#!/usr/bin/env python3
"""
SAR Mission Node — timer-driven finite state machine.

Flies the full search-and-rescue mission over the hilly Gazebo world:

    WAIT_FOR_SERVICES -> ARM -> GUIDED -> TAKEOFF -> CLIMB
        -> SEARCH (lawnmower pattern, one waypoint at a time)
            |  detection from /sar/detections with confidence
            |  >= TRIGGER_CONF aborts the sweep and enters:
            -> VERIFY (hover in place, accumulate detections for
            |          VERIFY_DURATION seconds)
            |     enough evidence (count & confidence) -> REPORT
            |     otherwise                            -> resume SEARCH
            -> REPORT (estimate victim geo-position, publish JSON on
            |          /sar/victim_report, log it, resume SEARCH)
        -> RETURN_HOME (fly back above the launch point)
        -> LAND (LAND mode, mission done)

Built on ArduPilot's AP_DDS ROS 2 interface (services + topics under
/ap/...).  Copter-specific: Copter has no separate TAKEOFF flight mode,
GUIDED handles both takeoff and waypoint navigation.

Design notes (for the thesis write-up):

* The node is non-blocking.  A single timer callback advances the FSM
  every MISSION_TICK seconds; service responses and detection messages
  arrive through callbacks.  This is what makes the "verify target
  for 5-10 s" behaviour possible: the drone simply hovers (GUIDED
  holds the last setpoint) while the FSM keeps running and detection
  messages keep arriving.

* Detection messages come from the separate yolo_detection_node
  (vision_msgs/Detection2DArray on /sar/detections).  The mission node
  never talks to YOLO directly -- the two nodes only share this topic,
  so either side can be replaced independently.

* Localisation (v1): the victim is assumed to be directly below the
  UAV (nadir camera assumption).  The pixel offset of the detection
  from the image centre is converted to a ground offset using the
  camera's horizontal FOV and the UAV's approximate AGL.  This is a
  documented simplification; refining it (camera pose, terrain model)
  is future work.
"""

import json
import math

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy

from geographic_msgs.msg import GeoPoseStamped
from ardupilot_msgs.msg import GlobalPosition
from ardupilot_msgs.srv import ArmMotors, ModeSwitch, Takeoff
from vision_msgs.msg import Detection2DArray
from std_msgs.msg import String


# ============================================================
# ArduPilot / MAVLink constants
# ============================================================

# ArduCopter flight mode numbers (different from Plane's).
COPTER_MODE_GUIDED = 4
COPTER_MODE_LAND = 9

# MAVLink coordinate frame: global position, altitude AMSL.
FRAME_GLOBAL_INT = 5

# ============================================================
# World-specific constants (from iris_hilly_sar_terrain.sdf)
# ============================================================

ORIGIN_LAT = -35.363262
ORIGIN_LON = 149.165237
ORIGIN_ELEVATION = 584.0   # meters AMSL, <spherical_coordinates><elevation>
EARTH_RADIUS = 6378137.0   # meters

# ============================================================
# Mission parameters (all overridable as ROS parameters)
# ============================================================

TAKEOFF_ALT_AGL = 10.0     # cruise altitude; ~5 m clearance over the
                           # ~4.5 m max terrain inside the search area, and keeps
                           # persons large enough for detection
WAYPOINT_ACCEPT_RADIUS = 3.0
WAYPOINT_TIMEOUT = 120.0   # give up on a waypoint after this long

# Search area in local Gazebo coordinates.  Sized to cover all victims:
#   victim_1 (12.88, -21.28), victim_2 (-18.23, -0.3), victim_3 (18, 23)
# (X_MAX 26 puts a lane within the ~5.5 m camera footprint of victim_3;
#  Y_MAX 26 covers the northern hill where victim_3 sits)
X_MIN, X_MAX = -20.0, 26.0
Y_MIN, Y_MAX = -26.0, 26.0
SPACING = 8.0

# Detection verification thresholds.
TRIGGER_CONF = 0.40        # detection confidence that interrupts the search
CONFIRM_CONF = 0.50        # best confidence required after VERIFY
VERIFY_DURATION = 5.0      # seconds spent verifying (5-10 s per the FSM)
MIN_VERIF_DETECTIONS = 3   # detection messages required during VERIFY

# Camera (gimbal) assumptions for localisation.
CAMERA_HFOV_DEG = 57.3     # gimbal camera horizontal field of view (1.0 rad)
MISSION_TICK = 0.2         # FSM timer period (seconds)


def local_to_latlon(x, y):
    """Convert local ENU x,y (meters, Gazebo world frame) to lat/lon."""
    lat = ORIGIN_LAT + (y / EARTH_RADIUS) * (180.0 / math.pi)
    lon = ORIGIN_LON + (
        x / (EARTH_RADIUS * math.cos(math.radians(ORIGIN_LAT)))
    ) * (180.0 / math.pi)
    return lat, lon


def latlon_to_local(lat, lon):
    """Convert lat/lon to local ENU x,y meters relative to the world origin."""
    north = math.radians(lat - ORIGIN_LAT) * EARTH_RADIUS
    east = math.radians(lon - ORIGIN_LON) * EARTH_RADIUS * math.cos(
        math.radians(ORIGIN_LAT))
    return east, north


def generate_lawnmower(x_min, x_max, y_min, y_max, spacing):
    """Generate a boustrophedon (lawnmower) sweep over the search area."""
    waypoints = []
    x = x_min
    going_up = True
    while x <= x_max:
        if going_up:
            waypoints.append((x, y_min))
            waypoints.append((x, y_max))
        else:
            waypoints.append((x, y_max))
            waypoints.append((x, y_min))
        x += spacing
        going_up = not going_up
    return [local_to_latlon(x, y) for x, y in waypoints]


class SarMissionNode(Node):
    """Autonomous SAR mission: search, verify detections, report victims."""

    def __init__(self):
        super().__init__("sar_mission_node")

        # ------------------------------------------------------
        # Parameters
        # ------------------------------------------------------
        self.declare_parameter("takeoff_alt_agl", TAKEOFF_ALT_AGL)
        self.declare_parameter("waypoint_accept_radius", WAYPOINT_ACCEPT_RADIUS)
        self.declare_parameter("waypoint_timeout", WAYPOINT_TIMEOUT)
        self.declare_parameter("trigger_conf", TRIGGER_CONF)
        self.declare_parameter("confirm_conf", CONFIRM_CONF)
        self.declare_parameter("verify_duration", VERIFY_DURATION)
        self.declare_parameter("min_verif_detections", MIN_VERIF_DETECTIONS)

        self.takeoff_alt_agl = self.get_parameter("takeoff_alt_agl").value
        self.wp_accept = self.get_parameter("waypoint_accept_radius").value
        self.wp_timeout = self.get_parameter("waypoint_timeout").value
        self.trigger_conf = self.get_parameter("trigger_conf").value
        self.confirm_conf = self.get_parameter("confirm_conf").value
        self.verify_duration = self.get_parameter("verify_duration").value
        self.min_verif = self.get_parameter("min_verif_detections").value

        # Cruise altitude (AMSL) for the whole search.
        self.cruise_alt_amsl = ORIGIN_ELEVATION + self.takeoff_alt_agl

        # ------------------------------------------------------
        # Service clients (AP_DDS)
        # ------------------------------------------------------
        self._client_arm = self.create_client(ArmMotors, "/ap/arm_motors")
        self._client_mode = self.create_client(ModeSwitch, "/ap/mode_switch")
        self._client_takeoff = self.create_client(
            Takeoff, "/ap/experimental/takeoff")

        # ------------------------------------------------------
        # Publishers
        # ------------------------------------------------------
        # GUIDED-mode target: lat/lon/alt the drone should fly to.
        self._cmd_gps_pub = self.create_publisher(
            GlobalPosition, "/ap/cmd_gps_pose", 10)
        # Victim reports (JSON strings) consumed by logging/GUI/analysis.
        self._victim_pub = self.create_publisher(String, "/sar/victim_report", 10)

        # ------------------------------------------------------
        # Subscribers
        # ------------------------------------------------------
        # AP_DDS publishes telemetry best-effort; a RELIABLE subscriber
        # would silently receive nothing.
        qos_sensor = QoSProfile(
            reliability=ReliabilityPolicy.BEST_EFFORT,
            durability=DurabilityPolicy.VOLATILE,
            depth=1)
        self._geopose_sub = self.create_subscription(
            GeoPoseStamped, "/ap/geopose/filtered", self._geopose_cb,
            qos_sensor)

        # Detections from yolo_detection_node.
        self._detections_sub = self.create_subscription(
            Detection2DArray, "/sar/detections", self._detections_cb, 10)

        # ------------------------------------------------------
        # Vehicle state
        # ------------------------------------------------------
        self._cur_geopose = None        # latest GeoPoseStamped
        self._victim_reports = []       # accumulated JSON reports

        # ------------------------------------------------------
        # Mission / FSM state
        # ------------------------------------------------------
        self.state = "WAIT_FOR_SERVICES"

        # Waypoint handling.  Sub-states within SEARCH:
        #   "SEND" - publish the current waypoint target
        #   "FLY"  - monitor progress towards it
        self.waypoints = generate_lawnmower(X_MIN, X_MAX, Y_MIN, Y_MAX, SPACING)
        self.wp_index = 0
        self.wp_substate = "SEND"
        self.wp_start_time = None

        # Already-reported victim positions (lat, lon) for duplicate
        # suppression: a re-detection near a reported victim is ignored.
        self.reported_positions = []

        # Verification bookkeeping.
        self.verify_start_time = None
        self.trigger_geopose = None     # UAV pose when the detection fired
        self.verify_confs = []          # confidences seen during VERIFY
        self.verify_last_pixel = None   # last bbox centre (u, v)

        # ------------------------------------------------------
        # FSM timer
        # ------------------------------------------------------
        self.mission_timer = self.create_timer(MISSION_TICK, self.mission_step)

        self.get_logger().info(
            f"SAR mission node started. {len(self.waypoints)} search "
            f"waypoints, cruise altitude {self.takeoff_alt_agl:.0f} m AGL.")

    # ========================================================
    # Callbacks
    # ========================================================

    def _geopose_cb(self, msg: GeoPoseStamped):
        """Store the latest position estimate from ArduPilot."""
        self._cur_geopose = msg

    def _detections_cb(self, msg: Detection2DArray):
        """Handle incoming detections from the YOLO node."""
        persons = []
        for det in msg.detections:
            for hyp in det.results:
                score = float(hyp.hypothesis.score)
                if hyp.hypothesis.class_id in ("person", "0") \
                        and score >= self.trigger_conf:
                    persons.append((score, det))
                    break

        if not persons:
            return

        best_score, best_det = max(persons, key=lambda p: p[0])
        best_score = round(best_score, 2)

        if self.state == "SEARCH" and self.wp_substate == "FLY":
            # Ignore re-detections whose projected estimate falls within
            # 8 m of an already-reported victim estimate (estimate-to-
            # estimate comparison; the UAV's current position is irrelevant
            # because the hold moves it around the sighting point).
            if self._cur_geopose is not None:
                est_lat, est_lon = self._project_pixel_to_ground(
                    best_det.bbox.center.position.x,
                    best_det.bbox.center.position.y,
                    self._cur_geopose)
                for rlat, rlon in self.reported_positions:
                    d = self._haversine_flat(est_lat, est_lon, rlat, rlon)
                    if d < 8.0:
                        self.get_logger().info(
                            f"Detection ignored: estimate {d:.1f} m from "
                            f"reported victim", throttle_duration_sec=5.0)
                        return
            # A candidate victim appeared mid-sweep: interrupt the search
            # and HOLD in place, so the sighting stays in the nadir view
            # while the aircraft is stationary and level (no projection
            # error is introduced into the hold target).
            pos = self._cur_geopose.pose.position
            self.send_waypoint(pos.latitude, pos.longitude, pos.altitude)
            self.get_logger().info(
                f"Detection (conf {best_score:.2f}) -> VERIFY "
                f"(holding {self.verify_duration:.0f} s)")
            self.verify_start_time = self.now_sec()
            self.trigger_geopose = self._cur_geopose
            self.verify_confs = [best_score]
            u = best_det.bbox.center.position.x
            v = best_det.bbox.center.position.y
            self.verify_last_pixel = (u, v)   # frozen at trigger time
            self.state = "VERIFY"

        elif self.state == "VERIFY":
            # Accumulate evidence while holding. The pixel stays frozen at
            # the trigger sighting (closest approach to the target).
            self.verify_confs.append(best_score)

    def now_sec(self):
        """Current sim time in seconds (header stamps come from /clock)."""
        if self._cur_geopose is not None:
            return self._cur_geopose.header.stamp.sec + \
                self._cur_geopose.header.stamp.nanosec * 1e-9
        return self.get_clock().now().nanoseconds * 1e-9

    # ========================================================
    # FSM
    # ========================================================

    def mission_step(self):
        """One tick of the mission finite state machine."""

        if self.state == "WAIT_FOR_SERVICES":
            if (self._client_arm.service_is_ready()
                    and self._client_mode.service_is_ready()
                    and self._client_takeoff.service_is_ready()):
                self.get_logger().info("ArduPilot services available -> ARM")
                self.state = "ARM"
            else:
                self.get_logger().info("Waiting for ArduPilot services...",
                                       throttle_duration_sec=5.0)

        elif self.state == "ARM":
            req = ArmMotors.Request()
            req.arm = True
            self._client_arm.call_async(req).add_done_callback(
                self._arm_done)
            self.state = "ARMING"

        elif self.state == "ARMING":
            pass    # advanced by _arm_done

        elif self.state == "GUIDED":
            req = ModeSwitch.Request()
            req.mode = COPTER_MODE_GUIDED
            self._client_mode.call_async(req).add_done_callback(
                self._guided_done)
            self.state = "SWITCHING_MODE"

        elif self.state == "SWITCHING_MODE":
            pass    # advanced by _guided_done

        elif self.state == "TAKEOFF":
            req = Takeoff.Request()
            req.alt = self.takeoff_alt_agl
            self._client_takeoff.call_async(req).add_done_callback(
                self._takeoff_done)
            self.state = "CLIMBING"

        elif self.state == "CLIMBING":
            self.check_takeoff_complete()

        elif self.state == "SEARCH":
            self.search_step()

        elif self.state == "VERIFY":
            self.verify_step()

        elif self.state == "REPORT":
            self.report_step()

        elif self.state == "RETURN_HOME":
            self.return_home_step()

        elif self.state == "LAND":
            req = ModeSwitch.Request()
            req.mode = COPTER_MODE_LAND
            self._client_mode.call_async(req).add_done_callback(
                self._land_done)
            self.state = "LANDING"

        elif self.state == "LANDING":
            pass    # advanced by _land_done

        elif self.state == "DONE":
            pass

    # ========================================================
    # Service response callbacks
    # ========================================================

    def _arm_done(self, future):
        try:
            resp = future.result()
            if resp.result:
                self.get_logger().info("Armed -> GUIDED")
                self.state = "GUIDED"
            else:
                self.get_logger().error("Arm rejected, retrying")
                self.state = "ARM"
        except Exception as e:      # noqa: BLE001
            self.get_logger().error(f"Arm service failed: {e}")
            self.state = "ARM"

    def _guided_done(self, future):
        try:
            resp = future.result()
            if resp.status:
                self.get_logger().info(
                    f"GUIDED active -> TAKEOFF to {self.takeoff_alt_agl:.0f} m")
                self.state = "TAKEOFF"
            else:
                self.get_logger().error("GUIDED switch failed, retrying")
                self.state = "GUIDED"
        except Exception as e:      # noqa: BLE001
            self.get_logger().error(f"Mode switch failed: {e}")
            self.state = "GUIDED"

    def _takeoff_done(self, future):
        try:
            resp = future.result()
            if resp.status:
                self.get_logger().info("Takeoff accepted, climbing...")
            else:
                self.get_logger().error("Takeoff rejected, retrying")
                self.state = "TAKEOFF"
        except Exception as e:      # noqa: BLE001
            self.get_logger().error(f"Takeoff service failed: {e}")
            self.state = "TAKEOFF"

    def _land_done(self, future):
        try:
            resp = future.result()
            if resp.status:
                n = len(self._victim_reports)
                self.get_logger().info(
                    f"LAND mode active. Mission complete — "
                    f"{n} victim(s) reported.")
                for r in self._victim_reports:
                    self.get_logger().info(f"  report: {r}")
                self.state = "DONE"
            else:
                self.get_logger().error("LAND switch failed, retrying")
                self.state = "LAND"
        except Exception as e:      # noqa: BLE001
            self.get_logger().error(f"LAND switch failed: {e}")
            self.state = "LAND"

    # ========================================================
    # Climb
    # ========================================================

    def check_takeoff_complete(self):
        if self._cur_geopose is None:
            return
        cur_alt = self._cur_geopose.pose.position.altitude
        error = cur_alt - self.cruise_alt_amsl
        if abs(error) <= 1.0:
            self.get_logger().info(
                f"Cruise altitude reached ({cur_alt:.1f} m AMSL) -> SEARCH")
            self.wp_index = 0
            self.wp_substate = "SEND"
            self.state = "SEARCH"

    # ========================================================
    # Search (lawnmower)
    # ========================================================

    def search_step(self):
        """Advance the lawnmower sweep, waypoint by waypoint."""

        if self.wp_substate == "SEND":
            if self.wp_index >= len(self.waypoints):
                self.get_logger().info(
                    "Search area complete -> RETURN_HOME")
                self.state = "RETURN_HOME"
                return

            lat, lon = self.waypoints[self.wp_index]
            self.send_waypoint(lat, lon, self.cruise_alt_amsl)
            self.wp_substate = "FLY"
            self.wp_start_time = self.now_sec()
            self.get_logger().info(
                f"Waypoint {self.wp_index + 1}/{len(self.waypoints)}: "
                f"lat={lat:.7f} lon={lon:.7f}")

        elif self.wp_substate == "FLY":
            lat, lon = self.waypoints[self.wp_index]
            dist = self.distance_to(lat, lon)

            if dist <= self.wp_accept:
                self.get_logger().info(
                    f"Waypoint {self.wp_index + 1} reached "
                    f"({dist:.1f} m). Next leg.")
                self.wp_index += 1
                self.wp_substate = "SEND"

            elif self.now_sec() - self.wp_start_time > self.wp_timeout:
                self.get_logger().warn(
                    f"Waypoint {self.wp_index + 1} timed out, skipping.")
                self.wp_index += 1
                self.wp_substate = "SEND"
            else:
                self.get_logger().info(
                    f"-> wp {self.wp_index + 1}: {dist:.1f} m",
                    throttle_duration_sec=3.0)

    # ========================================================
    # Verify (hover and accumulate evidence)
    # ========================================================

    def verify_step(self):
        """Hover over the victim while collecting detections, then decide."""

        elapsed = self.now_sec() - self.verify_start_time
        if elapsed < self.verify_duration:
            self.get_logger().info(
                f"VERIFY: {elapsed:.1f}/{self.verify_duration:.0f} s, "
                f"{len(self.verify_confs)} detections",
                throttle_duration_sec=2.0)
            return

        n = len(self.verify_confs)
        best = max(self.verify_confs) if self.verify_confs else 0.0
        mean = sum(self.verify_confs) / n if n else 0.0

        if n >= self.min_verif and best >= self.confirm_conf:
            self.get_logger().info(
                f"Target confirmed ({n} detections, best {best:.2f}, "
                f"mean {mean:.2f}) -> REPORT")
            self.state = "REPORT"
        else:
            self.get_logger().info(
                f"Target NOT confirmed ({n} detections, best {best:.2f}) "
                f"-> resume SEARCH")
            self.state = "SEARCH"
            self.wp_substate = "SEND"   # re-send the leg target after hold

    # ========================================================
    # Report (localise victim and publish)
    # ========================================================

    def report_step(self):
        """Estimate the victim's geo-position and publish a report.

        V1 localisation: nadir-camera assumption.  The pixel offset of
        the detection from the image centre is projected onto the ground
        using the camera FOV and the approximate AGL of the UAV.
        """
        pose_src = self.trigger_geopose or self._cur_geopose
        if pose_src is None:
            self.get_logger().warn("No geopose for report, resuming search")
            self.state = "SEARCH"
            self.wp_substate = "SEND"
            return

        pos = pose_src.pose.position
        uav_lat = pos.latitude
        uav_lon = pos.longitude
        uav_agl = max(pos.altitude - ORIGIN_ELEVATION, 1.0)

        # Pixel -> ground offset (nadir assumption).
        ground_width = 2.0 * uav_agl * math.tan(
            math.radians(CAMERA_HFOV_DEG) / 2.0)
        dx_east = 0.0
        dy_north = 0.0
        if self.verify_last_pixel is not None:
            u, v = self.verify_last_pixel
            img_w = 640.0     # gimbal camera resolution (see camera_info)
            img_h = 480.0
            dx_east = (u - img_w / 2.0) / img_w * ground_width
            dy_north = -(v - img_h / 2.0) / img_h * ground_width

        vic_lat, vic_lon = self._add_offset(
            uav_lat, uav_lon, dx_east, dy_north)

        report = {
            "victim_id": len(self._victim_reports) + 1,
            "latitude": round(vic_lat, 7),
            "longitude": round(vic_lon, 7),
            "confidence": round(max(self.verify_confs), 2),
            "n_detections": len(self.verify_confs),
            "pixel": list(self.verify_last_pixel) if
            self.verify_last_pixel else None,
            "uav_lat": round(uav_lat, 7),
            "uav_lon": round(uav_lon, 7),
        }
        self._victim_reports.append(json.dumps(report))
        self.reported_positions.append((vic_lat, vic_lon))
        msg = String()
        msg.data = json.dumps(report)
        self._victim_pub.publish(msg)

        self.get_logger().info(
            f"*** VICTIM REPORTED #{report['victim_id']}: "
            f"lat={vic_lat:.7f} lon={vic_lon:.7f} "
            f"conf={report['confidence']} ({report['n_detections']} dets) ***")

        # Resume the sweep on the same leg (re-send the leg target: the
        # hold overwrote the guided setpoint).
        self.state = "SEARCH"
        self.wp_substate = "SEND"

    def _add_offset(self, lat, lon, east_m, north_m):
        """Apply a local ENU offset (meters) to a lat/lon, return lat/lon."""
        e, n = latlon_to_local(lat, lon)
        return local_to_latlon(e + east_m, n + north_m)

    # ========================================================
    # Return home and land
    # ========================================================

    def return_home_step(self):
        """Fly back above the launch point, then land."""
        dist = self.distance_to(ORIGIN_LAT, ORIGIN_LON)
        if self._cur_geopose is None:
            return
        if dist <= self.wp_accept:
            self.get_logger().info(f"Home reached ({dist:.1f} m) -> LAND")
            self.state = "LAND"
            return
        # Re-send the home target periodically (GUIDED holds last target).
        if not hasattr(self, "_rth_last_send") or \
                self.now_sec() - self._rth_last_send > 5.0:
            self.send_waypoint(ORIGIN_LAT, ORIGIN_LON, self.cruise_alt_amsl)
            self._rth_last_send = self.now_sec()
        self.get_logger().info(f"Returning home: {dist:.1f} m",
                               throttle_duration_sec=3.0)

    # ========================================================
    # Command + geometry helpers
    # ========================================================

    def _project_pixel_to_ground(self, u, v, geopose):
        """Heading-aware pixel->ground projection (nadir camera, body-fixed):
        the image axes rotate with the vehicle yaw, so the pixel offset is
        rotated into ENU by the geopose quaternion heading before being
        applied to the UAV position. Used for duplicate-suppression
        estimates."""
        pos = geopose.pose.position
        uav_agl = max(pos.altitude - ORIGIN_ELEVATION, 1.0)
        img_w, img_h = 640.0, 480.0
        half_tan = math.tan(math.radians(CAMERA_HFOV_DEG) / 2.0)
        half_span_x = uav_agl * half_tan
        half_span_y = half_span_x * (img_h / img_w)
        u_off = (u - img_w / 2.0) / (img_w / 2.0) * half_span_x
        v_off = (v - img_h / 2.0) / (img_h / 2.0) * half_span_y
        q = geopose.pose.orientation
        yaw_enu = math.atan2(
            2.0 * (q.w * q.z + q.x * q.y),
            1.0 - 2.0 * (q.y * q.y + q.z * q.z))
        heading = math.pi / 2.0 - yaw_enu
        ch, sh = math.cos(heading), math.sin(heading)
        east = u_off * ch - v_off * sh
        north = -u_off * sh - v_off * ch
        return self._add_offset(pos.latitude, pos.longitude, east, north)

    def send_waypoint(self, lat, lon, alt_amsl):
        """Publish a GUIDED-mode GPS target to ArduPilot."""
        msg = GlobalPosition()
        msg.header.frame_id = "map"
        msg.coordinate_frame = FRAME_GLOBAL_INT
        msg.latitude = lat
        msg.longitude = lon
        msg.altitude = alt_amsl
        self._cmd_gps_pub.publish(msg)

    def distance_to(self, lat, lon):
        """Horizontal distance (m) from the UAV to a lat/lon target."""
        if self._cur_geopose is None:
            return float("inf")
        pos = self._cur_geopose.pose.position
        return self._haversine_flat(
            pos.latitude, pos.longitude, lat, lon)

    @staticmethod
    def _haversine_flat(lat1, lon1, lat2, lon2):
        """Flat-earth distance (m) between two nearby lat/lon points."""
        dlat = math.radians(lat2 - lat1)
        dlon = math.radians(lon2 - lon1)
        mean_lat = math.radians((lat1 + lat2) / 2.0)
        north = dlat * EARTH_RADIUS
        east = dlon * EARTH_RADIUS * math.cos(mean_lat)
        return math.sqrt(north ** 2 + east ** 2)


# ============================================================
# Main
# ============================================================

def main(args=None):
    rclpy.init(args=args)
    node = SarMissionNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
