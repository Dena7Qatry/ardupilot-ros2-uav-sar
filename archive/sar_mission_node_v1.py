#!/usr/bin/env python3
"""
SAR Mission Node.
 
Arms the copter, takes off to a set altitude, flies a lawnmower-pattern
search over the park world, then lands. Built on ArduPilot's AP_DDS
ROS2 interface (services + topics under /ap/...).
 
This is Copter-specific: unlike Plane, Copter has no separate TAKEOFF
flight mode. GUIDED mode handles both takeoff and waypoint navigation.
"""
 
import math
import time
 
import rclpy
from rclpy.node import Node
 
from ardupilot_msgs.msg import GlobalPosition
from ardupilot_msgs.srv import ArmMotors, ModeSwitch, Takeoff
from geographic_msgs.msg import GeoPoseStamped
from geopy import distance
 
# --- ArduCopter flight mode numbers (different from Plane's) ---
COPTER_MODE_GUIDED = 4
COPTER_MODE_LAND = 9
 
# MAVLink coordinate frame: global position, absolute altitude (AMSL)
FRAME_GLOBAL_INT = 5
 
# --- World-specific constants (from iris_hilly_sar.sdf) ---
ORIGIN_LAT = -35.363262
ORIGIN_LON = 149.165237
ORIGIN_ELEVATION = 584.0  # meters AMSL, from <spherical_coordinates><elevation>
EARTH_RADIUS = 6378137.0  # meters, used for local-to-latlon conversion
 
# --- Mission parameters ---
TAKEOFF_ALT_AGL = 15.0       # meters above ground, altitude to fly the search at
WAYPOINT_ACCEPT_RADIUS = 3.0  # meters; how close counts as "arrived"
 
 
def local_to_latlon(x, y):
    """Convert local ENU x,y (meters, from the world file) to lat/lon."""
    lat = ORIGIN_LAT + (y / EARTH_RADIUS) * (180 / math.pi)
    lon = ORIGIN_LON + (x / (EARTH_RADIUS * math.cos(math.radians(ORIGIN_LAT)))) * (180 / math.pi)
    return lat, lon
 
 
def generate_lawnmower(x_min, x_max, y_min, y_max, spacing):
    """Generate a boustrophedon (lawnmower) sweep covering the given area."""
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
    """Fly an autonomous lawnmower search pattern over the SAR test world."""
 
    def __init__(self):
     super().__init__("sar_mission_node")
 
        # --- Service clients ---
        self._client_arm = self.create_client(ArmMotors, "/ap/arm_motors")
        while not self._client_arm.wait_for_service(timeout_sec=1.0):
            self.get_logger().info("Waiting for /ap/arm_motors service...")
 
        self._client_mode_switch = self.create_client(ModeSwitch, "/ap/mode_switch")
        while not self._client_mode_switch.wait_for_service(timeout_sec=1.0):
            self.get_logger().info("Waiting for /ap/mode_switch service...")
 
        self._client_takeoff = self.create_client(Takeoff, "/ap/experimental/takeoff")
        while not self._client_takeoff.wait_for_service(timeout_sec=1.0):
            self.get_logger().info("Waiting for /ap/experimental/takeoff service...")
 
        # --- Publisher: send waypoint commands ---
        self._global_pos_pub = self.create_publisher(GlobalPosition, "/ap/cmd_gps_pose", 1)
 
        # --- Subscriber: track current position ---
        qos = rclpy.qos.QoSProfile(
            reliability=rclpy.qos.ReliabilityPolicy.BEST_EFFORT,
            durability=rclpy.qos.DurabilityPolicy.VOLATILE,
            depth=1,
        )
        self._subscription_geopose = self.create_subscription(
            GeoPoseStamped, "/ap/geopose/filtered", self._geopose_cb, qos
        )
        self._cur_geopose = None
 
    def _geopose_cb(self, msg: GeoPoseStamped):
        """Store the latest position estimate every time ArduPilot publishes one."""
        self._cur_geopose = msg
 
    # --- Arming ---
    def arm(self):
        req = ArmMotors.Request()
        req.arm = True
        future = self._client_arm.call_async(req)
        rclpy.spin_until_future_complete(self, future)
        return future.result()
 
    def arm_with_timeout(self, timeout_sec=30):
        start = self.get_clock().now()
        timeout = rclpy.duration.Duration(seconds=timeout_sec)
        armed = False
        while not armed and self.get_clock().now() - start < timeout:
            result = self.arm()
            armed = result.result if result else False
            time.sleep(1)
        return armed
 
    # --- Mode switching ---
    def switch_mode(self, mode):
        req = ModeSwitch.Request()
        req.mode = mode
        future = self._client_mode_switch.call_async(req)
        rclpy.spin_until_future_complete(self, future)
        return future.result()
 
    def switch_mode_with_timeout(self, desired_mode, timeout_sec=20):
        start = self.get_clock().now()
        timeout = rclpy.duration.Duration(seconds=timeout_sec)
        in_mode = False
        while not in_mode and self.get_clock().now() - start < timeout:
            result = self.switch_mode(desired_mode)
            in_mode = result.status or result.curr_mode == desired_mode
            time.sleep(1)
        return in_mode
 
    # --- Takeoff ---
    def takeoff(self, altitude_agl):
        req = Takeoff.Request()
        req.alt = altitude_agl
        future = self._client_takeoff.call_async(req)
        rclpy.spin_until_future_complete(self, future)
        return future.result()
 
    # --- Waypoint navigation ---
    def send_waypoint(self, lat, lon, alt_amsl):
        msg = GlobalPosition()
        msg.header.frame_id = "map"
        msg.coordinate_frame = FRAME_GLOBAL_INT
        msg.latitude = lat
        msg.longitude = lon
        msg.altitude = alt_amsl
        self._global_pos_pub.publish(msg)
 
    def distance_to_waypoint(self, lat, lon, alt_amsl):
        """Return 3D distance (m) from current position to a target lat/lon/alt."""
        if self._cur_geopose is None:
            return float("inf")
        cur = self._cur_geopose.pose.position
        flat_m = distance.distance((lat, lon), (cur.latitude, cur.longitude)).m
        vert_m = alt_amsl - cur.altitude
        return math.sqrt(flat_m**2 + vert_m**2)
 
    def fly_to_waypoint(self, lat, lon, alt_amsl, timeout_sec=60):
        """Send a waypoint and block until reached or timed out."""
        start = self.get_clock().now()
        timeout = rclpy.duration.Duration(seconds=timeout_sec)
        while self.get_clock().now() - start < timeout:
            self.send_waypoint(lat, lon, alt_amsl)
            rclpy.spin_once(self, timeout_sec=0.5)
            dist = self.distance_to_waypoint(lat, lon, alt_amsl)
            self.get_logger().info(f"Distance to waypoint: {dist:.1f} m")
            if dist < WAYPOINT_ACCEPT_RADIUS:
                return True
            time.sleep(1)
        return False
 
 
def main(args=None):
    rclpy.init(args=args)
    node = SarMissionNode()
 
    try:
        # 1. Arm
        if not node.arm_with_timeout():
            raise RuntimeError("Failed to arm")
        node.get_logger().info("Armed.")
 
        # 2. Switch to GUIDED (Copter needs no separate takeoff mode)
        if not node.switch_mode_with_timeout(COPTER_MODE_GUIDED):
            raise RuntimeError("Failed to switch to GUIDED")
        node.get_logger().info("In GUIDED mode.")
 
        # 3. Takeoff
        result = node.takeoff(TAKEOFF_ALT_AGL)
        if not result or not result.status:
            raise RuntimeError("Takeoff command failed")
        node.get_logger().info(f"Takeoff commanded to {TAKEOFF_ALT_AGL} m AGL.")
        time.sleep(10)  # give it time to climb before starting the search
 
        # 4. Generate and fly the lawnmower search pattern
        #    Area sized to cover all three actors in iris_hilly_sar.sdf:
        #    victim_1 (12,-10), victim_2 (-15,8), victim_3 (6,4)
        waypoints_latlon = generate_lawnmower(
            x_min=-20, x_max=17, y_min=-13, y_max=12, spacing=8
        )
        target_alt_amsl = ORIGIN_ELEVATION + TAKEOFF_ALT_AGL
 
        for i, (lat, lon) in enumerate(waypoints_latlon):
            node.get_logger().info(f"Flying to waypoint {i+1}/{len(waypoints_latlon)}")
            reached = node.fly_to_waypoint(lat, lon, target_alt_amsl)
            if not reached:
                node.get_logger().warn(f"Waypoint {i+1} not reached within timeout, continuing.")
 
        # 5. Land
        node.get_logger().info("Search complete. Landing.")
        node.switch_mode_with_timeout(COPTER_MODE_LAND)
 
    except KeyboardInterrupt:
        pass
    except RuntimeError as e:
        node.get_logger().error(str(e))
 
    node.destroy_node()
    rclpy.shutdown()
 
 
if __name__ == "__main__":
    main()
 

