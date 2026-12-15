#!usr/bin/env python3
import rclpy
from rclpy.node import Node

from sensor_msgs.msg import Image
from std_msgs.msg import Bool, String
from geometry_msgs.msg import Twist 
from cv_bridge import CvBridge
from ultralytics import YOLO

class PoseEstimationNode(Node):
 
   def __init__(self):
     super().__init__("yolo_pose_estimation")
     self.model              = YOLO('/home/user/ros2_ws/src/advanced_perception/models/yolov8n-pose.pt')
     self.subscription       = self.create_subscription(Image,'/camera/image_raw',self.image_callback,10)
     self.image_publisher    = self.create_publisher(Image,'/pose_estimation_result',10)
     self.pose_publisher     = self.create_publisher(String,'/human_pose',10)
     self.fall_publisher     = self.create_publisher(Bool,'/fall_detected',10)
     self.hands_up_publisher = self.create_publisher(Bool,'/hands_up',10)
     self.cmd_vel_publisher  = self.create_publisher(Twist,'/cmd_vel',10)
     self.bridge             = CvBridge()
     self.get_logger().info("YOLO Pose Node Started")

   def image_callback(self,msg):
       """ Performs
        """    
       img = self.bridge.imgmsg_to_cv2(msg,"bgr8") 

       results = self.model(img,verbose=False)
       if len(results[0].boxes) == 0:
         return

       # Check if results are valid and have keypoints
       if results and hasattr(results[0], 'keypoints') and results[0].keypoints.conf is not None:
        # Extract the keypoints and their confidence values
        keypoints = results[0].keypoints.xy.cpu().numpy()[0] #shape = (17,2)
        confidence = results[0].keypoints.conf.cpu().numpy()[0]
        
        pose_msg = String()
        pose_msg.data = str(keypoints.tolist())
        self.pose_publisher.publish(pose_msg)

        # --- Detect if hands are up ---:
        ''' Hands are up if both wrists are higher than s
           (y coordinate, higher is smallerin value)
                                                             '''
        left_shoulder  = keypoints[5]
        right_shoulder = keypoints[6]
        left_wrist     = keypoints[9]
        right_wrist    = keypoints[10]

        hands_up= bool(left_wrist[1]< left_shoulder[1] and right_wrist[1]<right_shoulder[1])
        gesture_msg = Bool()
        gesture_msg.data = hands_up
        self.hands_up_publisher.publish(gesture_msg)
        
        if hands_up:
          stop_msg = Twist()
          stop_msg.linear.x = 0.0
          stop_msg.linear.y = 0.0
          stop_msg.linear.z = 0.0
          
          stop_msg.angular.x = 0.0
          stop_msg.angular.y = 0.0
          stop_msg.angular.z = 0.0
          
          self.cmd_vel_publisher.publish(stop_msg)
          self.get_logger().info("Hands are up, Robot stopped")

        # --- Falling Detection ---:
        ''' if fallen--> nose and hips nearly same height
                                                             '''
        head      = keypoints[0] #nose
        left_hip  = keypoints[11]
        right_hip = keypoints[12]
        #compute hip centre:
        hip_y = (left_hip[1] + right_hip[1]) / 2
        fall_detected = bool(abs(head[1] - hip_y) < 50)
        
        fall_msg=Bool()
        fall_msg.data=fall_detected
        self.fall_publisher.publish(fall_msg)
        
        if fall_detected:
           self.get_logger().info("Emergency: FALL DETECTED")

       #yolo returns 17 keypoints, Confidence scores, Bounding box
       #type:numpy.ndarray
       annotated_frame=results[0].plot()

       #type: sensor_msgs/Image
       output_msg=self.bridge.cv2_to_imgmsg(annotated_frame,encoding='bgr8')
       
       self.image_publisher.publish(output_msg)



def main(args=None):
   rclpy.init(args=args)
   node=PoseEstimationNode()
   rclpy.spin(node)
   node.destroy_node()
   rclpy.shutdown()
   
if __name__=='__main__':
  main()
