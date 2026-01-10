import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Image
from geometry_msgs.msg import Twist
from std_msgs.msg import Int32
from cv_bridge import CvBridge
import cv2
import numpy as np
import os
import time

class VisualFollower(Node):
    def __init__(self):
        super().__init__('visual_follower')
        
        # Subscribe to the image topic published by sub_img node
        self.subscription = self.create_subscription(
            Image,
            '/esp32_img',
            self.image_callback,
            10)
        
        # Publisher for robot control
        self.publisher = self.create_publisher(Twist, '/cmd_vel', 10)
        
        # Publisher for servo control (Camera Tilt)
        self.servo_pub = self.create_publisher(Int32, '/servo_s2', 10)
        
        # Publisher for debug image
        self.debug_pub = self.create_publisher(Image, '/visual_follower/debug_img', 10)
        
        # Set initial camera position (0 degrees is usually horizontal)
        # Check periodically until subscriber is found
        self.timer = self.create_timer(0.5, self.init_camera_pos)

        self.bridge = CvBridge()
        
        # Define color range for tracking (e.g., YELLOW)
        # Adjust these values based on your environment and target object
        self.lower_color = np.array([20, 100, 100])
        self.upper_color = np.array([30, 255, 255])
        
        # Control variables
        self.prev_error_x = 0
        self.last_seen_time = 0
        self.last_error_x = 0
        
        self.get_logger().info('Visual Follower Node Started')

    def init_camera_pos(self):
        # Check if anyone is listening (the car's base node)
        if self.servo_pub.get_subscription_count() > 0:
            # Set camera to look straight ahead (0 degrees)
            # Range is typically -90 to 90
            msg = Int32()
            msg.data = 0 
            self.servo_pub.publish(msg)
            self.get_logger().info(f'Initialized camera tilt to {msg.data} degrees')
            self.timer.cancel()
        else:
            self.get_logger().info('Waiting for servo subscriber...')

    def image_callback(self, msg):
        try:
            cv_image = self.bridge.imgmsg_to_cv2(msg, "bgr8")
        except Exception as e:
            self.get_logger().error(f'Error converting image: {e}')
            return

        # Pre-processing: Gaussian Blur to reduce noise
        blurred = cv2.GaussianBlur(cv_image, (5, 5), 0)
        
        # Convert to HSV
        hsv = cv2.cvtColor(blurred, cv2.COLOR_BGR2HSV)
        
        # Create mask
        mask = cv2.inRange(hsv, self.lower_color, self.upper_color)
        
        # Morphological operations to remove noise
        kernel = np.ones((5, 5), np.uint8)
        mask = cv2.erode(mask, kernel, iterations=2)
        mask = cv2.dilate(mask, kernel, iterations=2)
        
        # Find contours
        contours, _ = cv2.findContours(mask, cv2.RETR_TREE, cv2.CHAIN_APPROX_SIMPLE)
        
        twist = Twist()
        height, width, _ = cv_image.shape
        
        if contours:
            # Find the largest contour
            c = max(contours, key=cv2.contourArea)
            
            # Calculate centroid
            M = cv2.moments(c)
            if M['m00'] > 0:
                cx = int(M['m10'] / M['m00'])
                cy = int(M['m01'] / M['m00'])
                
                # Update tracking info
                self.last_seen_time = time.time()
                error_x = cx - width / 2
                self.last_error_x = error_x
                
                # PD Control for angular velocity
                # Kp: Proportional gain, Kd: Derivative gain
                kp = 0.006
                kd = 0.003
                derivative = error_x - self.prev_error_x
                twist.angular.z = - (kp * error_x + kd * derivative)
                self.prev_error_x = error_x
                
                # Linear velocity control based on distance (area)
                area = cv2.contourArea(c)
                target_area = 20000 # Adjust based on desired stop distance
                
                if area < target_area:
                    # Move faster when far away, slower when close
                    speed_factor = 1.0 - (area / target_area)
                    twist.linear.x = 0.1 + (speed_factor * 0.2)
                    # Cap max speed
                    twist.linear.x = min(twist.linear.x, 0.3)
                else:
                    # Stop if close enough
                    twist.linear.x = 0.0
                
                # Visualization
                cv2.circle(cv_image, (cx, cy), 10, (0, 255, 0), -1)
                cv2.drawContours(cv_image, [c], -1, (0, 255, 0), 2)
                cv2.putText(cv_image, f"Area: {int(area)}", (10, 30), cv2.FONT_HERSHEY_SIMPLEX, 0.7, (0, 255, 0), 2)
                
        else:
            # Target Lost Logic
            # If lost recently, search in the last known direction
            if time.time() - self.last_seen_time < 2.0:
                if self.last_error_x > 0:
                    twist.angular.z = -0.5 # Turn right
                else:
                    twist.angular.z = 0.5 # Turn left
                twist.linear.x = 0.0
                cv2.putText(cv_image, "Searching...", (10, 30), cv2.FONT_HERSHEY_SIMPLEX, 0.7, (0, 0, 255), 2)
            else:
                # Stop if lost for too long
                twist.linear.x = 0.0
                twist.angular.z = 0.0
                self.prev_error_x = 0
                cv2.putText(cv_image, "Target Lost", (10, 30), cv2.FONT_HERSHEY_SIMPLEX, 0.7, (0, 0, 255), 2)
            
        self.publisher.publish(twist)
        
        # Publish debug image
        try:
            debug_msg = self.bridge.cv2_to_imgmsg(cv_image, "bgr8")
            self.debug_pub.publish(debug_msg)
        except Exception as e:
            pass
        
        # Show image (optional, might not work over SSH without X forwarding)
        # cv2.imshow("Camera View", cv_image)
        # cv2.waitKey(1)

    def stop_robot(self):
        print('Stopping robot...')
        try:
            # 尝试通过发布者停止 / Try to stop via publisher
            stop_twist = Twist()
            self.publisher_.publish(stop_twist)
        except Exception as e:
            print(f'Failed to publish stop command via node: {e}')
            # 如果失败，使用系统命令 / If failed, use system command
            cmd = "ros2 topic pub --once /cmd_vel geometry_msgs/msg/Twist \"{linear: {x: 0.0, y: 0.0, z: 0.0}, angular: {x: 0.0, y: 0.0, z: 0.0}}\""
            os.system(cmd)

def main(args=None):
    rclpy.init(args=args)
    visual_follower = VisualFollower()
    try:
        rclpy.spin(visual_follower)
    except KeyboardInterrupt:
        pass
    finally:
        visual_follower.stop_robot()
        visual_follower.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()

if __name__ == '__main__':
    main()
