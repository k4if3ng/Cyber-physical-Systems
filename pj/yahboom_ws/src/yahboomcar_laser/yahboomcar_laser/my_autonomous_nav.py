import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist
from sensor_msgs.msg import LaserScan
import math
import numpy as np
import os

class MyAutonomousNav(Node):
    def __init__(self):
        super().__init__('my_autonomous_nav')
        
        # 订阅雷达数据 / Subscribe to laser scan data
        self.subscription = self.create_subscription(
            LaserScan,
            '/scan',
            self.scan_callback,
            10)
        self.subscription  # prevent unused variable warning

        # 发布速度指令 / Publish velocity commands
        self.publisher_ = self.create_publisher(Twist, '/cmd_vel', 10)
        
        # 参数设置 / Parameters
        self.declare_parameter('linear_speed', 0.3)
        self.declare_parameter('angular_speed', 1.0)
        self.declare_parameter('stop_distance', 0.4)
        
        self.linear_speed = self.get_parameter('linear_speed').value
        self.angular_speed = self.get_parameter('angular_speed').value
        self.stop_distance = self.get_parameter('stop_distance').value
        
        self.turn_state = 0 # 0: None, 1: Left, -1: Right

        self.get_logger().info('My Autonomous Navigation Node Started')

    def scan_callback(self, msg):
        # 处理雷达数据 / Process laser data
        ranges = np.array(msg.ranges)
        
        # 过滤无效数据 / Filter invalid data
        # 将小于 range_min 或大于 range_max 的值设为无穷大 / Set values < range_min or > range_max to infinity
        ranges[ranges < msg.range_min] = float('inf')
        ranges[ranges > msg.range_max] = float('inf')

        # 计算每个点的角度 / Calculate angle for each point
        # 生成角度数组 / Generate angle array
        angles = np.arange(msg.angle_min, msg.angle_max, msg.angle_increment)
        # 确保 angles 和 ranges 长度一致 (有时会有微小差异) / Ensure lengths match
        if len(angles) > len(ranges):
            angles = angles[:len(ranges)]
        elif len(angles) < len(ranges):
            # 如果 angles 短了，补齐 / If angles is shorter, pad it (rare case)
            # 简单起见，截断 ranges / For simplicity, truncate ranges
            ranges = ranges[:len(angles)]
            
        # 弧度转角度 / Radians to degrees
        angles_deg = angles * 180 / math.pi
        
        # 归一化角度到 [-180, 180] / Normalize angles
        # np.where(condition, x, y) -> if condition x else y
        angles_deg = np.where(angles_deg > 180, angles_deg - 360, angles_deg)
        angles_deg = np.where(angles_deg < -180, angles_deg + 360, angles_deg)

        # 定义角度范围 / Define angle ranges
        front_angle_range = 20
        side_angle_range = 60 
        
        # 使用 NumPy 布尔索引快速筛选 / Use NumPy boolean indexing for fast filtering
        # 前方区域 / Front region
        front_mask = (angles_deg >= -front_angle_range) & (angles_deg <= front_angle_range)
        # 左方区域 / Left region
        left_mask = (angles_deg > front_angle_range) & (angles_deg <= front_angle_range + side_angle_range)
        # 右方区域 / Right region
        right_mask = (angles_deg >= -(front_angle_range + side_angle_range)) & (angles_deg < -front_angle_range)
        
        # 计算各区域最小距离 / Calculate min distance for each region
        # 如果区域为空（没有点），设为无穷大 / If region is empty, set to infinity
        min_dist_front = np.min(ranges[front_mask]) if np.any(front_mask) else float('inf')
        min_dist_left = np.min(ranges[left_mask]) if np.any(left_mask) else float('inf')
        min_dist_right = np.min(ranges[right_mask]) if np.any(right_mask) else float('inf')

        # 避障逻辑 / Obstacle Avoidance Logic
        twist = Twist()
        
        # 安全距离阈值 / Safety distance thresholds
        backup_distance = 0.20 # 距离过近，需要后退 / Too close, need to backup
        
        # 0. 距离过近，紧急后退 / Too close, emergency backup
        if min_dist_front < backup_distance:
            self.get_logger().warning(f'Too Close! Backup: {min_dist_front:.2f}m')
            twist.linear.x = -0.15 # 后退速度 / Backup speed
            twist.angular.z = 0.0
            self.turn_state = 0 # 重置转向状态 / Reset turn state
            
        # 1. 前方有障碍物 / Obstacle in front
        elif min_dist_front < self.stop_distance:
            self.get_logger().info(f'Front Obstacle: {min_dist_front:.2f}m')
            twist.linear.x = 0.0
            
            # 如果没有正在进行的转向，决定方向 / If no ongoing turn, decide direction
            if self.turn_state == 0:
                if min_dist_left > min_dist_right:
                    self.turn_state = 1 # Left
                else:
                    self.turn_state = -1 # Right
            
            # 执行转向 / Execute turn
            if self.turn_state == 1:
                twist.angular.z = self.angular_speed 
                self.get_logger().info('Turning Left (Locked)')
            else:
                twist.angular.z = -self.angular_speed 
                self.get_logger().info('Turning Right (Locked)')
                
        # 2. 左方有障碍物 / Obstacle on left
        elif min_dist_left < self.stop_distance:
            self.get_logger().info(f'Left Obstacle: {min_dist_left:.2f}m')
            twist.linear.x = self.linear_speed * 0.5 
            twist.angular.z = -self.angular_speed * 0.8 # 向右转 / Turn Right
            self.turn_state = 0 # 重置转向状态 / Reset turn state
            
        # 3. 右方有障碍物 / Obstacle on right
        elif min_dist_right < self.stop_distance:
            self.get_logger().info(f'Right Obstacle: {min_dist_right:.2f}m')
            twist.linear.x = self.linear_speed * 0.5 
            twist.angular.z = self.angular_speed * 0.8 # 向左转 / Turn Left
            self.turn_state = 0 # 重置转向状态 / Reset turn state
            
        # 4. 无障碍物 / No obstacle
        else:
            self.get_logger().info('Forward')
            twist.linear.x = self.linear_speed
            twist.angular.z = 0.0
            self.turn_state = 0 # 重置转向状态 / Reset turn state

        self.publisher_.publish(twist)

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
    node = MyAutonomousNav()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.stop_robot()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()

if __name__ == '__main__':
    main()
