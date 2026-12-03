import math
import time
from sensor_msgs.msg import LaserScan
from geometry_msgs.msg import TwistStamped
from nav_msgs.msg import Odometry
import rclpy
from rclpy.node import Node
from tf_transformations import euler_from_quaternion


class SimpleObstacleAvoiderAndEscaper(Node):
    def __init__(self):
        super().__init__('simple_obstacle_avoider_and_escaper')

        self.cmd_pub = self.create_publisher(TwistStamped, '/cmd_vel', 10)
        self.scan_sub = self.create_subscription(LaserScan, '/scan', self.scan_callback, 10)
        self.odom_sub = self.create_subscription(Odometry, '/odom', self.odom_callback, 10)

        self.state = "MOVE"

        self.front_threshold = 0.25
        self.linear_speed = 0.2
        self.angular_speed = 0.5
        
        self.current_yaw = 0.0
        self.target_yaw = 0.0
        self.yaw_tolerance = 0.05
        self.rotation_angle = math.pi / 6  # 30도

        self.turn_start_time = time.time()  # 마지막 직진 시각 (코너에서 시작하는 경우 대비)
        self.turn_duration_threshold = 5  # 회전 지속 한계 시간
        self.escape_front_threshold = 0.5
        self.escape_rotation_angle = math.pi / 3  # 60도

        self.turn_dir = 0

    def odom_callback(self, msg: Odometry):
        q = msg.pose.pose.orientation
        quat = [q.x, q.y, q.z, q.w]
        _, _, self.current_yaw = euler_from_quaternion(quat)

    def scan_callback(self, scan: LaserScan):
        left_vals = [distance for distance in scan.ranges[:31] if math.isfinite(distance)]
        left_avg = sum(left_vals) / len(left_vals) if left_vals else 0.0

        right_vals = [distance for distance in scan.ranges[-30:] if math.isfinite(distance)]
        right_avg = sum(right_vals) / len(right_vals) if right_vals else 0.0

        front_vals = left_vals + right_vals
        front_min = min(front_vals) if front_vals else float('inf')

        ts = TwistStamped()

        if self.state == "TURN":
            angle_diff = self.normalize_angle(self.target_yaw - self.current_yaw)

            if abs(angle_diff) > self.yaw_tolerance:
                turn_duration = time.time() - self.turn_start_time
                if turn_duration > self.turn_duration_threshold: 
                    self.state = "ESCAPE"

                ts.twist.linear.x = 0.0
                ts.twist.angular.z = self.angular_speed * (1 if angle_diff > 0 else -1)
            else:
                self.state = "MOVE"

        elif self.state == "MOVE":
            if front_min > self.front_threshold:
                self.turn_start_time = time.time()  # 마지막 직진 시각
                self.turn_dir = 0
                ts.twist.linear.x = self.linear_speed
                ts.twist.angular.z = 0.0
            else:
                self.state = "TURN"
                if self.turn_dir == 0:
                    self.turn_dir = 1 if left_avg > right_avg else -1
                self.target_yaw = self.normalize_angle(self.current_yaw + self.turn_dir * self.rotation_angle)

                ts.twist.linear.x = 0.0
                ts.twist.angular.z = self.angular_speed * self.turn_dir

        else :
            ts.twist.linear.x = -self.linear_speed  # 후진

            # 기존 임계값보다 여유롭게 후진을 한 뒤, 더 넓은 각으로 회전 후 직진
            if front_min > self.escape_front_threshold:
                self.turn_dir = 1 if left_avg > right_avg else -1
                self.target_yaw = self.normalize_angle(self.current_yaw + self.turn_dir * self.escape_rotation_angle)
                self.state = "TURN"
                self.turn_start_time = time.time()  # 회전 시작 시간 다시 초기화

            

        self.cmd_pub.publish(ts)  # 값이 설정된 TwistStamped 메세지를 Publish

    def normalize_angle(self, angle):
        return math.atan2(math.sin(angle), math.cos(angle))


def main():
    rclpy.init()
    node = SimpleObstacleAvoiderAndEscaper()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
