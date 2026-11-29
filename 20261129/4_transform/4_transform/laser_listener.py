import rclpy
from rclpy.node import Node
from sensor_msgs.msg import LaserScan
from tf2_geometry_msgs import PointStamped
import tf2_ros
import math

class LaserListener(Node):
    def __init__(self):
        super().__init__('laser_listener')

        self.angle_increment = 0.0
        self.dot_cnt = 0
        self.scan_time = 0.0
        self.ranges = [0.0,]
        self.scan_sub = self.create_subscription(LaserScan, '/scan', self.scan_callback, 10)

        self.tf_buffer = tf2_ros.Buffer()
        self.tf_listener = tf2_ros.TransformListener(self.tf_buffer, self)  # buffer = memory space = notepad

        # self.timer1 = self.create_timer(self.time_increment * self.dot_cnt, self.print)
        # self.timer = self.create_timer(self.time_increment, self.lookup_tf)
        # self.timer = self.create_timer(self.scan_time, self.print)


    def scan_callback(self, scan: LaserScan):
        angle_increment = scan.angle_increment
        angle_min = scan.angle_min
        angle_max = scan.angle_max
        self.dot_cnt = int((angle_max - angle_min) / angle_increment)
        self.angle_increment = scan.angle_increment
        self.ranges = scan.ranges
        self.lookup_tf()

    def lookup_tf(self):
        point = PointStamped()  # point.x, y, z
        # point.header.frame_id = 'hello_base_link'
        point.header.frame_id = 'hello_laser'
        # point.header.frame_id = 'hello_base_link'
        point.header.stamp = rclpy.time.Time()

        print()
        for i in range(self.dot_cnt):
            point.point.x = self.ranges[i] * math.cos(self.angle_increment * i)
            point.point.y = self.ranges[i] * math.sin(self.angle_increment * i)
            point.point.z = 0.0

            try:
                transformed = self.tf_buffer.transform(point, 'hello_laser')
                # transformed = self.tf_buffer.transform(point, 'hello_base_link')
                # transformed = self.tf_buffer.transform(point, 'hello_odom')

                self.get_logger().info(f"TF point: x={transformed.point.x:.2f}, y={transformed.point.y:.2f}, z={transformed.point.z:.2f}")

            except Exception as e:
                self.get_logger().warn(f"TF not ready: {e}")

    def print(self):
        self.get_logger().info("------------------------------------------------------------------------")
        self.get_logger().info(f'Print Laser metadata: dot_cnt : {self.dot_cnt}')

def main():
    rclpy.init()
    node = LaserListener()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()
