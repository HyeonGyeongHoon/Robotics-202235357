"""
엔코더 count -> Odometry (/odom) + TF (odom -> base_footprint)

ESP32(micro-ROS)가 보내는 /encoder_counts ([FL, FR, RL, RR] 누적 count)를 받아
차동 구동(4륜 스키드 스티어) 운동학으로 로봇의 x, y, theta 를 적분한다.

Gazebo 에서는 DiffDrive 플러그인이 해주던 일을 실제 로봇에서는 이 노드가 대신한다.
"""
import math

import rclpy
from rclpy.node import Node
from std_msgs.msg import Int32MultiArray
from nav_msgs.msg import Odometry
from geometry_msgs.msg import TransformStamped
from tf2_ros import TransformBroadcaster


FL, FR, RL, RR = 0, 1, 2, 3


class OdomDynamicTF(Node):
    def __init__(self):
        super().__init__('odom_dynamic_tf')

        # URDF(pcb_robot.urdf) + 엔코더 사양에서 가져온 값. launch 에서 바꿀 수 있게 파라미터로 둔다.
        self.declare_parameter('wheel_radius', 0.0325)       # 바퀴 collision cylinder 반지름 [m]
        self.declare_parameter('wheel_separation', 0.145)    # 좌우 바퀴 간격 (0.0725 * 2) [m], 360° 회전 실험으로 보정
        self.declare_parameter('counts_per_rev', 8332)       # 2083 pulse * 4 (쿼드러처)
        self.declare_parameter('odom_frame', 'odom')
        self.declare_parameter('base_frame', 'base_footprint')  # URDF 트리의 루트
        self.declare_parameter('max_delta_counts', 2000)     # 한 번에 이보다 많이 변하면 ESP32 리셋으로 판단
        # 좌/우 이동거리에 쓸 엔코더 (0=FL, 1=FR, 2=RL, 3=RR).
        # 실습 로봇은 RL 엔코더가 고장(핀 레벨 로그로 A/B 모두 고정 확인)이라 left_wheels:=[0] 으로 실행한다.
        self.declare_parameter('left_wheels', [FL, RL])
        self.declare_parameter('right_wheels', [FR, RR])

        self.r = self.get_parameter('wheel_radius').value
        self.W = self.get_parameter('wheel_separation').value
        self.cpr = self.get_parameter('counts_per_rev').value
        self.odom_frame = self.get_parameter('odom_frame').value
        self.base_frame = self.get_parameter('base_frame').value
        self.max_delta = self.get_parameter('max_delta_counts').value
        self.left_idx = list(self.get_parameter('left_wheels').value)
        self.right_idx = list(self.get_parameter('right_wheels').value)

        # count 1개당 바퀴가 굴러간 거리 [m]
        self.m_per_count = 2.0 * math.pi * self.r / self.cpr

        self.x = 0.0
        self.y = 0.0
        self.theta = 0.0
        self.prev_counts = None
        self.prev_time = None

        self.odom_pub = self.create_publisher(Odometry, '/odom', 10)
        self.tf_broadcaster = TransformBroadcaster(self)
        self.create_subscription(Int32MultiArray, '/encoder_counts', self.encoder_callback, 10)

        self.get_logger().info(
            f'r={self.r} W={self.W} cpr={self.cpr} -> {self.m_per_count * 1000:.4f} mm/count')

    def encoder_callback(self, msg: Int32MultiArray):
        if len(msg.data) != 4:
            return

        now = self.get_clock().now()
        counts = list(msg.data)

        # 첫 메시지: 기준값만 저장
        if self.prev_counts is None:
            self.prev_counts = counts
            self.prev_time = now
            return

        delta = [c - p for c, p in zip(counts, self.prev_counts)]
        dt = (now - self.prev_time).nanoseconds * 1e-9
        self.prev_counts = counts
        self.prev_time = now

        # ESP32 가 재부팅되면 count 가 0 으로 돌아가 큰 음수 변화가 생긴다 -> 이번 변화는 버린다
        if any(abs(d) > self.max_delta for d in delta) or dt <= 0.0:
            self.get_logger().warn(f'encoder jump ignored: {delta}')
            return

        # 1) 좌/우 바퀴 이동거리: 같은 쪽에서 사용하는 엔코더의 평균
        #    (스키드 스티어는 같은 쪽 앞뒤 바퀴가 같은 명령으로 함께 돌므로 한 개만 써도 된다)
        d_left = sum(delta[i] for i in self.left_idx) / len(self.left_idx) * self.m_per_count
        d_right = sum(delta[i] for i in self.right_idx) / len(self.right_idx) * self.m_per_count

        # 2) 로봇 중심의 전진거리와 회전각
        d_center = (d_left + d_right) / 2.0
        d_theta = (d_right - d_left) / self.W

        # 3) 적분: 이번 구간의 '중간 방향'으로 전진했다고 근사 (midpoint)
        mid = self.theta + d_theta / 2.0
        self.x += d_center * math.cos(mid)
        self.y += d_center * math.sin(mid)
        self.theta = math.atan2(math.sin(self.theta + d_theta), math.cos(self.theta + d_theta))

        v = d_center / dt
        w = d_theta / dt

        self.publish(now, v, w)

    def publish(self, now, v, w):
        stamp = now.to_msg()
        qz = math.sin(self.theta / 2.0)
        qw = math.cos(self.theta / 2.0)

        # TF: odom -> base_footprint
        t = TransformStamped()
        t.header.stamp = stamp
        t.header.frame_id = self.odom_frame
        t.child_frame_id = self.base_frame
        t.transform.translation.x = self.x
        t.transform.translation.y = self.y
        t.transform.rotation.z = qz
        t.transform.rotation.w = qw
        self.tf_broadcaster.sendTransform(t)

        # Odometry: 위치 + 속도 (MPPI controller 가 현재 속도로 사용)
        odom = Odometry()
        odom.header.stamp = stamp
        odom.header.frame_id = self.odom_frame
        odom.child_frame_id = self.base_frame
        odom.pose.pose.position.x = self.x
        odom.pose.pose.position.y = self.y
        odom.pose.pose.orientation.z = qz
        odom.pose.pose.orientation.w = qw
        odom.twist.twist.linear.x = v
        odom.twist.twist.angular.z = w
        self.odom_pub.publish(odom)


def main():
    rclpy.init()
    node = OdomDynamicTF()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    node.destroy_node()
    rclpy.try_shutdown()


if __name__ == '__main__':
    main()
