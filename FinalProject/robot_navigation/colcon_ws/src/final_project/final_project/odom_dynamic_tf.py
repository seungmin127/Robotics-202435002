"""/odom (nav_msgs/Odometry) 을 구독해 odom -> base_footprint Dynamic TF 로 방송한다.

Gazebo 에서는 DiffDrive 플러그인이 이 TF 를 대신 만들어 줬지만,
실제 로봇에서는 MCU(ESP32)가 Encoder 로 계산한 /odom 만 발행하므로
PC 쪽에서 이 노드가 TF 로 바꿔 줘야 AMCL / SLAM / Nav2 가 동작한다.

TF 트리:
  map --(AMCL 또는 slam_toolbox)--> odom --(이 노드)--> base_footprint
      --(robot_state_publisher, static)--> base_link --> base_scan
"""

import rclpy
from geometry_msgs.msg import TransformStamped
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy
from tf2_ros import TransformBroadcaster


class OdomDynamicTF(Node):

    def __init__(self):
        super().__init__('odom_dynamic_tf')

        # 기본값: MCU 가 찍어 보낸 stamp 사용 (MCU 에서 시간 동기화 필수)
        # 시간 동기화가 안 될 때만 True 로 바꿔 PC 현재 시간을 사용
        self.declare_parameter('use_current_time', False)
        self.declare_parameter('odom_frame', 'odom')
        self.declare_parameter('base_frame', 'base_footprint')

        self.use_current_time = self.get_parameter('use_current_time').value
        self.odom_frame = self.get_parameter('odom_frame').value
        self.base_frame = self.get_parameter('base_frame').value

        self.broadcaster = TransformBroadcaster(self)

        qos = QoSProfile(
            reliability=ReliabilityPolicy.BEST_EFFORT,  # MCU 가 reliable 이어도 수신 가능
            history=HistoryPolicy.KEEP_LAST,
            depth=10,
        )
        self.create_subscription(Odometry, '/odom', self.odom_callback, qos)

        self.get_logger().info(
            f'/odom -> TF ({self.odom_frame} -> {self.base_frame}) 방송 시작')

    def odom_callback(self, msg: Odometry):
        t = TransformStamped()

        if self.use_current_time:
            t.header.stamp = self.get_clock().now().to_msg()
        else:
            t.header.stamp = msg.header.stamp

        t.header.frame_id = self.odom_frame
        t.child_frame_id = self.base_frame

        # 2D 주행이므로 z = 0, orientation 은 yaw 만 들어 있는 quaternion
        t.transform.translation.x = msg.pose.pose.position.x
        t.transform.translation.y = msg.pose.pose.position.y
        t.transform.translation.z = 0.0
        t.transform.rotation = msg.pose.pose.orientation

        self.broadcaster.sendTransform(t)


def main(args=None):
    rclpy.init(args=args)
    node = OdomDynamicTF()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
