import rclpy
from rclpy.node import Node
from sensor_msgs.msg import LaserScan
from tf2_geometry_msgs import PointStamped
from geometry_msgs.msg import TwistStamped
import tf2_ros
import math

class TFListener(Node):
    def __init__(self):
        super().__init__('tf_listen')
        self.scan_sub = self.create_subscription(LaserScan, '/scan', self.scan_callback, 10)

        self.tf_buffer = tf2_ros.Buffer()
        self.tf_listener = tf2_ros.TransformListener(self.tf_buffer, self)

    def scan_callback(self, msg: LaserScan):
        angle = msg.angle_min
        lidar_scan = [distance for distance in msg.ranges[:] if math.isfinite(distance)]

        x = lidar_scan * math.cos(angle)
        y = lidar_scan * math.sin(angle)

        point = PointStamped()
        point.header.frame_id = 'msg_header'
        point.header.stamp = rclpy.time.Time()
        point.point.x = 0.0
        point.point.y = 0.0
        point.point.z = 0.0

        try:
            transformed = self.tf_buffer.transform(point, 'hello_laser')

            self.get_logger().info(f"TF point: x={transformed.point.x:.2f}, y={transformed.point.y:.2f}, z={transformed.point.z:.2f}")

        except Exception as e:
            self.get_logger().warn(f"TF not ready: {e}")

        self.cmd_pub.publish(point)  # 값이 설정된 TwistStamped 메세지를 Publish


def main():
    rclpy.init()
    node = TFListener()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()
