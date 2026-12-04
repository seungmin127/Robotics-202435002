import rclpy
from rclpy.node import Node
from tf2_geometry_msgs import PointStamped
from sensor_msgs.msg import LaserScan           
import tf2_ros
import math                                      

class LidarPointListener(Node):
    def __init__(self):
        super().__init__('lidar_point_listener')

        self.tf_buffer = tf2_ros.Buffer()
        self.tf_listener = tf2_ros.TransformListener(self.tf_buffer, self)

        self.scan_sub = self.create_subscription(LaserScan, '/scan', self.lookup_tf, 10)   

    def lookup_tf(self, msg):                                                 
        for i, r in enumerate(msg.ranges):                                   
            if not math.isfinite(r):
                continue  # 안 맞은 빔(inf)은 건너뜀
            angle = msg.angle_min + i * msg.angle_increment

            point = PointStamped()
            point.header.frame_id = msg.header.frame_id                       
            point.header.stamp = rclpy.time.Time().to_msg()
            point.point.x = r * math.cos(angle)                              
            point.point.y = r * math.sin(angle)                              
            point.point.z = 0.0

            try:
                transformed = self.tf_buffer.transform(point, 'hello_odom')   

                self.get_logger().info(f"TF point: x={transformed.point.x:.2f}, y={transformed.point.y:.2f}, z={transformed.point.z:.2f}")

            except Exception as e:
                self.get_logger().warn(f"TF not ready: {e}")

def main():
    rclpy.init()
    node = LidarPointListener()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()