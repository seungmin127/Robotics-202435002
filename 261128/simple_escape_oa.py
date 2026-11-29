import math
import random
from sensor_msgs.msg import LaserScan
from geometry_msgs.msg import TwistStamped
from nav_msgs.msg import Odometry
import rclpy
from rclpy.node import Node
from tf_transformations import euler_from_quaternion


class SimpleYawObstacleAvoider(Node):
    def __init__(self):
        super().__init__('simple_yaw_obstacle_avoider')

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
        self.rotation_angle = math.pi / 6

        self.turn_count = 0       # 연속 회전 횟수
        self.max_turns = 6        # 이 이상이면 갇힌 걸로 보고 ESCAPE
        self.back_time = 1.0      # 후진 시간(초)
        self.escape_until = 0.0   # 후진이 끝나는 시각

        self.x = 0.0
        self.y = 0.0
        self.anchor = (0.0, 0.0)  # 연속 회전이 시작된 위치
        self.reset_dist = 0.3     # 여기서 이만큼 벗어나야 '빠져나왔다'고 인정

    def now(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def odom_callback(self, msg: Odometry):
        q = msg.pose.pose.orientation
        quat = [q.x,q.y,q.z,q.w]
        self.current_roll, self.current_pitch, self.current_yaw = euler_from_quaternion(quat)
        self.x = msg.pose.pose.position.x
        self.y = msg.pose.pose.position.y

    def scan_callback(self, scan: LaserScan):
        left_vals = [distance for distance in scan.ranges[:31] if math.isfinite(distance)]
        left_avg = sum(left_vals) / len(left_vals) if left_vals else 0.0

        right_vals = [distance for distance in scan.ranges[-30:] if math.isfinite(distance)]
        right_avg = sum(right_vals) / len(right_vals) if right_vals else 0.0

        front_vals = left_vals + right_vals
        front_min = min(front_vals) if front_vals else float('inf')

        rear_vals = [d for d in scan.ranges[150:211] if math.isfinite(d) and d > scan.range_min]
        rear_min = min(rear_vals, default=float('inf'))

        ts = TwistStamped()

        if self.state == "ESCAPE":
            if self.now() < self.escape_until and rear_min > self.front_threshold:
                ts.twist.linear.x = -self.linear_speed / 2  # 1단계: 천천히 후진 (뒤가 막히면 생략)
            else:
                turn_dir = random.choice([-1, 1])           # 2단계: 무작위 각도로 TURN에 넘김
                angle = random.uniform(math.pi / 2, math.pi)
                self.target_yaw = self.normalize_angle(self.current_yaw + turn_dir * angle)
                self.turn_count = 0
                self.state = "TURN"

        elif self.state == "TURN":
            angle_diff = self.normalize_angle(self.target_yaw - self.current_yaw)

            if abs(angle_diff) > self.yaw_tolerance:
                ts.twist.linear.x = 0.0
                ts.twist.angular.z = self.angular_speed * (1 if angle_diff > 0 else -1)
            else:
                self.state = "MOVE"

        else:
            if front_min > self.front_threshold:
                ts.twist.linear.x = self.linear_speed
                ts.twist.angular.z = 0.0
                if math.hypot(self.x - self.anchor[0], self.y - self.anchor[1]) > self.reset_dist:
                    self.turn_count = 0  # 충분히 벗어났을 때만 리셋
            elif self.turn_count >= self.max_turns:
                self.state = "ESCAPE"
                self.escape_until = self.now() + self.back_time
            else:
                if self.turn_count == 0:
                    self.anchor = (self.x, self.y)  # 연속 회전의 시작점 기록
                self.turn_count += 1
                self.state = "TURN"

                turn_dir = 1 if left_avg > right_avg else -1
                self.target_yaw = self.normalize_angle(self.current_yaw + turn_dir * self.rotation_angle)

                ts.twist.linear.x = 0.0
                ts.twist.angular.z = self.angular_speed * turn_dir

        self.cmd_pub.publish(ts)  # 값이 설정된 TwistStamped 메세지를 Publish

    def normalize_angle(self, angle):
        return math.atan2(math.sin(angle), math.cos(angle))


def main():
    rclpy.init()
    node = SimpleYawObstacleAvoider()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()