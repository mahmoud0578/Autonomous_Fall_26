import math
import rclpy
from rclpy.node import Node
from nav_msgs.msg import Odometry
from geometry_msgs.msg import Pose2D
from std_msgs.msg import Bool, String


def get_yaw(q):
    siny_cosp = 2.0 * (q.w * q.z + q.x * q.y)
    cosy_cosp = 1.0 - 2.0 * (q.y * q.y + q.z * q.z)
    return math.atan2(siny_cosp, cosy_cosp)


def normalize_angle(a):
    return math.atan2(math.sin(a), math.cos(a))


class MotionSequence(Node):
    def __init__(self):
        super().__init__('motion_sequence_node')

        self.odom_sub = self.create_subscription(Odometry, '/odom', self.odom_callback, 10)
        self.obs_sub = self.create_subscription(Bool, '/obstacle_detected', self.obs_callback, 10)
        self.pid_status_sub = self.create_subscription(Bool, '/goal_reached', self.status_callback, 10)
        self.start_stop_sub = self.create_subscription(String, '/gui_command', self.start_stop_callback, 10)

        self.target_pub = self.create_publisher(Pose2D, '/target_pose', 10)
        self.obs_avoid_pub = self.create_publisher(Bool, '/obstacle_avoidance', 10)

        # Track geometry (MCT443s: two 40 cm lanes)
        self.lane_shift_dist = 0.40           # Exact center-to-center lane spacing (m)
        self.turn_angle = math.radians(90.0)  # Change to 45.0 if 90-deg in-place turn clips tape
        self.pass_dist = 0.45                 # Forward clearance past the obstacle (m)

        self.pose = None
        self.yaw = 0.0
        self.road_yaw = 0.0
        self.turn_yaw = 0.0

        self.obstacle_detected = False
        self.pid_goal_reached = True
        self.start = False

        self.state = 0
        self.right_lane = True  # Task 2 always starts in the right lane

        self.timer = self.create_timer(0.1, self.sequence_loop)

    def start_stop_callback(self, msg):
        command = msg.data.strip().lower()
        if command == 'auto':
            self.get_logger().info('Obstacle avoidance armed.')
            self.start = True
        elif command == 'stop':
            self.get_logger().info('Stopping and resetting obstacle avoidance.')
            self.start = False
            self.state = 0
            self.right_lane = True
            self.pid_goal_reached = True
        else:
            self.get_logger().warn(f'Unknown command received: {msg.data}')

    def odom_callback(self, msg):
        self.pose = msg.pose.pose
        self.yaw = get_yaw(self.pose.orientation)

    def obs_callback(self, msg):
        self.obstacle_detected = msg.data

    def status_callback(self, msg):
        self.pid_goal_reached = msg.data

    def publish_target(self, x, y, yaw):
        target = Pose2D()
        target.x = x
        target.y = y
        target.theta = normalize_angle(yaw)
        self.target_pub.publish(target)
        self.pid_goal_reached = False
        self.get_logger().info(
            f'Sent PID Target: X:{x:.2f}, Y:{y:.2f}, Yaw:{math.degrees(target.theta):.1f}°'
        )

    def sequence_loop(self):
        if self.pose is None:
            return

        if not self.start:
            self.obs_avoid_pub.publish(Bool(data=False))
            return

        is_avoiding = (self.state != 0)
        self.obs_avoid_pub.publish(Bool(data=is_avoiding))

        # 0 -> Wait for obstacle
        if self.state == 0 and self.obstacle_detected:
            self.road_yaw = self.yaw
            direction = 1.0 if self.right_lane else -1.0
            self.turn_yaw = normalize_angle(self.road_yaw + direction * self.turn_angle)
            self.state = 1
            self.get_logger().info('Obstacle detected! Starting turn-cross-turn sequence.')

        # 1 -> Turn out toward adjacent lane
        elif self.state == 1 and self.pid_goal_reached:
            self.publish_target(self.pose.position.x, self.pose.position.y, self.turn_yaw)
            self.state = 2

        # 2 -> Drive across into the adjacent lane center
        elif self.state == 2 and self.pid_goal_reached:
            cross_dist = self.lane_shift_dist / math.sin(self.turn_angle)
            target_x = self.pose.position.x + cross_dist * math.cos(self.turn_yaw)
            target_y = self.pose.position.y + cross_dist * math.sin(self.turn_yaw)
            self.publish_target(target_x, target_y, self.turn_yaw)
            self.state = 3

        # 3 -> Turn back parallel to original road heading
        elif self.state == 3 and self.pid_goal_reached:
            self.publish_target(self.pose.position.x, self.pose.position.y, self.road_yaw)
            self.state = 4

        # 4 -> Drive forward past the obstacle before handing back to lane follower
        elif self.state == 4 and self.pid_goal_reached:
            target_x = self.pose.position.x + self.pass_dist * math.cos(self.road_yaw)
            target_y = self.pose.position.y + self.pass_dist * math.sin(self.road_yaw)
            self.publish_target(target_x, target_y, self.road_yaw)
            self.state = 5

        # 5 -> Flip active lane and resume lane following
        elif self.state == 5 and self.pid_goal_reached:
            self.right_lane = not self.right_lane
            self.state = 0
            lane_name = 'RIGHT' if self.right_lane else 'LEFT'
            self.get_logger().info(f'Avoidance complete! Now in {lane_name} lane.')


def main(args=None):
    rclpy.init(args=args)
    node = MotionSequence()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()