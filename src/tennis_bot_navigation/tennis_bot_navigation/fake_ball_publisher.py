"""Publish placeholder ball positions for testing collector."""
import rclpy
from geometry_msgs.msg import Pose, PoseArray
from rclpy.node import Node


class FakeBallPublisher(Node):
    def __init__(self):
        super().__init__('fake_ball_publisher')
        # use placeholder x, y pairs; replace them with positions inside gazebo map
        self.declare_parameter('ball_positions', [2.0, 1.0, 4.0, -2.0, -3.0, 2.0])     
        self.ball_positions = self.get_parameter('ball_positions').value
        self.balls_pub = self.create_publisher(PoseArray, '/tennis_balls', 10)
        self.create_timer(1.0, self.publish_balls)

    def publish_balls(self):
        # publish fake ball positions in map frame
        if len(self.ball_positions) % 2 != 0:
            self.get_logger().error('ball_positions must contain x, y pairs')
            return

        msg = PoseArray()
        msg.header.frame_id = 'map'         # placeholder: match sim SLAM map frame
        msg.header.stamp = self.get_clock().now().to_msg()
        for index in range(0, len(self.ball_positions), 2):
            ball = Pose()
            ball.position.x = self.ball_positions[index]
            ball.position.y = self.ball_positions[index + 1]
            ball.orientation.w = 1.0
            msg.poses.append(ball)
        self.balls_pub.publish(msg)


def main(args = None):
    # initialize ROS
    rclpy.init(args = args)
    # create and run fake ball publisher
    node = FakeBallPublisher()
    rclpy.spin(node)
    # stop ROS
    node.destroy_node()
    rclpy.shutdown()