"""Picking up balls. OWNER: Fabiha.

Provides the /robot/pickup service (std_srvs/Trigger), see docs/interfaces.md.
"""
import rclpy
from rclpy.node import Node
from std_srvs.srv import Trigger


def balls_in_range(robot_pose, ball_poses, max_distance):
    """Return the balls that are within `max_distance` of the robot (and in front of it)."""
    raise NotImplementedError


def remove_ball(name):
    """Take the ball called `name` out of the world (it counts as collected)."""
    raise NotImplementedError


class BallPickup(Node):
    def __init__(self):
        super().__init__('ball_pickup')
        self.create_service(Trigger, '/robot/pickup', self.handle_pickup)

    def handle_pickup(self, request, response):
        # get the robot and ball poses, use balls_in_range(), then remove_ball() on the
        # closest one. success=True if a ball was picked up, otherwise False.
        response.success = False
        response.message = 'not implemented yet'
        return response


def main(args=None):
    rclpy.init(args=args)
    node = BallPickup()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()
