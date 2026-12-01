"""Picking up balls. OWNER: Fabiha.

Provides the /robot/pickup service (std_srvs/Trigger), see docs/interfaces.md.
"""
import rclpy
from rclpy.node import Node
from std_srvs.srv import Trigger
import math
def get_yaw(orientation):
    x = orientation.x
    y = orientation.y
    z = orientation.z
    w = orientation.w

    sin_yaw = 2.0 * (w * z + x * y)
    cos_yaw = 1.0 - 2.0 * (y * y + z * z)

    return math.atan2(sin_yaw, cos_yaw)

# This calculates the distance between two positions in meters.
def calculate_distance(robot_pose, ball_pose):
    dx = ball_pose.position.x - robot_pose.position.x
    dy = ball_pose.position.y - robot_pose.position.y

    return math.sqrt(dx**2 + dy**2)


# Check whether the tennis ball is in front of the robot (Temp solution for ros)
def is_ball_in_front(robot_pose, ball_pose):
    yaw = get_yaw(robot_pose.orientation)

    dx = ball_pose.position.x - robot_pose.position.x
    dy = ball_pose.position.y - robot_pose.position.y

    forward_x = math.cos(yaw)
    forward_y = math.sin(yaw)

    dot_product = dx * forward_x + dy * forward_y

    return dot_product > 0


def balls_in_range(robot_pose, ball_poses, max_distance):
    """Return the balls that are within `max_distance` of the robot (and in front of it)."""
    nearby_balls = []

    for ball_pose in ball_poses:
        distance = calculate_distance(robot_pose, ball_pose)

        if distance <= max_distance and is_ball_in_front(robot_pose, ball_pose):
            nearby_balls.append(ball_pose)

    return nearby_balls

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
