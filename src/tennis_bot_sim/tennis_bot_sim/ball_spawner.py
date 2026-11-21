"""Put tennis balls in the world. OWNER: Fabiha."""
import rclpy
from rclpy.node import Node


def random_ball_pose(court_length, court_width, margin):
    """Return a random (x, y) on the court, at least `margin` meters away from the edges."""
    raise NotImplementedError


def spawn_ball(name, x, y):
    """Create one ball model called `name` at (x, y), resting on the floor."""
    raise NotImplementedError


def spawn_balls(count):
    """Spawn `count` balls at random positions (call random_ball_pose, then spawn_ball)."""
    raise NotImplementedError


class BallSpawner(Node):
    def __init__(self):
        super().__init__('ball_spawner')
        # read the ball count from a parameter and call spawn_balls() once at startup.


def main(args=None):
    rclpy.init(args=args)
    node = BallSpawner()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()
