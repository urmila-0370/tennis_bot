
"""Dynamically spawn tennis balls in Gazebo. OWNER: Fabiha."""

import random
import math
from pathlib import Path

import rclpy
from rclpy.node import Node
import re

from ament_index_python.packages import get_package_share_directory
from ros_gz_interfaces.srv import SpawnEntity


# COURT CONFIGURATION

COURT_LENGTH = 30.0
COURT_WIDTH = 15.0

BALL_MARGIN = 1.0
MIN_BALL_DISTANCE = 0.5

BALL_RADIUS = 0.0335
MAX_ATTEMPTS = 1000

EXISTING_BALL_POSITIONS = [
    (2.0, 1.0),
    (4.0, -2.0),
    (-3.0, 2.0)
]


# RANDOM POSITION GENERATION

def random_ball_pose(court_length, court_width, margin):
    """Generate a random position inside the court."""

    x = random.uniform(
        -court_length / 2 + margin,
        court_length / 2 - margin
    )

    y = random.uniform(
        -court_width / 2 + margin,
        court_width / 2 - margin
    )

    return x, y


def is_position_available(x, y, positions):
    """Check minimum distance from existing balls."""

    for other_x, other_y in positions:

        distance = math.sqrt(
            (x - other_x) ** 2 +
            (y - other_y) ** 2
        )

        if distance < MIN_BALL_DISTANCE:
            return False

    return True


def generate_ball_positions(count):
    """Generate collision-free positions for additional balls."""

    positions = EXISTING_BALL_POSITIONS.copy()
    balls = []

    for i in range(count):

        for attempt in range(MAX_ATTEMPTS):

            x, y = random_ball_pose(
                COURT_LENGTH,
                COURT_WIDTH,
                BALL_MARGIN
            )

            if is_position_available(x, y, positions):
                break

        else:
            raise RuntimeError(
                "Could not find a suitable position for another ball."
            )

        name = f'random_tennis_ball_{i + 1}'

        balls.append({
            'name': name,
            'x': x,
            'y': y,
            'z': BALL_RADIUS
        })

        positions.append((x, y))

    return balls


# LOAD TENNIS BALL SDF

def load_ball_model():
    """Load the tennis ball SDF description."""

    package_path = get_package_share_directory(
        'tennis_bot_sim'
    )

    model_path = (
        Path(package_path) /
        'models' /
        'tennis_ball.sdf'
    )

    if not model_path.exists():
        raise FileNotFoundError(
            f'Tennis ball model not found: {model_path}'
        )

    with open(model_path, 'r', encoding='utf-8') as file:
        return file.read()

# MAKE COURT BALLS STATIONARY

def make_court_ball(ball_sdf):
    """Make a ball that stays where it was spawned."""

    ball_sdf = re.sub(r'<collision.*?</collision>', '', ball_sdf, flags=re.S)
    ball_sdf = re.sub(r'(<model[^>]*>)', r'\1\n    <static>true</static>', ball_sdf, count=1)
    return ball_sdf

# BALL SPAWNER NODE

class BallSpawner(Node):

    def __init__(self):

        super().__init__('ball_spawner')

        self.declare_parameter('ball_count', 5)
        self.declare_parameter('random_seed', -1)
        self.declare_parameter('world_name', 'tennis_court')

        ball_count = self.get_parameter(
            'ball_count'
        ).value

        random_seed = self.get_parameter(
            'random_seed'
        ).value

        world_name = self.get_parameter(
            'world_name'
        ).value

        if ball_count < 0:
            raise ValueError('ball_count cannot be negative.')

        if random_seed >= 0:
            random.seed(random_seed)

        self.balls = []

        service_name = f'/world/{world_name}/create'

        self.spawn_client = self.create_client(
            SpawnEntity,
            service_name
        )

        self.get_logger().info(
            f'Connecting to Gazebo service: {service_name}'
        )

        if not self.spawn_client.wait_for_service(timeout_sec=15.0):
            raise RuntimeError(
                f'Gazebo service unavailable: {service_name}'
            )

        self.get_logger().info(
            'Connected to Gazebo create service.'
        )

        self.ball_sdf = make_court_ball(load_ball_model())

        self.balls = generate_ball_positions(ball_count)

        self.get_logger().info(
            f'Preparing to spawn {len(self.balls)} balls.'
        )

        self.spawn_all_balls()

    # SPAWN ONE BALL

    def spawn_ball(self, ball):
        """Send a tennis ball creation request to Gazebo."""

        request = SpawnEntity.Request()

        request.entity_factory.name = ball['name']
        request.entity_factory.allow_renaming = False
        request.entity_factory.sdf = self.ball_sdf

        request.entity_factory.pose.position.x = float(ball['x'])
        request.entity_factory.pose.position.y = float(ball['y'])
        request.entity_factory.pose.position.z = float(ball['z'])

        request.entity_factory.pose.orientation.w = 1.0
        request.entity_factory.relative_to = 'world'

        self.get_logger().info(
            f"Spawning {ball['name']} at "
            f"x={ball['x']:.2f}, y={ball['y']:.2f}"
        )

        future = self.spawn_client.call_async(request)

        rclpy.spin_until_future_complete(
            self,
            future,
            timeout_sec=10.0
        )

        if not future.done():
            self.get_logger().error(
                f"Timeout while spawning {ball['name']}."
            )
            return False

        if future.exception() is not None:
            self.get_logger().error(
                f"Service error for {ball['name']}: {future.exception()}"
            )
            return False

        response = future.result()

        if response.success:
            self.get_logger().info(
                f"{ball['name']} spawned successfully!"
            )
            return True

        self.get_logger().error(
            f"Gazebo rejected {ball['name']}: {response.status_message}"
        )

        return False

    # SPAWN ALL BALLS

    def spawn_all_balls(self):
        """Spawn every generated ball and report results."""

        successful = 0
        failed = 0

        for ball in self.balls:

            if self.spawn_ball(ball):
                successful += 1
            else:
                failed += 1

        self.get_logger().info('==============================')
        self.get_logger().info('BALL SPAWNING SUMMARY')
        self.get_logger().info('==============================')

        self.get_logger().info(
            f'Requested: {len(self.balls)}'
        )

        self.get_logger().info(
            f'Successful: {successful}'
        )

        self.get_logger().info(
            f'Failed: {failed}'
        )

        self.get_logger().info('==============================')

        if failed == 0:
            self.get_logger().info(
                'All tennis balls spawned successfully!'
            )
        else:
            self.get_logger().warning(
                f'{failed} tennis ball(s) could not be spawned.'
            )


# MAIN

def main(args=None):

    rclpy.init(args=args)

    node = None

    try:
        node = BallSpawner()

    except Exception as error:

        if node is not None:
            node.get_logger().error(str(error))
        else:
            print(f'BallSpawner failed: {error}')

    finally:

        if node is not None:
            node.destroy_node()

        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()

