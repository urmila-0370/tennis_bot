"""Picking up balls. OWNER: Fabiha (roller pickup added by Urmila).

A "virtual roller": any ball inside a box in front of the robot gets
removed from Gazebo and counted on /balls_collected.
Also provides the /robot/pickup service (std_srvs/Trigger).

Robot and ball poses are read from Gazebo with `gz topic` in a background
thread, because the ROS bridge does not pass entity names.
"""

import math
import re
import subprocess
import threading
import time

import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Pose
from std_msgs.msg import Int32
from std_srvs.srv import Trigger
from ros_gz_interfaces.msg import Entity
from ros_gz_interfaces.srv import DeleteEntity


# Get the robot's direction from its orientation.
def get_yaw(orientation):
    x = orientation.x
    y = orientation.y
    z = orientation.z
    w = orientation.w

    sin_yaw = 2.0 * (w * z + x * y)
    cos_yaw = 1.0 - 2.0 * (y * y + z * z)

    return math.atan2(sin_yaw, cos_yaw)


# Calculate the distance between the robot and a tennis ball.
def calculate_distance(robot_pose, ball_pose):
    dx = ball_pose.position.x - robot_pose.position.x
    dy = ball_pose.position.y - robot_pose.position.y
    return math.sqrt(dx**2 + dy**2)


# Check whether the tennis ball is in front of the robot.
def is_ball_in_front(robot_pose, ball_pose):
    yaw = get_yaw(robot_pose.orientation)

    dx = ball_pose.position.x - robot_pose.position.x
    dy = ball_pose.position.y - robot_pose.position.y

    forward_x = math.cos(yaw)
    forward_y = math.sin(yaw)

    dot_product = dx * forward_x + dy * forward_y
    return dot_product > 0


# Find the balls that are close enough and in front of the robot.
def balls_in_range(robot_pose, ball_poses, max_distance):
    nearby_balls = []

    for ball_pose in ball_poses:
        distance = calculate_distance(robot_pose, ball_pose)

        if distance <= max_distance and is_ball_in_front(robot_pose, ball_pose):
            nearby_balls.append(ball_pose)

    return nearby_balls


# Check whether a ball is inside the roller zone (a box in front of the robot).
def is_ball_in_roller_zone(robot_pose, ball_pose, reach, half_width):
    yaw = get_yaw(robot_pose.orientation)

    dx = ball_pose.position.x - robot_pose.position.x
    dy = ball_pose.position.y - robot_pose.position.y

    # How far ahead of the robot, and how far to the side, the ball is.
    forward = dx * math.cos(yaw) + dy * math.sin(yaw)
    side = -dx * math.sin(yaw) + dy * math.cos(yaw)

    # -0.25 also catches a ball that has slipped under the body.
    return -0.25 < forward <= reach and abs(side) <= half_width


# READING POSES FROM GAZEBO

NUMBER = r'(-?[\d.]+(?:[eE][-+]?\d+)?)'


def read_part(block, label, defaults):
    """Read x/y/z/w numbers from the 'label { ... }' part of a pose block."""
    values = dict(defaults)
    part = re.search(label + r' \{(.*?)\}', block, re.S)

    if part:
        for field in values:
            match = re.search(r'\b' + field + ': ' + NUMBER, part.group(1))
            if match:
                values[field] = float(match.group(1))

    return values


def read_world_poses(world_name):
    """Return {entity name: Pose} for everything in the Gazebo world."""
    result = subprocess.run(
        ['gz', 'topic', '-e', '-t', f'/world/{world_name}/pose/info', '-n', '1'],
        capture_output=True, text=True, timeout=5.0
    )

    poses = {}

    for block in re.split(r'(?m)^pose \{', result.stdout)[1:]:
        name_match = re.search(r'name: "([^"]+)"', block)
        if not name_match:
            continue

        pos = read_part(block, 'position', {'x': 0.0, 'y': 0.0, 'z': 0.0})
        ori = read_part(block, 'orientation',
                        {'x': 0.0, 'y': 0.0, 'z': 0.0, 'w': 1.0})

        pose = Pose()
        pose.position.x = pos['x']
        pose.position.y = pos['y']
        pose.position.z = pos['z']
        pose.orientation.x = ori['x']
        pose.orientation.y = ori['y']
        pose.orientation.z = ori['z']
        pose.orientation.w = ori['w']

        poses[name_match.group(1)] = pose

    return poses


class BallPickup(Node):

    def __init__(self):
        super().__init__('ball_pickup')

        # How far in front of the robot's center a ball can be picked up.
        self.declare_parameter('pickup_distance', 0.5)
        # Half the width of the roller zone (metres).
        self.declare_parameter('roller_half_width', 0.2)
        # Pick up balls automatically as the robot drives over them.
        self.declare_parameter('auto_pickup', True)
        self.declare_parameter('robot_name', 'tennis_bot')
        self.declare_parameter('world_name', 'tennis_court')

        self.pickup_distance = self.get_parameter('pickup_distance').value
        self.roller_half_width = self.get_parameter('roller_half_width').value
        self.auto_pickup = self.get_parameter('auto_pickup').value
        self.robot_name = self.get_parameter('robot_name').value
        self.world_name = self.get_parameter('world_name').value

        # Latest world poses from Gazebo.
        self.robot_pose = None
        self.ball_poses = {}      # ball name -> Pose
        self.pending = set()      # balls with a delete request in flight
        self.recent = {}          # ball name -> time it was removed
        self.collected = 0

        # Gazebo "delete entity" service (bridged by sim.launch.py).
        self.delete_client = self.create_client(
            DeleteEntity,
            f'/world/{self.world_name}/remove'
        )

        self.count_pub = self.create_publisher(Int32, '/balls_collected', 10)

        self.create_service(Trigger, '/robot/pickup', self.handle_pickup)

        # Keep the poses up to date in the background.
        self.stop_event = threading.Event()
        self.poll_thread = threading.Thread(target=self.poll_poses, daemon=True)
        self.poll_thread.start()

        # Check the roller zone 10 times per second.
        if self.auto_pickup:
            self.create_timer(0.1, self.auto_pickup_callback)

        self.get_logger().info('Ball pickup node started.')

    # Runs in a background thread: read Gazebo poses over and over.
    def poll_poses(self):
        warned = False

        while not self.stop_event.is_set():
            try:
                poses = read_world_poses(self.world_name)
            except Exception as error:
                self.get_logger().warning(f'Could not read poses: {error}')
                time.sleep(1.0)
                continue

            robot = poses.get(self.robot_name)

            if robot is None:
                if not warned:
                    self.get_logger().warning(
                        f'Robot "{self.robot_name}" not found in Gazebo poses '
                        f'({len(poses)} entities read).'
                    )
                    warned = True
            else:
                self.robot_pose = robot

            self.ball_poses = {
                name: pose for name, pose in poses.items()
                if 'tennis_ball' in name
            }

            time.sleep(0.1)

    # Names of the balls currently inside the roller zone.
    def balls_in_zone(self):
        zone = []
        now = time.time()

        for name, pose in list(self.ball_poses.items()):
            if name in self.pending:
                continue
            if now - self.recent.get(name, 0.0) < 3.0:
                continue
            if is_ball_in_roller_zone(
                self.robot_pose, pose,
                self.pickup_distance, self.roller_half_width
            ):
                zone.append(name)

        return zone

    # Remove a collected tennis ball from Gazebo.
    def remove_ball(self, name):
        if not self.delete_client.service_is_ready():
            self.get_logger().warning('Gazebo remove service is not ready.')
            return False

        request = DeleteEntity.Request()
        request.entity.name = name
        request.entity.type = Entity.MODEL

        self.pending.add(name)
        future = self.delete_client.call_async(request)
        future.add_done_callback(
            lambda f, n=name: self.removed_callback(n, f)
        )
        return True

    # Runs when Gazebo answers the delete request.
    def removed_callback(self, name, future):
        self.pending.discard(name)

        try:
            ok = future.result().success
        except Exception as error:
            self.get_logger().error(f'Delete failed for {name}: {error}')
            return

        if ok:
            self.recent[name] = time.time()
            self.ball_poses.pop(name, None)
            self.collected += 1
            self.count_pub.publish(Int32(data=self.collected))
            self.get_logger().info(
                f'Collected {name}. Total collected: {self.collected}'
            )
        else:
            self.get_logger().warning(f'Gazebo did not remove {name}.')

    # Runs 10 times per second: pick up whatever is in the roller zone.
    def auto_pickup_callback(self):
        if self.robot_pose is None:
            return

        for name in self.balls_in_zone():
            self.remove_ball(name)

    # Handle requests sent to the /robot/pickup service.
    def handle_pickup(self, request, response):
        if self.robot_pose is None:
            response.success = False
            response.message = 'Robot position is not available.'
            return response

        names = self.balls_in_zone()

        if not names:
            response.success = False
            response.message = 'No ball in front of the robot.'
            return response

        for name in names:
            self.remove_ball(name)

        response.success = True
        response.message = f'Picking up {len(names)} ball(s).'
        return response


# Start the ball pickup node.
def main(args=None):
    rclpy.init(args=args)
    node = BallPickup()

    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.stop_event.set()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()