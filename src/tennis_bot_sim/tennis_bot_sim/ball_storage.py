"""Storing balls in the robot's basket. Replaces fake_storage_server. OWNER: Tasneem"""

import math
import queue
import threading

import rclpy
from rclpy.node import Node
from std_srvs.srv import Trigger
from ros_gz_interfaces.srv import SpawnEntity

from tennis_bot_sim.ball_pickup import get_yaw, read_world_poses
from tennis_bot_sim.ball_spawner import load_ball_model


BALL_RADIUS = 0.0335

# BASKET SIZE

# Inside of the basket, in base_link coordinates (from tennis_bot.urdf.xacro):
BASKET_REAR_X = -0.5225
BASKET_FRONT_X = -0.23
BASKET_HALF_WIDTH = 0.1525
BASKET_FLOOR_Z = 0.07
# Ball radius plus 2 mm, so a new ball never starts inside a wall.
EDGE_GAP = BALL_RADIUS + 0.002


# BALL POSITIONS IN THE BASKET

def basket_slots(spacing=0.07):
    """Return the ball centers (x, y) of one layer, in base_link coordinates."""
    xs = []
    x = BASKET_REAR_X + EDGE_GAP
    while x <= BASKET_FRONT_X - EDGE_GAP:
        xs.append(x)
        x += spacing
    ys = []
    y = -BASKET_HALF_WIDTH + EDGE_GAP
    while y <= BASKET_HALF_WIDTH - EDGE_GAP:
        ys.append(y)
        y += spacing
    return [(sx, sy) for sx in xs for sy in ys]


def slot_position(index, slots, drop_height=0.01):
    """Ball center (x, y, z) in base_link coordinates for the index-th stored ball."""
    layer = index // len(slots)
    x, y = slots[index % len(slots)]
    z = BASKET_FLOOR_Z + BALL_RADIUS + layer * 2 * BALL_RADIUS + drop_height
    return x, y, z


def to_world(robot_pose, x, y, z):
    """Turn a point in base_link coordinates into Gazebo world coordinates."""
    yaw = get_yaw(robot_pose.orientation)
    world_x = robot_pose.position.x + x * math.cos(yaw) - y * math.sin(yaw)
    world_y = robot_pose.position.y + x * math.sin(yaw) + y * math.cos(yaw)
    world_z = robot_pose.position.z + z
    return world_x, world_y, world_z


# BALL STORAGE NODE

class BallStorage(Node):

    def __init__(self):
        super().__init__('ball_storage')

        self.declare_parameter('robot_name', 'tennis_bot')
        self.declare_parameter('world_name', 'tennis_court')
        # Layers of balls the basket holds before new balls stop appearing.
        self.declare_parameter('max_layers', 2)

        self.robot_name = self.get_parameter('robot_name').value
        self.world_name = self.get_parameter('world_name').value
        self.max_layers = self.get_parameter('max_layers').value

        self.slots = basket_slots()
        self.capacity = len(self.slots) * self.max_layers
        self.ball_sdf = load_ball_model()

        self.court_balls = set()  # court balls seen in Gazebo so far
        self.missing_once = set() # balls missing from the last read only
        self.removed = 0          # court balls that have disappeared
        self.stored = 0           # balls sp        # awned in the basket so far
        self.to_store = queue.Queue()

        self.spawn_client = self.create_client(
            SpawnEntity, f'/world/{self.world_name}/create')
        self.create_service(Trigger, '/robot/store_ball', self.handle_store)

        # Reading the robot pose runs a `gz topic` command, which is slow, so spawning happens in a background thread instead of a callback.
        self.stop_event = threading.Event()
        self.worker = threading.Thread(target=self.store_loop, daemon=True)
        self.worker.start()

        self.get_logger().info(
            f'Ball storage node started. Basket holds {self.capacity} balls '
            f'({len(self.slots)} per layer).'
        )

    # Queue one stored ball for every court ball that has left the world.
    def check_court_balls(self, poses):
        current = {name for name in poses if 'tennis_ball' in name}
        self.court_balls |= current

        missing = self.court_balls - current
        gone = missing & self.missing_once
        self.missing_once = missing - gone

        for name in gone:
            self.court_balls.discard(name)
            self.removed += 1
            self.get_logger().info(f'{name} left the court.')
            self.to_store.put(True)

    # Handle requests sent to the /robot/store_ball service.
    def handle_store(self, request, response):
        if self.removed >= self.capacity:
            response.success = False
            response.message = 'Basket is full.'
            return response

        response.success = True
        response.message = f'{self.removed} ball(s) in the basket.'
        self.get_logger().info(response.message)
        return response

    # Runs in a background thread: watch the court and put each queued ball in the basket.
    def store_loop(self):
        while not self.stop_event.is_set():
            try:
                poses = read_world_poses(self.world_name)
            except Exception as error:
                self.get_logger().warning(f'Could not read poses: {error}')
                self.stop_event.wait(1.0)
                continue

            # Skip reads that came back empty or without the robot.
            if self.robot_name in poses:
                self.check_court_balls(poses)

            try:
                self.to_store.get(timeout=0.2)
            except queue.Empty:
                continue
            if self.stored >= self.capacity:
                self.get_logger().warning('Basket is full, not showing more balls.')
                continue
            if self.store_one_ball():
                self.stored += 1
            else:
                self.to_store.put(True)     # try this ball again
                self.stop_event.wait(1.0)

    # Spawn one ball in the next free spot of the basket.
    def store_one_ball(self):
        if not self.spawn_client.wait_for_service(timeout_sec=2.0):
            self.get_logger().warning('Gazebo create service is not ready.')
            return False
        try:
            # Fresh pose right before spawning, so a moving robot is not missed.
            robot = read_world_poses(self.world_name).get(self.robot_name)
        except Exception as error:
            self.get_logger().warning(f'Could not read robot pose: {error}')
            return False
        if robot is None:
            self.get_logger().warning(f'Robot "{self.robot_name}" not found in Gazebo.')
            return False

        x, y, z = to_world(robot, *slot_position(self.stored, self.slots))
        yaw = get_yaw(robot.orientation)

        request = SpawnEntity.Request()
        request.entity_factory.name = f'stored_ball_{self.stored + 1}'
        request.entity_factory.allow_renaming = True
        request.entity_factory.sdf = self.ball_sdf
        request.entity_factory.pose.position.x = x
        request.entity_factory.pose.position.y = y
        request.entity_factory.pose.position.z = z
        request.entity_factory.pose.orientation.z = math.sin(yaw / 2.0)
        request.entity_factory.pose.orientation.w = math.cos(yaw / 2.0)

        # The main thread is spinning, so just wait for the answer here.
        done = threading.Event()
        future = self.spawn_client.call_async(request)
        future.add_done_callback(lambda f: done.set())
        if not done.wait(5.0):
            self.get_logger().warning('Timed out spawning a stored ball.')
            return False
        if future.exception() is not None or not future.result().success:
            self.get_logger().warning('Gazebo did not spawn the stored ball.')
            return False

        self.get_logger().info(f'Ball {self.stored + 1} is in the basket.')
        return True


# Start the ball storage node.
def main(args=None):
    rclpy.init(args=args)
    node = BallStorage()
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
