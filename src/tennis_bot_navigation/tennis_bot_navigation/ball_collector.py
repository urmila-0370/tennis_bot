"""Decides what the robot does next. OWNER: Tasneem.

Subscribes: /tennis_balls, /balls_collected (roller count from the sim)
Uses:       Nav2 (navigate_to_pose and spin actions), /robot/pickup and /robot/store_ball services
Publishes:  /cmd_vel (only when Nav2 can't plan a short hop, like going through the net gap)
States:     SEARCH -> APPROACH -> COLLECT -> STORE -> back to SEARCH ... -> DONE
"""
from enum import Enum, auto

import rclpy
import math
from geometry_msgs.msg import Pose, PoseArray, PoseStamped, TwistStamped
from rclpy.node import Node
from std_msgs.msg import Int32
from std_srvs.srv import Trigger
from action_msgs.msg import GoalStatus
from nav2_msgs.action import NavigateToPose, Spin
from rclpy.action import ActionClient
from rclpy.time import Time
from tf2_ros import Buffer, TransformListener


class State(Enum):
    SEARCH = auto()    # go to each lookout spot and spin around until a ball is seen
    APPROACH = auto()  # drive to the closest ball we know about
    COLLECT = auto()   # call /robot/pickup (skipped if the roller already got it)
    STORE = auto()     # put the ball in the bin on the robot
    DONE = auto()      # stop when the bin is full or the court is covered and no balls are left


class BallCollector(Node):
    def __init__(self):
        super().__init__('ball_collector')

        # state and ball tracking
        self.state = State.SEARCH
        self.known_balls = []
        self.collected_balls = []
        self.failed_balls = []
        self.current_target = None
        self.navigation_pending = False
        self.pickup_pending = False
        self.store_pending = False
        self.nav_goal_handle = None
        self.nav_purpose = None         # 'patrol', 'spin' or 'ball'
        self.gave_up = False
        self.target_picked_up = False
        self.pickup_attempts = 0
        self.bin_count = 0              # comes from /balls_collected

        # parameters, the values are in config/collector_params.yaml
        self.declare_parameter('bin_capacity', 30)
        self.bin_capacity = self.get_parameter('bin_capacity').value
        self.declare_parameter('ball_match_distance', 0.4)
        self.ball_match_distance = self.get_parameter('ball_match_distance').value
        self.declare_parameter('collected_ignore_distance', 0.6)
        self.collected_ignore_distance = self.get_parameter('collected_ignore_distance').value
        self.declare_parameter('roller_match_distance', 0.8)
        self.roller_match_distance = self.get_parameter('roller_match_distance').value
        self.declare_parameter('pickup_retries', 3)
        self.pickup_retries = self.get_parameter('pickup_retries').value
        # patrol route is a flat list like [x1, y1, x2, y2, ...]
        self.declare_parameter('patrol_waypoints', [0.0, 0.0])
        flat = self.get_parameter('patrol_waypoints').value
        if len(flat) % 2 != 0:
            raise ValueError('patrol_waypoints must contain x, y pairs')
        self.patrol_waypoints = [(flat[i], flat[i + 1]) for i in range(0, len(flat), 2)]
        self.patrol_index = 0
        self.patrol_phase = 'drive'     # first 'drive' to the waypoint, then 'spin'
        self.force_start = None         # only set while we're driving straight
        self.declare_parameter('force_distance', 4.0)
        self.force_distance = self.get_parameter('force_distance').value
        self.declare_parameter('force_timeout', 15.0)
        self.force_timeout = self.get_parameter('force_timeout').value
        self.declare_parameter('max_recoveries', 2)
        self.max_recoveries = self.get_parameter('max_recoveries').value

        # subscriptions, Nav2 action clients, publisher and service clients
        self.create_subscription(PoseArray, '/tennis_balls', self.on_balls, 10)
        self.create_subscription(Int32, '/balls_collected', self.on_collected_count, 10)
        self.nav_client = ActionClient(self, NavigateToPose, 'navigate_to_pose')
        self.spin_client = ActionClient(self, Spin, 'spin')
        self.cmd_pub = self.create_publisher(TwistStamped, 'cmd_vel_nav', 10)
        self.pickup_client = self.create_client(Trigger, '/robot/pickup')
        self.store_client = self.create_client(Trigger, '/robot/store_ball')
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)

        # runs step() 5 times a second
        self.create_timer(0.2, self.step)


    ### helper functions for on_balls
    def distance_between(self, ball_a, ball_b):
        """Straight line distance in meters between two ball positions."""

        return math.hypot(ball_a.position.x - ball_b.position.x,
                          ball_a.position.y - ball_b.position.y)

    def find_matching_ball(self, new_ball, balls, match_distance = None):
        """Looks for a ball in the list that is within match_distance of the new one (default is ball_match_distance)."""

        if match_distance is None:
            match_distance = self.ball_match_distance
        for ball in balls:
            if self.distance_between(new_ball, ball) < match_distance:
                return ball
        return None

    def on_balls(self, msg):
        """Adds newly seen balls to known_balls, but skips ones we already know, collected or failed on."""

        # the ball poses have to be in the map frame because Nav2 goals use it too
        if msg.header.frame_id and msg.header.frame_id != 'map':
            self.get_logger().warning('expected /tennis_balls in map frame')
            return
        for ball in msg.poses:
            already_known = self.find_matching_ball(ball, self.known_balls)
            already_collected = self.find_matching_ball(
                ball, self.collected_balls, self.collected_ignore_distance)
            already_failed = self.find_matching_ball(ball, self.failed_balls)
            if already_known and not already_collected:
                # the tracker averages its sightings so the newest position is the best guess
                already_known.position = ball.position
            if not (already_known or already_collected or already_failed):
                self.get_logger().info(
                    f'new ball at ({ball.position.x:.2f}, {ball.position.y:.2f})')
                self.known_balls.append(ball)

    def on_collected_count(self, msg):
        """Updates the bin count when the sim roller picks up a ball, and figures out which ball it was."""

        if msg.data <= self.bin_count:
            return
        self.bin_count = msg.data
        self.get_logger().info(f'{self.bin_count} / {self.bin_capacity} balls in bin')
        robot = self.get_robot_pose()
        if robot is None:
            return
        robot_x, robot_y, robot_yaw = robot

        # the roller got the ball we were going for, so stop driving and store it
        # (STORE is in here too because the pickup service answers before the count updates)
        if (self.state in (State.APPROACH, State.COLLECT, State.STORE)
                and self.current_target is not None
                and math.hypot(self.current_target.position.x - robot_x,
                               self.current_target.position.y - robot_y) < self.roller_match_distance):
            self.get_logger().info('roller grabbed target ball so switching to STORE')
            self.target_picked_up = True
            if self.state == State.APPROACH:
                self.cancel_navigation_goal()
                self.state = State.STORE
            return

        # the roller ran over a different ball while we were patrolling,
        # so remember the spot just in front of base_link
        ahead = self.make_ball_pose(robot_x + 0.25 * math.cos(robot_yaw), robot_y + 0.25 * math.sin(robot_yaw))
        self.mark_collected(ahead)

    ### helper functions for step()
    def make_ball_pose(self, x, y):
        """Makes a Pose for a ball position, same kind as the ones in /tennis_balls."""

        ball = Pose()
        ball.position.x = x
        ball.position.y = y
        return ball

    def mark_collected(self, ball):
        """Remembers a collected ball and forgets any known balls at the same spot."""

        self.collected_balls.append(ball)
        self.known_balls = [
            known for known in self.known_balls
            if known is self.current_target
            or self.distance_between(known, ball) >= self.collected_ignore_distance
        ]

    def get_robot_pose(self):
        """Robot's x, y and yaw in the map frame, or None if TF isn't ready yet."""

        if not self.tf_buffer.can_transform('map', 'base_link', Time()):
            self.get_logger().warning('waiting for map to base_link transform', throttle_duration_sec = 5.0)
            return None
        robot = self.tf_buffer.lookup_transform('map', 'base_link', Time())
        q = robot.transform.rotation
        # quaternion to yaw
        yaw = math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))
        return robot.transform.translation.x, robot.transform.translation.y, yaw

    def distance_to_robot(self, ball, robot):
        return math.hypot(ball.position.x - robot[0], ball.position.y - robot[1])

    def choose_next_target(self):
        """Closest known ball that isn't collected or failed, or None if there isn't one."""

        robot = self.get_robot_pose()
        if robot is None:
            return None
        available_balls = [
            ball for ball in self.known_balls
            if self.find_matching_ball(ball, self.collected_balls, self.collected_ignore_distance) is None
            and self.find_matching_ball(ball, self.failed_balls) is None
        ]
        if not available_balls:
            return None
        return min(available_balls, key = lambda ball: self.distance_to_robot(ball, robot))

    def make_goal(self, x, y, yaw):
        """Builds a Nav2 goal in the map frame, facing yaw."""

        goal = NavigateToPose.Goal()
        goal.pose = PoseStamped()
        goal.pose.header.frame_id = 'map'
        goal.pose.header.stamp = self.get_clock().now().to_msg()
        goal.pose.pose.position.x = x
        goal.pose.pose.position.y = y
        goal.pose.pose.orientation.z = math.sin(yaw / 2.0)
        goal.pose.pose.orientation.w = math.cos(yaw / 2.0)
        return goal

    def retarget_if_closer_ball(self):
        """While driving to a ball, switch targets if a clearly closer ball shows up."""

        if self.state != State.APPROACH or self.nav_purpose != 'ball' or self.nav_goal_handle is None:
            return
        robot = self.get_robot_pose()
        closest = self.choose_next_target()
        if robot is None or closest is None or closest is self.current_target:
            return
        current_distance = self.distance_to_robot(self.current_target, robot)
        closest_distance = self.distance_to_robot(closest, robot)
        # only switch when it's a lot closer, otherwise it could flip back and forth
        if closest_distance < 0.7 * current_distance and current_distance - closest_distance > 0.5:
            self.get_logger().info('closer ball found so switching target')
            self.current_target = closest
            self.cancel_navigation_goal()

    def make_approach_goal(self, target):
        """Goal to drive onto the ball, facing the way the robot is already heading."""

        robot = self.get_robot_pose()
        if robot is None:
            return None
        yaw = math.atan2(target.position.y - robot[1], target.position.x - robot[0])
        return self.make_goal(target.position.x, target.position.y, yaw)

    def make_patrol_goal(self):
        """Goal for just the next waypoint, facing the direction we travel."""

        robot = self.get_robot_pose()
        if robot is None:
            return None
        waypoint_x, waypoint_y = self.patrol_waypoints[self.patrol_index]
        yaw = math.atan2(waypoint_y - robot[1], waypoint_x - robot[0])
        return self.make_goal(waypoint_x, waypoint_y, yaw)

    def make_spin_goal(self):
        """One full turn in place."""

        goal = Spin.Goal()
        goal.target_yaw = 2.0 * math.pi
        goal.time_allowance.sec = 20
        return goal

    def on_nav_feedback(self, feedback_msg):
        self.check_recoveries(feedback_msg.feedback)

    def start_force_drive(self):
        """Nav2 couldn't get to a waypoint that's close by, so we drive straight at it instead."""

        self.get_logger().warning('Nav2 could not plan to nearby waypoint so driving straight to it')
        self.force_start = self.get_clock().now()

    def force_drive(self):
        """Turns toward the current waypoint and drives at it, stops when close or out of time."""

        robot = self.get_robot_pose()
        if robot is None:
            return
        waypoint_x, waypoint_y = self.patrol_waypoints[self.patrol_index]
        distance = math.hypot(waypoint_x - robot[0], waypoint_y - robot[1])
        elapsed = (self.get_clock().now() - self.force_start).nanoseconds * 1e-9
        cmd = TwistStamped()
        cmd.header.stamp = self.get_clock().now().to_msg()
        cmd.header.frame_id = 'base_link'
        if distance < 0.3 or elapsed > self.force_timeout:
            self.cmd_pub.publish(cmd)       # all zeros means stop
            self.force_start = None
            self.patrol_phase = 'spin' if distance < 0.3 else 'drive'
            if distance >= 0.3:
                self.get_logger().warning('straight drive timed out so skipping waypoint')
                self.patrol_index += 1
            return
        heading_error = math.atan2(waypoint_y - robot[1], waypoint_x - robot[0]) - robot[2]
        heading_error = math.atan2(math.sin(heading_error), math.cos(heading_error))   # wrap to -pi..pi
        cmd.twist.angular.z = max(-0.6, min(0.6, 1.5 * heading_error))
        cmd.twist.linear.x = 0.25 if abs(heading_error) < 0.3 else 0.0   # only drive once we're facing it
        self.cmd_pub.publish(cmd)

    def check_recoveries(self, feedback):
        """Gives up on the goal once Nav2 has tried max_recoveries recovery moves."""

        if feedback.number_of_recoveries >= self.max_recoveries and not self.gave_up:
            self.get_logger().warning(f'Nav2 tried {feedback.number_of_recoveries} recoveries so giving up on this goal')
            self.gave_up = True
            self.cancel_navigation_goal()

    def give_up_on_target(self, reason):
        """Saves the target as failed so we don't pick it again, then goes back to searching."""

        if self.current_target is not None and self.find_matching_ball(self.current_target, self.failed_balls) is None:
            self.failed_balls.append(self.current_target)
        self.get_logger().warning(f'{reason} so returning to SEARCH')
        self.current_target = None
        self.state = State.SEARCH

    def send_navigation_goal(self, goal, purpose):
        """Sends a goal to Nav2 and remembers if it's a patrol, spin or ball goal."""

        self.navigation_pending = True
        self.nav_purpose = purpose
        self.gave_up = False
        if purpose == 'spin':
            future = self.spin_client.send_goal_async(goal)
        else:
            future = self.nav_client.send_goal_async(
                goal, feedback_callback = self.on_nav_feedback)
        future.add_done_callback(self.on_navigation_goal_response)

    def cancel_navigation_goal(self):
        """navigation_pending stays True until Nav2 says the goal is actually cancelled."""

        if self.nav_goal_handle is not None:
            self.nav_goal_handle.cancel_goal_async()

    def on_navigation_goal_response(self, future):
        """Checks if Nav2 accepted the goal."""

        goal_handle = future.result()
        if not goal_handle.accepted:
            # usually this just means Nav2 isn't active yet, so the next step sends the same goal again
            self.navigation_pending = False
            self.get_logger().warning('Nav2 rejected goal so retrying', throttle_duration_sec = 5.0)
            return
        self.nav_goal_handle = goal_handle
        # a ball showed up while this patrol or spin goal was still being accepted, so cancel it now
        if self.nav_purpose in ('patrol', 'spin') and self.state != State.SEARCH:
            self.cancel_navigation_goal()
        goal_handle.get_result_async().add_done_callback(self.on_navigation_result)

    def on_navigation_result(self, future):
        """Runs when Nav2 finishes (or cancels) a goal."""

        self.navigation_pending = False
        self.nav_goal_handle = None
        status = future.result().status
        # if check_recoveries cancelled it, treat that as a failure so we skip the waypoint or give up on the ball
        if self.gave_up and status == GoalStatus.STATUS_CANCELED:
            status = GoalStatus.STATUS_ABORTED

        # spin is over (worked or not), this lookout is done and we'll come back if we see a ball
        if self.nav_purpose == 'spin':
            self.patrol_phase = 'drive'
            if status != GoalStatus.STATUS_CANCELED:
                self.patrol_index += 1
            return

        # patrol goal: either we reached the waypoint so look around, or it was cancelled to chase a ball
        if self.nav_purpose == 'patrol':
            if status == GoalStatus.STATUS_SUCCEEDED:
                self.patrol_phase = 'spin'
            elif status != GoalStatus.STATUS_CANCELED:
                robot = self.get_robot_pose()
                waypoint_x, waypoint_y = self.patrol_waypoints[self.patrol_index]
                if robot is not None and math.hypot(waypoint_x - robot[0], waypoint_y - robot[1]) < self.force_distance:
                    self.start_force_drive()
                else:
                    self.get_logger().warning('could not reach patrol waypoint so skipping it')
                    self.patrol_index += 1
            return

        # ball goal: ignore the result if the roller already got the ball or the goal was cancelled
        if self.state != State.APPROACH or status == GoalStatus.STATUS_CANCELED:
            return
        if status == GoalStatus.STATUS_SUCCEEDED:
            self.get_logger().info('reached ball so switching to COLLECT')
            self.state = State.COLLECT
        else:
            self.give_up_on_target('navigation failed')

    def on_pickup_result(self, future):
        """Moves to STORE after a successful pickup."""

        self.pickup_pending = False
        response = future.result()
        if self.state != State.COLLECT:
            return
        if response.success or self.target_picked_up:
            self.get_logger().info('ball picked up so switching to STORE')
            self.state = State.STORE
        elif self.pickup_attempts < self.pickup_retries:
            self.get_logger().warning(f'pickup failed ({response.message}) so trying again')
        else:
            self.give_up_on_target(f'pickup failed ({response.message})')

    def on_store_result(self, future):
        """The bin count comes from /balls_collected, so here we just remember the ball as collected."""

        self.store_pending = False
        if not future.result().success:
            # stop here so we don't lose the ball the robot is holding
            self.get_logger().error('storage failed so stopping for manual recovery')
            self.state = State.DONE
            return
        self.get_logger().info('ball stored')
        self.mark_collected(self.current_target)
        self.known_balls = [ball for ball in self.known_balls if ball is not self.current_target]
        self.current_target = None
        self.target_picked_up = False
        self.state = State.SEARCH

    def step(self):
        """One step of the state machine: does what the current state needs and changes self.state when it's finished."""

        # DONE: don't send any more navigation or pickup requests
        if self.state == State.DONE:
            return

        # also DONE: stop collecting once the bin is full
        if self.bin_count >= self.bin_capacity:
            self.get_logger().info('bin is full so stopping collection')
            self.cancel_navigation_goal()
            self.state = State.DONE
            return

        # finish the straight line drive before doing anything else (like when we're in the net gap)
        if self.force_start is not None:
            self.force_drive()
            return

        self.retarget_if_closer_ball()

        # SEARCH: go for the closest known ball, otherwise drive to the next lookout and look around
        if self.state == State.SEARCH:
            target = self.choose_next_target()
            if target is not None:
                self.get_logger().info('ball found so switching to APPROACH')
                self.current_target = target
                self.target_picked_up = False
                self.pickup_attempts = 0
                self.state = State.APPROACH
                # stop the patrol or spin, APPROACH starts once Nav2 confirms the cancel
                if self.navigation_pending and self.nav_purpose in ('patrol', 'spin'):
                    self.cancel_navigation_goal()
            elif not self.navigation_pending:
                # went through every waypoint and nothing is left to collect
                if self.patrol_index >= len(self.patrol_waypoints):
                    self.get_logger().info('court covered and no balls left so DONE')
                    self.state = State.DONE
                    return
                if self.patrol_phase == 'spin':
                    if not self.spin_client.wait_for_server(timeout_sec = 0.1):
                        self.get_logger().warning('waiting for Nav2 spin action', throttle_duration_sec = 5.0)
                        return
                    self.get_logger().info(f'looking around at waypoint {self.patrol_index + 1} / {len(self.patrol_waypoints)}')
                    self.send_navigation_goal(self.make_spin_goal(), 'spin')
                    return
                if not self.nav_client.wait_for_server(timeout_sec = 0.1):
                    self.get_logger().warning('waiting for Nav2 navigate_to_pose action', throttle_duration_sec = 5.0)
                    return
                goal = self.make_patrol_goal()
                if goal is None:
                    return
                self.get_logger().info(f'driving to waypoint {self.patrol_index + 1} / {len(self.patrol_waypoints)}')
                self.send_navigation_goal(goal, 'patrol')
                return

        # APPROACH: send the ball position to Nav2
        if self.state == State.APPROACH and not self.navigation_pending:
            if not self.nav_client.wait_for_server(timeout_sec = 0.1):
                self.get_logger().warning('waiting for Nav2 navigate_to_pose action', throttle_duration_sec = 5.0)
                return
            goal = self.make_approach_goal(self.current_target)
            if goal is None:
                return
            self.get_logger().info('sending ball goal to Nav2')
            self.send_navigation_goal(goal, 'ball')
            return

        # COLLECT: call the pickup service once we get there (unless the roller already got the ball)
        if self.state == State.COLLECT and self.target_picked_up:
            self.get_logger().info('roller already grabbed ball so switching to STORE')
            self.state = State.STORE
        if self.state == State.COLLECT and not self.pickup_pending:
            if not self.pickup_client.wait_for_service(timeout_sec = 0.1):
                self.get_logger().warning('waiting for /robot/pickup service', throttle_duration_sec = 5.0)
                return
            self.pickup_pending = True
            self.pickup_attempts += 1
            future = self.pickup_client.call_async(Trigger.Request())
            future.add_done_callback(self.on_pickup_result)

        # STORE: put the picked up ball in the bin
        if self.state == State.STORE and not self.store_pending:
            if not self.store_client.wait_for_service(timeout_sec = 0.1):
                self.get_logger().warning('waiting for /robot/store_ball service', throttle_duration_sec = 5.0)
                return
            self.store_pending = True
            future = self.store_client.call_async(Trigger.Request())
            future.add_done_callback(self.on_store_result)


def main(args = None):
    rclpy.init(args = args)
    node = BallCollector()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()
