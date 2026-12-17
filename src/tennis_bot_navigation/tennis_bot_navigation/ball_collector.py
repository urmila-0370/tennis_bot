"""Decides what the robot does next. OWNER: Tasneem.

Subscribes: /tennis_balls, /balls_collected (sim roller count)
Uses:       Nav2 (navigate_to_pose + spin actions), /robot/pickup service, /robot/store_ball service
Publishes:  /cmd_vel (only when Nav2 can't plan a short hop, e.g. through the net gap)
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
    SEARCH = auto()    # drive to each lookout and spin there, until ball is seen
    APPROACH = auto()  # drive onto closest known ball
    COLLECT = auto()   # call /robot/pickup to grab ball (skipped if roller already grabbed it)
    STORE = auto()     # place collected ball in bin on robot
    DONE = auto()      # stop when bin is full, or court is covered and no balls are left


class BallCollector(Node):
    def __init__(self):
        super().__init__('ball_collector')

        # initialize state and ball tracking
        self.state = State.SEARCH
        self.known_balls = []
        self.collected_balls = []
        self.failed_balls = []
        self.current_target = None
        self.navigation_pending = False
        self.pickup_pending = False
        self.store_pending = False
        self.nav_goal_handle = None     # current Nav2 goal, so it can be cancelled
        self.nav_purpose = None         # 'patrol', 'spin' or 'ball': what current Nav2 goal is for
        self.gave_up = False            # cancelled because Nav2 kept running recoveries
        self.target_picked_up = False   # roller already grabbed current target
        self.pickup_attempts = 0        # /robot/pickup calls for current target
        # balls in bin = sim's /balls_collected count, so each ball is counted once
        self.bin_count = 0

        # all of these are set in config/collector_params.yaml
        # set number of balls bin can hold
        self.declare_parameter('bin_capacity', 30)
        self.bin_capacity = self.get_parameter('bin_capacity').value
        # two ball positions closer than this are same ball
        self.declare_parameter('ball_match_distance', 0.4)
        self.ball_match_distance = self.get_parameter('ball_match_distance').value
        # ignore sightings this close to a collected ball (tracker keeps publishing it for a while)
        self.declare_parameter('collected_ignore_distance', 0.6)
        self.collected_ignore_distance = self.get_parameter('collected_ignore_distance').value
        # how close current target must be when roller count goes up to count as that ball
        self.declare_parameter('roller_match_distance', 0.8)
        self.roller_match_distance = self.get_parameter('roller_match_distance').value
        # /robot/pickup tries before giving up on a ball
        self.declare_parameter('pickup_retries', 3)
        self.pickup_retries = self.get_parameter('pickup_retries').value
        # patrol route in map frame as flat list [x1, y1, x2, y2, ...]
        self.declare_parameter('patrol_waypoints', [0.0, 0.0])
        flat = self.get_parameter('patrol_waypoints').value
        if len(flat) % 2 != 0:
            raise ValueError('patrol_waypoints must contain x, y pairs')
        self.patrol_waypoints = [(flat[i], flat[i + 1]) for i in range(0, len(flat), 2)]
        self.patrol_index = 0           # first waypoint not reached yet
        self.patrol_phase = 'drive'     # 'drive' to waypoint, then 'spin' there to look around
        self.force_start = None         # time straight-line drive started, None when not forcing
        # if Nav2 can't reach a waypoint this close (e.g. through net gap), drive straight to it
        self.declare_parameter('force_distance', 4.0)
        self.force_distance = self.get_parameter('force_distance').value
        # give up on straight-line drive after this many seconds
        self.declare_parameter('force_timeout', 15.0)
        self.force_timeout = self.get_parameter('force_timeout').value
        # recovery moves (clear, spin, wait, back up) allowed before giving up on a goal
        self.declare_parameter('max_recoveries', 2)
        self.max_recoveries = self.get_parameter('max_recoveries').value

        # subscribe to ball detections and sim roller count
        self.create_subscription(PoseArray, '/tennis_balls', self.on_balls, 10)
        self.create_subscription(Int32, '/balls_collected', self.on_collected_count, 10)
        # create Nav2 action clients and pickup + storage service clients
        self.nav_client = ActionClient(self, NavigateToPose, 'navigate_to_pose')
        # spin in place at each waypoint so camera and lidar see all around
        self.spin_client = ActionClient(self, Spin, 'spin')
        # straight-line drive when Nav2 can't plan (same TwistStamped as Nav2 sends)
        self.cmd_pub = self.create_publisher(TwistStamped, 'cmd_vel_nav', 10)
        self.pickup_client = self.create_client(Trigger, '/robot/pickup')       # sim ball_pickup node
        self.store_client = self.create_client(Trigger, '/robot/store_ball')    # sim ball_storage node
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)

        # run step 5 times a second, so there is no idle gap between goals
        self.create_timer(0.2, self.step)


    ### helper functions w on_balls
    def distance_between(self, ball_a, ball_b):
        # straight-line distance in meters between two ball positions
        return math.hypot(ball_a.position.x - ball_b.position.x,
                          ball_a.position.y - ball_b.position.y)

    def find_matching_ball(self, new_ball, balls, match_distance = None):
        # find ball within match_distance (default ball_match_distance) of new detection
        if match_distance is None:
            match_distance = self.ball_match_distance
        for ball in balls:
            if self.distance_between(new_ball, ball) < match_distance:
                return ball
        return None

    def on_balls(self, msg):
        # add new balls to self.known_balls, ignoring ones already known about
        # (ball_tracker republishes every ball it has confirmed) and ones already collected.

        # ball poses must use map frame, like Nav2 goals
        if msg.header.frame_id and msg.header.frame_id != 'map':
            self.get_logger().warning('expected /tennis_balls in map frame')
            return
        for ball in msg.poses:
            already_known = self.find_matching_ball(ball, self.known_balls)
            already_collected = self.find_matching_ball(
                ball, self.collected_balls, self.collected_ignore_distance)
            already_failed = self.find_matching_ball(ball, self.failed_balls)
            if already_known and not already_collected:
                # tracker averages sightings, so its newest position is the best guess
                already_known.position = ball.position
            if not (already_known or already_collected or already_failed):
                self.get_logger().info(
                    f'new ball at ({ball.position.x:.2f}, {ball.position.y:.2f})')
                self.known_balls.append(ball)

    def on_collected_count(self, msg):
        # sim roller removed ball(s) from Gazebo; count only goes up
        if msg.data <= self.bin_count:
            return
        self.bin_count = msg.data
        self.get_logger().info(f'{self.bin_count} / {self.bin_capacity} balls in bin')
        robot = self.get_robot_pose()
        if robot is None:
            return
        robot_x, robot_y, robot_yaw = robot

        # roller grabbed ball we were driving to, so stop driving and store it
        if (self.state in (State.APPROACH, State.COLLECT)
                and self.current_target is not None
                and math.hypot(self.current_target.position.x - robot_x,
                               self.current_target.position.y - robot_y) < self.roller_match_distance):
            self.get_logger().info('roller grabbed target ball so switching to STORE')
            self.target_picked_up = True
            if self.state == State.APPROACH:
                self.cancel_navigation_goal()
                self.state = State.STORE
            return

        # roller drove over some other ball (e.g. while patrolling): remember spot a bit
        # ahead of base_link (where roller is) as collected
        ahead = self.make_ball_pose(robot_x + 0.25 * math.cos(robot_yaw),
                                    robot_y + 0.25 * math.sin(robot_yaw))
        self.mark_collected(ahead)


    ### helper functions w step()
    def make_ball_pose(self, x, y):
        # ball position as a Pose, same as the ones in /tennis_balls
        ball = Pose()
        ball.position.x = x
        ball.position.y = y
        return ball

    def mark_collected(self, ball):
        # remember collected ball and forget known balls at the same spot
        self.collected_balls.append(ball)
        self.known_balls = [
            known for known in self.known_balls
            if known is self.current_target
            or self.distance_between(known, ball) >= self.collected_ignore_distance
        ]

    def get_robot_pose(self):
        # robot's x, y, and yaw in map frame, or None if TF isn't ready yet
        if not self.tf_buffer.can_transform('map', 'base_link', Time()):
            self.get_logger().warning('waiting for map to base_link transform', throttle_duration_sec = 5.0)
            return None
        robot = self.tf_buffer.lookup_transform('map', 'base_link', Time())
        q = robot.transform.rotation
        yaw = math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))
        return robot.transform.translation.x, robot.transform.translation.y, yaw

    def distance_to_robot(self, ball, robot):
        return math.hypot(ball.position.x - robot[0], ball.position.y - robot[1])

    def choose_next_target(self):
        # closest known ball that is not collected or failed, or None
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
        # build Nav2 goal in map frame facing yaw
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
        # while driving to a ball, switch if a clearly closer ball is now known
        if self.state != State.APPROACH or self.nav_purpose != 'ball' or self.nav_goal_handle is None:
            return
        robot = self.get_robot_pose()
        closest = self.choose_next_target()
        if robot is None or closest is None or closest is self.current_target:
            return
        current_distance = self.distance_to_robot(self.current_target, robot)
        closest_distance = self.distance_to_robot(closest, robot)
        # only switch if it is clearly closer, so it doesn't flip back and forth
        if closest_distance < 0.7 * current_distance and current_distance - closest_distance > 0.5:
            self.get_logger().info('closer ball found so switching target')
            self.current_target = closest
            self.cancel_navigation_goal()

    def make_approach_goal(self, target):
        # drive onto ball, facing it (direction robot is driving in, so it doesn't turn on top of ball)
        robot = self.get_robot_pose()
        if robot is None:
            return None
        yaw = math.atan2(target.position.y - robot[1], target.position.x - robot[0])
        return self.make_goal(target.position.x, target.position.y, yaw)

    def make_patrol_goal(self):
        # next waypoint only, facing direction of travel; short goals are easy to plan on a live map
        robot = self.get_robot_pose()
        if robot is None:
            return None
        waypoint_x, waypoint_y = self.patrol_waypoints[self.patrol_index]
        yaw = math.atan2(waypoint_y - robot[1], waypoint_x - robot[0])
        return self.make_goal(waypoint_x, waypoint_y, yaw)

    def make_spin_goal(self):
        # one full turn on the spot
        goal = Spin.Goal()
        goal.target_yaw = 2.0 * math.pi
        goal.time_allowance.sec = 20
        return goal

    def on_nav_feedback(self, feedback_msg):
        self.check_recoveries(feedback_msg.feedback)

    def start_force_drive(self):
        # Nav2 couldn't reach a nearby waypoint (usually net gap on unmapped side), so drive straight
        self.get_logger().warning('Nav2 could not plan to nearby waypoint so driving straight to it')
        self.force_start = self.get_clock().now()

    def force_drive(self):
        # turn toward current waypoint, then drive at it; stop when close or out of time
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
            self.cmd_pub.publish(cmd)       # all zeros = stop
            self.force_start = None
            self.patrol_phase = 'spin' if distance < 0.3 else 'drive'
            if distance >= 0.3:
                self.get_logger().warning('straight drive timed out so skipping waypoint')
                self.patrol_index += 1
            return
        heading_error = math.atan2(waypoint_y - robot[1], waypoint_x - robot[0]) - robot[2]
        heading_error = math.atan2(math.sin(heading_error), math.cos(heading_error))
        cmd.twist.angular.z = max(-0.6, min(0.6, 1.5 * heading_error))
        cmd.twist.linear.x = 0.25 if abs(heading_error) < 0.3 else 0.0
        self.cmd_pub.publish(cmd)

    def check_recoveries(self, feedback):
        # stop waiting once Nav2 has tried max_recoveries recovery moves
        if feedback.number_of_recoveries >= self.max_recoveries and not self.gave_up:
            self.get_logger().warning(f'Nav2 tried {feedback.number_of_recoveries} recoveries so giving up on this goal')
            self.gave_up = True
            self.cancel_navigation_goal()

    def give_up_on_target(self, reason):
        # record failed target so its not chosen again, and go back to searching
        if self.current_target is not None and self.find_matching_ball(self.current_target, self.failed_balls) is None:
            self.failed_balls.append(self.current_target)
        self.get_logger().warning(f'{reason} so returning to SEARCH')
        self.current_target = None
        self.state = State.SEARCH

    def send_navigation_goal(self, goal, purpose):
        # send goal to Nav2 and remember whether it is patrol, spin or ball goal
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
        # navigation_pending stays True until Nav2 reports goal as cancelled
        if self.nav_goal_handle is not None:
            self.nav_goal_handle.cancel_goal_async()

    def on_navigation_goal_response(self, future):
        # check whether Nav2 accepted goal
        goal_handle = future.result()
        if not goal_handle.accepted:
            # usually Nav2 is not active yet, so the next step sends the same goal again
            self.navigation_pending = False
            self.get_logger().warning('Nav2 rejected goal so retrying', throttle_duration_sec = 5.0)
            return
        self.nav_goal_handle = goal_handle
        # ball was found while this patrol or spin goal was being accepted, so cancel now
        if self.nav_purpose in ('patrol', 'spin') and self.state != State.SEARCH:
            self.cancel_navigation_goal()
        # wait for Nav2 to finish moving to goal
        goal_handle.get_result_async().add_done_callback(self.on_navigation_result)

    ### navigation result callback
    def on_navigation_result(self, future):
        self.navigation_pending = False
        self.nav_goal_handle = None
        status = future.result().status
        # cancelled by check_recoveries counts as failed, so skip waypoint / give up on ball
        if self.gave_up and status == GoalStatus.STATUS_CANCELED:
            status = GoalStatus.STATUS_ABORTED

        # spin finished (or failed): this lookout is done. Cancelled to chase ball: come back later
        if self.nav_purpose == 'spin':
            self.patrol_phase = 'drive'
            if status != GoalStatus.STATUS_CANCELED:
                self.patrol_index += 1
            return

        # patrol goal: reached waypoint so look around, or cancelled to chase ball (keep same waypoint)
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

        # ball goal: ignore result if roller already grabbed ball (STORE) or goal was cancelled
        if self.state != State.APPROACH or status == GoalStatus.STATUS_CANCELED:
            return
        if status == GoalStatus.STATUS_SUCCEEDED:
            self.get_logger().info('reached ball so switching to COLLECT')
            self.state = State.COLLECT
        else:
            self.give_up_on_target('navigation failed')

    def on_pickup_result(self, future):
        # move to STORE after successful pickup
        self.pickup_pending = False
        response = future.result()
        if self.state != State.COLLECT:
            return      # roller count already moved us to STORE
        if response.success or self.target_picked_up:
            self.get_logger().info('ball picked up so switching to STORE')
            self.state = State.STORE
        elif self.pickup_attempts < self.pickup_retries:
            # roller may have just removed ball and /balls_collected hasn't arrived yet, so try again
            self.get_logger().warning(f'pickup failed ({response.message}) so trying again')
        else:
            self.give_up_on_target(f'pickup failed ({response.message})')

    def on_store_result(self, future):
        # bin count comes from /balls_collected, so just remember ball as collected
        self.store_pending = False
        if not future.result().success:
            # stop so ball held by robot isnt forgotten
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
        # one step of the state machine: do what the current state needs and switch
        # self.state when its job is finished.

        # DONE: stop sending navigation and pickup requests
        if self.state == State.DONE:
            return

        # also DONE: stop collecting when bin is full
        if self.bin_count >= self.bin_capacity:
            self.get_logger().info('bin is full so stopping collection')
            self.cancel_navigation_goal()
            self.state = State.DONE
            return

        # straight-line drive (e.g. through net gap) finishes before anything else
        if self.force_start is not None:
            self.force_drive()
            return

        self.retarget_if_closer_ball()

        # SEARCH: go for closest known ball, otherwise drive to next lookout and look around
        if self.state == State.SEARCH:
            target = self.choose_next_target()
            if target is not None:
                self.get_logger().info('ball found so switching to APPROACH')
                self.current_target = target
                self.target_picked_up = False
                self.pickup_attempts = 0
                self.state = State.APPROACH
                # stop patrol or spin; APPROACH starts once Nav2 confirms cancel
                if self.navigation_pending and self.nav_purpose in ('patrol', 'spin'):
                    self.cancel_navigation_goal()
            elif not self.navigation_pending:
                # court is covered and nothing is left to collect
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

        # APPROACH: send ball position to Nav2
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

        # COLLECT: call pickup service after reaching goal (unless roller already grabbed ball)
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

        # STORE: place picked-up ball into bin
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