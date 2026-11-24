"""Decides what the robot does next. OWNER: Tasneem.

Subscribes: /tennis_balls
Uses:       Nav2 (navigate_to_pose action), /robot/pickup service
States:     SEARCH -> APPROACH -> COLLECT -> back to SEARCH ... -> DONE
"""
from enum import Enum, auto

import rclpy
from geometry_msgs.msg import PoseArray, PoseStamped
from rclpy.node import Node
from std_srvs.srv import Trigger
from action_msgs.msg import GoalStatus
from nav2_msgs.action import NavigateToPose
from rclpy.action import ActionClient


class State(Enum):
    SEARCH = auto()    # wait for a fake ball detection | not yet: explore court until a ball is seen
    APPROACH = auto()  # drive to detected ball position | not yet: drive next to closest known ball
    COLLECT = auto()   # call /robot/pickup | not yet: (ball ends up in basket)
    DONE = auto()      # not yet: court is covered and no balls are left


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
        self.ball_frame = 'map'
        # subscribe to ball detections
        self.create_subscription(PoseArray, '/tennis_balls', self.on_balls, 10)
        # create Nav2 action client and pickup service client
        self.nav_client = ActionClient(self, NavigateToPose, 'navigate_to_pose')
        self.pickup_client = self.create_client(Trigger, '/robot/pickup')

        #  Nav2 action client (navigate_to_pose)
        self.create_timer(1.0, self.step)


    ### psuedocode - helper functions w on_balls
    ## distance_between(ball_a, ball_b)
    # calculate distance between two ball positions using x and y
    # return distance
    def distance_between(self, ball_a, ball_b):
        # calculate distance between two ball positions using x and y
        x_distance = ball_a.position.x - ball_b.position.x
        y_distance = ball_a.position.y - ball_b.position.y
        # calculate and return straight-line distance in meters
        return math.hypot(x_distance, y_distance)
    
    def find_matching_ball(self, new_ball, balls):
        # find a ball within 30 cm of new detection
        for ball in balls:
            if self.distance_between(new_ball, ball) < 0.30:
                return ball
        return None
    

    def on_balls(self, msg):
        # add new balls to self.known_balls, ignoring ones we already know about
        # (the same ball is seen many times) and ones already collected.
        
        # fake ball poses must use map frame, like Nav2 goals
        if msg.header.frame_id and msg.header.frame_id != 'map':
            self.get_logger().warning('expected /tennis_balls in map frame')
            return
        # add detections that are not already known, collected, failed, or targeted
        for ball in msg.poses:
            already_known = self.find_matching_ball(ball, self.known_balls)
            already_collected = self.find_matching_ball(ball, self.collected_balls)
            already_failed = self.find_matching_ball(ball, self.failed_balls)
            is_current_target = (
                self.current_target is not None
                and self.distance_between(ball, self.current_target) < 0.30
            )
            if not (already_known or already_collected or already_failed or is_current_target):
                self.known_balls.append(ball)
 

    ### psudocode - helper functions w step():
    ## choose_next_target()
    # find known balls that are not collected or failed
    # choose closest available ball
    # return that ball, or none if there are no available balls
    ## make_approach_goal(target)
    # choose a position robot can reach near target
    # set goal frame to "map"
    # return navigation goal
    ## mark_target_failed(target)
    # record that navigation or pickup failed for this target
    # prevent robot from immediately choosing it again

    def on_navigation_goal_response(self, future):
        # check whether Nav2 accepted goal
        goal_handle = future.result()
        if not goal_handle.accepted:
            self.navigation_pending = False
            self.failed_balls.append(self.current_target)
            self.current_target = None
            self.state = State.SEARCH
            self.get_logger().warning('Nav2 rejected goal')
            return
        # wait for Nav2 to finish moving to goal
        result = goal_handle.get_result_async()
        result.add_done_callback(self.on_navigation_result)

    ### psuedocode - navigation result callback
    def on_navigation_result(self, future):
        # move to COLLECT if Nav2 reached goal
        self.navigation_pending = False
        result = future.result()
        if result.status == GoalStatus.STATUS_SUCCEEDED:
            self.get_logger().info('reached ball so switching to COLLECT')
            self.state = State.COLLECT
        else:
            self.failed_balls.append(self.current_target)
            self.current_target = None
            self.state = State.SEARCH
            self.get_logger().warning('navigation failed so returning to SEARCH')
    
    def on_pickup_result(self, future):
        # record pickup result and return to SEARCH
        self.pickup_pending = False
        response = future.result()
        if response.success:
            self.collected_balls.append(self.current_target)
            # keep known balls other than the one that was collected
            remaining_balls = []
            for ball in self.known_balls:
                if self.distance_between(ball, self.current_target) >= 0.30:
                    remaining_balls.append(ball)
            self.known_balls = remaining_balls
            self.get_logger().info('ball collected so returning to SEARCH')
        else:
            self.failed_balls.append(self.current_target)
            self.get_logger().warning('pickup failed so returning to SEARCH')

        self.current_target = None
        self.state = State.SEARCH


    def step(self):
        # one step of the state machine: do what the current state needs and switch
        # self.state when its job is finished.

        # SEARCH: choose next known ball or wait for a fake detection
        if self.state == State.SEARCH:
            if not self.known_balls:
                return
            self.current_target = self.known_balls.pop(0)
            self.get_logger().info('ball found so switching to APPROACH')
            self.state = State.APPROACH

        # APPROACH: send ball position to Nav2
        if self.state == State.APPROACH and not self.navigation_pending:
            if not self.nav_client.wait_for_server(timeout_sec = 0.1):
                self.get_logger().warning('waiting for Nav2 navigate_to_pose action')
                return
            goal = NavigateToPose.Goal()
            goal.pose = PoseStamped()
            goal.pose.header.frame_id = self.ball_frame
            goal.pose.header.stamp = self.get_clock().now().to_msg()
            goal.pose.pose = self.current_target
            self.navigation_pending = True
            self.get_logger().info('sending ball goal to Nav2')
            future = self.nav_client.send_goal_async(goal)
            future.add_done_callback(self.on_navigation_goal_response)
            return

        # COLLECT: call pickup service after reaching goal
        if self.state == State.COLLECT and not self.pickup_pending:
            if not self.pickup_client.wait_for_service(timeout_sec = 0.1):
                self.get_logger().warning('waiting for /robot/pickup service')
                return
            self.pickup_pending = True
            future = self.pickup_client.call_async(Trigger.Request())
            future.add_done_callback(self.on_pickup_result)
           
        
        # FUTURE: if state == SEARCH:
            # if an available ball is known:
                # choose one as curent_target
                # state = APPROACH
            # else:
                # send search waypoint to nav2, if no goal is atcive
                # when search is finished and no more waypoints remain:
                    # state = DONE

        # if state == DONE:
            # stop sending goals


def main(args=None):
    rclpy.init(args=args)
    node = BallCollector()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()
