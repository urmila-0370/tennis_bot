"""Decides what the robot does next. OWNER: Tasneem.

Subscribes: /tennis_balls
Uses:       Nav2 (navigate_to_pose action), /robot/pickup service
States:     SEARCH -> APPROACH -> COLLECT -> back to SEARCH ... -> DONE
"""
from enum import Enum, auto

import rclpy
from geometry_msgs.msg import PoseArray
from rclpy.node import Node
from std_srvs.srv import Trigger


class State(Enum):
    SEARCH = auto()    # explore the court until a ball is seen
    APPROACH = auto()  # drive next to the closest known ball
    COLLECT = auto()   # call /robot/pickup (the ball ends up in the basket)
    DONE = auto()      # the court is covered and no balls are left


class BallCollector(Node):
    def __init__(self):
        super().__init__('ball_collector')
       
        #  Nav2 action client (navigate_to_pose)
        self.create_timer(1.0, self.step)

    def on_balls(self, msg):
        # add new balls to self.known_balls, ignoring ones we already know about
        # (the same ball is seen many times) and ones already collected.
        self.known_balls = list(msg.poses)

    def step(self):
        # one step of the state machine: do what the current state needs and switch
        # self.state when its job is finished.
        pass


def main(args=None):
    rclpy.init(args=args)
    node = BallCollector()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()
