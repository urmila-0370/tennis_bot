#!/usr/bin/env python3
"""Drive the robot with the keyboard. Publishes TwistStamped on /cmd_vel."""

import select
import sys
import termios
import tty

import rclpy
from geometry_msgs.msg import TwistStamped

LINEAR_SPEED = 0.3    # m/s
ANGULAR_SPEED = 0.8   # rad/s

# key -> (linear, angular)
KEYS = {
    'w': (LINEAR_SPEED, 0.0),
    's': (-LINEAR_SPEED, 0.0),
    'a': (0.0, ANGULAR_SPEED),
    'd': (0.0, -ANGULAR_SPEED),
    ' ': (0.0, 0.0),
}


def make_cmd(node, linear, angular):
    msg = TwistStamped()
    msg.header.stamp = node.get_clock().now().to_msg()
    msg.header.frame_id = 'base_link'
    msg.twist.linear.x = linear
    msg.twist.angular.z = angular
    return msg


def get_key(timeout):
    ready, _, _ = select.select([sys.stdin], [], [], timeout)
    return sys.stdin.read(1) if ready else ''


def main():
    rclpy.init()
    node = rclpy.create_node('wasd_teleop')
    pub = node.create_publisher(TwistStamped, '/cmd_vel', 10)

    print('Drive the robot with the keyboard.\n')
    print('W forward, S backward, A turn left, D turn right, SPACE stop, Q quit.')
    print('Click on the terminal window before pressing keys.')
    print('(Keys are not shown on screen. That is normal.)\n')

    settings = termios.tcgetattr(sys.stdin)
    linear = 0.0
    angular = 0.0

    try:
        tty.setcbreak(sys.stdin.fileno())
        while rclpy.ok():
            key = get_key(0.1).lower()
            if key == 'q':
                break
            if key in KEYS:
                linear, angular = KEYS[key]
            pub.publish(make_cmd(node, linear, angular))
    except KeyboardInterrupt:
        pass
    finally:
        termios.tcsetattr(sys.stdin, termios.TCSADRAIN, settings)
        pub.publish(make_cmd(node, 0.0, 0.0))   # stop the robot on exit
        rclpy.spin_once(node, timeout_sec=0.1)
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()