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

# each key maps to (linear, angular)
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
    # wait up to `timeout` seconds for a key, give back '' if nothing was pressed
    ready, _, _ = select.select([sys.stdin], [], [], timeout)
    return sys.stdin.read(1) if ready else ''


def main():
    rclpy.init()
    node = rclpy.create_node('wasd_teleop')
    pub = node.create_publisher(TwistStamped, '/cmd_vel', 10)

    print('Keyboard control for the robot.\n')
    print('w = forward, s = backward, a = turn left, d = turn right, space = stop, q = quit')
    print('click on this terminal first so it gets your key presses')
    print("(you won't see the keys you type, that's normal)\n")

    settings = termios.tcgetattr(sys.stdin)   # save the terminal settings so we can put them back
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
            # keeps sending the last command so the robot keeps moving
            pub.publish(make_cmd(node, linear, angular))
    except KeyboardInterrupt:
        pass
    finally:
        termios.tcsetattr(sys.stdin, termios.TCSADRAIN, settings)
        pub.publish(make_cmd(node, 0.0, 0.0))   # make sure the robot stops when we quit
        rclpy.spin_once(node, timeout_sec=0.1)
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
