"""Drive the robot with the keyboard.

W forward, S backward, A turn left, D turn right, SPACE stop, Q quit.
Click on the terminal window before pressing keys.
"""
import select
import sys
import termios
import tty

import rclpy
from geometry_msgs.msg import Twist

LINEAR = 0.4    # meters per second
ANGULAR = 1.0   # radians per second


def get_key(timeout=0.1):
    ready, _, _ = select.select([sys.stdin], [], [], timeout)
    return sys.stdin.read(1) if ready else ''


def main():
    settings = termios.tcgetattr(sys.stdin)
    rclpy.init()
    node = rclpy.create_node('wasd_teleop')
    pub = node.create_publisher(Twist, '/cmd_vel', 10)
    print(__doc__)
    cmd = Twist()
    try:
        tty.setcbreak(sys.stdin.fileno())
        while True:
            key = get_key().lower()
            if key == 'w':
                cmd = Twist()
                cmd.linear.x = LINEAR
            elif key == 's':
                cmd = Twist()
                cmd.linear.x = -LINEAR
            elif key == 'a':
                cmd = Twist()
                cmd.angular.z = ANGULAR
            elif key == 'd':
                cmd = Twist()
                cmd.angular.z = -ANGULAR
            elif key == ' ':
                cmd = Twist()
            elif key == 'q':
                break
            pub.publish(cmd)
    finally:
        pub.publish(Twist())   # stop the robot on exit
        termios.tcsetattr(sys.stdin, termios.TCSADRAIN, settings)
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()