#!/usr/bin/env python3
"""Emergency stop from the keyboard, above the navigation in twist_mux.

Any key stops the robot: zero velocity is published on /cmd_vel_joy (priority 100) until 'r' is
pressed. While this program runs and is not stopped it publishes /parada/liberado = True, so
that autonomous motion can require it: closing it or losing the SSH session also stops the robot
when the motion program checks this topic. It starts stopped.
"""

import select
import sys
import termios
import tty


def next_state(stopped, key):
    """Return the new stopped state for a key press ('' means no key)."""
    if not key:
        return stopped
    return key.lower() != 'r'


def main():
    import rclpy
    from geometry_msgs.msg import Twist
    from std_msgs.msg import Bool

    settings = termios.tcgetattr(sys.stdin)
    rclpy.init()
    node = rclpy.create_node('parada_teclado')
    velocity = node.create_publisher(Twist, '/cmd_vel_joy', 1)
    enabled = node.create_publisher(Bool, '/parada/liberado', 1)
    stopped = True

    def show():
        text = '*** PARADO ***  r = liberar' if stopped else 'LIBERADO  qualquer tecla = PARAR'
        print(f'\r{text:<50}', end='', flush=True)

    print('Parada de emergência. Ctrl+C sai (e para).')
    try:
        tty.setcbreak(sys.stdin.fileno())
        show()
        while rclpy.ok():
            key = ''
            if select.select([sys.stdin], [], [], 0.05)[0]:
                key = sys.stdin.read(1)
                if not key:
                    break
            if next_state(stopped, key) != stopped:
                stopped = not stopped
                show()
            if stopped:
                velocity.publish(Twist())
            enabled.publish(Bool(data=not stopped))
            rclpy.spin_once(node, timeout_sec=0.0)
    except KeyboardInterrupt:
        pass
    finally:
        termios.tcsetattr(sys.stdin, termios.TCSADRAIN, settings)
        if rclpy.ok():
            for _ in range(5):
                velocity.publish(Twist())
                enabled.publish(Bool(data=False))
        node.destroy_node()
        rclpy.try_shutdown()
        print()


if __name__ == '__main__':
    main()
