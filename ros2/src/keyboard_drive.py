"""Drive the rover with the keyboard. HOLD a key to move, let go to stop.

Publishes:  /cmd_vel  (geometry_msgs/Twist)

A terminal cannot see a key being released, only the repeats while it is held.
So the rover stops when the repeats stop, including when Wi-Fi drops.
"""

import os
import select
import signal
import sys
import termios
import time
import tty

import rclpy
from geometry_msgs.msg import Twist
from rclpy.signals import SignalHandlerOptions

LINEAR_SPEED = 0.3   # m/s
ANGULAR_SPEED = 2.0  # rad/s

PERIOD_S = 0.05
FIRST_PRESS_S = 0.6  # covers the pause before a held key starts repeating
REPEATING_S = 0.25   # once it repeats, stop sooner after release

# key -> (forward, turn). Positive turn is left.
KEYS = {
    "w": (1, 0),
    "s": (-1, 0),
    "a": (0, 1),
    "d": (0, -1),
    "q": (1, 0.5),   # forward, curving left
    "e": (1, -0.5),  # forward, curving right
}

HELP = """HOLD a key to drive, let go to stop.
  Q W E    forward-left / forward / forward-right
  A S D    turn left    / back    / turn right
  Space    stop now
  X        quit"""


def interrupt(signum, frame):
    raise KeyboardInterrupt


def main():
    if not sys.stdin.isatty():
        raise SystemExit("Run this in an interactive terminal.")

    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    for sig in (signal.SIGTERM, signal.SIGHUP):
        signal.signal(sig, interrupt)

    node = rclpy.create_node("keyboard_drive")
    publisher = node.create_publisher(Twist, "/cmd_vel", 1)
    fd = sys.stdin.fileno()
    old_settings = termios.tcgetattr(fd)
    print(HELP, flush=True)

    held = None
    expires = 0.0
    try:
        tty.setcbreak(fd)
        while True:
            ready, _, _ = select.select([fd], [], [], PERIOD_S)
            if ready:
                data = os.read(fd, 1024)
                if not data:
                    break  # terminal closed
                key = data.decode(errors="ignore").lower()[-1:]
                if key == "x":
                    break
                if key in KEYS:
                    wait = REPEATING_S if key == held else FIRST_PRESS_S
                    held, expires = key, time.monotonic() + wait
                else:
                    held = None  # space, or any other key, stops

            if time.monotonic() >= expires:
                held = None
            forward, turn = KEYS.get(held, (0, 0))
            command = Twist()
            command.linear.x = float(forward * LINEAR_SPEED)
            command.angular.z = float(turn * ANGULAR_SPEED)
            publisher.publish(command)
    except KeyboardInterrupt:
        pass
    finally:
        publisher.publish(Twist())
        try:
            termios.tcsetattr(fd, termios.TCSADRAIN, old_settings)
        except termios.error:
            pass  # terminal already gone
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
