"""Drive two real motors through one RoboClaw.

Listens:  /cmd_vel  (geometry_msgs/Twist)

Usage:    python3 roboclaw_drive_node.py            MOVES REAL MOTORS
          python3 roboclaw_drive_node.py --dry-run  prints power, no hardware
"""

import math
import signal
import sys
import time

import rclpy
from geometry_msgs.msg import Twist
from rclpy.node import Node
from rclpy.signals import SignalHandlerOptions

# ---- Match these to your rover ----
PORT = "/dev/ttyACM0"
ADDRESS = 0x80
LEFT_IS_M1 = True        # False if the left motor is wired to M2
INVERT_LEFT = False      # True if the left wheel spins backward
INVERT_RIGHT = False     # True if the right wheel spins backward
WHEEL_TRACK_M = 0.30     # left wheel to right wheel (measure this)
FULL_POWER_MS = 1.5      # speed at 100% power (estimate, measure this)

# ---- Safety ----
MAX_POWER = 0.25         # never exceed this fraction of full power
RAMP_PER_S = 1.0         # power change per second; stopping is immediate
STALE_AFTER_S = 0.5      # stop if /cmd_vel goes quiet
CONTROLLER_TIMEOUT_S = 0.5  # RoboClaw stops itself if this program dies
MAX_FAILURES = 3

PERIOD_S = 0.05


def twist_to_power(linear, angular):
    """Return (left, right) power, scaled together so turns keep their shape."""
    if not (math.isfinite(linear) and math.isfinite(angular)):
        return 0.0, 0.0
    left = (linear - angular * WHEEL_TRACK_M / 2) / FULL_POWER_MS
    right = (linear + angular * WHEEL_TRACK_M / 2) / FULL_POWER_MS
    scale = max(1.0, abs(left) / MAX_POWER, abs(right) / MAX_POWER)
    return left / scale, right / scale


def ramp(current, target):
    if target == 0.0:
        return 0.0
    step = RAMP_PER_S * PERIOD_S
    return current + max(-step, min(step, target - current))


class RoboClawMotors:
    def __init__(self, logger):
        from basicmicro import Basicmicro

        self.controller = Basicmicro(PORT, 38400)
        if not self.controller.Open():
            raise RuntimeError(f"could not open RoboClaw on {PORT}")
        if not self.set_power(0.0, 0.0):
            self.controller.close()
            raise RuntimeError(f"RoboClaw at {ADDRESS:#x} is not answering")
        if not self.controller.SetTimeout(ADDRESS, CONTROLLER_TIMEOUT_S):
            logger.error(
                "RoboClaw did not accept its safety timeout. Motors may KEEP "
                "RUNNING if USB is unplugged."
            )

    def set_power(self, left, right):
        left = int(32767 * (-left if INVERT_LEFT else left))
        right = int(32767 * (-right if INVERT_RIGHT else right))
        m1, m2 = (left, right) if LEFT_IS_M1 else (right, left)
        return self.controller.DutyM1M2(ADDRESS, m1, m2)

    def close(self):
        try:
            for _ in range(3):
                if self.set_power(0.0, 0.0):
                    break
        finally:
            self.controller.close()


class DryRunMotors:
    def __init__(self, logger):
        self.logger = logger
        self.last = None

    def set_power(self, left, right):
        current = (round(left, 2), round(right, 2))
        if current != self.last:
            self.logger.info(f"[DRY RUN] left={current[0]:+.2f} right={current[1]:+.2f}")
            self.last = current
        return True

    def close(self):
        self.set_power(0.0, 0.0)


class RoboClawDriveNode(Node):
    def __init__(self, dry_run):
        super().__init__("roboclaw_drive")
        self.motors = (DryRunMotors if dry_run else RoboClawMotors)(self.get_logger())
        self.target = (0.0, 0.0)
        self.power = (0.0, 0.0)
        self.last_command = float("-inf")
        self.failures = 0
        self.create_subscription(Twist, "/cmd_vel", self.receive_command, 1)
        self.create_timer(PERIOD_S, self.update)
        self.get_logger().info(f"Ready, stopped. Power limit {MAX_POWER:.0%}")

    def receive_command(self, msg):
        self.target = twist_to_power(msg.linear.x, msg.angular.z)
        self.last_command = time.monotonic()

    def update(self):
        fresh = time.monotonic() - self.last_command < STALE_AFTER_S
        target = self.target if fresh else (0.0, 0.0)
        self.power = tuple(ramp(c, t) for c, t in zip(self.power, target))
        if self.motors.set_power(*self.power):
            self.failures = 0
            return
        self.failures += 1
        self.get_logger().warning("RoboClaw did not acknowledge a command")
        if self.failures >= MAX_FAILURES:
            raise RuntimeError("lost contact with the RoboClaw")


def interrupt(signum, frame):
    raise KeyboardInterrupt


def main():
    # Handle signals here, so the motors are stopped on Ctrl+C, on kill, and
    # when the SSH connection closes.
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    for sig in (signal.SIGTERM, signal.SIGHUP):
        signal.signal(sig, interrupt)

    node = None
    try:
        node = RoboClawDriveNode(dry_run="--dry-run" in sys.argv)
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        if node is not None:
            node.motors.close()
            node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
