"""EMG reader node: SIMULATED muscle signals, until there is a real sensor.

Publishes:  /emg/raw        (std_msgs/Float32MultiArray, channels x samples)
Listens:    /emg/fake_flex  (std_msgs/Int32: 1-4 flexes a muscle, 0 relaxes)

By default it flexes each muscle in turn, for sim_launch.py. With
--interactive it flexes only when told to, for driving the real rover.

The fake signal has the problems a real one has: sensor offset, 60 Hz hum,
noise, and muscles leaking into each other's electrodes.
"""

import math
import random
import signal
import sys
import time

import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from std_msgs.msg import Float32MultiArray, Int32, MultiArrayDimension

from emg_filters import highpass, lowpass

NUM_CHANNELS = 4
SAMPLE_RATE_HZ = 1000
CHUNK_SAMPLES = 50  # one message every 50 ms

# Sizes in microvolts, typical for electrodes on the skin.
REST_UV = 6.0
FLEX_UV = 300.0
OFFSET_UV = 200.0
HUM_UV = 40.0
LEAK = 0.35            # how much of a muscle its neighbours' electrodes pick up
RISE_S = 0.05          # muscles take a moment to tense and relax
STALE_FLEX_S = 0.5     # relax if the flex commands stop


class FakeEmgBoard:
    """Stand-in for the real sensor. Replace with a class that has read_chunk()."""

    def __init__(self, channels, sample_rate):
        self.channels = channels
        self.sample_rate = sample_rate
        self.shapers = [
            (highpass(40, sample_rate), lowpass(200, sample_rate)) for _ in range(channels)
        ]
        self.offsets = [OFFSET_UV * random.uniform(0.5, 1.5) for _ in range(channels)]
        self.tension = [0.0] * channels
        self.effort = 1.0
        self.sample = 0

    def read_chunk(self, num_samples, muscle):
        """Return one list of samples per electrode. muscle is 0-3, or None."""
        self.effort += 0.1 * (1 - self.effort) + random.gauss(0, 0.05)  # never quite steady
        follow = 1 - math.exp(-1 / (RISE_S * self.sample_rate))
        chunk = [[] for _ in range(self.channels)]
        for _ in range(num_samples):
            hum = HUM_UV * math.sin(2 * math.pi * 60 * self.sample / self.sample_rate)
            self.sample += 1
            for ch in range(self.channels):
                goal = 0.0
                if muscle is not None:
                    goal = LEAK ** abs(ch - muscle) * self.effort
                self.tension[ch] += follow * (goal - self.tension[ch])
                noise = random.gauss(0, 1)
                for stage in self.shapers[ch]:
                    noise = stage.step(noise)
                size = REST_UV + FLEX_UV * max(0.0, self.tension[ch])
                chunk[ch].append(1.8 * size * noise + self.offsets[ch] + hum)
        return chunk


class EmgReaderNode(Node):
    def __init__(self, interactive):
        super().__init__("emg_reader")
        self.interactive = interactive
        self.flex = 0
        self.flex_received = float("-inf")
        self.start = time.monotonic()
        self.board = FakeEmgBoard(NUM_CHANNELS, SAMPLE_RATE_HZ)
        self.publisher = self.create_publisher(Float32MultiArray, "/emg/raw", 10)
        self.create_subscription(Int32, "/emg/fake_flex", self.receive_flex, 1)
        self.timer = self.create_timer(CHUNK_SAMPLES / SAMPLE_RATE_HZ, self.publish_chunk)
        self.get_logger().info(
            f"EMG reader ready (SIMULATED signal): {NUM_CHANNELS} ch @ {SAMPLE_RATE_HZ} Hz"
        )

    def receive_flex(self, msg):
        self.flex = msg.data if 0 <= msg.data <= NUM_CHANNELS else 0
        self.flex_received = time.monotonic()

    def muscle(self):
        """Which muscle is flexing now, or None."""
        now = time.monotonic()
        if self.interactive:
            fresh = now - self.flex_received < STALE_FLEX_S
            return self.flex - 1 if fresh and self.flex else None
        elapsed = now - self.start  # flex for 1.5 s out of every 3
        return int(elapsed // 3) % NUM_CHANNELS if elapsed % 3 < 1.5 else None

    def publish_chunk(self):
        chunk = self.board.read_chunk(CHUNK_SAMPLES, self.muscle())
        msg = Float32MultiArray()
        msg.layout.dim = [
            MultiArrayDimension(
                label="channels", size=NUM_CHANNELS, stride=NUM_CHANNELS * CHUNK_SAMPLES
            ),
            MultiArrayDimension(label="samples", size=CHUNK_SAMPLES, stride=CHUNK_SAMPLES),
        ]
        msg.data = [sample for channel in chunk for sample in channel]
        self.publisher.publish(msg)


def main():
    rclpy.init()
    node = EmgReaderNode(interactive="--interactive" in sys.argv)
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        signal.signal(signal.SIGINT, signal.SIG_IGN)  # finish cleaning up
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
