"""EMG processor node: filter -> how hard is each muscle working -> gesture.

Listens:    /emg/raw        (std_msgs/Float32MultiArray, channels x samples)
            /emg/calibrate  (std_msgs/Empty, starts calibration)
Publishes:  /gesture        (std_msgs/String)
            /emg/view       (std_msgs/String, JSON for the web page)

Calibration measures you at rest, then making each gesture once. After that,
a gesture is whichever recorded one the muscles look most like. If nothing
matches well, the answer is "rest", which stops the rover.

By default it uses a built-in calibration for the simulated signal. With
--calibrate it answers only "rest" until you have calibrated.
"""

import json
import math
import signal
import sys
from collections import deque

import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from std_msgs.msg import Empty, Float32MultiArray, String

from emg_filters import EmgFilter

SAMPLE_RATE_HZ = 1000  # must match the EMG reader
WINDOW_SAMPLES = 150   # look at the last 150 ms
GESTURES = ["fist", "open", "wrist_left", "wrist_right"]

START_LEVEL = 0.35     # effort needed to start a gesture (1 = as hard as in calibration)
HOLD_LEVEL = 0.20      # effort needed to keep it going
MIN_MATCH = 0.90       # how alike the pattern must be, 0 to 1
MIN_LEAD = 0.05        # how much better than the second-best gesture
AGREE = 2              # results in a row before starting a gesture; stopping needs one

# Calibration steps, in seconds.
REST_S = 3.0
READY_S = 2.0          # time to read the prompt and start the gesture
FLEX_S = 1.5
MIN_FLEX_RATIO = 3.0   # a flex must be this many times stronger than rest
MAX_ALIKE = 0.95       # two gestures more alike than this can't be told apart

# Built-in values for the simulated signal in emg_reader_node.py.
SIM_REST = [8.0] * 4
SIM_FLEX = [[300 * 0.35 ** abs(ch - g) for ch in range(4)] for g in range(4)]


def rms(samples):
    return math.sqrt(sum(s * s for s in samples) / len(samples))


def alike(a, b):
    """1 if two muscle patterns have the same shape, 0 if nothing in common."""
    size = math.hypot(*a) * math.hypot(*b)
    return sum(x * y for x, y in zip(a, b)) / size if size else 0.0


def average(rows):
    return [sum(column) / len(rows) for column in zip(*rows)]


class GestureModel:
    def __init__(self, rest, flexes):
        """rest: RMS per electrode. flexes: RMS per electrode, for each gesture."""
        self.rest = rest
        self.scale = []
        for ch, quiet in enumerate(rest):
            peak = max(flex[ch] for flex in flexes)
            self.scale.append(1 / (peak - quiet) if peak > 2 * quiet else 0.0)
        self.patterns = [self.levels(flex) for flex in flexes]
        self.gesture = "rest"
        self.streak = deque(maxlen=AGREE)
        self.relaxed = False  # must see you relax before the first gesture

    def levels(self, strengths):
        """Effort per electrode: 0 at rest, 1 at the calibration flex."""
        return [
            max(0.0, (now - quiet) * scale)
            for now, quiet, scale in zip(strengths, self.rest, self.scale)
        ]

    def match(self, levels):
        needed = START_LEVEL if self.gesture == "rest" else HOLD_LEVEL
        if not max(levels) >= needed:  # written this way so NaN means rest
            return "rest"
        scores = sorted(((alike(levels, p), i) for i, p in enumerate(self.patterns)), reverse=True)
        (best, index), (second, _) = scores[:2]
        if best < MIN_MATCH or best - second < MIN_LEAD:
            return "rest"
        return GESTURES[index]

    def update(self, strengths):
        found = self.match(self.levels(strengths))
        self.streak.append(found)
        if found == "rest":
            self.gesture = "rest"
            self.relaxed = self.relaxed or max(self.levels(strengths)) < HOLD_LEVEL
        elif not self.relaxed:
            return "rest"
        elif found != self.gesture:
            agreed = len(self.streak) == AGREE and len(set(self.streak)) == 1
            self.gesture = found if agreed else "rest"
        return self.gesture


class Calibration:
    """Collects strengths for each step, then builds a GestureModel."""

    def __init__(self):
        self.steps = [(None, REST_S)] + [(g, READY_S + FLEX_S) for g in range(len(GESTURES))]
        self.recorded = [[] for _ in self.steps]
        self.step = 0
        self.elapsed = 0.0

    @property
    def gesture(self):
        return self.steps[self.step][0]

    @property
    def progress(self):
        return self.elapsed / self.steps[self.step][1]

    def add(self, strengths, seconds):
        """Return True when finished."""
        self.elapsed += seconds
        skip = READY_S if self.gesture is not None else 1.0
        if self.elapsed > skip:
            self.recorded[self.step].append(strengths)
        if self.elapsed >= self.steps[self.step][1]:
            self.step += 1
            self.elapsed = 0.0
        return self.step == len(self.steps)

    def build(self):
        """Return a GestureModel, or raise ValueError saying what went wrong."""
        rest, *flexes = [average(rows) for rows in self.recorded]
        for g, flex in enumerate(flexes):
            if not max(f / max(r, 1e-9) for f, r in zip(flex, rest)) >= MIN_FLEX_RATIO:
                raise ValueError(f"no clear flex for {g + 1}")
        model = GestureModel(rest, flexes)
        for a in range(len(flexes)):
            for b in range(a):
                if alike(model.patterns[a], model.patterns[b]) > MAX_ALIKE:
                    raise ValueError(f"{b + 1} and {a + 1} look the same")
        return model


class EmgProcessorNode(Node):
    def __init__(self, must_calibrate):
        super().__init__("emg_processor")
        self.model = None if must_calibrate else GestureModel(SIM_REST, SIM_FLEX)
        self.calibration = None
        self.problem = ""
        self.filters = None
        self.windows = []
        self.last_gesture = None

        self.create_subscription(Float32MultiArray, "/emg/raw", self.receive_chunk, 10)
        self.create_subscription(Empty, "/emg/calibrate", self.start_calibration, 1)
        self.publisher = self.create_publisher(String, "/gesture", 10)
        self.view_publisher = self.create_publisher(String, "/emg/view", 10)
        self.get_logger().info(
            "EMG processor ready, waiting for calibration" if must_calibrate
            else "EMG processor ready"
        )

    def start_calibration(self, _):
        self.calibration = Calibration()
        self.model = None
        self.problem = ""
        self.get_logger().info("Calibrating")

    def receive_chunk(self, msg):
        if len(msg.layout.dim) < 2:
            self.get_logger().warning("Chunk missing layout; skipping")
            return
        channels, samples = msg.layout.dim[0].size, msg.layout.dim[1].size
        if channels != len(GESTURES) or samples == 0 or len(msg.data) != channels * samples:
            self.get_logger().warning("Chunk has the wrong size; skipping")
            return
        if not all(map(math.isfinite, msg.data)):
            self.get_logger().warning("Invalid sensor values; stopping")
            self.filters = None  # start clean once the signal is good again
            self.publisher.publish(String(data="rest"))
            return
        if self.filters is None:
            self.filters = [EmgFilter(SAMPLE_RATE_HZ) for _ in range(channels)]
            self.windows = [deque(maxlen=WINDOW_SAMPLES) for _ in range(channels)]

        clean = []
        for ch in range(channels):
            raw = msg.data[ch * samples:(ch + 1) * samples]
            clean.append([self.filters[ch].step(x) for x in raw])
            self.windows[ch].extend(clean[ch])
        if len(self.windows[0]) < WINDOW_SAMPLES:
            return

        gesture = self.classify([rms(window) for window in self.windows], samples)
        self.publisher.publish(String(data=gesture))
        if gesture != self.last_gesture:
            self.get_logger().info(f"Gesture: {gesture}")
            self.last_gesture = gesture
        self.publish_view(clean, gesture)

    def classify(self, strengths, samples):
        if self.calibration is not None:
            if self.calibration.add(strengths, samples / SAMPLE_RATE_HZ):
                try:
                    self.model = self.calibration.build()
                    self.get_logger().info("Calibrated")
                except ValueError as error:
                    self.problem = str(error)
                    self.get_logger().warning(f"Calibration failed: {error}")
                self.calibration = None
            return "rest"
        return self.model.update(strengths) if self.model else "rest"

    def publish_view(self, clean, gesture):
        # Keep the biggest of every 5 samples: smaller, but the spikes survive.
        view = {
            "wave": [
                [round(max(ch[i:i + 5], key=abs)) for i in range(0, len(ch), 5)] for ch in clean
            ],
            "gesture": gesture,
            "ready": self.model is not None,
            "problem": self.problem,
        }
        if self.calibration is not None:
            step = self.calibration.gesture
            view["step"] = 0 if step is None else step + 1
            view["progress"] = round(self.calibration.progress, 2)
        self.view_publisher.publish(String(data=json.dumps(view)))


def main():
    rclpy.init()
    node = EmgProcessorNode(must_calibrate="--calibrate" in sys.argv)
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
