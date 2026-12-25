"""Start the whole simulated chain: fake EMG -> gesture -> /cmd_vel -> fake motors.

Usage:  ros2 launch ~/neurover/neurorover/ros2/launch/sim.launch.py

Ctrl+C stops every node. If one node crashes, the rest are stopped too.
To add a node, add its filename to NODES.
"""

import os
from pathlib import Path

from launch import LaunchDescription
from launch.actions import ExecuteProcess, Shutdown

REPO = Path(__file__).resolve().parents[2]
SRC = REPO / "ros2" / "src"

NODES = [
    "emg_reader_node.py",
    "emg_processor_node.py",
    "command_mapper_node.py",
    "motor_driver_node.py",
]


def generate_launch_description():
    # Lets nodes import from other repo folders, e.g. emg.processing.
    python_path = f"{REPO}{os.pathsep}{os.environ.get('PYTHONPATH', '')}"

    return LaunchDescription([
        ExecuteProcess(
            cmd=["python3", "-u", str(SRC / name)],
            name=Path(name).stem,
            output="screen",
            additional_env={"PYTHONPATH": python_path},
            on_exit=Shutdown(reason=f"{name} exited"),
        )
        for name in NODES
    ])
