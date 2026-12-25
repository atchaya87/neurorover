"""Drive the REAL rover from a web page: motor driver + mouse/keyboard control.

Usage:  ros2 launch ~/neurover/neurorover/ros2/launch/drive_launch.py

Open the link it prints. Ctrl+C stops every node. If one node crashes, the rest are stopped too.
To add a node, add its filename to NODES.
"""

import os
from pathlib import Path

from launch import LaunchDescription
from launch.actions import ExecuteProcess, Shutdown

REPO = Path(__file__).resolve().parents[2]
SRC = REPO / "ros2" / "src"

NODES = [
    "roboclaw_drive_node.py",
    "web_drive.py",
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
