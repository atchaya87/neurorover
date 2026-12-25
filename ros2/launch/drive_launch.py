"""Drive the REAL rover from a web page: motor driver + mouse/keyboard control.

Usage:  ros2 launch ~/neurover/neurorover/ros2/launch/drive_launch.py

The webcam is optional: without one, or without ustreamer installed, you can
still drive. Open the link it prints. Ctrl+C stops every node. If one node crashes, the rest are stopped too.
To add a node, add its filename to NODES.
"""

import os
import shutil
from pathlib import Path

from launch import LaunchDescription
from launch.actions import ExecuteProcess, LogInfo, Shutdown

REPO = Path(__file__).resolve().parents[2]
SRC = REPO / "ros2" / "src"

NODES = [
    "roboclaw_drive_node.py",
    "web_drive.py",
]


def camera():
    if shutil.which("ustreamer") is None:
        return LogInfo(msg="No camera view: run 'sudo apt install ustreamer' to add it.")
    # Only reachable from this Pi. web_drive.py passes frames on to the page.
    return ExecuteProcess(
        cmd=["ustreamer", "--device=/dev/video0", "--host=127.0.0.1", "--port=8080",
             "--resolution=640x480", "--desired-fps=30"],
        name="camera",
        output="log",
        respawn=True,
        respawn_delay=3.0,
    )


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
    ] + [camera()])
