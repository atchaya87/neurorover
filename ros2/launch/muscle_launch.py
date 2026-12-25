"""Everything in drive_launch.py, plus driving with SIMULATED muscle signals.

Usage:  ros2 launch ~/neurover/neurorover/ros2/launch/muscle_launch.py

simulated EMG -> filter and classify -> gesture -> speed -> web page -> motors

The gesture commands go to /cmd_vel_emg, not straight to the motors. The web
page passes them on only in muscle mode, and only while the page is connected.
"""

import os
from pathlib import Path

from launch import LaunchDescription
from launch.actions import ExecuteProcess, IncludeLaunchDescription, Shutdown
from launch.launch_description_sources import PythonLaunchDescriptionSource

HERE = Path(__file__).resolve().parent
REPO = HERE.parents[1]
SRC = REPO / "ros2" / "src"

NODES = {
    "emg_reader_node.py": ["--interactive"],
    "emg_processor_node.py": ["--calibrate"],
    "command_mapper_node.py": ["--ros-args", "-r", "/cmd_vel:=/cmd_vel_emg"],
}


def generate_launch_description():
    python_path = f"{REPO}{os.pathsep}{os.environ.get('PYTHONPATH', '')}"
    drive = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(str(HERE / "drive_launch.py"))
    )
    return LaunchDescription([drive] + [
        ExecuteProcess(
            cmd=["python3", "-u", str(SRC / name), *options],
            name=Path(name).stem,
            output="screen",
            additional_env={"PYTHONPATH": python_path},
            on_exit=Shutdown(reason=f"{name} exited"),
        )
        for name, options in NODES.items()
    ])
