import os
import sys

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, Shutdown
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    # launch 默认给子进程分配管道，显式接回启动终端供 KeyboardInterface 读取。
    prefix = None
    if sys.stdin.isatty():
        prefix = f"""bash -c 'exec "$@" < {os.ttyname(sys.stdin.fileno())}' real_dog_w1"""
    return LaunchDescription([
        DeclareLaunchArgument("imu_source", default_value="serial", choices=["serial", "leg"]),
        DeclareLaunchArgument("direct_stones", default_value="false", choices=["true", "false"]),
        DeclareLaunchArgument("direct_gap", default_value="false", choices=["true", "false"]),
        Node(package="rl_sar", executable="rl_real_dog_w1", output="screen",
             prefix=prefix, parameters=[{"imu_source": LaunchConfiguration("imu_source"),
                                         "direct_gap": LaunchConfiguration("direct_gap"),
                                         "direct_stones": LaunchConfiguration("direct_stones")}],
             on_exit=Shutdown()),
    ])
