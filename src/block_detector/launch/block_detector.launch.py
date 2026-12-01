"""启动 block_detector 检测节点，可选同时打开 RViz。

    ros2 launch block_detector block_detector.launch.py                   # 只起检测节点
    ros2 launch block_detector block_detector.launch.py use_rviz:=true    # 检测 + RViz

前置：astra_camera 已用 depth_align:=true 启动（用 scripts/run.sh 会自动处理）。
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description() -> LaunchDescription:
    share = get_package_share_directory("block_detector")
    params_file = os.path.join(share, "config", "detector.yaml")
    rviz_file = os.path.join(share, "rviz", "block_detector.rviz")

    use_rviz = LaunchConfiguration("use_rviz")

    return LaunchDescription(
        [
            DeclareLaunchArgument(
                "use_rviz", default_value="false",
                description="是否同时打开 RViz 三维可视化",
            ),
            Node(
                package="block_detector",
                executable="block_detector",
                name="block_detector",
                output="screen",
                emulate_tty=True,
                parameters=[params_file],
            ),
            Node(
                package="rviz2",
                executable="rviz2",
                name="rviz2",
                output="screen",
                condition=IfCondition(use_rviz),
                arguments=["-d", rviz_file],
            ),
        ]
    )

