"""Tên launch tương thích; logic chính nằm ở factory/launch/monitor.launch.py."""
from pathlib import Path
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from ament_index_python.packages import get_package_share_directory


def generate_launch_description():
    path = Path(get_package_share_directory('warehouse_sim')) / 'factory/launch/monitor.launch.py'
    return LaunchDescription([IncludeLaunchDescription(PythonLaunchDescriptionSource(str(path)))])
