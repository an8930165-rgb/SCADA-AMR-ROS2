# RVIZ hiển thị dữ liệu ROS; không mô phỏng vật lý hay thay thế Nav2.
# Có thể xem cả ba robot nhưng công cụ pose/goal chỉ nhắm robot_id đang chọn.

"""Open RViz with displays and Nav2 tools bound to the selected robot."""

import atexit
from pathlib import Path
import tempfile

from warehouse_sim.factory.configuration.loader import from_launch

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
import yaml

from warehouse_sim.factory.configuration.robot_builder import load_fleet_runtime_config
from warehouse_sim.factory.configuration.robot_builder import package_root
from warehouse_sim.factory.interfaces.visualization import build_fleet_rviz_profile
from warehouse_sim.factory.interfaces.visualization import selected_robot_remappings


# Đọc nhóm robot hiển thị và robot được chọn để tạo profile RViz tương ứng.
def _launch(context):
    config_path, selected_traffic, layout_info = from_launch(context, package_root())
    runtime = load_fleet_runtime_config(
        config_path=config_path,
        robot_ids=LaunchConfiguration('robot_ids').perform(context) or None,
        robot_count=context.launch_configurations.get('robot_count', ''))
    selected_id = LaunchConfiguration('robot_id').perform(context)
    robots = [entry['robot'] for entry in runtime['robots']]
    profile = yaml.safe_load((package_root() / 'factory/rviz/factory.rviz').read_text())
    # Nhân các display theo robot: scan, model, plan, footprint và costmap có topic riêng.
    profile = build_fleet_rviz_profile(
        profile, robots, selected_id,
        configured_ids=[robot['id'] for robot in runtime['fleet_config']['robots']])
    if layout_info['layout_id'] == 'factory':
        # Nhà máy lớn hơn kho cũ: thu góc nhìn để thấy đủ 24 × 16 m.
        manager = profile['Visualization Manager']
        manager['Views']['Current'].update(Scale=30, X=0, Y=0, Angle=0.)
        manager['Displays'].append({
            'Class': 'rviz_default_plugins/MarkerArray', 'Name': 'Factory IN OUT Q S',
            'Enabled': True, 'Value': True,
            'Topic': {'Value': '/factory/layout_markers', 'Depth': 1,
                      'Durability Policy': 'Transient Local', 'Reliability Policy': 'Reliable',
                      'History Policy': 'Keep Last'}})
    robot = next(robot for robot in robots if robot['id'] == selected_id)
    # Ghi profile tạm để mỗi lần mở RViz có cấu hình riêng; profile mẫu vẫn được giữ.
    directory = tempfile.TemporaryDirectory(prefix='warehouse_fleet_rviz_')
    atexit.register(directory.cleanup)
    path = Path(directory.name) / ('warehouse_fleet_' + selected_id + '.rviz')
    path.write_text(yaml.safe_dump(profile, sort_keys=False), encoding='utf-8')
    # Chạy rviz2 với map làm hệ tọa độ chung và thời gian mô phỏng từ /clock.
    return [Node(
        package='rviz2', executable='rviz2', name='rviz2',
        namespace=robot['namespace'], output='screen',
        arguments=['-d', str(path), '-t',
                   'Warehouse fleet | selected: {} ({{NAMESPACE}})'.format(selected_id)],
        parameters=[{'use_sim_time': runtime['fleet']['use_sim_time']}],
        # Chuyển initialpose/action của panel đến robot đã chọn.
        # Trong chế độ traffic, gửi nhiệm vụ qua SCADA; goal trực tiếp từ RViz không có permit.
        remappings=selected_robot_remappings(robot),
    )]


def generate_launch_description():
    """Display the enabled fleet and choose one robot for pose/goal commands."""
    return LaunchDescription([
        DeclareLaunchArgument(
            'layout', default_value='factory', choices=[
                '', 'current', 'regular', 'factory']),
        DeclareLaunchArgument('robot_count', default_value='', choices=['', '3', '4', '5'],
                              description='Factory: number of active robots; empty uses YAML'),
        DeclareLaunchArgument('config', default_value=''),
        DeclareLaunchArgument('robot_id', default_value='robot_1',
                              description='Robot controlled by pose tools and the Nav2 panel'),
        DeclareLaunchArgument('robot_ids', default_value='',
                              description='Comma-separated display subset; empty displays all'),
        OpaqueFunction(function=_launch),
    ])
