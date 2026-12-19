# MONITOR là cầu nối ROS ↔ UDP ↔ WinForms cho cả đội.
# Một socket nhận JSON; robot_id quyết định ngữ cảnh ROS nào xử lý gói tin.
# Khi bật traffic, gateway còn quản lý đặt chỗ vùng và nhiệm vụ điều hướng.

"""Launch one UDP gateway for all selected, enabled namespaced robots."""

import json
from pathlib import Path

from warehouse_sim.factory.configuration.loader import from_launch

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue

from warehouse_sim.factory.configuration.loader import ConfigError
from warehouse_sim.factory.configuration.loader import load_fleet_config
from warehouse_sim.factory.configuration.robot_builder import package_root
from warehouse_sim.factory.configuration.robot_builder import robot_selection


# Đọc robots.yaml để biết ID, namespace và cổng UDP; chỉ lấy robot enabled.
def _launch(context):
    root = package_root()
    config_path, selected_traffic, layout_info = from_launch(context, root)
    configured = load_fleet_config(config_path, root,
                                   robot_count=context.launch_configurations.get('robot_count', ''))
    if configured['stage'] != 'runtime_enabled':
        raise ConfigError('UDP fleet gateway requires stage: runtime_enabled')
    selected = robot_selection(
        robot_id=LaunchConfiguration('robot_id').perform(context) or None,
        robot_ids=LaunchConfiguration('robot_ids').perform(context) or None)
    enabled = [robot for robot in configured['robots'] if robot['enabled']]
    traffic = context.launch_configurations.get('traffic', 'true').lower() == 'true'
    # Lọc catalog theo yêu cầu; bộ điều phối phải quan sát đủ robot enabled để biết vùng đang bị
    # chiếm.
    if selected is not None:
        missing = set(selected) - {robot['id'] for robot in enabled}
        if missing:
            raise ConfigError('Requested robot IDs are not enabled: ' + ', '.join(sorted(missing)))
        if traffic and set(selected) != {r['id'] for r in enabled}:
            raise ConfigError('Traffic coordination must observe every enabled robot; '
                              'disable unused robots in robots.yaml or use traffic:=false')
        enabled = [robot for robot in enabled if robot['id'] in selected]
    if not enabled:
        raise ConfigError('UDP fleet gateway requires at least one enabled robot')
    if layout_info['layout_id'] == 'factory':
        layout_info['active_robot_ids'] = [robot['id'] for robot in enabled]
    udp = configured['fleet']['udp']
    # Dùng giá trị rỗng cả khi kiểm thử gọi trực tiếp, chưa khai báo launch argument.
    operations = context.launch_configurations.get('operations_config', '')
    if not operations and traffic:
        if layout_info['layout_id'] == 'regular' and len(enabled) == 3:
            operations = str(root / 'legacy/resources/config/warehouse_operations_regular.yaml')
        # Chạy chọn 1/2 xe để kiểm điều hướng vẫn là thủ công; bộ sản xuất cần 3–5 xe.
        elif layout_info['layout_id'] == 'factory' and 3 <= len(enabled) <= 5:
            operations = str(root / 'factory/config/production.yaml')
    parameters = {
            'bind_host': udp['bind_host'], 'bind_port': udp['bind_port'],
            'localization_source': configured['fleet']['localization']['source'],
            # Truyền file vùng giao thông khi bật điều phối; chuỗi rỗng giữ cách chạy độc lập
            # cũ.
            'traffic_config': (selected_traffic if traffic else ''),
            'map_path': str(configured['source_files']['map']),
            'layout_json': ParameterValue(json.dumps(layout_info), value_type=str),
            'operations_config': operations,
            'battery_config': ((context.launch_configurations.get('battery_config', '') or
                                str(root/'factory/config/battery.yaml'))
                               if layout_info['layout_id'] == 'factory' and
                               context.launch_configurations.get('battery', 'true').lower() == 'true' else ''),
            'battery_stations': str(root/'factory/config/layout.yaml'),
            'operations_store': LaunchConfiguration('operations_store'),
            # Danh sách Python được đóng thành chuỗi JSON để truyền qua tham số ROS.
            # value_type=str giữ nguyên chuỗi, tránh launch hiểu nhầm thành cấu trúc YAML.
            'robots_json': ParameterValue(json.dumps([
                dict(id=robot['id'], namespace=robot['namespace']) for robot in enabled]),
                value_type=str),
    }
    # Factory 3–5 xe: cùng lệnh monitor nhưng ba PID độc lập. Runtime
    # nghiệp vụ không mở UDP; traffic service giữ journal/Nav2/gate cũ.
    split = (layout_info['layout_id'] == 'factory' and traffic and bool(operations)
             and context.launch_configurations.get('runtime_mode', 'split') == 'split')
    if split:
        return [Node(package='warehouse_udp_bridge', executable=executable,
                     name=name, output='screen', parameters=[parameters])
                for executable, name in (
                    ('udp_fleet', 'warehouse_udp_fleet'),
                    ('traffic_service', 'warehouse_traffic_service'),
                    ('fleet_runtime', 'warehouse_fleet_runtime'))]
    return [Node(package='warehouse_udp_bridge', executable='udp_fleet_legacy',
                 name='warehouse_udp_fleet', output='screen', parameters=[parameters])]



# Khai báo lựa chọn robot và traffic; chưa mở socket cho đến khi node được chạy.
def generate_launch_description():
    """Select the whole fleet by default; retain an explicit one-robot selector."""
    return LaunchDescription([
        DeclareLaunchArgument(
            'layout', default_value='factory', choices=[
                '', 'current', 'regular', 'factory']),
        DeclareLaunchArgument('robot_count', default_value='', choices=['', '3', '4', '5'],
                              description='Factory: number of active robots; empty uses YAML'),
        DeclareLaunchArgument('config', default_value=''),
        DeclareLaunchArgument('robot_id', default_value=''),
        DeclareLaunchArgument('robot_ids', default_value=''),
        DeclareLaunchArgument('traffic', default_value='true', choices=['true', 'false']),
        DeclareLaunchArgument('runtime_mode', default_value='split', choices=['split', 'legacy'],
                              description='Factory: isolate UDP, traffic and production processes'),
        DeclareLaunchArgument('battery', default_value='true', choices=['true', 'false']),
        DeclareLaunchArgument('battery_config', default_value=''),
        DeclareLaunchArgument('traffic_config', default_value=''),
        DeclareLaunchArgument('operations_store', default_value=str(
            Path.home() / '.local/state/warehouse_sim/operations')),
        DeclareLaunchArgument('operations_config', default_value=''),
        OpaqueFunction(function=_launch),
    ])
