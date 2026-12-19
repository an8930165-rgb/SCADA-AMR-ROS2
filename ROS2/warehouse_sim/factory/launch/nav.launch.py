# NAV: map server chung, một nguồn định vị được chọn và bộ Nav2 riêng cho mỗi robot.
# NAV cần scan, odom, clock và TF do SIM cung cấp; không tự tạo robot trong Gazebo.
# Thứ tự đọc: generate_launch_description khai báo đối số -> _launch đọc YAML
# -> node dùng chung -> vòng for tạo từng stack -> lifecycle kích hoạt stack.

"""Chạy map chung và các stack Nav2 riêng, dùng nguồn định vị được chọn trong YAML."""

import tempfile
import json
import logging

import launch.logging

from warehouse_sim.factory.configuration.loader import from_launch

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, LogInfo, OpaqueFunction, RegisterEventHandler
from launch.event_handlers import OnProcessExit, OnShutdown
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

from warehouse_sim.factory.configuration.robot_builder import NAVIGATION_NODES
from warehouse_sim.factory.configuration.robot_builder import load_fleet_runtime_config
from warehouse_sim.factory.configuration.robot_builder import navigation_remappings
from warehouse_sim.factory.configuration.robot_builder import package_root
from warehouse_sim.factory.configuration.robot_builder import robot_selection
from warehouse_sim.factory.configuration.robot_builder import write_runtime_files


class _NavConsoleFilter(logging.Filter):
    """Ẩn INFO của bộ chạy launch, vẫn chuyển tiếp cảnh báo/lỗi từ tiến trình con."""
    warehouse_nav_filter = True

    def __init__(self, level):
        super().__init__()
        self.threshold = getattr(logging, {'warn': 'WARNING', 'fatal': 'CRITICAL'}.get(
            level, level.upper()))

    def filter(self, record):
        # launch gắn INFO cho cả dòng [WARN]/[ERROR] nhận từ stdout/stderr.
        # Mức ROS đã lọc tại node; không được chặn luồng chuyển tiếp này.
        return (record.levelno >= self.threshold or
                record.name.endswith(('-stdout', '-stderr')))


def _configure_console(level):
    handler = launch.logging.launch_config.get_screen_handler()
    for previous in list(handler.filters):
        if getattr(previous, 'warehouse_nav_filter', False):
            handler.removeFilter(previous)
    handler.addFilter(_NavConsoleFilter(level))


class _NavStartupFailure(LogInfo):
    """NAV không sẵn sàng là lỗi; vẫn phải thấy khi bỏ log thông tin."""
    def execute(self, context):
        launch.logging.get_logger('launch.user').error(''.join(
            context.perform_substitution(part) for part in self.msg))


# Chọn robot theo đối số, rồi đọc mẫu Burger để sinh tham số đúng namespace/frame/topic.
def _launch(context):
    log_level = context.launch_configurations.get('log_level', 'warn').lower()
    _configure_console(log_level)

    def logged_node(**kwargs):
        # Dùng chung cho cả Nav2, costmap cùng tiến trình và các node hỗ trợ.
        return Node(arguments=['--ros-args', '--log-level', log_level], **kwargs)

    config_path, selected_traffic, layout_info = from_launch(context, package_root())
    selected = robot_selection(LaunchConfiguration('robot_id').perform(context),
                               LaunchConfiguration('robot_ids').perform(context))
    runtime = load_fleet_runtime_config(
        config_path, package_root(),
        robot_ids=selected, robot_count=context.launch_configurations.get('robot_count', ''))
    if layout_info['layout_id'] == 'factory':
        layout_info['active_robot_ids'] = [item['robot']['id'] for item in runtime['robots']]
    autostart = LaunchConfiguration('autostart').perform(context).lower() == 'true'
    sequential = autostart and runtime['fleet']['localization']['source'] == 'ground_truth'
    startup_groups = [('/lifecycle_manager_map', ['/map_server'])]
    navigation_groups = []
    localization_actions, navigation_actions, peer_actions = [], [], []
    # Bật điều phối thì thêm gate chặn vận tốc; phải chạy monitor để nhận permit.
    # Goal trực tiếp từ RViz/CLI không đi qua điều phối nên không được gate cấp quyền.
    traffic = context.launch_configurations.get('traffic', 'true').lower() == 'true'
    diagnostics = context.launch_configurations.get('diagnostics', 'false').lower() == 'true'
    traffic_config = selected_traffic
    if traffic or layout_info['layout_id'] == 'factory':
        from warehouse_udp_bridge.factory.traffic.topology import TrafficMap
        topology = TrafficMap.load(
            traffic_config, str(runtime['robots'][0]['source_files']['map']))
    operating_map = (getattr(topology, 'operating_area_path', None)
                     if traffic or layout_info['layout_id'] == 'factory' else None)
    if operating_map:
        # Map vật cản vật lý /map giữ nguyên. Map này chỉ cấm sàn xám và
        # được cùng một lifecycle manager kích hoạt trước các stack Nav2.
        startup_groups[0][1].append('/operating_area_map')
    temporary = tempfile.TemporaryDirectory(prefix='warehouse_fleet_nav_')
    if operating_map:
        from warehouse_sim.factory.configuration.geometry import write_navigation_area
        # Chừa một ô raster cho planner; gate/coordinator vẫn dùng ranh giới
        # sàn gốc. Các file này chỉ tồn tại trong phiên chạy, không sửa YAML mẫu.
        operating_map = write_navigation_area(operating_map, temporary.name)
    # Topic TF dùng chung cho cả đội; nội dung frame vẫn khác nhau, ví dụ robot_2/odom.
    shared_tf = [('tf', '/tf'), ('tf_static', '/tf_static')]

    def cleanup(_context):
        temporary.cleanup()
        return []

    # Hàm tạo node dùng chung, tránh lặp cấu hình namespace, YAML và remapping.
    def node(package, name, namespace, parameter_file, extra_remappings=()):
        return logged_node(
            package=package, executable=name, name=name, namespace=namespace,
            output='screen', parameters=[parameter_file],
            remappings=shared_tf + list(extra_remappings))

    # Lifecycle manager cấu hình/kích hoạt các node và theo dõi bond.
    # Có node trên graph chưa đủ: node lifecycle cần ở trạng thái active mới phục vụ điều hướng.
    def lifecycle(name, nodes, robot_namespace=''):
        # Python LifecycleNode không phát bond của nav2_util. Riêng localizer
        # này được giám sát bằng GetState + độ mới pose/TF/clock tại bridge/gate.
        overrides = {'bond_timeout': 0.0} if nodes == ['ground_truth_localizer'] else {}
        return logged_node(
            package='nav2_lifecycle_manager', executable='lifecycle_manager',
            name=name, namespace=robot_namespace, output='screen',
            parameters=[{'use_sim_time': True, 'autostart': autostart and not sequential,
                         'node_names': nodes, **overrides}])

    # Chỉ tạo một map_server phát /map; từng AMCL/costmap cùng sử dụng bản đồ đó.
    actions = [
        RegisterEventHandler(OnShutdown(on_shutdown=[OpaqueFunction(function=cleanup)])),
        logged_node(package='nav2_map_server', executable='map_server', name='map_server',
             output='screen', parameters=[runtime['shared_map_params']]),
        lifecycle('lifecycle_manager_map',
                  ['map_server']+(['operating_area_map'] if operating_map else [])),
    ]
    if operating_map:
        actions.append(logged_node(package='nav2_map_server', executable='map_server',
                            name='operating_area_map', output='screen',
                            parameters=[{'use_sim_time': True, 'yaml_filename': operating_map,
                                         'topic_name': '/warehouse/operating_area',
                                         'frame_id': 'map'}]))
    if traffic:
        # Peer xuất snapshot thân robot cho costmap và scan ảo cho Collision
        # Monitor. Snapshot thay toàn bộ dấu cũ, kể cả phần bị che khuất.
        peer_actions.append(logged_node(
            package='warehouse_udp_bridge', executable='fleet_peer_obstacles',
            name='fleet_peer_obstacles', output='screen',
            parameters=[{'use_sim_time': True, 'radius': topology.robot_radius,
                         'flow_global': topology.spatial.get('same_direction', {}).get('enabled', False),
                         'map_path': str(runtime['robots'][0]['source_files']['map']),
                         'robots_json': json.dumps([
                             {'id': item['robot']['id'],
                              'namespace': item['robot']['namespace']}
                             for item in runtime['robots']])}],
            remappings=shared_tf))
    # Vòng lặp gắn AMCL, các server Nav2 và gate vào đúng robot bằng namespace và YAML riêng.
    for robot_runtime in runtime['robots']:
        namespace = robot_runtime['robot']['namespace']
        from warehouse_sim.factory.configuration.navigation import configure_navigation
        configure_navigation(robot_runtime, topology if traffic or operating_map else None,
                             traffic=traffic, operating_map=operating_map,
                             fleet_count=len(runtime['robots']))
        paths = write_runtime_files(robot_runtime, temporary.name)
        parameter_file = str(paths['nav_params'])
        if log_level in ('debug', 'info'):
            for kind in ('local_costmap', 'global_costmap'):
                costmap = robot_runtime['nav_params'][kind][kind]['ros__parameters']
                print(f'[warehouse_fleet] /{namespace}/{kind}: '
                      f'inflation_radius={costmap["inflation_layer"]["inflation_radius"]} m '
                      f'(YAML), robot_radius={costmap["robot_radius"]} m, '
                      f'footprint_padding={costmap["footprint_padding"]} m', flush=True)
        local_nodes = []
        local = runtime['fleet']['localization']
        if local['source'] == 'amcl':
            local_nodes.append(node('nav2_amcl', 'amcl', namespace, parameter_file))
            localization_node = 'amcl'
        else:
            localization_node = 'ground_truth_localizer'
            offset = local['map_from_world']
            local_nodes.append(logged_node(
                package='warehouse_sim', executable='warehouse_ground_truth_localizer',
                name=localization_node, namespace=namespace, output='screen',
                parameters=[{'use_sim_time': True, 'map_frame': 'map',
                             'odom_frame': namespace + '/odom',
                             'base_frame': namespace + '/base_footprint',
                             'map_from_world': [float(offset[k]) for k in ('x', 'y', 'yaw')]}],
                remappings=shared_tf))
        local_nodes.append(lifecycle('lifecycle_manager_localization',
                                 [localization_node], namespace))
        startup_groups.append(('/'+namespace+'/lifecycle_manager_localization',
                               ['/'+namespace+'/'+localization_node]))
        localization_actions.append(local_nodes)
        robot_nodes = []
        if traffic:
            robot_nodes.append(logged_node(
                package='warehouse_udp_bridge', executable='traffic_gate',
                name='traffic_gate', namespace=namespace, output='screen',
                parameters=[{'use_sim_time': True, 'traffic_config': traffic_config,
                             'map_path': str(robot_runtime['source_files']['map']),
                             'base_frame': namespace + '/base_footprint',
                             'backup_scan_guard': getattr(topology, 'spatial', {}).get(
                                 'native_navigation', False)}],
                remappings=shared_tf))
            if topology.policy == 'spatial_horizon':
                # Bridge/BT gọi action compute_safe_path_to_pose. Smac gốc
                # vẫn ở compute_path_to_pose; mọi lần BT tính lại
                # đường cũng qua kiểm tra, không chỉ lần SCADA gửi đích.
                if not topology.spatial.get('native_navigation'):
                    robot_nodes.append(logged_node(
                        package='warehouse_udp_bridge', executable='safe_path_server',
                        name='safe_path_server', namespace=namespace, output='screen',
                        parameters=[{'use_sim_time': True, 'traffic_config': traffic_config,
                                     'map_path': str(robot_runtime['source_files']['map']),
                                     'base_frame': namespace + '/base_footprint'}],
                        remappings=shared_tf))
                else:
                    # BT cần action từ lúc kích hoạt. Proxy này chỉ chuyển
                    # action, không nhân thêm các subscriber TF/scan/map.
                    robot_nodes.append(logged_node(
                        package='warehouse_sim', executable='warehouse_traffic_path_proxy',
                        name='traffic_path_proxy', namespace=namespace, output='screen',
                        parameters=[{'use_sim_time': False, 'map_frame': 'map'}]))
                if topology.spatial.get('native_navigation') and diagnostics:
                    # Node chỉ ghi bằng chứng khi lỗi; không gửi Twist, xóa
                    # costmap hay thay pose. File ở ROS_LOG_DIR/warehouse_diagnostics.
                    robot_nodes.append(logged_node(
                        package='warehouse_sim', executable='warehouse_costmap_diagnostics',
                        name='costmap_diagnostics', namespace=namespace, output='screen',
                        parameters=[{'use_sim_time': True,
                                     'base_frame': namespace+'/base_footprint'}],
                        remappings=shared_tf))
        # Planner tìm đường, controller bám đường, BT điều hành và behavior phục hồi.
        # Các node này chỉ giao tiếp với scan/odom/action của robot cùng namespace.
        for package, name in NAVIGATION_NODES:
            remappings = list(navigation_remappings(name))
            if traffic and topology.policy == 'spatial_horizon' and name == 'planner_server':
                remappings += [('plan', 'plan_nav2')]
            robot_nodes.append(node(package, name, namespace, parameter_file,
                                    remappings))
        robot_nodes.append(lifecycle('lifecycle_manager_navigation',
                                 [name for _, name in NAVIGATION_NODES], namespace))
        navigation_groups.append(('/'+namespace+'/lifecycle_manager_navigation',
                                  ['/'+namespace+'/'+name for _, name in NAVIGATION_NODES]))
        navigation_actions.append(robot_nodes)
    layout_publisher = logged_node(
        package='warehouse_sim', executable='warehouse_layout_state',
        name='warehouse_nav_layout', output='screen',
        parameters=[{'identity_json': json.dumps(layout_info),
                     'topic': '/warehouse/nav_layout'}])
    if sequential:
        # Tạo tiến trình cũng phải theo nhóm; chỉ kích hoạt tuần tự vẫn tạo
        # burst DDS của cả 5 stack. Map -> toàn bộ localizer -> từng stack Nav2.
        cleanup_handler, map_nodes = actions[0], actions[1:]
        stages = [(map_nodes, startup_groups[0])]
        stages += list(zip(localization_actions, startup_groups[1:]))
        stages += list(zip(navigation_actions, navigation_groups))
        # Peer bắt đầu sau khi tất cả TF định vị đã có, trước costmap đầu tiên.
        stages[len(startup_groups)][0][:0] = peer_actions

        def stage(index):
            if index == len(stages):
                # Lifecycle active chưa bảo đảm StaticLayer đã nhận dữ liệu.
                # Mask của gateway được phát trước nav_layout để không tạo vòng chờ.
                guard = logged_node(
                    package='warehouse_sim', executable='warehouse_nav_data_guard',
                    name='warehouse_nav_data_guard', output='screen',
                    parameters=[{
                        'namespaces_json': json.dumps([
                            item['robot']['namespace'] for item in runtime['robots']]),
                        'operating_area': bool(operating_map), 'traffic': traffic,
                        'stationary': bool(traffic and topology.spatial.get('stationary_yield')),
                        'flow_global': bool(traffic and topology.spatial.get('same_direction', {}).get('enabled')),
                        'timeout': 60.}])

                def data_checked(event, current_context):
                    if current_context.is_shutdown:
                        return []
                    if event.returncode:
                        return [_NavStartupFailure(msg='NAV data startup blocked; see missing topic/frame above; '
                                        'nodes retained for diagnosis.')]
                    return [layout_publisher]

                return [RegisterEventHandler(OnProcessExit(
                    target_action=guard, on_exit=data_checked)), guard]
            nodes, (manager, targets) = stages[index]
            startup = logged_node(
                package='warehouse_sim', executable='warehouse_fleet_startup',
                name='warehouse_fleet_startup_'+str(index), output='screen',
                parameters=[{'groups_json': json.dumps([(manager, targets)]), 'attempts': 3}])

            def finished(event, current_context):
                if current_context.is_shutdown:
                    return []
                if event.returncode:
                    # Giữ node để xem lỗi. Không phát Shutdown và không khởi động
                    # các nhóm sau; nav_layout chưa phát nên điều khiển vẫn bị khóa.
                    return [_NavStartupFailure(msg='NAV startup blocked at '+manager+
                                     '; nodes retained for diagnosis; restart NAV after fixing the cause.')]
                return stage(index+1)

            return [RegisterEventHandler(OnProcessExit(target_action=startup, on_exit=finished)),
                    *nodes, startup]

        actions = [cleanup_handler, *stage(0)]
    else:
        # Giữ chế độ AMCL/autostart=false hiện có để người vận hành tự kích hoạt.
        actions += peer_actions
        actions += [item for group in localization_actions for item in group]
        actions += [item for group in navigation_actions for item in group]
        actions.append(layout_publisher)
    return actions


# Đối số autostart điều khiển kích hoạt lifecycle; traffic mặc định true cho đội robot.
def generate_launch_description():
    """Expose the fleet input and lifecycle startup policy."""
    return LaunchDescription([
        DeclareLaunchArgument(
            'layout', default_value='factory', choices=[
                '', 'current', 'regular', 'factory']),
        DeclareLaunchArgument('robot_count', default_value='', choices=['', '3', '4', '5'],
                              description='Factory: number of active robots; empty uses YAML'),
        DeclareLaunchArgument('config', default_value='',
                              description='Fleet YAML; launch all enabled robots by default'),
        DeclareLaunchArgument('robot_id', default_value='',
                              description='Optional single enabled robot ID'),
        DeclareLaunchArgument('robot_ids', default_value='',
                              description='Comma-separated enabled IDs; exclusive with robot_id'),
        DeclareLaunchArgument('autostart', default_value='true',
                              choices=['true', 'false'],
                              description='Activate map, localization and navigation nodes'),
        DeclareLaunchArgument('traffic', default_value='true', choices=['true', 'false'],
                              description='Require fresh traffic permits before motion'),
        DeclareLaunchArgument('log_level', default_value='warn',
                              choices=['debug', 'info', 'warn', 'error', 'fatal'],
                              description='ROS node verbosity; info enables navigation diagnostics'),
        DeclareLaunchArgument('diagnostics', default_value='false', choices=['true', 'false'],
                              description='Capture costmap evidence while diagnosing faults'),
        DeclareLaunchArgument('traffic_config', default_value=''),
        OpaqueFunction(function=_launch),
    ])
