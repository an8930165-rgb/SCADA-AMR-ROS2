"""Sinh SDF/URDF và tham số riêng từng robot từ cấu hình chung."""

# CÁCH ĐỌC CHO NGƯỜI MỚI
# 1. Đọc lớp/hàm chính để biết đầu vào và trạng thái được lưu.
# 2. Đọc các callback/tick để theo dõi dữ liệu và quyết định.
# 3. Đọc nhánh chờ/lỗi cuối cùng; tọa độ dùng mét, góc ROS dùng radian.

# 1. Phụ thuộc và kiểu dữ liệu.
import xml.etree.ElementTree as ElementTree
from pathlib import Path
import copy
import yaml

# 2. Luồng xử lý và các khối chức năng.
NAVIGATION_NODES = (
    ('nav2_controller', 'controller_server'),
    ('nav2_smoother', 'smoother_server'),
    ('nav2_planner', 'planner_server'),
    ('nav2_behaviors', 'behavior_server'),
    ('nav2_bt_navigator', 'bt_navigator'),
    ('nav2_waypoint_follower', 'waypoint_follower'),
    ('nav2_collision_monitor', 'collision_monitor'),
    ('nav2_velocity_smoother', 'velocity_smoother'),
)

def navigation_remappings(node_name):
    """Route navigation and recovery through smoothing and the final collision stop."""
    if node_name in ('controller_server', 'behavior_server'):
        return [('cmd_vel', 'cmd_vel_nav')]
    if node_name == 'velocity_smoother':
        return [('cmd_vel', 'cmd_vel_nav'), ('cmd_vel_smoothed', 'cmd_vel_raw')]
    return []

def package_root():
    """Locate source resources or the installed warehouse_sim share directory."""
    return _default_root()

def _parameter_block(document, *path):
    cursor = document
    for part in path + ('ros__parameters',):
        if not isinstance(cursor, dict) or part not in cursor:
            raise ConfigError('Nav2 template is missing ' + '/'.join(path + (part,)))
        cursor = cursor[part]
    if not isinstance(cursor, dict):
        raise ConfigError('Nav2 parameter block must be a mapping: ' + '/'.join(path))
    return cursor

def _simulation_clock(document):
    if isinstance(document, dict):
        for key, value in document.items():
            if key == 'ros__parameters':
                if not isinstance(value, dict):
                    raise ConfigError('ros__parameters must contain a mapping')
                value['use_sim_time'] = True
            else:
                _simulation_clock(value)

def build_nav_parameters(template, robot, map_yaml):
    """Preserve shared tuning and bind navigation/safety interfaces to one robot."""
    if not isinstance(template, dict):
        raise ConfigError('Nav2 template must be a mapping')
    params = copy.deepcopy(template)
    params.pop('factory_profile', None)
    _simulation_clock(params)
    names = robot['projected']
    frames, topics = names['frames'], names['topics']
    # Namespace của node không tự đổi frame_id; phải gán frame TF và topic rõ ràng.
    # map dùng chung, còn odom/base_footprint/scan thuộc đúng robot được chọn.
    amcl = _parameter_block(params, 'amcl')
    amcl.update(global_frame_id=frames['map'], odom_frame_id=frames['odom'],
                base_frame_id=frames['base_footprint'], scan_topic=topics['scan'],
                map_topic=names['shared_topics']['map'])
    navigator = _parameter_block(params, 'bt_navigator')
    navigator.update(global_frame=frames['map'], robot_base_frame=frames['base_footprint'],
                     odom_topic=topics['odom'])
    _parameter_block(params, 'controller_server')['odom_topic'] = topics['odom']
    _parameter_block(params, 'velocity_smoother')['odom_topic'] = topics['odom']
    # Local costmap bám odom để phản ứng gần robot; global costmap đặt trong map chung.
    # Cả hai dùng laser riêng; global costmap còn đọc bản đồ tĩnh /map của nhà kho.
    for kind in ('local_costmap', 'global_costmap'):
        costmap = _parameter_block(params, kind, kind)
        costmap['global_frame'] = frames['odom'] if kind == 'local_costmap' else frames['map']
        costmap['robot_base_frame'] = frames['base_footprint']
        obstacle = costmap.get('obstacle_layer')
        if not isinstance(obstacle, dict) or not isinstance(obstacle.get('scan'), dict):
            raise ConfigError(kind + ' template must provide obstacle_layer/scan')
        obstacle['scan']['topic'] = topics['scan']
        if kind == 'global_costmap':
            layer = costmap.get('static_layer')
            if not isinstance(layer, dict):
                raise ConfigError('global_costmap template must provide static_layer')
            layer['map_topic'] = names['shared_topics']['map']
    # Recovery cần costmap/footprint đúng namespace để không xoay/lùi theo robot khác.
    behavior = _parameter_block(params, 'behavior_server')
    behavior.update(global_frame=frames['odom'], robot_base_frame=frames['base_footprint'],
                    costmap_topic='/' + robot['namespace'] + '/local_costmap/costmap_raw',
                    footprint_topic='/' + robot['namespace'] +
                    '/local_costmap/published_footprint')
    # Collision Monitor kiểm tra laser sau xử lý vận tốc và có thể giảm tốc/dừng khẩn.
    if 'collision_monitor' not in params:
        params['collision_monitor'] = {'ros__parameters': _legacy_collision_monitor()}
    monitor = _parameter_block(params, 'collision_monitor')
    monitor.update(use_sim_time=True, base_frame_id=frames['base_footprint'],
                   odom_frame_id=frames['odom'],
                   cmd_vel_in_topic='/' + robot['namespace'] + '/cmd_vel_raw',
                   cmd_vel_out_topic=topics['cmd_vel'], observation_sources=['scan'])
    scan = monitor.setdefault('scan', {})
    if not isinstance(scan, dict):
        raise ConfigError('collision_monitor template must provide a scan parameter mapping')
    scan.update(type='scan', topic=topics['scan'], enabled=True)
    for name in monitor.get('polygons', []):
        polygon = monitor.get(name)
        if isinstance(polygon, dict) and polygon.get('action_type') == 'approach':
            if polygon.get('type') == 'polygon':
                polygon['footprint_topic'] = ('/' + robot['namespace'] +
                                              '/local_costmap/published_footprint')
    # Kiểm tra đủ khối node trước khi launch, tránh thiếu tham số mới phát hiện khi chạy.
    for _, node in NAVIGATION_NODES:
        _parameter_block(params, node)
    # Tách map_server khỏi bản từng robot: toàn đội chỉ cần một máy chủ bản đồ chung.
    common_map = _parameter_block(params, 'map_server')
    common_map.update(yaml_filename=str(map_yaml), frame_id=frames['map'],
                      topic_name=names['shared_topics']['map'])
    del params['map_server']
    return params, common_map

def _legacy_collision_monitor():
    """Retain the October 9 policy for older templates without a monitor block."""
    return {
        'use_sim_time': True,
        'transform_tolerance': 0.2,
        'source_timeout': 0.5,
        'base_shift_correction': True,
        'stop_pub_timeout': 1.0,
        'polygons': ['CircleSlow', 'CircleStop', 'ForwardStop'],
        'CircleSlow': {
            'type': 'circle', 'radius': 0.35, 'action_type': 'slowdown', 'max_points': 1,
            'slowdown_ratio': 0.2, 'visualize': True,
            'polygon_pub_topic': 'collision_slow', 'enabled': True,
        },
        'CircleStop': {
            'type': 'circle', 'radius': 0.18, 'action_type': 'stop', 'max_points': 1,
            'visualize': True, 'polygon_pub_topic': 'collision_stop', 'enabled': True,
        },
        'ForwardStop': {
            'type': 'polygon',
            'points': [0.30, 0.15, 0.30, -0.15, 0.0, -0.15, 0.0, 0.15],
            'action_type': 'stop', 'max_points': 1, 'visualize': True,
            'polygon_pub_topic': 'collision_forward_stop', 'enabled': True,
        },
        'observation_sources': ['scan'],
        'scan': {'type': 'scan', 'enabled': True},
    }

def _replace_child(parent, name, text):
    """Write a single SDF option, removing stale or duplicate copies."""
    children = parent.findall(name)
    child = children[0] if children else ElementTree.SubElement(parent, name)
    for duplicate in children[1:]:
        parent.remove(duplicate)
    child.text = text

def build_robot_sdf(sdf_xml, robot, localization=None, publication_rates=None):
    """Namespace Gazebo ROS plugins while preserving physical links and joints."""
    try:
        root = ElementTree.fromstring(sdf_xml)
    except ElementTree.ParseError as exc:
        raise ConfigError('Cannot parse TurtleBot3 SDF: ' + str(exc)) from exc
    model = root.find('model')
    if root.tag != 'sdf' or model is None:
        raise ConfigError('TurtleBot3 SDF must have one top-level model')
    model.set('name', robot['gazebo_entity'])
    publication_rates = publication_rates or {}
    names = robot['projected']
    frames = names['frames']
    # Bốn plugin lần lượt phục vụ bánh xe, laser, IMU và trạng thái khớp.
    supported = {
        'libgazebo_ros_diff_drive.so': None,
        'libgazebo_ros_ray_sensor.so': frames['base_scan'],
        'libgazebo_ros_imu_sensor.so': frames['imu_link'],
        'libgazebo_ros_joint_state_publisher.so': None,
    }
    plugins = model.findall('.//plugin')
    found = set()
    for plugin in plugins:
        library = plugin.get('filename', '')
        if library == 'libgazebo_ros_p3d.so' and plugin.get('name') == 'ground_truth_pose':
            # Cho phép xử lý lại SDF đã sinh mà không nhân đôi plugin ground truth.
            continue
        if library not in supported:
            raise ConfigError('Unsupported Burger Gazebo plugin: ' + library)
        found.add(library)
        ros = plugin.find('ros')
        if ros is None:
            ros = ElementTree.SubElement(plugin, 'ros')
        # Namespace tách topic; frame_name/odometry_frame bên dưới tách tên frame TF.
        _replace_child(ros, 'namespace', '/' + robot['namespace'])
        # Gazebo publishes the prefixed frame IDs on the shared TF bus.
        for remapping in list(ros.findall('remapping')):
            lhs = (remapping.text or '').split(':=', 1)[0]
            if lhs in ('tf', '/tf', 'tf_static', '/tf_static'):
                ros.remove(remapping)
        # Mọi robot gửi lên /tf và /tf_static chung nhưng frame bên trong có tiền tố riêng.
        for topic in ('tf', 'tf_static'):
            ElementTree.SubElement(ros, 'remapping').text = topic + ':=/' + topic
        if supported[library] is not None:
            _replace_child(plugin, 'frame_name', supported[library])
        # Plugin bánh xe nhận cmd_vel, xuất odom và phép biến đổi odom -> base của robot.
        if library == 'libgazebo_ros_joint_state_publisher.so' and 'joints' in publication_rates:
            _replace_child(plugin, 'update_rate', str(publication_rates['joints']))
        if library == 'libgazebo_ros_diff_drive.so':
            if 'odom' in publication_rates:
                _replace_child(plugin, 'update_rate', str(publication_rates['odom']))
            _replace_child(plugin, 'odometry_frame', frames['odom'])
            _replace_child(plugin, 'robot_base_frame', frames['base_footprint'])
            _replace_child(plugin, 'command_topic', 'cmd_vel')
            _replace_child(plugin, 'odometry_topic', 'odom')
            _replace_child(plugin, 'publish_odom_tf', 'true')
            _replace_child(plugin, 'publish_wheel_tf', 'false')
    missing = set(supported) - found
    if missing:
        raise ConfigError('Burger SDF is missing plugins: ' + ', '.join(sorted(missing)))
    if localization and localization['source'] == 'ground_truth':
        # Chỉ thêm vào bản SDF tạm; giữ nguyên plugin động cơ/odom và model gốc.
        plugin = model.find("plugin[@name='ground_truth_pose']")
        if plugin is None:
            plugin = ElementTree.SubElement(model, 'plugin', name='ground_truth_pose',
                                   filename='libgazebo_ros_p3d.so')
        ros = plugin.find('ros')
        if ros is None:
            ros = ElementTree.SubElement(plugin, 'ros')
        _replace_child(ros, 'namespace', '/' + robot['namespace'])
        for child in list(ros.findall('remapping')):
            ros.remove(child)
        for mapping in ('odom:=ground_truth/odom', 'tf:=/tf', 'tf_static:=/tf_static'):
            ElementTree.SubElement(ros, 'remapping').text = mapping
        for name, value in (('body_name', 'base_footprint'), ('frame_name', 'world'),
                            ('update_rate', str(localization['publish_rate'])),
                            ('gaussian_noise', '0.0')):
            _replace_child(plugin, name, value)
    # gazebo_ros/spawn_entity passes decoded text to lxml.fromstring().
    # A Unicode XML declaration must not claim a byte encoding there.
    return ElementTree.tostring(root, encoding='unicode', xml_declaration=False)

def _read_model(path, where):
    try:
        return Path(path).read_text(encoding='utf-8')
    except (OSError, UnicodeError) as exc:
        raise ConfigError('Cannot read {}: {}'.format(where, exc)) from exc

def robot_selection(robot_id=None, robot_ids=None):
    """Normalize optional single/fleet selectors without changing enable flags."""
    if robot_id and robot_ids:
        raise ConfigError('robot_id and robot_ids are mutually exclusive')
    if robot_id:
        if not isinstance(robot_id, str):
            raise ConfigError('robot_id must be a robot ID string')
        return [robot_id]
    if robot_ids is None or robot_ids == '':
        return None
    if isinstance(robot_ids, str):
        selected = [item.strip() for item in robot_ids.split(',')]
    elif isinstance(robot_ids, (list, tuple)):
        selected = list(robot_ids)
    else:
        raise ConfigError('robot_ids must be a list or comma-separated robot IDs')
    if not selected or any(not isinstance(item, str) or not item for item in selected):
        raise ConfigError('robot_ids must contain at least one nonempty robot ID')
    if len(set(selected)) != len(selected):
        raise ConfigError('robot_ids must not contain duplicate robot IDs')
    return selected

def load_fleet_runtime_config(config_path=None, package_root=None,
                              model_sdf_path=None, model_urdf_path=None, robot_ids=None, robot_count=None):
    """Return one shared map and independent runtime inputs for selected enabled robots."""
    root = Path(package_root) if package_root is not None else _default_root()
    config_path = Path(config_path) if config_path else root / 'factory/config/robots.yaml'
    configured = load_fleet_config(config_path, root, robot_count=robot_count)
    if configured['stage'] != 'runtime_enabled':
        raise ConfigError('Runtime launch requires stage: runtime_enabled; '
                          'configuration_only remains an offline preparation mode')
    enabled = [robot for robot in configured['robots'] if robot['enabled']]
    selected = robot_selection(robot_ids=robot_ids)
    if selected is not None:
        enabled_ids = {robot['id'] for robot in enabled}
        missing = set(selected) - enabled_ids
        if missing:
            raise ConfigError('Requested robot IDs are not enabled: ' + ', '.join(sorted(missing)))
        enabled = [robot for robot in enabled if robot['id'] in selected]
    publication_rates = {}
    if Path(configured['source_files']['world']).name in ('factory.world', 'factory_multistage.world') and len(enabled) == 5:
        # Năm stack nghe chung TF. Giảm lưu lượng xuất bản, không nới độ mới
        # dữ liệu, footprint, tốc độ hay nhịp controller/costmap/collision monitor.
        # Odom/ground truth 20 Hz vẫn nhanh gấp đôi controller 10 Hz hiện tại.
        configured['fleet']['localization']['publish_rate'] = min(
            configured['fleet']['localization']['publish_rate'], 20.)
        publication_rates = dict(odom=20., joints=10., state=10.)
    # Mặc định lấy mô hình Burger đã cài trong turtlebot3_gazebo, không suy từ RViz.
    if model_sdf_path is None or model_urdf_path is None:
        try:
            from ament_index_python.packages import get_package_share_directory
            model_share = Path(get_package_share_directory('turtlebot3_gazebo'))
        except (ImportError, LookupError) as exc:
            raise ConfigError('Cannot locate turtlebot3_gazebo; source ROS 2 Humble') from exc
        model_sdf_path = model_sdf_path or model_share / 'models/turtlebot3_burger/model.sdf'
        model_urdf_path = model_urdf_path or model_share / 'urdf/turtlebot3_burger.urdf'
    model_xml = _read_model(model_sdf_path, 'Burger SDF')
    urdf_xml = _read_model(model_urdf_path, 'Burger URDF')
    try:
        urdf = ElementTree.fromstring(urdf_xml)
    except ElementTree.ParseError as exc:
        raise ConfigError('Cannot parse Burger URDF: ' + str(exc)) from exc
    if urdf.tag != 'robot':
        raise ConfigError('Burger URDF must have a robot root')
    # URDF dùng cho robot_state_publisher/RViz; kiểm tra tên link trước khi thêm frame_prefix.
    links = {link.get('name') for link in urdf.findall('link')}
    source = configured['source_files']
    template = _yaml(source['nav2_params'])
    robots = []
    # Mỗi phần tử chứa cùng tham số tuning nhưng khác topic/frame/entity/namespace.
    for robot in enabled:
        needed = set(robot['projected']['frames']) - {'map', 'odom'}
        if not needed.issubset(links):
            raise ConfigError('Burger URDF is missing links: ' + ', '.join(sorted(needed - links)))
        nav, common_map = build_nav_parameters(template, robot, source['map'])
        robots.append({
            'fleet_config': configured, 'fleet': configured['fleet'], 'robot': robot,
            'source_files': source, 'nav_params': nav, 'shared_map_params': common_map,
            'sdf_xml': build_robot_sdf(model_xml, robot, configured['fleet']['localization'], publication_rates),
            'publication_rates': dict(publication_rates),
            'factory_profile': copy.deepcopy(template.get('factory_profile', {})),
            'urdf_xml': urdf_xml,
            'frame_prefix': robot['namespace'] + '/',
        })
    return {
        'fleet_config': configured, 'fleet': configured['fleet'], 'source_files': source,
        'shared_map_params': copy.deepcopy(robots[0]['shared_map_params']), 'robots': robots,
    }

def load_runtime_config(config_path=None, package_root=None, robot_id=None,
                        model_sdf_path=None, model_urdf_path=None):
    """Select one enabled robot; an ambiguous fleet requires an explicit robot_id."""
    runtime = load_fleet_runtime_config(
        config_path, package_root, model_sdf_path, model_urdf_path,
        robot_ids=robot_selection(robot_id=robot_id))
    if len(runtime['robots']) != 1:
        raise ConfigError('Multiple robots are enabled; select an explicit robot_id '
                          'or use load_fleet_runtime_config for the fleet')
    return runtime['robots'][0]

def write_runtime_files(runtime, directory):
    """Write generated inputs below a robot ID in a caller-managed temporary directory."""
    directory = Path(directory) / runtime['robot']['id']
    directory.mkdir(parents=True, exist_ok=True)
    sdf = directory / 'robot.sdf'
    parameters = directory / 'nav2.yaml'
    sdf.write_text(runtime['sdf_xml'], encoding='utf-8')
    parameters.write_text(yaml.safe_dump(
        {runtime['robot']['namespace']: runtime['nav_params']}, sort_keys=False),
        encoding='utf-8')
    return {'sdf': sdf, 'nav_params': parameters}

def write_ground_truth_world(source_world, directory):
    """Copy the world and add optional Gazebo entity-state diagnostics without editing physics."""
    try:
        tree = ElementTree.parse(source_world)
    except (OSError, ElementTree.ParseError) as exc:
        raise ConfigError('Cannot read diagnostic world: ' + str(exc)) from exc
    world = tree.getroot().find('world')
    if world is None:
        raise ConfigError('Diagnostic world must contain an SDF world')
    if any(plugin.get('filename') == 'libgazebo_ros_state.so' or
           plugin.get('name') == 'warehouse_ground_truth' for plugin in world.findall('plugin')):
        raise ConfigError('World already contains an entity-state diagnostic plugin')
    plugin = ElementTree.SubElement(world, 'plugin', name='warehouse_ground_truth',
                           filename='libgazebo_ros_state.so')
    ros = ElementTree.SubElement(plugin, 'ros')
    ElementTree.SubElement(ros, 'namespace').text = '/warehouse_ground_truth'
    ElementTree.SubElement(plugin, 'update_rate').text = '10.0'
    destination = Path(directory) / 'warehouse_ground_truth.world'
    destination.parent.mkdir(parents=True, exist_ok=True)
    tree.write(destination, encoding='utf-8', xml_declaration=True)
    return destination

# 3. Liên kết nội bộ sau định nghĩa để tránh vòng import.
from warehouse_sim.factory.configuration.loader import ConfigError
from warehouse_sim.factory.configuration.loader import _default_root
from warehouse_sim.factory.configuration.loader import _yaml
from warehouse_sim.factory.configuration.loader import load_fleet_config
