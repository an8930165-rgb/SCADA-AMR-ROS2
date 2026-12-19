"""Đọc và kiểm tra YAML, danh mục robot và danh tính mặt bằng; chưa tạo node ROS."""

# CÁCH ĐỌC CHO NGƯỜI MỚI
# 1. Đọc lớp/hàm chính để biết đầu vào và trạng thái được lưu.
# 2. Đọc các callback/tick để theo dõi dữ liệu và quyết định.
# 3. Đọc nhánh chờ/lỗi cuối cùng; tọa độ dùng mét, góc ROS dùng radian.

# 1. Phụ thuộc và kiểu dữ liệu.
import xml.etree.ElementTree as ElementTree
from pathlib import Path
import argparse
import hashlib
import importlib
import ipaddress
import json
import math
import re
import sys
import yaml

# 2. Luồng xử lý và các khối chức năng.
def _roundtrip(value):
    """Cùng cách double.ToString('R') của .NET Framework trong WarehouseMap."""
    value = float(value)
    text = format(value, '.15g')
    if float(text) != value:
        text = format(value, '.17g')
    if 'e' in text:
        coefficient, exponent = text.split('e')
        sign = '+' if int(exponent) >= 0 else '-'
        text = coefficient+'E'+sign+str(abs(int(exponent))).zfill(2)
    return text

def identity(root, config):
    """Hash map và world giúp SCADA từ chối tài nguyên khác phiên bản."""
    root, config = Path(root), Path(config)
    fleet = load_fleet_config(config, root)['fleet']
    world, map_path = root/fleet['world'], root/fleet['map']
    meta = yaml.safe_load(map_path.read_text())
    raster = (map_path.parent/meta['image']).read_bytes()
    numbers = [meta['resolution'], *meta['origin'], meta.get('occupied_thresh', .65),
               meta.get('free_thresh', .196)]
    raw = '|'.join([*map(_roundtrip, numbers), str(int(meta.get('negate', 0)))])
    map_id = hashlib.sha256(raw.encode()+raster).hexdigest()
    world_hash = hashlib.sha256(world.read_bytes()).hexdigest()
    kind = {'warehouse.world': 'current', 'warehouse_regular.world': 'regular',
            'factory.world': 'factory', 'factory_multistage.world': 'factory'}.get(world.name)
    if kind is None:
        raise ConfigError('Unknown world layout: '+str(world))
    names = {'current': 'Kho hiện tại', 'regular': 'Kho kệ đồng nhất',
             'factory': 'Nhà máy nhiều công đoạn'}
    return dict(layout_id=kind, name=names[kind],
                map_identity=map_id, world_hash=world_hash,
                layout_revision=hashlib.sha256((kind+map_id+world_hash).encode()).hexdigest())

def select(root, layout='', config='', traffic=''):
    """config:= vẫn hỗ trợ catalog thử riêng; layout:= chọn cấu hình mặc định."""
    root = Path(root)
    profiles = _yaml(root/'factory/config/layouts.yaml')['layouts']
    if layout and layout not in profiles:
        raise ConfigError('layout must be one of: '+', '.join(profiles))
    chosen = Path(config) if config else root/profiles[layout or 'current']['config']
    info = identity(root, chosen)
    if layout and layout != info['layout_id']:
        raise ConfigError('layout and config select different worlds')
    traffic_path = Path(traffic) if traffic else root/profiles[info['layout_id']]['traffic']
    content = _yaml(traffic_path)
    expected = root/yaml.safe_load(chosen.read_text())['fleet']['map']
    declared = traffic_path.parent/content['map']
    # Runtime truyền map đã chọn vào TrafficMap; bản traffic tạm cùng tên map
    # vẫn hợp lệ. Hai profile chuẩn có tên map khác nhau, nên không được trộn.
    if declared.resolve() != expected.resolve() and declared.name != expected.name:
        raise ConfigError('Traffic configuration and world use different maps')
    return str(chosen), str(traffic_path), info

def from_launch(context, root):
    """Dùng chung trong sim/nav/rviz/monitor, tránh bốn nơi chọn khác nhau."""
    args = context.launch_configurations
    return select(root, args.get('layout', ''), args.get('config', ''),
                  args.get('traffic_config', ''))

class ConfigError(ValueError):
    """Describe an invalid or unsafe preparation configuration."""

class _UniqueLoader(yaml.SafeLoader):
    pass

def _unique_mapping(loader, node, deep=False):
    result = {}
    for key_node, value_node in node.value:
        key = loader.construct_object(key_node, deep=deep)
        if not isinstance(key, str):
            raise ConfigError('YAML keys must be strings')
        if key in result:
            raise ConfigError('Duplicate YAML key: ' + key)
        result[key] = loader.construct_object(value_node, deep=deep)
    return result

_UniqueLoader.add_constructor(
    yaml.resolver.BaseResolver.DEFAULT_MAPPING_TAG, _unique_mapping)

def _yaml(path):
    try:
        return yaml.load(Path(path).read_text(encoding='utf-8'), Loader=_UniqueLoader)
    except (OSError, UnicodeError, yaml.YAMLError) as exc:
        raise ConfigError('Cannot read YAML {}: {}'.format(path, exc)) from exc

def _mapping(value, fields, where, optional=()):
    if not isinstance(value, dict):
        raise ConfigError(where + ' must be a mapping')
    missing = set(fields) - set(value)
    extra = set(value) - set(fields) - set(optional)
    if missing or extra:
        raise ConfigError('{}: missing={}, unknown={}'.format(
            where, sorted(missing), sorted(extra)))
    return value

def _number(value, where, positive=False):
    try:
        finite = type(value) in (int, float) and math.isfinite(value)
    except OverflowError:
        finite = False
    if not finite:
        raise ConfigError(where + ' must be a finite number, not a boolean')
    if positive and value <= 0:
        raise ConfigError(where + ' must be positive')
    return float(value)

def _relative_file(root, value, where):
    if not isinstance(value, str) or not value:
        raise ConfigError(where + ' must be a package-relative path')
    path = Path(value)
    if path.is_absolute() or '..' in path.parts or '\\' in value:
        raise ConfigError(where + ' must not escape the package directory')
    resolved = root / path
    # Ament --symlink-install legitimately links package resources into build/.
    # Reject traversal in the supplied path while allowing installed resource links.
    if not resolved.is_file():
        raise ConfigError('{} does not name a file inside the package: {}'.format(where, value))
    return resolved

def _name(value, where, namespace=False):
    pattern = r'[A-Za-z_][A-Za-z0-9_]*(?:/[A-Za-z_][A-Za-z0-9_]*)*'
    if not isinstance(value, str) or not re.fullmatch(
            pattern if namespace else r'[A-Za-z_][A-Za-z0-9_]*', value):
        raise ConfigError(where + ' must be a valid name without a leading slash')
    # The project keeps names readable and reserves space for action/service suffixes.
    # Humble validators allow a standalone '_', which remains accepted here.
    if '__' in value:
        raise ConfigError(where + ' must not contain repeated underscores (fleet convention)')
    maximum = 200 if namespace else 255
    if len(value) > maximum:
        raise ConfigError('{} is too long (maximum {} ASCII characters)'.format(where, maximum))
    return value

def _pose(text, where):
    values = [0.0] * 6 if text is None else [float(item) for item in text.split()]
    if len(values) != 6 or not all(math.isfinite(item) for item in values):
        raise ConfigError(where + ' must contain six finite pose values')
    if abs(values[3]) > 1e-9 or abs(values[4]) > 1e-9:
        raise ConfigError(where + ': tilted geometry is not supported by the offline check')
    return values

def _compose(left, right):
    cosine, sine = math.cos(left[5]), math.sin(left[5])
    return [left[0] + cosine * right[0] - sine * right[1],
            left[1] + sine * right[0] + cosine * right[1],
            left[2] + right[2], 0.0, 0.0, left[5] + right[5]]

def _element_pose(element, where):
    pose = element.find('pose')
    if pose is not None and pose.get('relative_to'):
        raise ConfigError(where + ': relative_to poses require a full SDF resolver')
    return _pose(None if pose is None else pose.text, where)

def _world_obstacles(path):
    try:
        world = ElementTree.parse(path).getroot().find('world')
        if world is None:
            raise ConfigError('SDF file must contain a world')
        obstacles = []
        for include in world.findall('include'):
            if include.findtext('uri') not in ('model://ground_plane', 'model://sun'):
                raise ConfigError('Offline check cannot resolve SDF include: ' +
                                  str(include.findtext('uri')))
        for model in world.findall('model'):
            name = model.get('name', '<unnamed>')
            if model.findall('model'):
                raise ConfigError('Offline check cannot resolve nested model: ' + name)
            collisions = model.findall('./link/collision')
            if collisions and model.findtext('static', '').strip().lower() not in ('true', '1'):
                raise ConfigError('Offline check cannot resolve dynamic model: ' + name)
            model_pose = _element_pose(model, name)
            for link in model.findall('link'):
                link_pose = _compose(model_pose, _element_pose(link, name + '/link'))
                for collision in link.findall('collision'):
                    where = name + '/' + collision.get('name', 'collision')
                    pose = _compose(link_pose, _element_pose(collision, where))
                    geometry = collision.find('geometry')
                    if geometry is None:
                        raise ConfigError('Missing collision geometry: ' + where)
                    box, cylinder = geometry.find('box'), geometry.find('cylinder')
                    if box is not None:
                        sizes = [float(item) for item in box.findtext('size', '').split()]
                        if len(sizes) != 3 or any(
                                not math.isfinite(item) or item <= 0 for item in sizes):
                            raise ConfigError('Invalid box size: ' + where)
                        shape = {'kind': 'box', 'size': sizes}
                    elif cylinder is not None:
                        shape = {'kind': 'cylinder',
                                 'radius': _number(float(cylinder.findtext('radius', 'nan')),
                                                   where + '/radius', positive=True),
                                 'height': _number(float(cylinder.findtext('length', 'nan')),
                                                   where + '/length', positive=True)}
                    else:
                        raise ConfigError('Unsupported collision geometry: ' + where)
                    # Burger body/sensors fit below 0.3 m from the floor.
                    # Bỏ vật thể quá cao/thấp so với thân Burger khi xét va chạm trên sàn.
                    height = shape['size'][2] if box is not None else shape['height']
                    if pose[2] - height / 2 > 0.3 or pose[2] + height / 2 < 0:
                        continue
                    obstacles.append(dict(shape, name=where, pose=pose))
        world_names = {model.get('name') for model in world.findall('model')}
        world_names.update(('ground_plane', 'sun'))
        return obstacles, world_names
    except (OSError, ElementTree.ParseError, ValueError) as exc:
        if isinstance(exc, ConfigError):
            raise
        raise ConfigError('Cannot validate SDF geometry: ' + str(exc)) from exc

def _touches_box(x, y, radius, pose, width, height):
    dx, dy = x - pose[0], y - pose[1]
    cosine, sine = math.cos(pose[5]), math.sin(pose[5])
    local_x, local_y = cosine * dx + sine * dy, -sine * dx + cosine * dy
    dx = max(abs(local_x) - width / 2, 0)
    dy = max(abs(local_y) - height / 2, 0)
    return dx * dx + dy * dy <= radius * radius

def _pgm(path):
    data = path.read_bytes()
    index = 0

    # Đọc một mục trong header, bỏ khoảng trắng và dòng chú thích của định dạng PGM.
    def token():
        nonlocal index
        while index < len(data):
            if data[index] in b' \t\r\n':
                index += 1
            elif data[index] == 35:
                while index < len(data) and data[index] not in b'\r\n':
                    index += 1
            else:
                break
        start = index
        while index < len(data) and data[index] not in b' \t\r\n#':
            index += 1
        if start == index:
            raise ConfigError('Truncated PGM header or raster')
        return data[start:index]

    try:
        kind, width, height, maximum = token(), int(token()), int(token()), int(token())
        if kind not in (b'P2', b'P5') or not 0 < width * height <= 10000000:
            raise ConfigError('PGM must be P2/P5 with valid dimensions')
        if width <= 0 or height <= 0 or not 0 < maximum <= 255:
            raise ConfigError('PGM must use 8-bit positive dimensions and maximum')
        if kind == b'P5':
            if index >= len(data) or data[index] not in b' \t\r\n':
                raise ConfigError('Missing separator before PGM binary raster')
            delimiter = data[index]
            index += 1
            if delimiter == 13 and index < len(data) and data[index] == 10:
                index += 1
            pixels = list(data[index:])
            if len(pixels) != width * height:
                raise ConfigError('PGM raster length does not match its dimensions')
        else:
            pixels = [int(token()) for _ in range(width * height)]
            try:
                token()
            except ConfigError:
                pass
            else:
                raise ConfigError('Extra samples after PGM raster')
        if any(item < 0 or item > maximum for item in pixels):
            raise ConfigError('Invalid PGM sample')
        return width, height, maximum, pixels
    except (OSError, ValueError) as exc:
        if isinstance(exc, ConfigError):
            raise
        raise ConfigError('Cannot read PGM {}: {}'.format(path, exc)) from exc

def _map(root, path):
    fields = ['image', 'resolution', 'origin', 'negate', 'occupied_thresh', 'free_thresh']
    value = _mapping(_yaml(path), fields, 'map YAML', ['mode'])
    if value.get('mode', 'trinary') != 'trinary':
        raise ConfigError('Offline spawn check supports trinary maps only')
    if type(value['negate']) is not int or value['negate'] not in (0, 1):
        raise ConfigError('map.negate must be 0 or 1')
    resolution = _number(value['resolution'], 'map.resolution', positive=True)
    if not isinstance(value['origin'], list) or len(value['origin']) != 3:
        raise ConfigError('map.origin must be [x, y, yaw]')
    origin = [_number(item, 'map.origin') for item in value['origin']]
    free = _number(value['free_thresh'], 'map.free_thresh')
    occupied = _number(value['occupied_thresh'], 'map.occupied_thresh')
    if not 0 <= free < occupied <= 1:
        raise ConfigError('map thresholds must satisfy 0 <= free < occupied <= 1')
    image = value['image']
    if not isinstance(image, str):
        raise ConfigError('map.image must be a relative path')
    relative_image = str(path.parent.relative_to(root) / image)
    raster_path = _relative_file(root, relative_image, 'map.image')
    width, height, maximum, pixels = _pgm(raster_path)
    return dict(width=width, height=height, maximum=maximum, pixels=pixels,
                resolution=resolution, origin=origin, free=free,
                occupied=occupied, negate=value['negate'], image=str(raster_path))

def _check_map_spawn(raster, robot, radius):
    x, y = robot['spawn']['x'], robot['spawn']['y']
    ox, oy, yaw = raster['origin']
    cosine, sine = math.cos(yaw), math.sin(yaw)
    local_x = cosine * (x - ox) + sine * (y - oy)
    local_y = -sine * (x - ox) + cosine * (y - oy)
    resolution, width, height = raster['resolution'], raster['width'], raster['height']
    if (local_x - radius < 0 or local_y - radius < 0 or
            local_x + radius >= width * resolution or
            local_y + radius >= height * resolution):
        raise ConfigError(robot['id'] + ': spawn clearance disk extends outside map bounds')
    for row in range(math.floor((local_y - radius) / resolution),
                     math.floor((local_y + radius) / resolution) + 1):
        for column in range(math.floor((local_x - radius) / resolution),
                            math.floor((local_x + radius) / resolution) + 1):
            pose = [(column + 0.5) * resolution, (row + 0.5) * resolution, 0, 0, 0, 0]
            if not _touches_box(local_x, local_y, radius, pose, resolution, resolution):
                continue
            # Ảnh bắt đầu từ hàng trên; trục y của map đi từ dưới lên nên phải đảo hàng.
            pixel = raster['pixels'][(height - 1 - row) * width + column]
            grey = pixel / raster['maximum']
            occupancy = grey if raster['negate'] else 1.0 - grey
            if occupancy >= raster['free']:
                raise ConfigError(robot['id'] + ': spawn disk touches occupied/unknown map cells')

def _project(robot, shared, localization=None):
    namespace = robot['namespace']

    def topic(name):
        return '/' + namespace + '/' + name

    frames = ['odom', 'base_footprint', 'base_link', 'base_scan', 'imu_link',
              'wheel_left_link', 'wheel_right_link', 'caster_back_link']
    localization = localization or {'source': 'amcl'}
    source = localization['source']
    localizer = 'ground_truth_localizer' if source == 'ground_truth' else 'amcl'
    lifecycle = [localizer, 'controller_server', 'planner_server', 'bt_navigator']
    offset = localization.get('map_from_world', dict(x=0., y=0., yaw=0.))
    spawn = robot['spawn']
    c, s = math.cos(offset['yaw']), math.sin(offset['yaw'])
    map_spawn = dict(x=offset['x'] + c*spawn['x'] - s*spawn['y'],
                     y=offset['y'] + s*spawn['x'] + c*spawn['y'],
                     yaw=math.atan2(math.sin(offset['yaw']+spawn['yaw']),
                                    math.cos(offset['yaw']+spawn['yaw'])))
    return dict(robot, projected={
        'localization': dict(source=source, node=localizer),
        'frames': dict([(name, namespace + '/' + name) for name in frames],
                       map=shared['map_frame']),
        'topics': {name: topic(name) for name in (
            'scan', 'odom', 'cmd_vel', 'initialpose', 'amcl_pose', 'plan',
            'joint_states', 'robot_description', 'bond', 'ground_truth/odom',
            'localization_pose')},
        'shared_topics': {name: shared[name] for name in ('clock', 'map', 'tf', 'tf_static')},
        'actions': {name: topic(name) for name in (
            'navigate_to_pose', 'navigate_through_poses', 'follow_waypoints')},
        'lifecycle_services': {name: topic(name + '/get_state') for name in lifecycle},
    }, map_spawn=map_spawn)

def load_fleet_config(config_path, package_root, robot_count=None):
    """Return configured names; do not inspect or mutate the live ROS graph."""
    root = Path(package_root).resolve()
    config_path = Path(config_path).resolve()
    document = _mapping(_yaml(config_path), ['schema_version', 'stage', 'fleet', 'robots'],
                        'configuration')
    if type(document['schema_version']) is not int or document['schema_version'] != 1:
        raise ConfigError('schema_version must be integer 1')
    if document['stage'] not in ('configuration_only', 'runtime_enabled'):
        raise ConfigError('stage must be configuration_only or runtime_enabled')
    # fleet giữ dữ liệu dùng chung; robots bên dưới giữ ID/namespace/entity/pose riêng.
    fleet_fields = ['ros_distro', 'simulator', 'model', 'use_sim_time', 'world', 'map',
                    'nav2_params', 'spawn_clearance_radius', 'shared', 'udp']
    # Thiếu khóa mới vẫn hiểu là AMCL để giữ tương thích các cấu hình đã lưu.
    fleet = dict(_mapping(document['fleet'], fleet_fields, 'fleet', optional=('localization',)))
    local = _mapping(fleet.get('localization', dict(
        source='amcl', publish_rate=30., map_from_world=dict(x=0., y=0., yaw=0.))),
        ['source', 'publish_rate', 'map_from_world'], 'fleet.localization')
    if local['source'] not in ('amcl', 'ground_truth'):
        raise ConfigError('localization.source must be amcl or ground_truth')
    rate = _number(local['publish_rate'], 'localization.publish_rate', positive=True)
    if not 10 <= rate <= 100:
        raise ConfigError('localization.publish_rate must be between 10 and 100 Hz')
    offset = _mapping(local['map_from_world'], ['x', 'y', 'yaw'], 'map_from_world')
    for key, value in offset.items():
        _number(value, 'map_from_world.' + key)
    if abs(offset['yaw']) > math.pi:
        raise ConfigError('map_from_world.yaw must be between -pi and pi')
    fleet['localization'] = dict(local)
    for key, expected in [('ros_distro', 'humble'), ('simulator', 'gazebo_classic'),
                          ('model', 'burger'), ('use_sim_time', True)]:
        if type(fleet[key]) is not type(expected) or fleet[key] != expected:
            raise ConfigError('fleet.{} must be {!r}'.format(key, expected))
    radius = _number(fleet['spawn_clearance_radius'], 'spawn_clearance_radius', positive=True)
    if not 0.15 <= radius <= 1.0:
        raise ConfigError('Burger spawn_clearance_radius must be between 0.15 and 1.0 m')
    shared = _mapping(fleet['shared'], ['clock', 'map', 'tf', 'tf_static', 'map_frame'], 'shared')
    expected = dict(clock='/clock', map='/map', tf='/tf', tf_static='/tf_static', map_frame='map')
    if shared != expected:
        raise ConfigError('Shared names must be ' + repr(expected))
    # Một địa chỉ/cổng UDP phục vụ cả đội; gói lệnh sẽ chọn robot theo robot_id.
    udp = _mapping(fleet['udp'], ['transport', 'bind_host', 'bind_port'], 'udp')
    if udp['transport'] != 'udp':
        raise ConfigError('udp.transport must be udp')
    if not isinstance(udp['bind_host'], str):
        raise ConfigError('udp.bind_host must be an IPv4 address string')
    try:
        ipaddress.IPv4Address(udp['bind_host'])
    except (ipaddress.AddressValueError, TypeError) as exc:
        raise ConfigError('udp.bind_host must be an IPv4 address') from exc
    if type(udp['bind_port']) is not int or not 1 <= udp['bind_port'] <= 65535:
        raise ConfigError('udp.bind_port must be an integer from 1 to 65535')
    files = {key: _relative_file(root, fleet[key], 'fleet.' + key)
             for key in ('world', 'map', 'nav2_params')}
    if not isinstance(document['robots'], list) or not 1 <= len(document['robots']) <= 32:
        raise ConfigError('robots must contain 1..32 robot mappings')
    # ID chọn robot trong ứng dụng; namespace chọn endpoint ROS; entity chọn mẫu Gazebo.
    # Ba loại tên đều phải duy nhất để tránh gửi lệnh hoặc đọc cảm biến nhầm robot.
    robots, seen = [], {key: set() for key in ('id', 'namespace', 'gazebo_entity')}
    for index, robot in enumerate(document['robots']):
        where = 'robots[{}]'.format(index)
        _mapping(robot, ['id', 'namespace', 'gazebo_entity', 'enabled', 'spawn'], where)
        for key in seen:
            value = _name(robot[key], where + '.' + key, namespace=key == 'namespace')
            if value in seen[key]:
                raise ConfigError('Duplicate ' + key + ': ' + value)
            if key == 'namespace' and any(
                    value.startswith(other + '/') or other.startswith(value + '/')
                    for other in seen[key]):
                raise ConfigError('Robot namespaces must not be nested: ' + value)
            seen[key].add(value)
        if type(robot['enabled']) is not bool:
            raise ConfigError(where + '.enabled must be a boolean')
        spawn = _mapping(robot['spawn'], ['x', 'y', 'yaw'], where + '.spawn')
        for key, value in spawn.items():
            _number(value, where + '.spawn.' + key)
        if abs(spawn['yaw']) > math.pi:
            raise ConfigError(where + '.spawn.yaw must be radians between -pi and pi')
        robots.append(robot)
    # Tùy chọn phiên factory: catalog có 5 xe nhưng chỉ bật N xe đầu tiên.
    # Không ghi ngược YAML, nên chạy thử 5 xe không đổi mặc định của lần chạy sau.
    if robot_count not in (None, ''):
        if type(robot_count) not in (str, int) or str(robot_count) not in ('3', '4', '5'):
            raise ConfigError('robot_count must be 3, 4 or 5')
        if Path(files['world']).name != 'factory.world':
            raise ConfigError('robot_count is only supported by layout factory')
        count = int(robot_count)
        if len(robots) < count:
            raise ConfigError('robot_count exceeds the configured robot catalog')
        robots = [dict(robot, enabled=index < count) for index, robot in enumerate(robots)]
    if not any(robot['enabled'] for robot in robots):
        raise ConfigError('At least one robot must be enabled')
    # So với cả world vật lý lẫn map điều hướng để phát hiện vị trí spawn không hợp lệ.
    obstacles, world_names = _world_obstacles(files['world'])
    raster = _map(root, files['map'])
    for robot in robots:
        if robot['gazebo_entity'] in world_names:
            raise ConfigError('gazebo_entity already exists in world: ' + robot['gazebo_entity'])
        x, y = robot['spawn']['x'], robot['spawn']['y']
        for obstacle in obstacles:
            pose = obstacle['pose']
            if obstacle['kind'] == 'box':
                touches = _touches_box(x, y, radius, pose, *obstacle['size'][:2])
            else:
                touches = math.hypot(x - pose[0], y - pose[1]) <= radius + obstacle['radius']
            if touches:
                raise ConfigError(robot['id'] + ': spawn disk touches ' + obstacle['name'])
        map_robot = dict(robot, spawn=_project(robot, shared, local)['map_spawn'])
        _check_map_spawn(raster, map_robot, radius)
    # Robot đang bật phải đủ xa nhau ngay khi sinh ra, tránh chồng thân trong Gazebo.
    enabled = [robot for robot in robots if robot['enabled']]
    for index, robot in enumerate(enabled):
        for other in enabled[index + 1:]:
            if math.hypot(robot['spawn']['x'] - other['spawn']['x'],
                          robot['spawn']['y'] - other['spawn']['y']) <= 2 * radius:
                raise ConfigError('Enabled spawn disks overlap: {} and {}'.format(
                    robot['id'], other['id']))
    # Spawn đặt robot trong Gazebo; AMCL vẫn cần initialpose để định vị trên map.
    notes = [
        'Configured names must be checked against the live ROS graph during acceptance.',
        'Spawn checks are static and conservative; validate dynamics and TF in Gazebo.',
        ('Ground truth initializes automatically from stamped Gazebo poses.'
         if local['source'] == 'ground_truth' else 'Spawn pose does not initialize AMCL.'),
    ]
    if document['stage'] == 'configuration_only':
        notes.insert(0, 'Configuration-only stage; warehouse_fleet runtime requires '
                     'runtime_enabled.')
    else:
        notes.insert(0, 'warehouse_fleet creates an independent namespaced runtime per enabled '
                     'robot; live sensor/TF/navigation checks remain necessary.')
    return {'schema_version': 1, 'stage': document['stage'], 'package_root': str(root),
            'config': str(config_path), 'fleet': fleet,
            'source_files': dict({key: str(value) for key, value in files.items()},
                                 map_image=raster['image']),
            'robots': [_project(robot, shared, local) for robot in robots],
            'enabled_count': len(enabled), 'static_obstacle_count': len(obstacles),
            'warnings': notes,
            }

def _default_root():
    source = Path(__file__).resolve().parents[3]
    if (source / 'factory/config/robots.yaml').is_file():
        return source
    try:
        from ament_index_python.packages import get_package_share_directory
        return Path(get_package_share_directory('warehouse_sim'))
    except (ImportError, LookupError) as exc:
        raise ConfigError('Cannot locate warehouse_sim; supply --package-root') from exc

def main(argv=None):
    """Validate configuration and baseline, reporting errors with a nonzero exit code."""
    parser = argparse.ArgumentParser(
        description='Check fleet configuration; no ROS mutation')
    parser.add_argument('--robot-count', choices=['3', '4', '5'])
    parser.add_argument('--package-root', type=Path)
    parser.add_argument('--config', type=Path)
    parser.add_argument('--layout', choices=['current', 'regular', 'factory'])
    parser.add_argument('--json', action='store_true', help='Emit one JSON object to stdout')
    parser.add_argument('--skip-baseline', action='store_true', help='Check fleet YAML only')
    parser.add_argument('--snapshots-only', action='store_true',
                        help='Verify baseline snapshots without comparing live source files')
    parser.add_argument('--baseline-root', action='append', default=[], metavar='KEY=PATH',
                        help='Relocate a root used by the baseline source checks')
    args = parser.parse_args(argv)
    try:
        root = (args.package_root or _default_root()).resolve()
        pass
        if args.layout:
            chosen, _, info = select(root, args.layout, str(args.config or ''))
            result = load_fleet_config(chosen, root, robot_count=args.robot_count)
            result['layout'] = info
        else:
            result = load_fleet_config(args.config or root / 'factory/config/robots.yaml', root, robot_count=args.robot_count)
        # Baseline chỉ so nội dung tệp với bản đã lưu, không cấu hình node đang chạy.
        if not args.skip_baseline:
            overrides = {}
            for entry in args.baseline_root:
                key, separator, value = entry.partition('=')
                if not separator or not key or not value or key in overrides:
                    raise ConfigError('--baseline-root requires a unique KEY=PATH')
                overrides[key] = Path(value).resolve()
            baseline = importlib.import_module('warehouse_sim.baseline')
            result['baseline'] = baseline.check_baseline(
                root / 'legacy/resources/config/baseline_single_robot.json', root_overrides=overrides,
                check_sources=not args.snapshots_only)
            if not result['baseline']['ok']:
                raise ConfigError('Baseline verification failed: ' +
                                  '; '.join(result['baseline']['errors']))
        result['ok'] = True
    except (ConfigError, OSError, ImportError) as exc:
        result = {'ok': False, 'errors': [str(exc)]}
    # --json phục vụ công cụ tự động; chế độ còn lại in tên dự kiến cho người đọc.
    if args.json:
        print(json.dumps(result, ensure_ascii=False, allow_nan=False, indent=2))
    elif not result['ok']:
        for error in result['errors']:
            print('ERROR: ' + error, file=sys.stderr)
    else:
        print('Fleet configuration PASS (stage={}; configured names, not live ROS).'.format(
            result['stage']))
        print('Enabled robots: {}'.format(result['enabled_count']))
        for robot in result['robots']:
            print('{} [{}] namespace=/{} entity={} spawn={}'.format(
                robot['id'], 'enabled' if robot['enabled'] else 'disabled',
                robot['namespace'], robot['gazebo_entity'], robot['spawn']))
            for kind in ('frames', 'topics', 'shared_topics', 'actions', 'lifecycle_services'):
                names = json.dumps(robot['projected'][kind], sort_keys=True)
                print('  {}: {}'.format(kind, names))
        if 'baseline' in result:
            print('Baseline PASS: {} files checked'.format(result['baseline']['checked_files']))
            for warning in result['baseline'].get('warnings', []):
                print('WARNING: ' + warning)
        for warning in result['warnings']:
            print('NOTE: ' + warning)
    return 0 if result['ok'] else 1
