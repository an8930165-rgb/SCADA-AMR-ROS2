"""Biểu diễn các robot còn lại thành vật cản trong scan/costmap, có đánh dấu và xóa theo dữ liệu mới."""

# CÁCH ĐỌC CHO NGƯỜI MỚI
# 1. Đọc lớp/hàm chính để biết đầu vào và trạng thái được lưu.
# 2. Đọc các callback/tick để theo dõi dữ liệu và quyết định.
# 3. Đọc nhánh chờ/lỗi cuối cùng; tọa độ dùng mét, góc ROS dùng radian.

# 1. Phụ thuộc và kiểu dữ liệu.
from collections import OrderedDict
from numbers import Real
from array import array
import copy
import json
from functools import lru_cache
import math
import re
import time

# 2. Luồng xử lý và các khối chức năng.
try:
    import rclpy
    from rclpy.clock import Clock
    from rclpy.clock import ClockType
    from rclpy.duration import Duration
    from rclpy.executors import ExternalShutdownException
    from rclpy.node import Node
    from rclpy.qos import DurabilityPolicy
    from rclpy.qos import QoSProfile
    from rclpy.qos import ReliabilityPolicy
    from rclpy.time import Time
    from nav_msgs.msg import OccupancyGrid as OccupancyGridMessage
    from rosgraph_msgs.msg import Clock as ClockMessage
    from sensor_msgs.msg import LaserScan
    from std_msgs.msg import String
    from tf2_ros import Buffer
    from tf2_ros import TransformException
    from tf2_ros import TransformListener
except ImportError:
    # Hàm hình học bên dưới vẫn kiểm thử được trên máy chưa cài ROS.
    rclpy, Node = None, object

PEER_MARK_RANGE = 10.

def _finite_number(value, name, minimum=None, maximum=None):
    if isinstance(value, bool) or not isinstance(value, Real):
        raise ValueError(name + ' must be a finite number within its limits')
    try:
        number = float(value)
    except (ValueError, OverflowError) as exc:
        raise ValueError(name + ' must be a finite number within its limits') from exc
    if (not math.isfinite(number) or minimum is not None and number < minimum
            or maximum is not None and number > maximum):
        raise ValueError(name + ' must be a finite number within its limits')
    return number

def _pose(value, name):
    if not isinstance(value, (tuple, list)) or len(value) != 3:
        raise ValueError(name + ' must contain x, y, yaw')
    return tuple(_finite_number(item, name, -1e6, 1e6) for item in value)

@lru_cache(maxsize=8)
def _ray_directions(count):
    increment = 2 * math.pi / count
    return tuple((math.cos(-math.pi + index * increment),
                  math.sin(-math.pi + index * increment)) for index in range(count))

def peer_scan_ranges(own_pose, peer_poses, radius, count=720, range_max=12.):
    """
    Return nearest ray-circle distances in the owner's body frame.

    Poses are (x, y, yaw) in the shared map. The caller excludes the owner from
    peer_poses. Angles start at -pi and increase by 2*pi/count. Infinite values
    clear a previous peer out to range_max; finite marks stop at 10 metres.
    """
    own_x, own_y, own_yaw = _pose(own_pose, 'own_pose')
    range_max = _finite_number(range_max, 'range_max', .01, 1000.)
    radius = _finite_number(radius, 'radius', .001, range_max)
    if isinstance(count, bool) or not isinstance(count, int) or not 4 <= count <= 8192:
        raise ValueError('count must be an integer in 4..8192')
    if not isinstance(peer_poses, (tuple, list)) or len(peer_poses) > 32:
        raise ValueError('peer_poses must contain at most 32 poses')
    peers = [_pose(value, 'peer_pose') for value in peer_poses]
    result = [math.inf] * count
    c, s = math.cos(own_yaw), math.sin(own_yaw)
    radius_sq = radius * radius
    mark_range = min(PEER_MARK_RANGE, range_max)
    directions = _ray_directions(count)
    for peer_x, peer_y, _ in peers:
        dx, dy = peer_x - own_x, peer_y - own_y
        # Quay tâm robot khác từ hệ map sang hệ base_footprint của robot đang nhìn.
        cx, cy = c * dx + s * dy, -s * dx + c * dy
        distance_sq = cx * cx + cy * cy
        if distance_sq <= radius_sq:
            # Tâm cảm biến đã ở trong thân robot khác: mọi tia báo khoảng cách 0.
            return [0.] * count
        if math.sqrt(distance_sq) - radius > mark_range:
            continue
        for index, (ray_x, ray_y) in enumerate(directions):
            along = cx * ray_x + cy * ray_y
            if along < 0:
                continue
            perpendicular_sq = max(0., distance_sq - along * along)
            if perpendicular_sq > radius_sq + 1e-12:
                continue
            nearest = along - math.sqrt(max(0., radius_sq - perpendicular_sq))
            if 0 <= nearest <= mark_range and nearest < result[index]:
                result[index] = nearest
    return result

def peer_costmap_data(grid, peer_poses, radii, *, packed=False):
    """Vẽ thân peer; packed=True trả mảng int8 để ROS đóng gói nhanh."""
    if (grid.width < 1 or grid.height < 1 or grid.width * grid.height > 1000000
            or len(peer_poses) != len(radii) or len(peer_poses) > 32):
        raise ValueError('peer grid dimensions or bodies are invalid')
    # -1 nghĩa là lớp peer không đưa thông tin tại ô này; không biến vùng chưa
    # biết của map tĩnh thành ô trống. Mỗi snapshot bắt đầu lại từ đầu nên thân
    # peer cũ không còn trong dữ liệu sau khi robot đã chuyển sang vị trí mới.
    # Setter OccupancyGrid.data kiểm từng phần tử Python khi nhận list lớn.
    # Mảng int8 có cùng dữ liệu nhưng được ROS nhận trực tiếp; giữ list làm
    # mặc định để các công cụ/hàm kiểm tra cũ không đổi kiểu kết quả.
    size = grid.width * grid.height
    data = array('b', [-1]) * size if packed else [-1] * size
    resolution = grid.resolution
    for pose, radius in zip(peer_poses, radii):
        x, y, _ = _pose(pose, 'peer_pose')
        radius = _finite_number(radius, 'peer radius', .001, 2.)
        x, y = grid._local((x, y))
        low_x = max(0, math.floor((x - radius) / resolution))
        high_x = min(grid.width - 1, math.floor((x + radius) / resolution))
        low_y = max(0, math.floor((y - radius) / resolution))
        high_y = min(grid.height - 1, math.floor((y + radius) / resolution))
        for row in range(low_y, high_y + 1):
            dy = max(row * resolution - y, 0., y - (row + 1) * resolution)
            for column in range(low_x, high_x + 1):
                dx = max(column * resolution - x, 0., x - (column + 1) * resolution)
                if dx * dx + dy * dy <= radius * radius + 1e-12:
                    data[row * grid.width + column] = 100
    return data

def filter_peer_returns(ranges, angle_min, angle_increment, sensor_pose, peers, radius):
    """Replace only finite lidar endpoints inside trustworthy peer footprints."""
    sensor_x, sensor_y, sensor_yaw = _pose(sensor_pose, 'sensor pose')
    angle_min = _finite_number(angle_min, 'angle_min', -1e6, 1e6)
    angle_increment = _finite_number(angle_increment, 'angle_increment', -1e6, 1e6)
    radius = _finite_number(radius, 'filter radius', .001, 2.)
    if len(ranges) > 8192 or len(peers) > 32:
        raise ValueError('lidar/peer count exceeds limits')
    centers = [_pose(peer, 'peer_pose')[:2] for peer in peers]
    result = list(ranges)
    for index, value in enumerate(ranges):
        if not math.isfinite(value) or value <= 0:
            continue
        angle = sensor_yaw + angle_min + index * angle_increment
        x, y = sensor_x + value * math.cos(angle), sensor_y + value * math.sin(angle)
        if any((x - px)**2 + (y - py)**2 <= radius * radius
               for px, py in centers):
            # NaN bỏ cả đánh dấu lẫn ray clearing của tia này. Dùng +inf sẽ làm
            # costmap hiểu phía sau robot đang che tia cũng là vùng đã thấy trống.
            result[index] = math.nan
    return result

def _transform_pose(transform):
    q = transform.transform.rotation
    yaw = math.atan2(2 * (q.w * q.z + q.x * q.y),
                     1 - 2 * (q.y * q.y + q.z * q.z))
    p = transform.transform.translation
    return _pose((p.x, p.y, yaw), 'TF pose')

def _robot_specs(payload):
    try:
        values = json.loads(payload)
    except (TypeError, ValueError) as exc:
        raise ValueError('robots_json must contain JSON robot objects') from exc
    if not isinstance(values, list) or not 1 <= len(values) <= 32:
        raise ValueError('robots_json must contain 1..32 robot objects')
    ids, namespaces, result = set(), set(), []
    for value in values:
        if not isinstance(value, dict) or set(value) != {'id', 'namespace'}:
            raise ValueError('each peer robot must contain id and namespace')
        ident, namespace = value['id'], value['namespace']
        if (not isinstance(ident, str) or len(ident) > 64
                or re.fullmatch(r'[A-Za-z][A-Za-z0-9_]*', ident) is None or ident in ids):
            raise ValueError('peer robot ids must be unique valid names')
        if not isinstance(namespace, str):
            raise ValueError('peer namespaces must be strings')
        namespace = namespace.strip('/')
        tokens = namespace.split('/')
        if (not namespace or len(namespace) > 200 or namespace in namespaces
                or any(re.fullmatch(r'[A-Za-z_][A-Za-z0-9_]*', token) is None
                       or '__' in token for token in tokens)
                or any(namespace.startswith(other + '/') or other.startswith(namespace + '/')
                       for other in namespaces)):
            raise ValueError('peer namespaces must be unique, valid and not nested')
        ids.add(ident)
        namespaces.add(namespace)
        result.append(dict(id=ident, namespace=namespace,
                           frame=namespace + '/base_footprint',
                           topic='/' + namespace + '/peer_scan',
                           costmap_topic='/' + namespace + '/peer_costmap',
                           scan_topic='/' + namespace + '/scan',
                           filtered_scan_topic='/' + namespace + '/scan_costmap'))
    return result

class FleetPeerObstacles(Node):
    """Publish each robot's peers in its own frame using fresh map TF."""

    # KHỞI TẠO: chuẩn bị dữ liệu, subscription/client/timer cần dùng; đọc phần này trước để biết đối tượng giữ những trạng thái nào.
    def __init__(self):
        if rclpy is None:
            raise RuntimeError('FleetPeerObstacles requires the ROS 2 environment')
        super().__init__('fleet_peer_obstacles')
        self.declare_parameter('robots_json', '[]')
        self.declare_parameter('radius', .18)
        self.declare_parameter('publish_hz', 10.)
        self.declare_parameter('snapshot_hz', 5.)
        self.declare_parameter('tf_freshness', .5)
        self.declare_parameter('stale_radius_growth', .15)
        self.declare_parameter('max_stale_expansion', .30)
        self.declare_parameter('map_path', '')
        self.declare_parameter('flow_global', False)
        self.declare_parameter('lidar_filter_padding', .025)
        self.robots = _robot_specs(self.get_parameter('robots_json').value)
        self.radius = _finite_number(self.get_parameter('radius').value, 'radius', .05, 1.)
        hz = _finite_number(self.get_parameter('publish_hz').value, 'publish_hz', 1., 30.)
        self._scan_period = 1 / hz
        snapshot_hz = _finite_number(
            self.get_parameter('snapshot_hz').value, 'snapshot_hz', 1., 30.)
        self._snapshot_period, self._grid_published_at = 1 / snapshot_hz, {}
        self.freshness = _finite_number(
            self.get_parameter('tf_freshness').value, 'tf_freshness', .05, 1.)
        self.growth = _finite_number(
            self.get_parameter('stale_radius_growth').value, 'stale_radius_growth', 0., 1.)
        self.max_expansion = _finite_number(
            self.get_parameter('max_stale_expansion').value, 'max_stale_expansion', 0., 1.)
        self._cache = {}
        self._pending_scans, self._next_scans, self._scan_tf_cache = {}, {}, OrderedDict()
        self._pending_received, self._next_received, self._scan_input_stamps = {}, {}, {}
        self._scan_states = {}
        map_path = self.get_parameter('map_path').value
        if not isinstance(map_path, str):
            raise ValueError('map_path must be a YAML path or empty string')
        self._grid = OccupancyGrid.load(map_path, radius=0.) if map_path else None
        if self._grid is not None and self._grid.width * self._grid.height > 1000000:
            raise ValueError('peer map exceeds one million cells')
        self.filter_padding = _finite_number(
            self.get_parameter('lidar_filter_padding').value, 'lidar_filter_padding', 0., .1)
        self._clock_stamp = self._clock_advanced_at = None
        self._buffer = Buffer(cache_time=Duration(seconds=3.))
        self._listener = TransformListener(self._buffer, self)
        qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT)
        self._peer_publishers = {
            robot['id']: self.create_publisher(LaserScan, robot['topic'], qos)
            for robot in self.robots}
        self._costmap_publishers, self._scan_publishers = {}, {}
        self._global_publishers, self._flow_subscriptions = {}, []
        self._flow_received, self._flow_epochs, self._retired_flow_epochs = {}, {}, {}
        self._flow_global = self.get_parameter('flow_global').value
        if type(self._flow_global) is not bool:
            raise ValueError('flow_global must be boolean')
        self._diagnostic_publishers, self._scan_subscriptions = {}, []
        if self._grid is not None:
            map_qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                                 durability=DurabilityPolicy.TRANSIENT_LOCAL)
            for robot in self.robots:
                ident = robot['id']
                self._costmap_publishers[ident] = self.create_publisher(
                    OccupancyGridMessage, robot['costmap_topic'], map_qos)
                if self._flow_global:
                    self._global_publishers[ident] = self.create_publisher(
                        OccupancyGridMessage, '/'+robot['namespace']+'/global_peer_costmap', map_qos)
                    self._flow_subscriptions.append(self.create_subscription(
                        String, '/'+robot['namespace']+'/traffic_permit',
                        lambda msg, key=ident: self._on_flow(key, msg), 1))
                self._scan_publishers[ident] = self.create_publisher(
                    LaserScan, robot['filtered_scan_topic'], qos)
                self._diagnostic_publishers[ident] = self.create_publisher(
                    String, '/' + robot['namespace'] + '/peer_obstacle_state', 1)
                self._scan_subscriptions.append(self.create_subscription(
                    LaserScan, robot['scan_topic'],
                    lambda message, owner=robot: self._on_scan(owner, message), qos))
                self._scan_states[ident] = dict(
                    status='initializing', source_at=None, filtered_at=None, diagnostic_at=None)
        self._clock_subscription = self.create_subscription(
            ClockMessage, '/clock', self._on_clock, qos)
        self._steady = Clock(clock_type=ClockType.STEADY_TIME)
        self._timer = self.create_timer(self._scan_period, self._tick, clock=self._steady)

    # NHẬN CLOCK: cập nhật thời gian Gazebo và xử lý đổi phiên/quay ngược đồng hồ mô phỏng.
    def _on_clock(self, message):
        stamp = message.clock.sec * 10**9 + message.clock.nanosec
        if self._clock_stamp is not None and stamp < self._clock_stamp:
            # Khi reset mô phỏng, không dùng vị trí robot của lần chạy trước để xóa costmap.
            self._cache.clear()
            getattr(self, '_flow_received', {}).clear()
            self._buffer.clear()
            self._pending_scans.clear()
            self._next_scans.clear()
            self._pending_received.clear()
            self._next_received.clear()
            self._scan_input_stamps.clear()
            self._scan_tf_cache.clear()
            getattr(self, '_grid_published_at', {}).clear()
            for state in self._scan_states.values():
                state.update(status='clock_reset', source_at=None, filtered_at=None)
        if stamp != self._clock_stamp:
            self._clock_stamp, self._clock_advanced_at = stamp, time.monotonic()

    def _observe_pose(self, robot, now):
        try:
            transform = self._buffer.lookup_transform(
                'map', robot['frame'], Time(), timeout=Duration())
            stamp = transform.header.stamp.sec * 10**9 + transform.header.stamp.nanosec
            if abs(self._clock_stamp - stamp) / 1e9 > self.freshness:
                return False
            pose = _transform_pose(transform)
            previous = self._cache.get(robot['id'])
            seen_at = previous['seen_at'] if previous and previous['stamp'] == stamp else now
            self._cache[robot['id']] = dict(pose=pose, stamp=stamp, seen_at=seen_at)
            return True
        except (TransformException, ValueError):
            return False

    # NHẬN SCAN: tiếp nhận dữ liệu cảm biến và kiểm tra thời điểm/nguồn trước khi dùng cho vật cản.
    def _on_scan(self, owner, message):
        ident = owner['id']
        now = time.monotonic()
        stamp = message.header.stamp.sec * 10**9 + message.header.stamp.nanosec
        # Gói lặp hoặc đến muộn không làm mới tuổi nguồn và không thay scan
        # kế tiếp bằng một mẫu cũ hơn. Mỗi scan có thời gian nhận riêng.
        if stamp <= self._scan_input_stamps.get(ident, 0):
            return
        self._scan_input_stamps[ident] = stamp
        if ident in self._pending_scans:
            # Giữ scan đang đợi TF, chỉ nhớ thêm scan mới nhất. Nếu liên tục
            # ghi đè scan đang đợi, TF chậm hơn chu kỳ lidar sẽ gây starvation.
            self._next_scans[ident] = message
            self._next_received[ident] = now
        else:
            self._pending_scans[ident] = message
            self._pending_received[ident] = now
        self._scan_states[ident]['source_at'] = now
        self._try_filtered_scan(owner, now)

    def _pose_at_scan(self, frame, message):
        stamp = message.header.stamp
        key = (stamp.sec, stamp.nanosec, frame)
        if key in self._scan_tf_cache:
            self._scan_tf_cache.move_to_end(key)
            return self._scan_tf_cache[key]
        transform = self._buffer.lookup_transform(
            'map', frame, Time.from_msg(stamp), timeout=Duration())
        # lookup ở đúng timestamp phải trả về phép biến đổi của thời điểm đó,
        # không thay bằng TF mới nhất rồi lọc nhầm robot đang chuyển động.
        actual = transform.header.stamp.sec * 10**9 + transform.header.stamp.nanosec
        requested = stamp.sec * 10**9 + stamp.nanosec
        if actual and abs(actual - requested) > 1000000:
            raise ValueError('scan TF timestamp mismatch')
        pose = _transform_pose(transform)
        self._scan_tf_cache[key] = pose
        if len(self._scan_tf_cache) > 128:
            self._scan_tf_cache.popitem(last=False)
        return pose

    def _finish_pending_scan(self, ident):
        self._pending_scans.pop(ident, None)
        self._pending_received.pop(ident, None)
        message = self._next_scans.pop(ident, None)
        received = self._next_received.pop(ident, None)
        if message is not None:
            self._pending_scans[ident] = message
            self._pending_received[ident] = received

    def _try_filtered_scan(self, owner, now):
        ident = owner['id']
        message = self._pending_scans.get(ident)
        if message is None:
            return
        state = self._scan_states[ident]
        if (self._clock_stamp is None or self._clock_advanced_at is None
                or now - self._clock_advanced_at > self.freshness):
            state['status'] = 'clock_stale'
            return
        stamp = message.header.stamp.sec * 10**9 + message.header.stamp.nanosec
        if (not message.header.frame_id or stamp <= 0
                or abs(self._clock_stamp - stamp) / 1e9 > self.freshness
                or now - self._pending_received[ident] > self.freshness):
            state['status'] = 'stale_scan'
            self._finish_pending_scan(ident)
            # Thử ngay mẫu kế tiếp còn mới; không mất thêm một nhịp timer.
            if ident in self._pending_scans:
                self._try_filtered_scan(owner, now)
            return
        try:
            sensor = self._pose_at_scan(message.header.frame_id, message)
            peers = [self._pose_at_scan(peer['frame'], message)
                     for peer in self.robots if peer['id'] != ident]
            filtered = copy.copy(message)
            filtered.ranges = filter_peer_returns(
                message.ranges, message.angle_min, message.angle_increment,
                sensor, peers, self.radius + self.filter_padding)
        except TransformException:
            # TF thường đến sau scan vài mili giây: giữ đúng một scan gần nhất
            # và thử lại ở nhịp timer. Không gửi scan thô rồi tạo dấu peer cũ.
            state['status'] = 'waiting_tf'
            return
        except (ValueError, TypeError, OverflowError):
            state['status'] = 'invalid_scan'
            self._finish_pending_scan(ident)
            return
        self._scan_publishers[ident].publish(filtered)
        state.update(status='filtered', filtered_at=now)
        self._finish_pending_scan(ident)

    def _on_flow(self, owner, message):
        try:
            value = json.loads(message.data)
            epoch, rows = value['epoch'], value.get('flow', [])
            if (not isinstance(epoch, str) or not re.fullmatch('[0-9a-f]{32}', epoch)
                    or not isinstance(rows, list) or len(rows) > len(self.robots)):
                return
            retired = self._retired_flow_epochs.setdefault(owner, set())
            if epoch in retired:
                return
            old = self._flow_epochs.get(owner)
            if old is not None and old != epoch:
                retired.add(old)
            self._flow_epochs[owner] = epoch
            known = {r['id'] for r in self.robots}
            accepted = []
            for row in rows:
                if (not isinstance(row, dict) or row.get('peer') not in known or row['peer'] == owner
                        or row.get('role') not in ('leader','follower','parallel')):
                    continue
                velocity = _finite_number(row['velocity'], 'velocity', 0., .3)
                position = tuple(row['position'])
                if len(position) != 2:
                    continue
                position = tuple(_finite_number(x, 'position', -10000., 10000.) for x in position)
                # Hợp đồng dựa trên ý định chuyến còn hiệu lực, kể cả khi
                # leader đang chờ planner. Local/gate giữ thân và chặn xe sau
                # nếu leader chưa tiến; nhờ vậy path đầu không vòng tránh giả.
                accepted.append((row['peer'], position))
            self._flow_received[owner] = (time.monotonic(), accepted)
        except (ValueError, TypeError, KeyError):
            self._flow_received.pop(owner, None)

    def _flow_excluded(self, owner, now):
        cached = getattr(self, '_flow_received', {}).get(owner)
        if cached is None or now-cached[0] > .35:
            return set()
        result = set()
        for key, position in cached[1]:
            body = self._cache.get(key)
            if (body is not None and now-body['seen_at'] <= self.freshness
                    and math.dist(body['pose'][:2], position) <= .15):
                result.add(key)
        return result

    def _publish_peer_grid(self, owner, peers, radii):
        grid = getattr(self, '_grid', None)
        if grid is None:
            return
        now = time.monotonic()
        published = getattr(self, '_grid_published_at', {})
        if now - published.get(owner['id'], -math.inf) < getattr(self, '_snapshot_period', 0.):
            return
        # Local costmap chạy 5 Hz, global 1 Hz: snapshot 5 Hz đủ cập nhật
        # thân peer, tránh gửi toàn lưới 10 Hz khi không có consumer cần.
        published[owner['id']] = now
        message = OccupancyGridMessage()
        message.header.frame_id = 'map'
        message.header.stamp.sec, message.header.stamp.nanosec = divmod(self._clock_stamp, 10**9)
        message.info.map_load_time = message.header.stamp
        message.info.resolution = grid.resolution
        message.info.width, message.info.height = grid.width, grid.height
        message.info.origin.position.x = float(grid.origin[0])
        message.info.origin.position.y = float(grid.origin[1])
        message.info.origin.orientation.z = math.sin(grid.origin[2] / 2)
        message.info.origin.orientation.w = math.cos(grid.origin[2] / 2)
        message.data = peer_costmap_data(grid, peers, radii, packed=True)
        self._costmap_publishers[owner['id']].publish(message)
        # Global lập đường qua chỗ peer sẽ rời đi; local/scan luôn giữ đủ thân.
        publisher = getattr(self, '_global_publishers', {}).get(owner['id'])
        if publisher is not None:
            excluded = self._flow_excluded(owner['id'], now)
            # Global chỉ cập nhật 1 Hz. Đổi loại peer được phát ngay để thu
            # ngoại lệ kịp thời; local/scan vẫn giữ nhịp cũ, không giảm an toàn.
            previous = getattr(self, '_global_grid_at', None)
            if previous is None:
                previous = self._global_grid_at = {}
            fingerprint = tuple(sorted(excluded))
            old = previous.get(owner['id'])
            if old and now-old[0] < 1. and old[1] == fingerprint:
                return
            previous[owner['id']] = (now, fingerprint)
            chosen = [(pose, radius) for pose, radius in zip(peers, radii)
                      if not any(math.dist(pose[:2], self._cache[key]['pose'][:2]) < .001 for key in excluded)]
            global_message = copy.deepcopy(message)
            global_message.data = peer_costmap_data(grid, [p for p, _ in chosen],
                                                    [r for _, r in chosen], packed=True)
            publisher.publish(global_message)

    def _publish_diagnostics(self, now, clock_fresh):
        for owner in self.robots:
            state = getattr(self, '_scan_states', {}).get(owner['id'])
            if state is None or (state['diagnostic_at'] is not None
                                 and now - state['diagnostic_at'] < 1.):
                continue
            pending = self._pending_scans.get(owner['id'])
            stamp = (pending.header.stamp.sec * 10**9 + pending.header.stamp.nanosec
                     if pending is not None else None)
            data = dict(scan_status=state['status'], clock_fresh=clock_fresh,
                        source_age_s=(None if state['source_at'] is None else
                                      round(now - state['source_at'], 3)),
                        filtered_age_s=(None if state['filtered_at'] is None else
                                        round(now - state['filtered_at'], 3)),
                        pending_age_s=(None if stamp is None or self._clock_stamp is None
                                       else round((self._clock_stamp - stamp) / 1e9, 3)),
                        stale_peers=[peer['id'] for peer in self.robots
                                     if peer['id'] != owner['id'] and (
                                         peer['id'] not in self._cache or
                                         now - self._cache[peer['id']]['seen_at']
                                         > self.freshness)])
            message = String()
            message.data = json.dumps(data, separators=(',', ':'), allow_nan=False)
            self._diagnostic_publishers[owner['id']].publish(message)
            state['diagnostic_at'] = now

    # VÒNG NỘI BỘ: xử lý một nhịp đã được lớp bên ngoài giới hạn tần số và kiểm soát lỗi.
    def _tick(self):
        now = time.monotonic()
        if (self._clock_stamp is None or self._clock_advanced_at is None
                or now - self._clock_advanced_at > self.freshness):
            self._publish_diagnostics(now, False)
            return
        for owner in self.robots:
            if getattr(self, '_grid', None) is not None:
                self._try_filtered_scan(owner, now)
        fresh = {robot['id']: self._observe_pose(robot, now) for robot in self.robots}
        # Chưa thấy đủ robot thì không giả định vùng chưa biết là trống. Sau khi
        # đã thấy, peer mất TF vẫn giữ hình tròn cũ và tăng biên an toàn có giới hạn.
        if len(self._cache) != len(self.robots):
            self._publish_diagnostics(now, True)
            return
        for owner in self.robots:
            if not fresh[owner['id']]:
                continue
            own_pose = self._cache[owner['id']]['pose']
            ranges = [math.inf] * 720
            peers, radii = [], []
            for peer in self.robots:
                if peer['id'] == owner['id']:
                    continue  # Cảm biến ảo luôn loại chính thân robot đang sở hữu nó.
                cached = self._cache[peer['id']]
                age = max(0., (self._clock_stamp - cached['stamp']) / 1e9 - self.freshness,
                          now - cached['seen_at'] - self.freshness)
                radius = self.radius + min(self.max_expansion, age * self.growth)
                peers.append(cached['pose'])
                radii.append(radius)
                peer_ranges = peer_scan_ranges(own_pose, [cached['pose']], radius)
                ranges = [min(old, new) for old, new in zip(ranges, peer_ranges)]
            scan = LaserScan()
            scan.header.frame_id = owner['frame']
            scan.header.stamp.sec, scan.header.stamp.nanosec = divmod(self._clock_stamp, 10**9)
            scan.angle_min = -math.pi
            scan.angle_increment = 2 * math.pi / 720
            scan.angle_max = scan.angle_min + 719 * scan.angle_increment
            scan.time_increment, scan.scan_time = 0., self._scan_period
            scan.range_min, scan.range_max = .01, 12.
            scan.ranges = [max(scan.range_min, value) for value in ranges]
            self._peer_publishers[owner['id']].publish(scan)
            self._publish_peer_grid(owner, peers, radii)
        self._publish_diagnostics(now, True)

def main(args=None):
    if rclpy is None:
        raise RuntimeError('Source ROS 2 before running fleet_peer_obstacles')
    rclpy.init(args=args)
    node = None
    try:
        node = FleetPeerObstacles()
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        if node is not None:
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()

# 3. Liên kết nội bộ sau định nghĩa để tránh vòng import.
from warehouse_udp_bridge.factory.traffic.validation import OccupancyGrid
