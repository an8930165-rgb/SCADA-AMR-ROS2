"""Node an toàn cục bộ: nhận vận tốc và permit, kiểm độ mới/hình học rồi mới chuyển tiếp; mất quyền phải dừng."""

# CÁCH ĐỌC CHO NGƯỜI MỚI
# 1. Đọc lớp/hàm chính để biết đầu vào và trạng thái được lưu.
# 2. Đọc các callback/tick để theo dõi dữ liệu và quyết định.
# 3. Đọc nhánh chờ/lỗi cuối cùng; tọa độ dùng mét, góc ROS dùng radian.

# 1. Phụ thuộc và kiểu dữ liệu.
from tf2_ros import Buffer
from rclpy.clock import ClockType
from rclpy.qos import DurabilityPolicy
from rclpy.duration import Duration
from rclpy.executors import ExternalShutdownException
from sensor_msgs.msg import LaserScan
from rclpy.node import Node
from rclpy.qos import QoSProfile
from rclpy.qos import ReliabilityPolicy
from std_msgs.msg import String
from rclpy.time import Time
from tf2_ros import TransformException
from tf2_ros import TransformListener
from geometry_msgs.msg import Twist
from rclpy.clock import Clock as clock_Clock
from collections import deque
import json
import math
from rosgraph_msgs.msg import Clock as msg_Clock
import rclpy
import time

# 2. Luồng xử lý và các khối chức năng.
class PermitWatchdog:
    """Pure bounded timeout and swept-motion guard, independently testable."""

    # Giấy phép có hạn 0,35 giây; phải được gateway phát đều để tiếp tục chạy.
    # KHỞI TẠO: chuẩn bị dữ liệu, subscription/client/timer cần dùng; đọc phần này trước để biết đối tượng giữ những trạng thái nào.
    def __init__(self, traffic_map, timeout=.35):
        self.map = traffic_map
        self.timeout = timeout
        self.traffic_factor = 1.
        self.received = None
        self.allowed = False
        self.resources = frozenset()
        self.epoch = None
        self.retired_epochs = set()
        self.path = ()
        self.reason = 'no_permission'
        self.escape = None
        self.escape_at = None
        self.escape_identity = None
        self.regions = None
        self.flow = []
        self.backup = None
        self.backup_at = None
        self.backup_identity = None

    # Nhận JSON quyền đi; epoch nhận diện lần chạy gateway và loại quyền cũ.
    # NHẬN YÊU CẦU: giải mã/kiểm tra dữ liệu đầu vào trước khi cập nhật trạng thái được giữ trong đối tượng.
    def receive(self, payload, now):
        """Malformed or false permits immediately revoke previous permission."""
        previous = self.allowed
        self.allowed = False
        try:
            value = json.loads(payload)
            spatial = self.map.policy == 'spatial_horizon'
            fields = {'allow', 'resources', 'epoch'}
            if spatial:
                fields |= {'mode', 'path', 'tolerance'}
            native = spatial and self.map.spatial.get('native_navigation', False)
            if native:
                fields |= {'sections', 'blocked_paths'}
                if self.map.spatial.get('simple_traffic'):
                    fields.add('traffic_control')
                if 'flow' in value:
                    fields.add('flow')
                if 'backup' in value:
                    fields.add('backup')
            if spatial and 'escape' in value:
                fields.add('escape')
            if (set(value) != fields
                    or type(value['allow']) is not bool
                    or not isinstance(value['epoch'], str) or len(value['epoch']) != 32
                    or any(c not in '0123456789abcdef' for c in value['epoch'])
                    or not isinstance(value['resources'], list)
                    or len(value['resources']) > len(self.map.zones)
                    or any(not isinstance(key, str) or key not in self.map.zones
                           for key in value['resources'])):
                return
            if spatial:
                path, tolerance = value.get('path'), value.get('tolerance')
                if (value.get('mode') != ('regions' if native else 'spatial') or not isinstance(path, list)
                        or len(path) > 256 or (value['allow'] and not path)
                        or type(tolerance) not in (int, float)
                        or tolerance != self.map.spatial['path_tolerance']
                        or any(not isinstance(point, (list, tuple)) or len(point) != 2
                               or any(type(v) not in (int, float) or not math.isfinite(v)
                                      or abs(v) > 10000 for v in point) for point in path)):
                    return
            regions = None
            if native:
                from warehouse_udp_bridge.factory.traffic.geometry import validate_region_permit
                regions = validate_region_permit(self.map, value)
            backup = value.get('backup')
            if backup is not None:
                from warehouse_udp_bridge.factory.traffic.recovery.backup import validate_permit
                backup = validate_permit(backup)
            escape = value.get('escape')
            if native and escape is not None and backup is not None:
                return
            if escape is not None:
                if native:
                    from warehouse_udp_bridge.factory.traffic.geometry import floor_escape_MAX_SPEED as MAX_SPEED
                    from warehouse_udp_bridge.factory.traffic.geometry import floor_escape_MAX_ANGULAR as MAX_ANGULAR
                    from warehouse_udp_bridge.factory.traffic.geometry import floor_escape_validate as floor_validate
                else:
                    from warehouse_udp_bridge.factory.traffic.geometry import padding_escape_MAX_SPEED as MAX_SPEED
                    from warehouse_udp_bridge.factory.traffic.geometry import padding_escape_MAX_ANGULAR as MAX_ANGULAR
                    from warehouse_udp_bridge.factory.traffic.geometry import padding_escape_validate as validate
                if (not isinstance(escape, dict) or
                        set(escape) != {'origin', 'target', 'linear', 'angular'} or
                        any(type(escape[k]) not in (int, float) or not math.isfinite(escape[k])
                            for k in ('linear', 'angular')) or
                        abs(escape['linear']) > MAX_SPEED or abs(escape['angular']) > MAX_ANGULAR):
                    return
                from warehouse_udp_bridge.factory.traffic.validation import _point
                origin, target = _point(escape['origin']), _point(escape['target'])
                if native:floor_validate(self.map, origin, target)
                else:validate(self.map, (origin, target), origin)
            if native and self.map.spatial.get('simple_traffic'):
                control = value['traffic_control']
                factors = {'RUN': 1., 'SLOW': .5, 'WAIT': 0.}
                if (not isinstance(control, dict) or set(control) != {'state', 'factor'}
                        or control['state'] not in factors
                        or type(control['factor']) not in (int, float)
                        or control['factor'] != factors[control['state']]):
                    return
            # Gói đến trễ thuộc gateway cũ không được phục hồi quyền sau khi gateway mới xuất hiện.
            if value['epoch'] in self.retired_epochs:
                self.allowed = previous
                return
            if self.epoch is not None and value['epoch'] != self.epoch:
                self.retired_epochs.add(self.epoch)
            identity = ((value['epoch'], tuple(escape['origin']), tuple(escape['target']))
                        if escape else None)
            if identity is not None and identity != self.escape_identity:
                # Native phải chờ Nav2 dừng trước khi được tự thoát. Gói đứng
                # yên ban đầu không tiêu hao thời gian chuyển động giới hạn.
                self.escape_at = None if native else now
            if (identity is not None and self.escape_at is None and
                    (abs(escape['linear']) > 1e-9 or abs(escape['angular']) > 1e-9)):
                self.escape_at = now
            self.escape_identity, self.escape = identity, escape
            identity = (value['epoch'], backup['id']) if backup else None
            if identity is not None and identity != self.backup_identity:
                self.backup_at = now
            self.backup, self.backup_identity = backup, identity
            flow = value.get('flow', [])
            if not isinstance(flow, list) or len(flow) > 16:
                return
            for row in flow:
                if (not self.map.spatial.get('same_direction', {}).get('enabled')
                        or not isinstance(row, dict) or set(row) != {'peer','role','position','velocity','heading'}
                        or not isinstance(row['peer'], str) or not 1 <= len(row['peer']) <= 64
                        or row['role'] not in ('leader','follower','parallel')
                        or type(row['velocity']) not in (int,float) or not math.isfinite(row['velocity'])
                        or not 0 <= row['velocity'] <= .3):
                    return
                from warehouse_udp_bridge.factory.traffic.validation import _point
                row['position'], row['heading'] = _point(row['position']), _point(row['heading'])
                if abs(math.hypot(*row['heading'])-1.) > 1e-5:
                    return
            if len({row['peer'] for row in flow}) != len(flow):
                return
            self.flow = flow
            if native and self.map.spatial.get('simple_traffic'):
                self.traffic_factor = factors[control['state']]
            self.regions = regions
            self.resources = frozenset(value['resources'])
            self.path = tuple(tuple(point) for point in value['path']) if spatial else ()
            self.allowed = value['allow']
            self.received, self.epoch = now, value['epoch']
        except (ValueError, TypeError, KeyError):
            pass

    # Dự đoán đoạn chuyển động sắp tới và yêu cầu mọi vùng quét qua đã được giữ.
    # CỔNG CHO PHÉP: chỉ trả quyền khi các kiểm tra độ mới và hình học đều đạt; không mặc định cho đi khi thiếu dữ liệu.
    def permits(self, now, pose, linear, angular):
        """Predict braking travel before allowing entry into an unowned region."""
        self.reason = 'no_permission'
        if not self.allowed or self.received is None:
            return False
        if now - self.received > self.timeout:
            self.reason = 'permit_expired'
            return False
        if not all(math.isfinite(value) for value in (*pose, linear, angular)):
            self.reason = 'invalid_motion'
            return False
        # 0.5 seconds covers heartbeat expiry plus braking for the configured 0.15 m/s.
        x, y, yaw = pose
        points = [(x, y)]
        # Mỗi bước dự đoán 0,05 giây; vận tốc góc khác 0 tạo cung tròn thay vì đoạn thẳng.
        for _ in range(10):
            if abs(angular) < 1e-8:
                x += linear * math.cos(yaw) * .05
                y += linear * math.sin(yaw) * .05
            else:
                following = yaw + angular * .05
                x += linear / angular * (math.sin(following) - math.sin(yaw))
                y -= linear / angular * (math.cos(following) - math.cos(yaw))
                yaw = following
            points.append((x, y))
        if self.map.policy == 'spatial_horizon' and self.map.spatial.get('native_navigation'):
            from warehouse_udp_bridge.factory.traffic.geometry import motion_permitted
            allowed, self.reason = motion_permitted(self.map, self.regions, points)
            if allowed and self.escape is not None:
                from warehouse_udp_bridge.factory.traffic.geometry import floor_escape_MAX_SPEED as MAX_SPEED
                from warehouse_udp_bridge.factory.traffic.geometry import floor_escape_MAX_ANGULAR as MAX_ANGULAR
                from warehouse_udp_bridge.factory.traffic.geometry import floor_escape_TIMEOUT as TIMEOUT
                from warehouse_udp_bridge.factory.traffic.geometry import floor_escape_segment_clear as segment_clear
                within_deadline = (self.escape_at is None and abs(linear) < 1e-9 and abs(angular) < 1e-9
                                   or self.escape_at is not None and now-self.escape_at <= TIMEOUT)
                allowed = (within_deadline and abs(linear) <= MAX_SPEED
                    and abs(angular) <= MAX_ANGULAR and all(
                        segment_clear(self.map, a, b, self.escape['origin'])
                        for a, b in zip(points, points[1:])))
                self.reason = 'floor_escape' if allowed else 'floor_escape_blocked'
            if allowed and self.backup is not None:
                from warehouse_udp_bridge.factory.traffic.recovery.backup import motion_clear
                allowed = (now-self.backup_at <= 6. and
                           motion_clear(self.map, self.backup, pose, points, linear, angular))
                self.reason = 'backing_up' if allowed else 'backup_motion_blocked'
            return allowed
        if self.map.policy == 'spatial_horizon':
            from warehouse_udp_bridge.factory.traffic.geometry import _projection
            if not self.path:
                self.reason = 'empty_corridor'
                return False
            segments = tuple(zip(self.path, self.path[1:])) or ((self.path[0], self.path[0]),)
            # Tất cả tâm dự đoán phải nằm trong dải đã cấp. Bề rộng thân và biên
            # đã được coordinator kiểm tra; cổng này giữ robot bám dải đó.
            in_corridor = all(min(_projection(point, a, b) for a, b in segments) <=
                              self.map.spatial['path_tolerance'] + 1e-9 for point in points)
            # Sai số bám đường có thể đưa thân sát tường hơn đường dự kiến.
            # Kiểm tra cả đĩa thân trên từng đoạn dự đoán, kể cả pose hiện tại;
            # một tâm còn nằm trong quyền đi chưa chứng minh thân tránh được tường.
            # Giữ cùng clearance với global footprint, không chỉ thân vật lý:
            # thân chưa chạm tường vẫn có thể nằm trong ô planner coi là
            # inscribed và không thể bắt đầu lập đường cho chặng tiếp theo.
            if self.escape is not None:
                from warehouse_udp_bridge.factory.traffic.geometry import padding_escape_MAX_SPEED as MAX_SPEED
                from warehouse_udp_bridge.factory.traffic.geometry import padding_escape_MAX_ANGULAR as MAX_ANGULAR
                from warehouse_udp_bridge.factory.traffic.geometry import padding_escape_TIMEOUT as TIMEOUT
                from warehouse_udp_bridge.factory.traffic.geometry import padding_escape_segment_clear as segment_clear
                safe = (now-self.escape_at <= TIMEOUT and abs(linear) <= MAX_SPEED
                        and abs(angular) <= MAX_ANGULAR and in_corridor
                        and all(segment_clear(self.map, a, b, self.escape['origin'])
                                for a, b in zip(points, points[1:])))
                self.reason = 'padding_escape' if safe else 'padding_escape_blocked'
                return safe
            body_clear = all(self.map.navigation_segment_clear(a, b)
                             for a, b in zip(points, points[1:]))
            self.reason = ('outside_permitted_corridor' if not in_corridor else
                           'static_clearance_or_inflation' if not body_clear else 'permitted')
            return in_corridor and body_clear
        allowed = self.map.resources_for_polyline(points) <= self.resources
        self.reason = 'permitted' if allowed else 'unowned_region'
        return allowed

    def _turning_toward_near_wall(self, pose, linear):
        # Biên phản ứng khi đang rẽ: không cho robot tiến gần thêm một kệ
        # chỉ còn cách ngưỡng thân+biên tường vài mm khi bánh chưa quay kịp.
        # Đây không đổi bán kính kiểm đường; lệnh không tiến gần kệ vẫn đi.
        if self.map.policy != 'spatial_horizon':
            return False
        occupancy = self.map.occupancy
        limit = self.map.navigation_radius + occupancy.resolution

        def gap(point):
            x, y = occupancy._local(point)
            r = occupancy.resolution
            closest = min(x, y, occupancy.width*r-x, occupancy.height*r-y, limit)
            for gx in range(math.floor((x-limit)/r), math.floor((x+limit)/r)+1):
                for gy in range(math.floor((y-limit)/r), math.floor((y+limit)/r)+1):
                    if (gx, gy) in occupancy.blocked:
                        dx = max(gx*r-x, 0., x-(gx+1)*r)
                        dy = max(gy*r-y, 0., y-(gy+1)*r)
                        closest = min(closest, math.hypot(dx, dy))
            return closest
        current = gap(pose[:2])
        if current >= self.map.navigation_radius + occupancy.resolution/4:
            return False
        following = (pose[0]+linear*.1*math.cos(pose[2]),
                     pose[1]+linear*.1*math.sin(pose[2]))
        return gap(following) < current - .00005

    def filter_motion(self, now, pose, linear, angular):
        """Giữ quay tại chỗ an toàn khi phần tiến của Twist đi quá sát tường."""
        if self.escape is not None:
            return (linear, angular) if self.permits(now, pose, linear, angular) else (0., 0.)
        if self.map.spatial.get('native_navigation'):
            if self.map.spatial.get('simple_traffic'):
                if self.traffic_factor == 0.:
                    self.reason = 'traffic_wait'
                    return 0., 0.
                # Co đồng thời v và omega để giữ độ cong cung chuyển động.
                linear, angular = linear*self.traffic_factor, angular*self.traffic_factor
            if self.flow and linear > 0.:
                from warehouse_udp_bridge.factory.traffic.geometry import speed_limit
                cap = speed_limit(self.map.spatial['same_direction'],
                                  self.map.robot_radius+self.map.spatial['safety_margin'], pose, self.flow)
                factor = min(1., cap/linear)
                linear, angular = linear*factor, angular*factor
            if self.permits(now, pose, linear, angular):
                return linear, angular
            reason = self.reason
            # Giữ đúng góc quay Nav2 yêu cầu nếu chỉ phần tiến lấn vùng peer.
            # Vẫn kiểm đầy đủ permit, thân xe và vùng giao thông với v=0;
            # không tạo hướng quay mới, không giảm bán kính hay bỏ watchdog.
            if (self.backup is None and reason == 'peer_region_occupied' and abs(angular) > 1e-8
                    and self.permits(now, pose, 0., angular)):
                self.reason = 'rotation_only_peer_clearance'
                return 0., angular
            self.reason = reason
            return 0., 0.
        if self.permits(now, pose, linear, angular):
            # Cung tròn theo angular yêu cầu có thể tránh kệ, nhưng thân thực
            # chưa quay kịp vì quán tính. Khi đường thẳng theo hướng hiện tại
            # còn đâm vào biên tường, quay trước rồi mới cho tiến; không dựa
            # vào giả định robot đạt vận tốc góc mới ngay lập tức.
            if abs(linear) > 1e-8 and abs(angular) > 1e-8:
                toward_wall = self._turning_toward_near_wall(pose, linear)
                straight = self.permits(now, pose, linear, 0.)
                if ((toward_wall or
                     not straight and self.reason == 'static_clearance_or_inflation')
                        and self.permits(now, pose, 0., angular)):
                    self.reason = 'rotation_only_static_clearance'
                    return 0., angular
                self.reason = 'permitted'
            return linear, angular
        reason = self.reason
        # Ưu tiên quay tại chỗ khi Nav2 đang vừa tiến vừa đổi hướng: giảm
        # tốc nhưng vẫn tiến về phía tường có thể tiêu mất khoảng hở ít ỏi.
        # Không tự sinh hướng quay; chỉ giữ đúng thành phần góc từ Nav2.
        # Dự đoán vượt dải cũng phải được quay trước như sát tường: chặn cả
        # quay khiến robot không thể căn hướng để quay lại dải. Mỗi ứng viên
        # vẫn gọi permits, không nới tolerance hay rút ngắn dự đoán 0,5 s.
        recoverable = reason in ('static_clearance_or_inflation', 'outside_permitted_corridor')
        if (recoverable and abs(angular) > 1e-8
                and abs(linear) > 1e-8 and self.permits(now, pose, 0., angular)):
            self.reason = ('rotation_only_permitted_corridor' if
                           reason == 'outside_permitted_corridor' else
                           'rotation_only_static_clearance')
            return 0., angular
        # Khi lệnh chỉ tiến, thử tốc độ thấp hơn thay vì chặn nhị phân.
        # Mỗi ứng viên vẫn dự đoán đủ 0,5 s, kiểm cả thân/biên và quyền đi.
        # Chặn thay vì bò ở 1/8 hoặc 1/16 rồi kích hoạt nhầm watchdog tiến độ.
        if recoverable and abs(linear) > 1e-8:
            for scale in (.5, .25):
                if self.permits(now, pose, linear*scale, angular):
                    self.reason = ('speed_limited_permitted_corridor' if
                                   reason == 'outside_permitted_corridor' else
                                   'speed_limited_static_clearance')
                    return linear*scale, angular
        self.reason = reason
        return 0., 0.

class TrafficGate(Node):
    """Publish zero unless velocity, clock, TF and a traffic heartbeat are fresh."""

    # Topic tương đối theo namespace robot; /clock tuyệt đối được dùng chung toàn mô phỏng.
    # KHỞI TẠO: chuẩn bị dữ liệu, subscription/client/timer cần dùng; đọc phần này trước để biết đối tượng giữ những trạng thái nào.
    def __init__(self):
        super().__init__('traffic_gate')
        self.declare_parameter('traffic_config', '')
        self.declare_parameter('map_path', '')
        self.declare_parameter('base_frame', '')
        self.declare_parameter('backup_scan_guard', False)
        self._base_frame = self.get_parameter('base_frame').value
        self.guard = PermitWatchdog(TrafficMap.load(
            self.get_parameter('traffic_config').value,
            self.get_parameter('map_path').value or None))
        from warehouse_udp_bridge.factory.traffic.geometry import navigation_grid
        navigation_grid(self.guard.map)
        self._last_output = (0., 0., 0.)
        self.operator = LocalOperatorGuard()
        self._velocity = Twist()
        self._velocity_at = None
        self._clock_stamp = None
        self._clock_at = None
        self._buffer = Buffer(cache_time=Duration(seconds=3.))
        self._listener = TransformListener(self._buffer, self)
        self._publisher = self.create_publisher(Twist, 'cmd_vel_traffic', 1)
        self._diagnostics = self.create_publisher(String, 'traffic_gate_state', 1)
        self._last_reason, self._diagnosed_at, self._warned_at = None, 0., 0.
        self._gate_subscriptions = [
            self.create_subscription(Twist, 'cmd_vel_raw', self._command, 1),
            self.create_subscription(String, 'traffic_permit',
                                     lambda msg: self.guard.receive(
                                         msg.data, time.monotonic()), 1),
            self.create_subscription(msg_Clock, '/clock', self._on_clock,
                                     QoSProfile(depth=1,
                                                reliability=ReliabilityPolicy.BEST_EFFORT)),
        ]
        # Khóa dừng độc lập với gateway/Nav2. Snapshot giữ lại giúp gate
        # khởi động muộn vẫn nhận ngay trạng thái dừng khẩn đang có hiệu lực.
        operator_qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                                  durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self._gate_subscriptions.extend([
            self.create_subscription(String, '/warehouse/fleet_safety',
                                     self._on_fleet_safety, operator_qos),
            self.create_subscription(String, 'manual_motion',
                                     self._on_manual_motion,
                                     QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE)),
        ])
        # Luồng cảm biến riêng chỉ phục vụ Collision Monitor. Costmap và
        # BackUp luôn nhận scan gốc; ngoài quyền lùi thì sao chép nguyên scan.
        if self.get_parameter('backup_scan_guard').value:
            qos = QoSProfile(depth=5, reliability=ReliabilityPolicy.BEST_EFFORT)
            self._collision_scan = self.create_publisher(LaserScan, 'scan_collision', qos)
            self._gate_subscriptions.append(self.create_subscription(
                LaserScan, 'scan', self._backup_scan, qos))
        # Timer dùng giờ thực của máy để vẫn phát vận tốc 0 khi Gazebo bị pause.
        self._steady = clock_Clock(clock_type=ClockType.STEADY_TIME)
        self._timer = self.create_timer(.02, self._tick, clock=self._steady)

    def _backup_scan(self, scan):
        result = scan
        now = time.monotonic()
        at, linear, angular = self._last_output
        backup = self.guard.backup
        if (backup is not None and now-at < .1 and -.05 <= linear < -1e-6
                and abs(angular) <= .02 and self._clock_at is not None
                and now-self._clock_at < .5):
            try:
                tf = self._buffer.lookup_transform('map', self._base_frame, Time())
                p, q = tf.transform.translation, tf.transform.rotation
                yaw = math.atan2(2*(q.w*q.z+q.x*q.y), 1-2*(q.y*q.y+q.z*q.z))
                pose = (p.x, p.y, yaw)
                scan_ns = scan.header.stamp.sec*10**9+scan.header.stamp.nanosec
                if (abs(self._clock_stamp-scan_ns) < 200_000_000
                        and self.guard.permits(now, pose, linear, angular)):
                    sensor = self._buffer.lookup_transform(
                        self._base_frame, scan.header.frame_id, Time())
                    dx, dy = p.x-backup['origin'][0], p.y-backup['origin'][1]
                    moved = -dx*math.cos(backup['yaw'])-dy*math.sin(backup['yaw'])
                    from warehouse_udp_bridge.factory.traffic.recovery.backup import receding_scan
                    result = receding_scan(scan, sensor.transform,
                        max(0., backup['distance']-moved), self.guard.map.navigation_robot_radius)
            except TransformException:
                pass  # Thiếu TF: giữ scan gốc để Collision Monitor dừng như cũ.
        self._collision_scan.publish(result)

    # Lưu vận tốc mới nhất và tuổi nhận; linear.x là m/s, angular.z là rad/s.
    def _command(self, message):
        self._velocity, self._velocity_at = message, time.monotonic()

    def _clear_command(self):
        """Phát zero ngay trong callback dừng, không đợi timer/Nav2 ACK."""
        self._velocity, self._velocity_at = Twist(), None
        self._last_output = (time.monotonic(), 0., 0.)
        self._publisher.publish(Twist())

    def _on_fleet_safety(self, message):
        accepted = self.operator.receive_safety(message.data, time.monotonic())
        if accepted or self.operator.stopped:
            # Reset cũng xóa vận tốc lưu đệm; nhả khóa không tự chạy lệnh cũ.
            self._clear_command()

    def _on_manual_motion(self, message):
        previous = self.operator.source
        accepted = self.operator.receive_motion(message.data, time.monotonic())
        if self.operator.source == 'hold' or accepted and previous != self.operator.source:
            self._clear_command()

    # Clock lùi làm quyền mất hiệu lực; clock đứng yên không được coi là dữ liệu mới.
    # NHẬN CLOCK: cập nhật thời gian Gazebo và xử lý đổi phiên/quay ngược đồng hồ mô phỏng.
    def _on_clock(self, message):
        stamp = message.clock.sec * 1000000000 + message.clock.nanosec
        if self._clock_stamp is not None and stamp < self._clock_stamp:
            self.guard.allowed = False
            self._buffer.clear()
        if stamp != self._clock_stamp:
            self._clock_stamp, self._clock_at = stamp, time.monotonic()

    # Mặc định phát Twist bằng 0; chỉ sao chép lệnh vào khi tất cả điều kiện đều đạt.
    # VÒNG NỘI BỘ: xử lý một nhịp đã được lớp bên ngoài giới hạn tần số và kiểm soát lỗi.
    def _tick(self):
        now = time.monotonic()
        # Twist() khởi tạo mọi thành phần bằng 0; thiếu điều kiện thì giữ giá trị dừng này.
        result = Twist()
        source, manual_linear, manual_angular, operator_reason = self.operator.select(now)
        reason = operator_reason or 'command_stale'
        # Jog không trộn với lệnh Nav2/BackUp còn nằm trong hàng đợi.
        # Mọi nguồn sau bước chọn này vẫn phải qua cùng guard hình học.
        escape = self.guard.escape if source == 'nav' else None
        has_command = (source == 'jog' or
                       self._velocity_at is not None and now-self._velocity_at < .25)
        requested_linear = manual_linear if source == 'jog' else self._velocity.linear.x
        requested_angular = manual_angular if source == 'jog' else self._velocity.angular.z
        if source != 'hold' and (has_command or escape is not None):
            reason = 'simulation_clock_stale'
            if self._clock_at is not None and now - self._clock_at < .5:
                reason = 'tf_unavailable'
                try:
                    transform = self._buffer.lookup_transform(
                        'map', self._base_frame, Time(), timeout=Duration())
                    stamp = (transform.header.stamp.sec * 1000000000 +
                             transform.header.stamp.nanosec)
                    reason = 'tf_stale'
                    if abs(self._clock_stamp - stamp) / 1e9 <= .5:
                        q = transform.transform.rotation
                        yaw = math.atan2(2 * (q.w * q.z + q.x * q.y),
                                         1 - 2 * (q.y * q.y + q.z * q.z))
                        p = transform.transform.translation
                        pose = (p.x, p.y, yaw)
                        if source == 'jog':
                            # Giữ nút không cần traffic_permit/FIFO/dải quyền.
                            # Gate vẫn kiểm TF, clock, tường, vùng hoạt động,
                            # dự đoán thân peer; Collision Monitor còn ở sau.
                            from warehouse_udp_bridge.factory.robot.manual import motion_reason
                            reason = motion_reason(self.guard.map, pose,
                                requested_linear, requested_angular, self.operator.peers,
                                now-self.operator.received)
                            if reason is None:
                                result.linear.x, result.angular.z = requested_linear, requested_angular
                                reason = 'permitted'
                        else:
                            linear, angular = self.guard.filter_motion(
                                now, pose,
                                escape['linear'] if escape else requested_linear,
                                escape['angular'] if escape else requested_angular)
                            result.linear.x, result.angular.z = linear, angular
                            reason = self.guard.reason
                except TransformException:
                    pass
        # Làm mượt đổi mức tốc độ sau khi đã kiểm an toàn. Nếu cung đang
        # giảm tốc không còn an toàn, dùng ngay lệnh đã được guard chấp thuận.
        if (source == 'nav' and reason == 'permitted'
                and self.guard.map.spatial.get('simple_traffic')
                and self.guard.backup is None and self.guard.escape is None):
            from warehouse_udp_bridge.factory.traffic.policy import ramp_velocity
            at, old_v, old_w = self._last_output
            if 0 <= now-at <= .1:
                v, w = ramp_velocity((old_v, old_w), (result.linear.x, result.angular.z), now-at)
                if self.guard.permits(now, pose, v, w):
                    result.linear.x, result.angular.z = v, w
        self._last_output = (now, result.linear.x, result.angular.z)
        self._publisher.publish(result)
        # Chẩn đoán riêng qua ROS, không tăng tần suất/gói UDP của SCADA.
        # Phát khi đổi lý do hoặc mỗi giây; log lệnh bị chặn tối đa 1 lần/5 s.
        if reason != self._last_reason or now - self._diagnosed_at >= 1:
            message = String()
            message.data = json.dumps(dict(
                reason=reason, source=source,
                linear=requested_linear, angular=requested_angular,
                output_linear=result.linear.x, output_angular=result.angular.z))
            self._diagnostics.publish(message)
            self._last_reason, self._diagnosed_at = reason, now
        if (reason not in (
                'permitted', 'padding_escape', 'backing_up', 'rotation_only_static_clearance',
                'speed_limited_static_clearance', 'rotation_only_permitted_corridor',
                'speed_limited_permitted_corridor', 'rotation_only_peer_clearance')
                and now-self._warned_at >= 5
                and (abs(requested_linear) > .015 or abs(requested_angular) > .03)):
            self.get_logger().warning(f'Chặn vận tốc: {reason}')
            self._warned_at = now

def main(args=None):
    """Keep the local watchdog alive independently of the UDP gateway process."""
    rclpy.init(args=args)
    node = None
    try:
        node = TrafficGate()
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        if node is not None:
            node._publisher.publish(Twist())
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()

MAX_LINEAR = .08

MAX_ANGULAR = .4

COMMAND_TIMEOUT = .35

MAX_COUNTER = 9007199254740991

def _identity(value):
    return (isinstance(value, str) and len(value) == 32
            and all(c in '0123456789abcdef' for c in value))

def _counter(value, minimum=0):
    return type(value) is int and minimum <= value <= MAX_COUNTER

def _number(value, limit):
    return (type(value) in (int, float) and math.isfinite(value)
            and abs(value) <= limit)

def jog_path_clear(topology, pose, linear, angular):
    """Jog không có Nav2 kiểm tường: gate tự kiểm thân trên cung phanh 0,5s."""
    if (len(pose) != 3 or any(not _number(value, 1e100) for value in pose)
            or not _number(linear, MAX_LINEAR) or not _number(angular, MAX_ANGULAR)):
        return False
    x, y, yaw = pose
    previous = (x, y)
    for _ in range(10):
        if abs(angular) < 1e-8:
            x += linear*math.cos(yaw)*.05
            y += linear*math.sin(yaw)*.05
        else:
            following = yaw+angular*.05
            x += linear/angular*(math.sin(following)-math.sin(yaw))
            y -= linear/angular*(math.cos(following)-math.cos(yaw))
            yaw = following
        point = (x, y)
        if not topology.navigation_segment_clear(previous, point):
            return False
        previous = point
    return True

class LocalOperatorGuard:
    """Chỉ chọn nguồn lệnh; quyền đường, TF, clock và lidar vẫn kiểm ở gate.

    Seq/revision ngăn gói đến trễ đổi nguồn hoặc nhả dừng. Đồng hồ monotonic
    bảo đảm nhả nút/mất gateway vẫn hết quyền chạy, kể cả Gazebo bị pause.
    """

    # KHỞI TẠO: chuẩn bị dữ liệu, subscription/client/timer cần dùng; đọc phần này trước để biết đối tượng giữ những trạng thái nào.
    def __init__(self, timeout=COMMAND_TIMEOUT):
        self.timeout = timeout
        self.stopped = False
        self.safety_epoch = None
        self.safety_revision = -1
        self.motion_epoch = None
        self.motion_seq = 0
        self.source = 'nav'  # Giữ hành vi cũ nếu deployment chưa gửi kênh mới.
        self.linear = self.angular = 0.
        self.received = None
        self.peers = None
        self.deadline = None
        self._retired_safety = deque(maxlen=64)
        self._retired_motion = deque(maxlen=64)

    def clear_motion(self):
        """Không cho lệnh giữ nút trước dừng/reset tự xuất hiện trở lại."""
        if self.source == 'jog':
            self.source = 'hold'
        self.linear = self.angular = 0.
        self.received = None

    def receive_safety(self, payload, now=None):
        """True chỉ khi snapshot mới được nhận; dữ liệu lỗi phải giữ dừng."""
        try:
            value = json.loads(payload)
            if (not isinstance(value, dict) or set(value) != {'epoch', 'revision', 'stopped'}
                    or not _identity(value['epoch']) or not _counter(value['revision'])
                    or type(value['stopped']) is not bool):
                raise ValueError('Invalid fleet safety snapshot')
            epoch, revision = value['epoch'], value['revision']
            if epoch in self._retired_safety:
                return False
            if epoch == self.safety_epoch and revision <= self.safety_revision:
                return False
            if self.safety_epoch is not None and epoch != self.safety_epoch:
                self._retired_safety.append(self.safety_epoch)
            self.safety_epoch, self.safety_revision = epoch, revision
            self.stopped = value['stopped']
            self.clear_motion()
            return True
        except (ValueError, TypeError, KeyError):
            # Không dùng packet lỗi làm bằng chứng đã nhả dừng khẩn.
            self.stopped = True
            self.clear_motion()
            return False

    def receive_motion(self, payload, now):
        """Mỗi seq chỉ gia hạn đúng một lần; gói trùng không nuôi TTL."""
        try:
            value = json.loads(payload)
            if (not isinstance(value, dict)
                    or set(value) not in ({'epoch', 'seq', 'source', 'linear', 'angular'},
                                          {'epoch', 'seq', 'source', 'linear', 'angular', 'peers'},
                                          {'epoch', 'seq', 'source', 'linear', 'angular', 'peers', 'ttl_ms'})
                    or not _identity(value['epoch']) or not _counter(value['seq'], 1)
                    or value['source'] not in ('nav', 'hold', 'jog')
                    or not _number(value['linear'], MAX_LINEAR)
                    or not _number(value['angular'], MAX_ANGULAR)
                    or not _number(now, 1e100)
                    or value['linear'] != 0 and value['angular'] != 0
                    or value['source'] != 'jog' and
                    (value['linear'] != 0 or value['angular'] != 0)):
                raise ValueError('Invalid manual motion snapshot')
            from warehouse_udp_bridge.factory.robot.manual import valid_peers
            peers = value.get('peers')
            if 'peers' in value and (value['source'] != 'jog' or not valid_peers(peers)):
                raise ValueError('Invalid manual peer snapshot')
            ttl = value.get('ttl_ms', 350)
            if (type(ttl) is not int or not 0 <= ttl <= 350
                    or 'ttl_ms' in value and value['source'] != 'jog'):
                raise ValueError('Invalid manual TTL')
            epoch, seq = value['epoch'], value['seq']
            if epoch in self._retired_motion:
                return False
            if self.safety_epoch is not None and epoch != self.safety_epoch:
                return False
            if epoch == self.motion_epoch and seq <= self.motion_seq:
                return False
            if self.motion_epoch is not None and epoch != self.motion_epoch:
                self._retired_motion.append(self.motion_epoch)
            self.motion_epoch, self.motion_seq = epoch, seq
            self.source = value['source']
            self.linear, self.angular = float(value['linear']), float(value['angular'])
            self.received = now
            self.peers = peers
            self.deadline = now+ttl/1000.
            return True
        except (ValueError, TypeError, KeyError):
            self.source = 'hold'
            self.clear_motion()
            return False

    def select(self, now):
        """Trả (nguồn, v, omega, lý do); nav để gate dùng chuỗi Nav2 cũ."""
        if self.stopped:
            return 'hold', 0., 0., 'fleet_emergency_stop'
        if self.source == 'hold':
            return 'hold', 0., 0., 'manual_hold'
        if self.source == 'jog':
            if (not _number(now, 1e100) or self.received is None
                    or not 0 <= now-self.received <= self.timeout
                    or self.deadline is not None and now > self.deadline):
                return 'hold', 0., 0., 'manual_command_stale'
            return 'jog', self.linear, self.angular, None
        return 'nav', 0., 0., None

# 3. Liên kết nội bộ sau định nghĩa để tránh vòng import.
from warehouse_udp_bridge.factory.traffic.topology import TrafficMap
