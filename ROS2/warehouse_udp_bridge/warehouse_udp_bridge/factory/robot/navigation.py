"""Nhận lệnh, gửi/hủy action Nav2 và lưu phản hồi của đúng một robot."""

# CÁCH ĐỌC CHO NGƯỜI MỚI
# 1. Đọc lớp/hàm chính để biết đầu vào và trạng thái được lưu.
# 2. Đọc các callback/tick để theo dõi dữ liệu và quyết định.
# 3. Đọc nhánh chờ/lỗi cuối cùng; tọa độ dùng mét, góc ROS dùng radian.

# 1. Phụ thuộc và kiểu dữ liệu.
from rclpy.action import ActionClient
from rclpy.qos import DurabilityPolicy
from action_msgs.msg import GoalStatusArray
from nav2_msgs.action import NavigateToPose
from nav_msgs.msg import OccupancyGrid
from collections import OrderedDict
from nav_msgs.msg import Path
from geometry_msgs.msg import PoseWithCovarianceStamped
from rclpy.qos import QoSProfile
from rclpy.qos import ReliabilityPolicy
from unique_identifier_msgs.msg import UUID
import math
import re
import time
import uuid

# 2. Luồng xử lý và các khối chức năng.
def resolve_robot_interfaces(namespace='', localization_source='amcl'):
    """Resolve one robot's ROS interfaces without changing the UDP protocol."""
    if not isinstance(namespace, str) or len(namespace) > 202:
        raise ValueError('robot_namespace must be a string of at most 200 name characters')
    if namespace in ('', '/'):
        namespace = ''
    else:
        namespace = namespace.removeprefix('/').removesuffix('/')
        tokens = namespace.split('/')
        if (not namespace or len(namespace) > 200 or any(
                re.fullmatch(r'[A-Za-z_][A-Za-z0-9_]*', token) is None
                or '__' in token for token in tokens)):
            raise ValueError('robot_namespace must contain valid ROS name tokens')
    if localization_source not in ('amcl', 'ground_truth'):
        raise ValueError('localization_source must be amcl or ground_truth')
    localizer = 'amcl' if localization_source == 'amcl' else 'ground_truth_localizer'
    prefix = '/' + namespace if namespace else ''
    names = {
        'robot_namespace': prefix,
        'map_frame': 'map',
        'base_frame': namespace + '/base_footprint' if namespace else 'base_footprint',
        'map_topic': '/map',
        'clock_topic': '/clock',
        'odom_topic': prefix + '/odom',
        'navigate_to_pose_action': prefix + '/navigate_to_pose',
        'action_status_topic': prefix + '/navigate_to_pose/_action/status',
        'plan_topic': prefix + '/plan',
        'amcl_pose_topic': prefix + '/amcl_pose',
        'initialpose_topic': prefix + '/initialpose',
        'navigate_through_poses_status_topic':
            prefix + '/navigate_through_poses/_action/status',
        'follow_waypoints_status_topic': prefix + '/follow_waypoints/_action/status',
    }
    names['lifecycle_services'] = {
        name: prefix + '/' + name + '/get_state'
        for name in (localizer, 'controller_server', 'planner_server', 'bt_navigator')
    }
    return names

class ControlAdapter:
    # Khởi tạo journal, cache và ActionClient; giữ subscription để nhận map, AMCL, plan và goal
    # ngoài bridge.
    # NỐI ĐIỀU KHIỂN: chuẩn bị action client, cache và các dữ liệu dùng để đối chiếu yêu cầu/kết quả.
    def _init_control(self):
        self._traffic = None
        self._ledger = ControlLedger(self._state.bridge_id)
        self._occupancy = OccupancyMap()
        self._validation_map = None
        self._path = PathCache()
        self._own = None
        self._goal_handle = None
        self._cancel_record = None
        self._initial_record = None
        self._initial_sent = None
        self._initial_stamp = None
        self._amcl_after_initial = False
        self._feedback = None
        self._feedback_at = 0
        self._stopped_since = None
        self._status_discovered = None
        self._status_seen = False
        self._status_observed_at = 0.
        self._active_status = {}
        self._goal_ownership_epoch = 0
        self._owned_goal_ids = OrderedDict()
        self._through_status = {}
        self._waypoints_status = {}
        self._path_goal = None
        self._path_min_stamp = 0
        self._goal_sent_at = None
        self._goal_sent_stamp = None
        self._result_future = None
        self._send_future = None
        names = self._ros_interfaces
        self._nav_client = ActionClient(
            self, NavigateToPose, names['navigate_to_pose_action'])
        # TRANSIENT_LOCAL cho phép bridge mới nối nhận lại bản đồ và trạng thái action được lưu bởi
        # publisher.
        durable = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                             durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self._control_subscriptions = [
            self.create_subscription(OccupancyGrid, names['map_topic'], self._on_map, durable),
            self.create_subscription(Path, names['plan_topic'], self._on_path, 10),
            self.create_subscription(PoseWithCovarianceStamped, names['amcl_pose_topic'],
                                     self._on_amcl_pose, 10),
            self.create_subscription(GoalStatusArray,
                                     names['navigate_through_poses_status_topic'],
                                     self._on_through_status, durable),
            self.create_subscription(GoalStatusArray, names['follow_waypoints_status_topic'],
                                     self._on_waypoints_status, durable),
        ]
        self._initial_publisher = self.create_publisher(
            PoseWithCovarianceStamped, names['initialpose_topic'], 10)

    # Thời điểm mô phỏng dùng để ghi nhật ký; None nếu chưa quan sát được /clock.
    def _sim_time(self):
        stamp = self._state._clock_stamp
        return None if stamp is None else round(stamp / 1e9, 6)

    # Đổi epoch thu hồi lease và dữ liệu quan sát; lệnh đang chạy thành unknown,
    # vẫn giữ handle để người vận hành có thể chủ động yêu cầu hủy.
    def _control_epoch(self):
        self._ledger.reset_epoch(self._state.bridge_id)
        # Sau khi clock quay lui, ACK của thế hệ trước không được mở lại nhiệm vụ.
        self._goal_ownership_epoch = getattr(self, '_goal_ownership_epoch', 0) + 1
        self._owned_goal_ids = OrderedDict()
        if self._initial_record is not None:
            self._initial_record.update(state='unknown', reason='clock_reset')
            self._initial_record = None
        # Existing action handle is kept for a deliberate cancel; no automatic cancel.
        if self._own is not None and self._own['state'] not in TERMINAL:
            self._own.update(state='unknown', reason='clock_reset')
        self._feedback = None
        self._path.clear()
        self._path_goal = None
        # Retain known external goals across a clock rewind until status resolves them.
        self._status_discovered, self._status_seen = None, False
        self._status_observed_at = 0.
        self._stopped_since = None
        if self._traffic is not None:
            self._traffic.invalidate()

    # Đọc origin/quaternion của OccupancyGrid; dữ liệu lỗi làm bản đồ mất trạng thái hợp lệ.
    def _on_map(self, message):
        origin = message.info.origin
        try:
            q = origin.orientation
            yaw = yaw_from_quaternion(q.x, q.y, q.z, q.w)
            self._occupancy.update(message.info.width, message.info.height,
                                   message.info.resolution, origin.position.x,
                                   origin.position.y, yaw, message.data,
                                   message.header.frame_id)
            # Chế độ single/traffic_disabled vẫn kiểm được đích từ /map hiện tại.
            # Profile không điều phối giữ footprint .14 + padding .01 của Nav2 gốc.
            self._validation_map = live_map_geometry(self._occupancy, radius=.15)
        except (ValueError, OverflowError):
            self._occupancy.valid = False
            self._validation_map = None

    # Giữ UUID goal đang accepted/executing/canceling trên action điều hướng đơn.
    def _on_control_status(self, message):
        self._status_seen = True
        self._status_observed_at = time.monotonic()
        self._active_status = {bytes(s.goal_info.goal_id.uuid).hex(): s.status
                               for s in message.status_list if s.status in (1, 2, 3)}
        self._sync_path_goal()

    # Theo dõi điều hướng qua nhiều pose để tránh gửi goal mới chồng lên tác vụ ngoài bridge.
    def _on_through_status(self, message):
        self._through_status = {
            bytes(s.goal_info.goal_id.uuid).hex(): s.status
            for s in message.status_list if s.status in (1, 2, 3)}
        self._sync_path_goal()

    # Tác vụ follow_waypoints đang chạy cũng khiến robot bận dù không do SCADA này gửi.
    def _on_waypoints_status(self, message):
        self._waypoints_status = {
            bytes(s.goal_info.goal_id.uuid).hex(): s.status
            for s in message.status_list if s.status in (1, 2, 3)}

    # Trạng thái unknown vẫn được xem là đang chiếm robot cho tới khi có kết quả xác định.
    def _own_active(self):
        return self._own is not None and self._own['state'] not in TERMINAL

    # Giữ tối đa 128 goal đã kết thúc trong 5 phút để status DDS đến muộn của
    # chặng trước không bị hiểu là một người khác đang điều khiển robot.
    # Goal chưa có kết quả vẫn giữ quyền sở hữu: lỗi/timeout không chứng minh nó đã dừng.
    _OWNED_GOAL_HISTORY = 128
    _OWNED_GOAL_TTL = 300.

    def _prune_owned_goals(self):
        now = time.monotonic()
        history = getattr(self, '_owned_goal_ids', None)
        if history is None:
            self._owned_goal_ids = history = OrderedDict()
        for key, entry in list(history.items()):
            retired = entry['retired_at']
            if retired is not None and now - retired > self._OWNED_GOAL_TTL:
                del history[key]
        retired = [key for key, entry in history.items()
                   if entry['retired_at'] is not None]
        while len(history) >= self._OWNED_GOAL_HISTORY and retired:
            del history[retired.pop(0)]
        return history

    # Tạo UUID TRƯỚC khi gửi ROS. Server có thể phát status trước khi ACK về bridge;
    # lúc đó ta đã biết UUID này thuộc lệnh nào, không khóa nhầm external_navigation.
    def _prepare_owned_goal(self, record):
        history = self._prune_owned_goals()
        if len(history) >= self._OWNED_GOAL_HISTORY:
            # Không bỏ quyền của goal chưa rõ kết quả chỉ để nhận thêm goal mới.
            raise RuntimeError('owned_goal_limit')
        message = UUID(uuid=list(uuid.uuid4().bytes))
        key = bytes(message.uuid).hex()
        epoch = getattr(self, '_goal_ownership_epoch', 0)
        history[key] = dict(epoch=epoch, retired_at=None)
        record['goal_id'] = key
        record['_goal_epoch'] = epoch
        return message

    # ACK phải trả đúng UUID đã gửi và đúng thế hệ đồng hồ; không nhận UUID lạ
    # vào danh sách sở hữu vì việc đó có thể che lệnh từ RViz/client khác.
    def _owned_goal_matches(self, record, handle):
        key = bytes(handle.goal_id.uuid).hex()
        entry = getattr(self, '_owned_goal_ids', {}).get(key)
        epoch = getattr(self, '_goal_ownership_epoch', 0)
        return bool(key == record.get('goal_id') and entry is not None
                    and entry['epoch'] == epoch and record.get('_goal_epoch') == epoch)

    def _retire_owned_goal(self, goal_id):
        entry = getattr(self, '_owned_goal_ids', {}).get(goal_id)
        if entry is not None and entry['retired_at'] is None:
            entry['retired_at'] = time.monotonic()
        self._prune_owned_goals()

    # Chỉ bỏ qua UUID bridge tự tạo. Goal khác/các action khác vẫn khóa robot.
    def _external_active(self):
        history = self._prune_owned_goals()
        # Epoch mới vẫn cho phép hủy goal hiện tại đang unknown; không mở đường
        # cho chuyến mới vì _own_active tiếp tục giữ robot ở trạng thái bận.
        own_id = self._own.get('goal_id') if self._own_active() else None
        return (any(key not in history and key != own_id for key in self._active_status)
                or bool(self._through_status) or bool(self._waypoints_status))

    # Đổi goal thì xóa đường cũ và đặt mốc stamp tối thiểu để không gán plan cũ cho goal mới.
    def _sync_path_goal(self):
        goal = None
        if self._own_active():
            goal = self._own['goal_id']
        elif self._active_status:
            goal = next(iter(self._active_status))
        elif self._through_status:
            goal = next(iter(self._through_status))
        # Không ghép plan của goal cũ vào goal vừa chọn dù cùng dùng topic /plan.
        if goal != self._path_goal:
            self._path.clear()
            self._path_goal = goal
            self._path_min_stamp = self._state._clock_stamp or 0

    # Chỉ nhận plan trong map, thuộc khoảng thời gian goal hiện tại và có tọa độ hữu hạn trong miền
    # cho phép.
    def _on_path(self, message):
        self._sync_path_goal()
        try:
            stamp = stamp_ns(message.header.stamp.sec, message.header.stamp.nanosec)
            if (message.header.frame_id != self._map_frame or self._path_goal is None
                    or stamp < self._path_min_stamp or len(message.poses) > 100000):
                return
            points = [(p.pose.position.x, p.pose.position.y) for p in message.poses]
            if any(not math.isfinite(v) or abs(v) > 10000 for p in points for v in p):
                return
            if self._traffic is None or not self._traffic.observe_path(self, points):
                self._path.update(points, self._path_goal)
        except (ValueError, OverflowError):
            return

    # Một bản tin AMCL từ thời điểm khởi tạo trở đi là phần xác nhận /initialpose đã được xử lý.
    def _on_amcl_pose(self, message):
        if self._initial_record is None or message.header.frame_id != self._map_frame:
            return
        try:
            stamp = stamp_ns(message.header.stamp.sec, message.header.stamp.nanosec)
            if stamp >= self._initial_stamp:
                self._amcl_after_initial = True
        except ValueError:
            pass

    # Cập nhật thời gian robot đứng yên, discovery action và các timeout theo monotonic.
    # Khởi tạo chỉ thành công khi có cả AMCL mới lẫn TF hợp lệ sau lúc gửi.
    def _tick_control(self):
        now = time.monotonic()
        velocity = self._state.velocity.snapshot(('linear', 'angular'), now, 2)
        # Đứng yên yêu cầu odom mới và vận tốc nhỏ liên tục; mẫu stale không chứng minh robot đã
        # dừng.
        if (velocity['state'] == 'fresh' and abs(velocity['linear']) <= .015
                and abs(velocity['angular']) <= .03):
            if self._stopped_since is None:
                self._stopped_since = now
        else:
            self._stopped_since = None
        # Discovery DDS là truy vấn graph khá đắt khi có nhiều robot.
        # Factory chỉ hỏi nền 1 Hz; vẫn cập nhật odom/timeout ở mọi tick.
        # Lệnh gửi goal bên dưới vẫn kiểm server trực tiếp trước khi gửi.
        if now >= getattr(self, '_next_discovery', 0.):
            self._next_discovery = now+getattr(self, '_discovery_period', 0.)
            if self._nav_client.server_is_ready() and self.count_publishers(
                    self.get_parameter('action_status_topic').value) > 0:
                if self._status_discovered is None:
                    self._status_discovered = now
            else:
                self._status_discovered = None
                self._status_seen = False
        if (self._traffic is None and self._own_active() and self._goal_handle is None
                and self._own['state'] in ('received', 'executing')
                and self._goal_sent_at is not None and now - self._goal_sent_at > 10):
            self._own.update(state='unknown', reason='goal_ack_timeout')
        if self._initial_record is not None:
            pose = self._state.pose
            if (self._amcl_after_initial and pose.valid and pose.advanced_at is not None
                    and pose.advanced_at >= self._initial_sent
                    and pose.stamp >= self._initial_stamp
                    and now - pose.advanced_at <= 2):
                self._initial_record.update(state='succeeded', reason='amcl_pose_observed')
                self._initial_record = None
            # Timeout là unknown và vẫn chặn navigate; dữ liệu xác nhận đến muộn vẫn có thể giải
            # quyết trạng thái.
            elif now - self._initial_sent >= 5:
                self._initial_record.update(state='unknown', reason='amcl_confirmation_timeout')
                # Keep blocking navigation until later confirmation or an explicit new
                # initialization.

    # Kiểm tra lần lượt robot rảnh, clock chạy, odom mới, dừng đủ lâu, bản đồ và các nguồn cần
    # thiết.
    # initial_pose có thể dùng khi chưa có TF vị trí nhưng phải có AMCL active và subscriber nhận
    # /initialpose.
    # ĐIỀU KIỆN SẴN SÀNG: gom lý do chưa thể nhận lệnh; không thay lỗi mất dữ liệu bằng trạng thái sẵn sàng.
    def _readiness(self, initial=False):
        layout_ready = getattr(self, '_layout_readiness', None)
        if layout_ready is not None and layout_ready() != 'ready':
            return layout_ready()
        # Ground truth tự định vị; không giả AMCL hoặc dịch chuyển entity Gazebo.
        if initial and getattr(self, '_localization_source', 'amcl') == 'ground_truth':
            return 'ground_truth_auto_localization'
        now = time.monotonic()
        if self._own_active() or self._external_active():
            return 'navigation_busy'
        if self._initial_record is not None:
            if not initial or self._initial_record['state'] != 'unknown':
                return 'initial_pose_pending'
        if self._state._clock_advanced_at is None or now - self._state._clock_advanced_at > 1:
            return 'clock_not_advancing'
        velocity = self._state.velocity.snapshot(('linear', 'angular'), now, 2)
        if velocity['state'] != 'fresh':
            return 'odom_stale'
        if self._stopped_since is None or now - self._stopped_since < .4:
            return 'robot_not_stopped'
        if not self._occupancy.valid:
            return 'map_missing'
        if initial:
            amcl = self._state._lifecycle.get('amcl')
            if amcl is None or not amcl[0] or now - amcl[1] > 2.5:
                return 'amcl_inactive'
            if self._initial_publisher.get_subscription_count() == 0:
                return 'initialpose_no_subscriber'
        else:
            if self._state.pose.snapshot(('x', 'y', 'yaw'), now, 2)['state'] != 'fresh':
                return 'pose_stale'
            if self._state.navigation_ready() is not True:
                return 'nav2_inactive'
        if not self._nav_client.server_is_ready():
            return None if initial else 'action_unavailable'
        # Đợi discovery ổn định 2 giây cho lịch sử status tới; server idle có thể chưa phát status
        # mới.
        # Status is event-driven. A new, idle server may have no sample yet; allow a
        # quiet two-second matched discovery window for its transient-local history.
        if self._status_discovered is None or now - self._status_discovered < 2:
            return 'status_syncing'
        if self._traffic is not None and not initial:
            return self._traffic.readiness(self)
        return None

    # Chỉ client sở hữu goal hiện tại và có handle mới được yêu cầu hủy; không hủy goal bên ngoài.
    def _can_cancel(self, client_id):
        if self._traffic is not None:
            return self._traffic.can_cancel(self, client_id)
        return bool(self._own_active() and self._own['client'] == client_id
                    and self._goal_handle is not None
                    and self._own['state'] != 'canceling')

    # Mọi phản hồi v2 giữ request_id và bridge_id để SCADA đối chiếu yêu cầu/epoch hiện tại.
    def _envelope(self, packet, kind, **fields):
        return dict(version=2, type=kind, request_id=packet['request_id'],
                    robot_id=self._state.robot_id, bridge_id=self._state.bridge_id, **fields)

    # Đóng gói trạng thái journal chung cho lần gửi đầu, gửi lại và truy vấn đối soát.
    def _command_reply(self, packet, record):
        return self._envelope(packet, 'command_state', command=self._ledger.public(record))

    # Các truy vấn trả dữ liệu; các lệnh thay đổi phải đi qua journal rồi mới kiểm tra/gọi ROS.
    def _handle_control(self, packet):
        kind, client_id = packet['type'], packet['client_id']
        operator = getattr(self, '_operator', None)
        if kind in ('get_operator_state', 'manual_drive', 'manual_stop', 'fleet_stop'):
            if operator is None:
                return self._envelope(packet, 'error', reason='operator_control_unavailable')
            try:
                if kind == 'fleet_stop':
                    operator.stop_fleet(packet['stop_id'])
                elif kind in ('manual_drive', 'manual_stop'):
                    operator.drive(self._state.robot_id, packet, stop=kind == 'manual_stop')
                return self._envelope(packet, 'operator_state',
                    **operator.snapshot(self._state.robot_id, client_id))
            except (ValueError, OSError) as error:
                return self._envelope(packet, 'error', reason=str(error)[:96])
        if kind in ('get_warehouse_state', 'get_warehouse_robot', 'get_warehouse_events',
                    'get_factory_state', 'get_factory_robot', 'get_factory_events'):
            warehouse = getattr(self, '_warehouse', None)
            try:
                if warehouse is None:
                    raise ValueError('warehouse_unavailable')
                view = warehouse.query(packet)
                response = view.pop('type')
                return self._envelope(packet, response, **view)
            except ValueError as error:
                return self._envelope(packet, 'error', reason=str(error))
        if kind == 'get_layout':
            info = getattr(self, '_layout_info', None)
            if info is None:
                return self._envelope(packet, 'error', reason='layout_unavailable')
            return self._envelope(packet, 'layout_state', **info,
                ready=self._layout_readiness() == 'ready')
        if kind == 'validate_goal':
            # Truy vấn đọc đi trước lease/admission: không tạo nhiệm vụ hay cấp quyền.
            geometry = (self._traffic.map if self._traffic is not None else
                        getattr(self, '_validation_map', None))
            return self._envelope(packet, 'goal_validation',
                                  **validate_static_goal(geometry, packet['pose']))
        if kind == 'get_robots':
            return self._envelope(packet, 'robots', robots=self._fleet_catalog or [dict(
                id=self._state.robot_id, name='TurtleBot3 Burger',
                namespace=self._robot_namespace,
                base_frame=self._base_frame, enabled=True)])
        # Hình học vùng được cache riêng; mỗi nhịp SCADA chỉ cần đọc trạng thái
        # các vùng đang có robot thay vì tải lại toàn bộ tọa độ zones trống.
        if kind == 'get_traffic_corridor':
            if self._traffic is None:
                view = dict(enabled=False, state='idle', reason='traffic_disabled',
                    waiting_for=None, blocking_robot=None, wait_ms=0,
                    snapshot_id='0'*32, frame_id='map', radius=0., source_fresh=False,
                    points=[], offset=0, total=0, more=False)
                if packet['offset']:
                    return self._envelope(packet, 'error', reason='invalid_offset')
            else:
                from warehouse_udp_bridge.factory.communication.snapshots import corridor_snapshot
                try:
                    view = corridor_snapshot(self._traffic, self._state.robot_id,
                        packet['offset'], client_id=client_id, snapshot_id=packet.get('snapshot_id'))
                except ValueError as error:
                    return self._envelope(packet, 'error', reason=str(error))
            return self._envelope(packet, 'traffic_corridor', **view)
        if kind in ('get_traffic_geometry', 'get_traffic_state'):
            if self._traffic is None:
                if packet['offset'] != 0:
                    return self._envelope(packet, 'error', reason='invalid_offset')
                view = dict(geometry_id='0' * 32, offset=0, total=0, more=False, zones=[])
                if kind == 'get_traffic_state':
                    view.update(enabled=False, state='idle', reason=None,
                                waiting_for=None, blocking_robot=None, wait_ms=0,
                                revision='0' * 32)
            else:
                method = (self._traffic.geometry_snapshot if kind == 'get_traffic_geometry'
                          else self._traffic.state_snapshot)
                try:
                    if kind == 'get_traffic_state':
                        view = method(self._state.robot_id, packet['offset'], client_id=client_id)
                    else:
                        view = method(self._state.robot_id, packet['offset'])
                except ValueError:
                    return self._envelope(packet, 'error', reason='invalid_offset')
            return self._envelope(packet, kind.removeprefix('get_'), **view)
        # SCADA chỉ đọc vùng để vẽ và giải thích trạng thái chờ; quyết định quyền đi nằm ở ROS.
        if kind == 'get_traffic':
            total = len(self._traffic.map.zones) if self._traffic is not None else 0
            if packet['offset'] > total:
                return self._envelope(packet, 'error', reason='invalid_offset')
            view = (self._traffic.snapshot(self._state.robot_id, packet['offset'])
                    if self._traffic is not None else dict(
                        enabled=False, state='idle', reason='traffic_disabled',
                        waiting_for=None, blocking_robot=None, wait_ms=0,
                        owned=[], zones=[], offset=packet['offset'], total=0))
            return self._envelope(packet, 'traffic', **view)
        # Polling trạng thái đồng thời cấp/gia hạn lease; quyền navigate và initialize được tính
        # riêng.
        if kind == 'get_control_state':
            client = self._ledger.lease(client_id)
            if client is None:
                return self._envelope(packet, 'error', reason='client_limit')
            warehouse = getattr(self, '_warehouse', None)
            block = warehouse.manual_block(self._state.robot_id) if warehouse is not None else None
            if operator is not None:
                block = operator.navigation_block(self._state.robot_id, client_id) or block
            reason = self._readiness() or block
            initial_reason = self._readiness(initial=True) or block
            active = self._own if self._own_active() else None
            external = self._external_active()
            owner = ('self' if active['client'] == client_id else 'external') if active else (
                'external' if external else 'none')
            state = active['state'] if active else (
                'executing' if external else ('initializing' if self._initial_record else 'idle'))
            goal_id = active['goal_id'] if active else next(iter(
                self._active_status or self._through_status), None)
            # Chỉ trả feedback còn mới cho chủ lệnh; UI không dùng tiến độ cũ hoặc của client khác.
            feedback = (self._feedback if active and owner == 'self'
                        and time.monotonic() - self._feedback_at <= 2 else None)
            return self._envelope(
                packet, 'control_state', lease_id=client['lease'],
                lease_ms=max(0, int((client['expires'] - time.monotonic()) * 1000)),
                seq_floor=client['floor'], can_navigate=reason is None,
                can_cancel=self._can_cancel(client_id), can_initialize=initial_reason is None,
                reason=reason or 'ready', state=state, owner=owner,
                active_command_id=active['id'] if active and owner == 'self' else None,
                last_command_id=client['last'], goal_id=goal_id,
                target=active['target'] if active else None, feedback=feedback)
        if kind == 'get_command':
            record = self._ledger.get(packet['command_id'], client_id)
            if record is None:
                return self._envelope(packet, 'error', reason='unknown_command')
            return self._command_reply(packet, record)
        if kind == 'get_path':
            self._sync_path_goal()
            from warehouse_udp_bridge.factory.communication.snapshots import path_confirmation
            page = self._path.page(packet.get('path_id'), packet['offset'])
            # Tuổi hình học không phải bằng chứng tuyến đã bị bỏ. Xác nhận
            # riêng chỉ có khi mission/UUID/tuyến và nguồn ROS đều khớp.
            page.update(path_confirmation(self, self._traffic))
            return self._envelope(
                packet, 'path', **page)
        # Admission/journal diễn ra trước các side effect: lệnh UDP trùng không tạo
        # goal/publish/hủy lần hai.
        info = getattr(self, '_layout_info', None)
        if kind in ('navigate', 'initial_pose', 'warehouse_control', 'factory_control') and info is not None:
            # Cancel vẫn được phép khi mặt bằng sai để người vận hành dừng chuyến.
            if (info['layout_id'] != 'current' or 'layout_id' in packet) and (
                    packet.get('layout_id') != info['layout_id'] or
                    packet.get('layout_revision') != info['layout_revision']):
                return self._envelope(packet, 'error', reason='layout_mismatch')
        record, error, new = self._ledger.admit(packet, self._sim_time())
        if error:
            return self._envelope(packet, 'error', reason=error)
        if not new:
            return self._command_reply(packet, record)
        # Kiểm tra điều kiện ngay lúc nhận lệnh, vì trạng thái có thể đã đổi sau lần polling của
        # giao diện.
        if kind in ('warehouse_control', 'factory_control'):
            try:
                warehouse = getattr(self, '_warehouse', None)
                if warehouse is None:
                    raise ValueError('warehouse_unavailable')
                if operator is not None:
                    operator.pre_action(self._state.robot_id, packet)
                if hasattr(warehouse, 'control_async'):
                    # ACK nhận lệnh khác ACK giao dịch nghiệp vụ đã hoàn tất.
                    # Journal giữ accepted; callback runtime mới ghi succeeded/rejected.
                    warehouse.control_async(packet, record, operator)
                else:
                    warehouse.control(packet)
                    if operator is not None:
                        operator.after_action(self._state.robot_id, packet)
                    record.update(state='succeeded')
            except (ValueError, OSError) as error:
                record.update(state='rejected', reason=str(error))
        elif kind == 'fleet_reset':
            try:
                if operator is None:
                    raise ValueError('operator_control_unavailable')
                operator.reset_fleet(self._state.robot_id, packet)
                record.update(state='succeeded')
            except (ValueError, OSError) as error:
                record.update(state='rejected', reason=str(error)[:96])
        elif kind in ('navigate', 'initial_pose'):
            warehouse = getattr(self, '_warehouse', None)
            reason = warehouse.manual_block(self._state.robot_id) if warehouse is not None else None
            if operator is not None:
                reason = operator.navigation_block(self._state.robot_id, client_id) or reason
            reason = reason or self._readiness(initial=kind == 'initial_pose')
            reason = reason or self._occupancy.check(packet['pose']['x'], packet['pose']['y'])
            if reason:
                record.update(state='rejected', reason=reason)
            elif kind == 'navigate':
                self._send_navigation(record)
                if operator is not None and record['state'] not in ('rejected', 'aborted'):
                    operator.after_navigation(self._state.robot_id)
            else:
                self._send_initial_pose(record)
        else:
            self._cancel_navigation(record, packet['target_command_id'])
        return self._command_reply(packet, record)

    # Chuyển pose 2D thành NavigateToPose.Goal và gắn callback vào future gửi goal/kết quả.
    def _send_navigation(self, record):
        if self._traffic is not None:
            # Có điều phối thì xếp nhiệm vụ qua FleetTraffic, thay vì gửi thẳng goal cuối.
            self._traffic.submit(self, record)
            return
        self._own = record
        self._goal_handle = None
        self._cancel_record = None
        self._feedback = None
        self._path.clear()
        self._path_goal = None
        self._goal_sent_at = time.monotonic()
        self._goal_sent_stamp = self._state._clock_stamp
        goal = NavigateToPose.Goal()
        goal.pose.header.frame_id = self._map_frame
        goal.pose.header.stamp = self.get_clock().now().to_msg()
        target = record['target']
        goal.pose.pose.position.x, goal.pose.pose.position.y = target['x'], target['y']
        goal.pose.pose.orientation.z = math.sin(target['yaw'] / 2)
        goal.pose.pose.orientation.w = math.cos(target['yaw'] / 2)
        try:
            goal_uuid = self._prepare_owned_goal(record)
            self._send_future = self._nav_client.send_goal_async(
                goal, goal_uuid=goal_uuid,
                feedback_callback=lambda msg: self._on_feedback(record, msg))
            self._send_future.add_done_callback(lambda future: self._goal_response(record, future))
        # Lỗi gửi cục bộ không chứng minh DDS chưa nhận goal, nên giữ unknown và tránh tự động gửi
        # goal mới.
        except Exception:
            # Sending may have reached DDS before a local error: retain uncertainty.
            record.update(state='unknown', reason='goal_send_failed')

    # Phản hồi chấp nhận chỉ cung cấp goal handle; kết quả hoàn tất sẽ tới qua future khác.
    def _goal_response(self, record, future):
        try:
            handle = future.result()
            if not self._owned_goal_matches(record, handle):
                if bytes(handle.goal_id.uuid).hex() != record.get('goal_id'):
                    record.update(state='unknown', reason='goal_uuid_mismatch')
                    return
                # UUID đúng nhưng ACK đến sau clock reset: chỉ giữ handle để hủy.
                record.update(state='unknown', reason='clock_reset')
                if record is self._own and handle.accepted:
                    self._goal_handle = handle
                    result_future = handle.get_result_async()
                    self._result_future = result_future
                    result_future.add_done_callback(lambda done: self._goal_result(record, done))
                return
            if not handle.accepted:
                self._retire_owned_goal(record['goal_id'])
                record.update(state='rejected', reason='nav2_rejected')
                self._path.clear()
                return
            record.update(state='accepted', reason=None)
            # Callback mang record ban đầu; chỉ goal hiện tại được gắn handle vào trạng thái đang
            # quản lý.
            if record is self._own:
                self._goal_handle = handle
                self._sync_path_goal()
            result_future = handle.get_result_async()
            self._result_future = result_future
            result_future.add_done_callback(lambda done: self._goal_result(record, done))
        except Exception:
            record.update(state='unknown', reason='goal_response_failed')

    # Bỏ feedback goal cũ hoặc đã kết thúc; lưu tiến độ mới nhất và thời điểm nhận cho giao diện.
    def _on_feedback(self, record, message):
        if record is not self._own or record['state'] in TERMINAL:
            return
        # Feedback còn tới trong lúc hủy không được chuyển trạng thái ngược từ canceling sang
        # executing.
        if record['state'] != 'canceling':
            record.update(state='executing', reason=None)
        feedback = message.feedback
        # ROS Duration gồm giây/nano giây; chuyển thành số giây ngắn gọn để gửi JSON.

        def seconds(duration):
            return round(duration.sec + duration.nanosec / 1e9, 3)
        values = dict(distance=round(float(feedback.distance_remaining), 3),
                      elapsed=seconds(feedback.navigation_time),
                      eta=seconds(feedback.estimated_time_remaining),
                      recoveries=int(feedback.number_of_recoveries))
        if all(math.isfinite(value) and 0 <= value <= 10000000 for value in values.values()):
            self._feedback, self._feedback_at = values, time.monotonic()

    # Kết quả action xác định succeeded/canceled/aborted và hoàn tất lệnh cancel liên quan nếu có.
    def _goal_result(self, record, future):
        try:
            status = future.result().status
            state = {4: 'succeeded', 5: 'canceled', 6: 'aborted'}.get(status, 'unknown')
            record.update(state=state, reason=None if state != 'unknown' else 'unexpected_result')
        except Exception:
            record.update(state='unknown', reason='result_unavailable')
        if record['state'] in TERMINAL:
            self._retire_owned_goal(record.get('goal_id'))
        if record is self._own:
            self._path.clear()
            self._feedback = None
            if record['state'] in TERMINAL:
                self._goal_handle = None
                self._active_status.pop(record['goal_id'], None)
            # Lệnh cancel có record riêng, kết quả của goal đích mới xác nhận thành công hay hủy
            # quá muộn.
            cancel = self._cancel_record
            if cancel is not None and cancel['state'] not in TERMINAL:
                if record['state'] == 'canceled':
                    cancel.update(state='succeeded', reason='target_canceled')
                elif record['state'] in ('succeeded', 'aborted', 'rejected'):
                    cancel.update(state='rejected', reason='too_late')

    # Hủy theo command_id thuộc đúng client, chỉ dùng handle của goal bridge đang quản lý.
    def _cancel_navigation(self, record, target_id):
        if self._traffic is not None:
            self._traffic.cancel(self, record, target_id)
            return
        target = self._ledger.get(target_id, record['client'])
        if target is None or target['kind'] != 'navigate':
            record.update(state='rejected', reason='not_owned_goal')
            return
        if target['state'] in TERMINAL:
            record.update(
                state='succeeded' if target['state'] == 'canceled' else 'rejected',
                reason='target_canceled' if target['state'] == 'canceled' else 'too_late')
            return
        if target is not self._own or self._goal_handle is None:
            record.update(state='rejected', reason='goal_handle_pending')
            return
        if self._cancel_record is not None and self._cancel_record['state'] not in TERMINAL:
            record.update(state='rejected', reason='cancel_pending')
            return
        self._cancel_record = record
        record.update(state='canceling', goal_id=target['goal_id'])
        target.update(state='canceling')
        try:
            future = self._goal_handle.cancel_goal_async()
            future.add_done_callback(lambda done: self._cancel_response(record, target, done))
        except Exception:
            record.update(state='unknown', reason='cancel_response_unknown')

    # ACK cancel chỉ cho biết server đưa goal vào danh sách hủy; chờ kết quả canceled
    # trong _goal_result mới kết luận lệnh hủy đã thành công.
    def _cancel_response(self, record, target, future):
        if record['state'] in TERMINAL:
            return
        try:
            response = future.result()
            # Server phải xác nhận đúng UUID đích; danh sách hủy rỗng/khác UUID nghĩa là yêu cầu bị
            # từ chối.
            matches = any(bytes(g.goal_id.uuid).hex() == target['goal_id']
                          for g in response.goals_canceling)
            if not matches:
                record.update(state='rejected', reason='cancel_rejected')
                if target['state'] == 'canceling':
                    target.update(state='executing', reason=None)
        except Exception:
            record.update(state='unknown', reason='cancel_response_unknown')

    # Phát vị trí ban đầu kèm covariance để AMCL khởi tạo phân bố; chờ quan sát xác nhận
    # thay vì coi publish thành công là robot đã định vị xong.
    def _send_initial_pose(self, record):
        if getattr(self, '_localization_source', 'amcl') == 'ground_truth':
            record.update(state='rejected', reason='ground_truth_auto_localization')
            return
        self._initial_record = record
        self._initial_sent = time.monotonic()
        self._initial_stamp = self._state._clock_stamp
        self._amcl_after_initial = False
        message = PoseWithCovarianceStamped()
        message.header.frame_id = self._map_frame
        message.header.stamp = self.get_clock().now().to_msg()
        target = record['target']
        message.pose.pose.position.x, message.pose.pose.position.y = target['x'], target['y']
        message.pose.pose.orientation.z = math.sin(target['yaw'] / 2)
        message.pose.pose.orientation.w = math.cos(target['yaw'] / 2)
        # Độ bất định ban đầu: phương sai x/y 0,25 m² và yaw (π/12)² rad² để AMCL tạo phân bố.
        message.pose.covariance[0] = message.pose.covariance[7] = .25
        message.pose.covariance[35] = (math.pi / 12) ** 2
        try:
            self._initial_publisher.publish(message)
            record.update(state='accepted', reason='waiting_amcl_pose')
            self._path.clear()
        except Exception:
            record.update(state='unknown', reason='initial_pose_publish_unknown')

# 3. Liên kết nội bộ sau định nghĩa để tránh vòng import.
from warehouse_udp_bridge.factory.robot.state import ControlLedger
from warehouse_udp_bridge.factory.robot.state import OccupancyMap
from warehouse_udp_bridge.factory.robot.state import PathCache
from warehouse_udp_bridge.factory.robot.state import TERMINAL
from warehouse_udp_bridge.factory.traffic.validation import live_map_geometry
from warehouse_udp_bridge.factory.robot.state import stamp_ns
from warehouse_udp_bridge.factory.traffic.validation import validate_static_goal
from warehouse_udp_bridge.factory.robot.state import yaw_from_quaternion
