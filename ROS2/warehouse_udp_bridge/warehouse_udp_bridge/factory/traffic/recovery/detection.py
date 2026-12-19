"""Phát hiện và xử lý cặp xe kẹt; chỉ cho lùi sau bằng chứng dừng và kiểm tra an toàn."""

# CÁCH ĐỌC CHO NGƯỜI MỚI
# 1. Đọc lớp/hàm chính để biết đầu vào và trạng thái được lưu.
# 2. Đọc các callback/tick để theo dõi dữ liệu và quyết định.
# 3. Đọc nhánh chờ/lỗi cuối cùng; tọa độ dùng mét, góc ROS dùng radian.

# 1. Phụ thuộc và kiểu dữ liệu.
from rclpy.qos import DurabilityPolicy
from nav_msgs.msg import OccupancyGrid
from rclpy.qos import QoSProfile
from rclpy.qos import ReliabilityPolicy
from dataclasses import dataclass
from collections import deque
import math
import time

# 2. Luồng xử lý và các khối chức năng.
class SourceWait:
    # KHỞI TẠO: chuẩn bị dữ liệu, subscription/client/timer cần dùng; đọc phần này trước để biết đối tượng giữ những trạng thái nào.
    def __init__(self, timeout=8., stable_for=.1):
        self.timeout, self.stable_for = timeout, stable_for
        self.budget = WaitBudget()
        self.waited = False
        self.fresh_since = None

    def update(self, now, fresh, clock_advancing):
        if fresh and not self.waited:
            return True
        self.waited = True
        self.budget.update(now, clock_advancing)
        if fresh:
            if self.fresh_since is None:
                self.fresh_since = now
            if now-self.fresh_since >= self.stable_for:
                return True
        else:
            self.fresh_since = None
        if self.budget.elapsed >= self.timeout:
            raise TimeoutError('native_source_timeout')
        return False

def parked_bodies(coordinator, owner, now):
    """Không suy đoán xe dừng từ một mẫu Twist bằng 0 hoặc TF đã cũ."""
    return [(key, coordinator.robots[key].pose) for key in coordinator.robots
            if key != owner and coordinator.robots[key].pose is not None and
            (not coordinator._fresh(coordinator.robots[key], now)
             or coordinator.parked(key, now)
             or coordinator._held_peer_stopped(owner, key, now)
             # WAIT mới có proof BT + odom, nhưng vẫn giữ NavigateToPose.
             # Vì vậy không thể chỉ nhận diện xe đỗ bằng state == idle.
             or (key in getattr(coordinator, 'yielded', ())
                 and coordinator.stationary_peer(owner, key, now)))]

class ParkedNavigationMixin:
    """Cấp dữ liệu planner và quản lý thử đường vòng, không tự dịch chuyển xe đỗ."""

    def _init_parked_navigation(self):
        qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                         durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.parked_publishers = {key: context.create_publisher(
            OccupancyGrid, context._robot_namespace+'/parked_costmap', qos)
            for key, context in self.contexts.items()}
        self.stationary_body_publishers = ({key: context.create_publisher(
            OccupancyGrid, context._robot_namespace+'/stationary_body_costmap', qos)
            for key, context in self.contexts.items()}
            if self.map.spatial.get('stationary_yield') else {})
        self.parked_published_at = -math.inf
        self.parked_snapshots = {}

    def _publish_parked_obstacles(self, now):
        if now-self.parked_published_at < .20:
            return
        self.parked_published_at = now
        grid = self.map.occupancy
        snapshots = getattr(self, 'parked_snapshots', {})
        self.parked_snapshots = snapshots
        for key, publisher in self.parked_publishers.items():
            # Chưa từng biết pose của peer: không phát mask trống giả. Khi đã
            # biết nhưng nguồn cũ, parked_bodies giữ vị trí cuối làm vật cản.
            if (not self.coordinator._fresh(self.coordinator.robots[key], now) or
                    any(robot.pose is None for peer, robot in self.coordinator.robots.items()
                        if peer != key)):
                continue
            bodies = parked_bodies(self.coordinator, key, now)
            retreat = (self._pair_backup_mask_peers(key, now)
                       if getattr(self, 'pair_backup', None) is not None else frozenset())
            fingerprint = (tuple((peer, round(p[0], 3), round(p[1], 3))
                                 for peer, p in bodies), tuple(sorted(retreat)),
                           self.pair_backup['id'] if retreat else None)
            previous = snapshots.get(key)
            # Snapshot transient-local đã được DDS giữ lại. Không phát lại
            # cả ảnh 5 Hz khi xe đứng yên; vẫn làm mới tối đa mỗi 2 giây.
            if previous and previous[0] == fingerprint and now-previous[1] < 2.:
                continue
            snapshots[key] = (fingerprint, now)
            message = OccupancyGrid()
            message.header.frame_id = self.contexts[key]._map_frame
            message.header.stamp = self.contexts[key].get_clock().now().to_msg()
            message.info.resolution = grid.resolution
            message.info.width, message.info.height = grid.width, grid.height
            x, y, yaw = grid.origin
            message.info.origin.position.x, message.info.origin.position.y = x, y
            message.info.origin.orientation.z = math.sin(yaw/2)
            message.info.origin.orientation.w = math.cos(yaw/2)
            # Đây là vùng cấm cho TÂM xe, không phải footprint giả. Layer
            # global được đặt SAU inflation để không cộng kích thước hai lần.
            # Đường dự kiến chừa sai số bám đường 5 cm và giản lược 3 mm;
            # ngưỡng kiểm chuyển động thật là 0,48 m với cấu hình factory. Local costmap
            # vẫn dùng thân peer thật, lidar và inflation của YAML như trước.
            radius = (self.map.robot_radius+self.coordinator.spatial_radius +
                      self.map.spatial['path_tolerance']+.003)
            # Chỉ factory simple mở rộng biên quanh xe WAIT đã có proof.
            # 0,60 m là khoảng cách TÂM; không phải bán kính thân robot.
            from warehouse_udp_bridge.factory.traffic.policy import WAIT_BODY_CLEARANCE
            wait_radius = max(radius, WAIT_BODY_CLEARANCE) if self.map.spatial.get('simple_traffic') else radius
            waiters = getattr(self.coordinator, 'yielded', ())
            message.data = peer_costmap_data(
                grid, [(point[0], point[1], 0.) for _, point in bodies],
                [self.map.robot_radius if peer in retreat else wait_radius if peer in waiters else radius
                 for peer, _ in bodies], packed=True)
            publisher.publish(message)
            local_publisher = getattr(self, 'stationary_body_publishers', {}).get(key)
            if local_publisher is not None:
                # Local DWB phải thấy cùng biên tránh peer với gate. Chỉ vẽ
                # thân peer + biên peer + sai số bám đường, rồi để inflation
                # cộng footprint xe mình. Như vậy local chừa cùng khoảng
                # cách ~0,53 m với global, trước biên gate 0,48 m; tránh
                # DWB cắt góc rồi mới bị gate dừng. Không sao chép mask
                # cấm TÂM global vào local để cộng footprint lần thứ hai.
                local = OccupancyGrid()
                local.header, local.info = message.header, message.info
                local.data = peer_costmap_data(
                    grid, [(point[0], point[1], 0.) for _, point in bodies],
                    [self.map.robot_radius if peer in retreat else
                     wait_radius-self.map.robot_radius if peer in waiters else
                     self.coordinator.spatial_radius+self.map.spatial['path_tolerance']
                     for peer, _ in bodies],
                    packed=True)
                local_publisher.publish(local)
                if retreat and self.pair_backup['mask_published_at'] is None:
                    # Bước lùi chỉ đọc map sau khi cả hai mask đã được phát.
                    # Peer khác và mọi vật cản tĩnh giữ nguyên như bình thường.
                    self.pair_backup['mask_published_at'] = now
                    stamp = message.header.stamp
                    self.pair_backup['mask_stamp'] = stamp.sec*10**9+stamp.nanosec

    def _plan(self, robot_id, purpose):
        if purpose == 'pair_resume':
            # Hai costmap nhận thân xe dừng cùng lúc. Chỉ chờ một lần khi
            # pose thực đổi; không chờ thêm 1,5 s sau mỗi thử planner của cặp.
            now = time.monotonic()
            group = getattr(self, 'pair_recovery', None)
            if group and now < group.get('mask_ready_at', -math.inf):
                mission = self.missions[robot_id]
                mission.pending_plan, mission.plan_at = purpose, now
                mission.record['reason'] = 'planning_route'
                return
            return super()._plan(robot_id, purpose)
        if purpose in ('initial', 'coordinated_resume'):
            now = time.monotonic()
            mission = self.missions[robot_id]
            # Global costmap cập nhật 1 Hz. Khi có xe đỗ ở gần, đợi snapshot
            # được gộp trước kế hoạch đầu, tránh xe đi theo path lập trước khi
            # layer nhận vùng tránh rồi tự tiến vào vùng không có đường thoát.
            nearby = tuple(peer for peer, point in parked_bodies(
                self.coordinator, robot_id, now)
                if math.dist(self.coordinator.robots[robot_id].pose, point) < 2.)
            mask_key = (purpose, getattr(mission, 'serial', None), nearby)
            if nearby and getattr(mission, 'parked_mask_key', None) != mask_key:
                # Sau bàn giao cũng phải đợi costmap nhận thân xe nhường,
                # trước khi Nav2 tính đường đi qua từ pose mới.
                mission.parked_mask_key = mask_key
                mission.parked_mask_ready_at = now+1.5
            if now < getattr(mission, 'parked_mask_ready_at', -math.inf):
                mission.pending_plan, mission.plan_at = purpose, now
                mission.record['reason'] = 'planning_route'
                return
        super()._plan(robot_id, purpose)

    def _pause_traffic_timers(self, now):
        super()._pause_traffic_timers(now)
        for mission in self.missions.values():
            budget = getattr(mission, 'parked_wait_budget', None)
            if budget is not None:
                budget.update(now, False)

    def _manage_parked_blocker(self, key, mission, status, now):
        blockers = tuple(status.get('blockers') or ())
        seen, gate_reason = self.gate_reasons.get(key, (0., ''))
        gate_blocked = (now-seen <= 2. and gate_reason in (
            'peer_region_occupied', 'rotation_only_peer_clearance'))
        if not blockers and gate_blocked:
            point = self.coordinator.robots[key].pose
            blockers = tuple(peer for peer, pose in parked_bodies(self.coordinator, key, now)
                             if math.dist(point, pose) <= self.map.robot_radius +
                             self.coordinator.spatial_radius+.10)
        if not blockers or not all(self.coordinator.parked(peer, now) for peer in blockers):
            return False
        if (not gate_blocked and status['permitted']
                and (mission.handle is None or mission.path_valid)
                and self._can_run_prefix(key, mission)):
            return False  # Vẫn còn đoạn an toàn thì cho xe tiến bình thường.
        if not hasattr(mission, 'parked_wait_budget'):
            mission.parked_wait_budget = WaitBudget()
            mission.parked_progress_mark = self.coordinator.robots[key].pose
            mission.parked_replans = 0
        point = self.coordinator.robots[key].pose
        if math.dist(point, mission.parked_progress_mark) >= .10:
            mission.parked_progress_mark = point
            mission.parked_wait_budget.reset()
        elapsed = mission.parked_wait_budget.update(now)
        mission.parked_blocked_at = now
        mission.parked_blockers = blockers
        mission.record['reason'] = 'parked_robot_blocking:'+','.join(blockers)
        if elapsed >= self.map.spatial['recovery_wait_timeout']:
            self._fault(key, mission.record['reason'])
        elif (elapsed >= self.map.spatial['replan_wait']
              and mission.parked_replans < self.map.spatial['max_recovery_attempts']):
            # Hủy goal cũ và xác nhận dừng theo cơ chế switch hiện có rồi
            # gọi lại Nav2 tới ĐÍCH GỐC. Không chọn hốc chờ xe đã đỗ đi qua.
            self._begin_switch((key,), 'parked_replan')
        return True

    def snapshot(self, robot_id, offset=0):
        value = super().snapshot(robot_id, offset)
        mission = self.missions.get(robot_id)
        if (mission is not None and mission.record['state'] not in TERMINAL
                and not mission.fault and time.monotonic()-getattr(
                    mission, 'parked_blocked_at', -math.inf) < 1.):
            # Có quyền hình học nhưng gate chặn vẫn phải hiển thị đang chờ,
            # tránh SCADA báo moving khi xe chỉ được quay tại chỗ.
            value.update(state='blocked', reason='parked_robot_blocking',
                         blocking_robot=mission.parked_blockers[0],
                         wait_ms=int(1000*mission.parked_wait_budget.elapsed))
        return value

class PairRecoveryMixin:
    """Bàn giao cặp bằng chứng dừng; factory còn dùng cho nhường tại chỗ."""

    def _init_recovery(self):
        super()._init_recovery()
        self.pair_recovery = None
        self._init_pair_backup()

    def readiness(self, selected=None):
        reason = super().readiness(selected)
        group = getattr(self, 'pair_recovery', None)
        if (reason is None and group and selected is not None
                and selected._state.robot_id in group['robots']):
            return 'traffic_settling'
        return reason

    def _pair_members(self, key):
        group = getattr(self, 'yield_group', None)
        if group and key in group['robots'] and len(group['robots']) == 2:
            return tuple(group['robots'])
        mission = self.missions[key]
        peers = set(self.coordinator.robots[key].blockers)
        peers.update(getattr(mission, 'yield_blockers', ()))
        for peer, robot in self.coordinator.robots.items():
            if key in robot.blockers:
                peers.add(peer)
        peers = [p for p in peers if p != key and p in self.missions
                 and self.missions[p].record['state'] not in TERMINAL]
        return (key, peers[0]) if len(peers) == 1 else ()

    # BẮT ĐẦU THOÁT KẸT: xác nhận cặp xe và thiết lập trạng thái dùng chung để hai xe không tự phục hồi ngược nhau.
    def _begin_pair_recovery(self, keys, now):
        if getattr(self, 'pair_recovery', None):
            return set(keys) <= set(self.pair_recovery['robots'])
        if (len(keys) != 2 or any(
                k not in self.missions or self.missions[k].fault
                or self.missions[k].cancel_requested
                or self.missions[k].record['state'] in TERMINAL
                or getattr(self.missions[k], 'native_backup', None) is not None for k in keys)):
            return False
        self.pair_recovery = dict(robots=tuple(keys), missions={k: self.missions[k] for k in keys},
                                  phase='stopping', baselines={}, routes={}, tried=set(),
                                  steps={k: 0 for k in keys}, distance={k: 0. for k in keys},
                                  backup_attempts={k: 0 for k in keys},
                                  rejected=set(), runner=None, candidate=None,
                                  live_keys=tuple(keys),
                                  budget=WaitBudget(), retry_at=now, fingerprint=None)
        if self.map.spatial.get('factory_coordination'):
            self.pair_recovery['stationary_yield'] = True
        self.yield_group = None
        self.switch = None
        self._stop_pair(now)
        return True

    def _stop_pair(self, now):
        group = self.pair_recovery
        from warehouse_udp_bridge.factory.traffic.yielding import capture_route
        # Lưu tuyến/progress khi còn nguyên; sau đây quyền bị thu về điểm thân.
        group['intent'] = {key: capture_route(self, key) for key in group['robots']}
        self.switch = None
        self.coordinator._yield_waiters.clear()
        group.update(phase='stopping', candidate=None, runner=None, tried=set(),
                     baselines=dict(group.get('baselines', {})))
        group['budget'].reset()
        for key in group['robots']:
            mission = self.missions[key]
            if mission.record['state'] in TERMINAL or mission.cancel_requested or mission.fault:
                continue
            group['baselines'][key] = self.coordinator.robots[key].version
            if key in self.coordinator.routes and self.coordinator.robots[key].state != 'stopping':
                self.coordinator.pause_for_replan((key,), now)
            # Callback planner cũ phải bị loại, kể cả khi ACK đến sau yêu cầu dừng.
            mission.plan_serial += 1
            if mission.plan_handle is not None:
                mission.plan_handle.cancel_goal_async()
            mission.planning, mission.plan_handle = False, None
            mission.pending_plan = mission.pending_since = None
            mission.pending_result = None
            mission.switching, mission.path_valid = True, False
            mission.switch_cancel_sent = False
            mission.record.update(state='executing', reason='waiting_for_region')
            if mission.handle is not None:
                mission.switch_cancel_sent = True
                self._cancel_handle(key)

    def _fault(self, key, reason):
        if reason == 'no_safe_recovery' and key in self.missions:
            keys = self._pair_members(key)
            if keys and self._begin_pair_recovery(keys, time.monotonic()):
                return
            group = getattr(self, 'pair_recovery', None)
            if group and key in group['robots']:
                return
        super()._fault(key, reason)

    def _fail_yield_group(self):
        group = getattr(self, 'yield_group', None)
        if group and self._begin_pair_recovery(tuple(group['robots']), time.monotonic()):
            return
        super()._fail_yield_group()

    # ĐIỀU PHỐI: chọn bước tiếp theo từ trạng thái hiện tại, các điều kiện dừng/chờ phải được xét trước khi cho đi.
    def _manage(self, now):
        if getattr(self, 'pair_recovery', None) is None:
            super()._manage(now)
        else:
            self._manage_outside_pair(now)

    def _switch_tick(self, now):
        if getattr(self, 'pair_recovery', None) is None:
            super()._switch_tick(now)

    def _pause_traffic_timers(self, now):
        super()._pause_traffic_timers(now)
        if getattr(self, 'pair_recovery', None):
            self.pair_recovery['budget'].update(now, False)
            if 'plan_budget' in self.pair_recovery:
                self.pair_recovery['plan_budget'].update(now, False)

    def _result(self, key, mission, serial, future, *, wait_for_pose=True):
        if self.missions.get(key) is mission and mission.serial == serial:
            try:
                if future.result().status in (4, 5, 6):
                    version = self.coordinator.robots[key].version
                    group = getattr(self, 'pair_recovery', None)
                    if group and key in group['robots']:
                        group['baselines'][key] = version
                    if getattr(mission, 'pair_outside_hold', None):
                        mission.pair_outside_hold['baseline'] = version
            except Exception:
                pass
        super()._result(key, mission, serial, future, wait_for_pose=wait_for_pose)

    def _manage_outside_pair(self, now):
        # Robot thứ ba vẫn được bảo vệ khỏi progress_timeout khi chờ cặp
        # đang phục hồi. Chặng của nó được dừng riêng, không chiếm switch của cặp.
        members = self.pair_recovery['robots']
        for key, mission in tuple(self.missions.items()):
            if (key in members or mission.record['state'] in TERMINAL or mission.fault
                    or mission.cancel_requested or mission.switching or mission.planning
                    or mission.route is None or mission.handle is None):
                continue
            robot = self.coordinator.robots[key]
            path, _, _ = self.coordinator._remaining(key, robot.authorized)
            length = sum(math.dist(a, b) for a, b in zip(path, path[1:])) if path else 0.
            boundary = bool(robot.blockers and length < .18)
            if (self.coordinator.is_permitted(key, now) and not boundary
                    and (mission.path_valid or self._first_path_pending(key, mission, now))):
                mission.pair_outside_blocked = None
                continue
            began = getattr(mission, 'pair_outside_blocked', None)
            if began is None:
                mission.pair_outside_blocked = now
                continue
            if now-began < self.map.spatial['traffic_hold_delay']:
                continue
            self.coordinator.pause_for_replan((key,), now)
            mission.pair_outside_hold = dict(baseline=robot.version)
            mission.switching, mission.path_valid = True, False
            mission.switch_cancel_sent = True
            self._cancel_handle(key)

    def _settle_outside_pair(self, now, fresh, external):
        if not fresh or external:
            return
        for key, mission in tuple(self.missions.items()):
            hold = getattr(mission, 'pair_outside_hold', None)
            if hold is None:
                continue
            if mission.record['state'] in TERMINAL:
                if self.coordinator.robots[key].state == 'idle':
                    mission.pair_outside_hold = None
                    mission.switching = False
                continue
            if (mission.cancel_requested or mission.fault
                    or not self._pair_stopped(key, hold['baseline'], now)):
                continue
            try:
                self.coordinator.clear_active_leg(key, now)
                group = getattr(self, 'pair_recovery', None)
                if group and group.get('stationary_yield'):
                    # Xe thứ ba đã bị giữ dừng cũng phải trở thành vật cản
                    # đứng yên của planner. Không xếp lại một dải tương lai
                    # cho nó trong lúc hai xe khác đang bàn giao quyền.
                    self.coordinator.trim_stopped_reservations((key,), now)
                    hold['settled'] = True
                    for owner in group['robots']:
                        peers = self.coordinator._yield_waiters.get(owner, ())
                        self.coordinator._yield_waiters[owner] = tuple(
                            dict.fromkeys((*peers, key)))
                    continue
                self._install_traffic_hold(key, now)
                mission.pair_outside_hold = None
                mission.pair_outside_blocked = None
            except TrafficError:
                continue

    def _finish_cancel(self, key):
        state = getattr(self, 'pair_backup', None)
        if state is not None and state['key'] == key:
            return  # ACK hủy chưa đủ: còn phải đợi BackUp terminal và odom dừng mới.
        super()._finish_cancel(key)

    def _finish(self, key, state, reason=None):
        group = getattr(self, 'pair_recovery', None)
        if (group and key in group['robots'] and state == 'aborted'
                and reason in ('nav2_failed', 'planner_unavailable', 'no_safe_recovery')):
            self._stop_pair(time.monotonic())
            return
        super()._finish(key, state, reason)

    def _plan_failed(self, key, mission, serial, reason):
        group = getattr(self, 'pair_recovery', None)
        if (group and group.get('candidate') == key and mission.plan_purpose == 'pair_resume'
                and self.missions.get(key) is mission and mission.plan_serial == serial):
            mission.planning, mission.plan_handle = False, None
            mission.pending_plan = mission.pending_since = None
            group['plan_failed'] = True
            group['last_error'] = reason
            mission.record['reason'] = 'waiting_for_region'
            return
        super()._plan_failed(key, mission, serial, reason)

    def _pair_live(self, group):
        return tuple(k for k in group['robots'] if self.missions[k].record['state'] not in TERMINAL
                     and not self.missions[k].cancel_requested and not self.missions[k].fault)

    def _pair_stopped(self, key, baseline, now):
        mission, context = self.missions[key], self.contexts[key]
        robot = self.coordinator.robots[key]
        # Pause có thể được tạo lại sau baseline của nhóm. Phải chờ mẫu mới
        # hơn CẢ HAI mốc, không dùng bằng chứng dừng của vòng phục hồi trước.
        baseline = max(baseline, self.coordinator._spatial_paused.get(key, baseline))
        return (self.coordinator.status(key, now)['fresh'] and robot.stopped
                and robot.version > baseline and mission.handle is None and not mission.sending
                and not mission.planning and not context._active_status
                and not context._through_status and not context._waypoints_status)

    def _hold_pair(self, keys, now):
        for key in keys:
            if key in self.coordinator.routes:
                self.coordinator.clear_active_leg(key, now)
            self.coordinator.hold_recovery_position(key, now)
            mission = self.missions[key]
            mission.yielding, mission.yield_wait_at = False, None
            mission.traffic_held = True
            mission.switching, mission.path_valid = True, False
        group = self.pair_recovery
        live = self._pair_live(group)
        if all(k in self.coordinator._spatial_paused and self.coordinator.robots[k].stopped
               and self.coordinator.routes[k].length <= 1e-9 for k in live):
            # Odom xe đứng yên vẫn trôi vài micromét. Khi thử ứng viên khác,
            # làm mới quyền điểm của TẤT CẢ xe đã chứng minh dừng trước khi
            # protect_yield_departure so khớp pose; không giữ một điểm cũ
            # khiến nhóm mắc mãi ở rehold dù pair_stop_ready đã đúng.
            outside = tuple(k for k, m in self.missions.items() if k not in group['robots']
                            and getattr(m, 'pair_outside_hold', None)
                            and m.pair_outside_hold.get('settled')
                            and k in self.coordinator._spatial_paused)
            protected = (*live, *outside)
            self.coordinator.trim_stopped_reservations(protected, now)
            for key in live:
                self.coordinator.protect_yield_departure(
                    key, tuple(k for k in protected if k != key), now)
        fingerprint = tuple((k, round(self.coordinator.robots[k].pose[0], 2),
                             round(self.coordinator.robots[k].pose[1], 2))
                            for k in group['robots'])
        if fingerprint != group.get('mask_fingerprint'):
            group.update(mask_fingerprint=fingerprint, mask_ready_at=now+1.5)

    def _pair_plan(self, key, now, releasing=False):
        group = self.pair_recovery
        held = tuple(k for k in group['robots'] if k != key
                     and k in self.coordinator._spatial_paused
                     and self.coordinator.robots[k].stopped)
        if held:
            # Quyền có thể đã được thay bởi lượt planner trước trong khi
            # nhóm quay lại ready. "stopped" chưa đủ: cần baseline pause,
            # terminal và mẫu odom MỚI cho cả ứng viên lẫn xe đang giữ chỗ.
            # Nếu chưa đủ thì dừng/chứng minh lại; không để lỗi dự kiến này
            # thoát lên gateway và đóng băng toàn đội.
            try:
                if any(not self._pair_stopped(k, group['baselines'].get(k, -1), now)
                       for k in (key, *held)):
                    raise TrafficError('pair_stop_proof_pending')
                self.coordinator.trim_stopped_reservations((key, *held), now)
                self.coordinator.protect_yield_departure(key, held, now)
            except TrafficError as error:
                group['last_error'] = str(error)
                self._stop_pair(now)
                return False
        mission = self.missions[key]
        mission.switching = True
        self.switch = dict(robots=(key,), kind='pair_resume', routes=None, proposal=None,
                           started=now, failed=False, budget=WaitBudget())
        group.update(candidate=key, phase='release_plan' if releasing else 'plan',
                     plan_failed=False, plan_started=now,
                     plan_budget=WaitBudget(last=now, valid=True))
        self._plan(key, 'pair_resume')
        return True

    def _pair_stall_fingerprint(self):
        """Không coi planner/UUID mới là không gian mới để thử cùng xe mãi."""
        group = self.pair_recovery
        return (tuple((k, round(self.coordinator.robots[k].pose[0], 2),
                       round(self.coordinator.robots[k].pose[1], 2))
                      for k in group['robots']),
                tuple((k, tuple((round(p[0], 2), round(p[1], 2)) for p in route.points))
                      for k, route in sorted(group['routes'].items())),
                self._pair_fingerprint())

    def _pair_wait(self, now):
        group = self.pair_recovery
        self.switch = None
        group.update(phase='waiting', retry_at=now+2., fingerprint=self._pair_fingerprint())
        for key in self._pair_live(group):
            self.missions[key].record['reason'] = 'waiting_for_region'

    def _pair_fingerprint(self):
        # Chỉ thay đổi BÊN NGOÀI cặp mới mở lại ngân sách lùi, tránh lùi vô hạn.
        group = self.pair_recovery
        return tuple((k, round(r.pose[0], 1), round(r.pose[1], 1),
                      getattr(r, 'state', ''), len(self.coordinator.spatial_paths.get(k, ())))
                     for k, r in self.coordinator.robots.items() if k not in group['robots']
                     and any(math.dist(r.pose, self.coordinator.robots[peer].pose) < 2.
                             for peer in group['robots']))

    def _pair_backup_candidates(self, now):
        group, choices = self.pair_recovery, []
        cfg = self.map.spatial['native_backup']
        for key in self._pair_live(group):
            if (key in group['rejected'] or group['steps'][key] >= 3
                    or group['backup_attempts'][key] >= 3
                    or group['distance'][key]+cfg['step'] > cfg['max_distance']+1e-6):
                continue
            robot = self.coordinator.robots[key]
            yaw = self.coordinator._spatial_yaws.get(key)
            if yaw is None:
                continue
            peers = tuple(k for k in group['robots'] if k != key
                          and k in self.coordinator._spatial_paused)
            try:
                if peers:
                    self.coordinator.protect_yield_departure(key, peers, now)
                path = pair_rear_path(self.map, (*robot.pose, yaw), cfg['step'])
                if self.coordinator._spatial_blockers(key, path, now):
                    continue
                gains = []
                for peer in peers:
                    # Peer đã terminal và bị giữ dừng: cần lùi xa THÂN xe
                    # đó, không phải xa toàn bộ đường dự kiến cũ. Hai xe
                    # ngược chiều trên cùng đường luôn có khoảng cách tới
                    # đường cũ bằng 0, dù lùi làm chúng cách xa rõ rệt.
                    point = self.coordinator.robots[peer].pose
                    gains.append(math.dist(path[-1], point)-math.dist(robot.pose, point))
                if gains and min(gains) >= -.001 and max(gains) > .002:
                    choices.append((-max(gains), self.coordinator.robots[key].sequence, key))
            except TrafficError:
                continue
        return [row[-1] for row in sorted(choices)]

    def _stationary_pass_cleared(self, group, runner, waiters, now):
        """Chỉ trả chuyến khi xe đi trước đã ra khỏi đường của xe đang chờ.

        Khoảng cách hai tâm tăng 20 cm chưa đủ: hai xe có thể vẫn đang tiến
        về nhau. Kiểm cả đường chờ lẫn phần đường runner còn được cấp.
        """
        from warehouse_udp_bridge.factory.traffic.yielding import local_release_ready
        if local_release_ready(self, runner, waiters, now):
            return True  # Chỉ mở bước thử planner; chưa cấp vận tốc cho xe chờ.
        clearance = 2*self.coordinator.spatial_radius+.05
        point = self.coordinator.robots[runner].pose
        # Chặng có thể đã kết thúc trước khi journal cập nhật terminal/đổi
        # dock stage. Hết route chỉ bỏ dải tương lai, thân xe vẫn là vật cản.
        remaining = (self.coordinator._remaining(
            runner, self.coordinator.robots[runner].authorized)[0]
            if runner in self.coordinator.routes else (point,))
        for key in waiters:
            route = self.missions[key].route
            if route is None or paths_conflict((point,), route.points, clearance):
                return False
            if remaining and paths_conflict(
                    remaining, (self.coordinator.robots[key].pose,), clearance):
                return False
        return True

    def _try_pair_backup(self, live, now):
        """Một lần bàn giao lùi; không đặt lại ngân sách khi thử planner."""
        group = self.pair_recovery
        for key in self._pair_backup_candidates(now):
            try:
                self.coordinator.protect_yield_departure(
                    key, tuple(k for k in live if k != key), now)
            except TrafficError as error:
                group['last_error'] = str(error)
                continue
            if self._start_pair_backup(key, now):
                group['backup_attempts'][key] += 1
                group.update(phase='backing', candidate=key)
                return True
        return False

    def _pair_recovery_tick(self, now, fresh, external):
        self._pair_backup_tick(now, fresh, external)
        self._settle_outside_pair(now, fresh, external)
        group = getattr(self, 'pair_recovery', None)
        if group is None:
            return
        # Không bao giờ dùng trạng thái của nhiệm vụ mới để tiếp tục phục hồi nhiệm vụ cũ.
        if any(self.missions.get(k) is not group['missions'][k] for k in group['robots']):
            self._cancel_pair_backup()
            return
        outcome = self._take_pair_backup_result()
        if outcome:
            key = outcome['key']
            group['distance'][key] += outcome['distance']
            if outcome['success'] or outcome['distance'] > .001:
                group['steps'][key] += 1
                # Xe vừa lùi đã tạo khoảng trống cho peer. Giữ nó chờ và
                # thử đường của peer trước; chỉ thử lại xe lùi nếu peer
                # không đi được, tránh quay/đứng rồi đổi lượt không cần thiết.
                group['deferred_runner'] = key
            transient = outcome['error'] in (
                'pair_backup_source_unavailable', 'pair_backup_timeout')
            if not outcome['success'] and (not transient or group['backup_attempts'][key] >= 3):
                group['rejected'].add(key)
            self._stop_pair(now)
        if not fresh or external or self.frozen:
            group['budget'].update(now, False)
            if 'plan_budget' in group:
                group['plan_budget'].update(now, False)
            return
        live = self._pair_live(group)
        if getattr(self, 'pair_backup', None) is not None:
            return
        if any(self.missions[k].fault for k in group['robots']):
            return  # Lỗi UUID/clock không được biến thành một lần phục hồi thành công.
        if live != group['live_keys']:
            group['live_keys'] = live
            if group['phase'] != 'stopping':
                self._stop_pair(now)
        for held in live:
            if (held != group.get('runner') and held in self.coordinator._spatial_paused
                    and self._pair_stopped(held, group['baselines'].get(held, -1), now)):
                # Giữ điểm thân xe đồng bộ với odom ở MỖI nhịp, không chỉ
                # lúc bắt đầu nhường. Điểm cũ lệch vài micromét không được
                # biến thành dải di động 0,60 m và chặn xe đang đi qua.
                try:
                    # Nav2 terminal chưa tự xóa index chặng trong coordinator.
                    # Chỉ xóa sau ACK + odom dừng mới đã được kiểm ở trên.
                    self.coordinator.clear_active_leg(held, now)
                    self.coordinator.trim_stopped_reservations((held,), now)
                except TrafficError as error:
                    # Giữ nguyên dải cũ và chờ tick sau, không làm chết UDP.
                    group['last_error'] = str(error)
                    continue
                for owner in group['robots']:
                    if owner != held:
                        peers = self.coordinator._yield_waiters.get(owner, ())
                        self.coordinator._yield_waiters[owner] = tuple(
                            dict.fromkeys((*peers, held)))
        if group['phase'] == 'stopping':
            if any(not self._pair_stopped(k, group['baselines'].get(k, -1), now)
                   for k in group['robots']):
                return
            if not live:
                self.coordinator._yield_waiters.clear()
                self.pair_recovery = None
                return
            try:
                self._hold_pair(live, now)
            except TrafficError as error:
                group['last_error'] = str(error)
                return
            group.update(phase='ready', tried=set())
        if group['phase'] in ('plan', 'release_plan'):
            key = group['candidate']
            mission = self.missions[key]
            routes = self.switch.get('routes') if self.switch else None
            failed = group['plan_failed'] or group['plan_budget'].update(now) > 8.
            if failed:
                mission.plan_serial += 1
                if mission.plan_handle is not None:
                    mission.plan_handle.cancel_goal_async()
                mission.planning, mission.plan_handle = False, None
                mission.pending_plan = mission.pending_since = None
                self.switch = None
                group['tried'].add(key)
                if group['phase'] == 'release_plan':
                    group.update(phase='passing', retry_at=now+2.)
                else:
                    group['phase'] = 'ready'
            elif routes is not None:
                route = routes[key]
                group['routes'][key] = route
                try:
                    self.coordinator.replace_routes({key: route}, now, kind='replan')
                except TrafficError as error:
                    group['last_error'] = str(error)
                    return
                self._install(key, route)
                from warehouse_udp_bridge.factory.traffic.yielding import capture_route
                group.setdefault('intent', {})[key] = capture_route(self, key)
                self.switch = None
                if group['phase'] == 'release_plan' or len(live) == 1:
                    self.coordinator._yield_waiters.clear()
                    self.pair_recovery = None
                    return
                if self.coordinator.departure_ready(key, now):
                    group.update(phase='passing', runner=key,
                                 runner_origin=self.coordinator.robots[key].pose, retry_at=now)
                    group['budget'].reset()
                    if self.map.spatial.get('factory_coordination'):
                        group.update(stall_timeout=8., turn_timeout=12.)
                        group['preferred_runner'] = key
                    return
                # Planner có đường nhưng prefix chưa đủ: chưa gửi NavigateToPose nào.
                mission.switching = True
                self.coordinator.pause_for_replan((key,), now)
                group.update(phase='rehold', candidate=key,
                             rehold_version=self.coordinator.robots[key].version)
                group['tried'].add(key)
            elif (not mission.planning and mission.pending_plan == 'pair_resume'
                  and now-mission.plan_at > .2):
                self._plan(key, 'pair_resume')
            return
        if group['phase'] == 'rehold':
            key = group['candidate']
            if not self._pair_stopped(key, group['rehold_version'], now):
                return
            try:
                self._hold_pair((key,), now)
            except TrafficError:
                return
            group['phase'] = 'ready'
        if group['phase'] == 'ready':
            # Nếu tâm xe đã nằm trong đệm planner của peer đứng dừng,
            # thử lại cùng planner chỉ tốn hết lượt chờ rồi mới lùi.
            # Lùi ngắn trước trong đúng trường hợp này; cặp ở xa vẫn dùng
            # luồng lập đường/nhường bình thường. Các proof và biên an toàn
            # vẫn do _start_pair_backup kiểm đầy đủ.
            center_mask = (self.map.robot_radius+self.coordinator.spatial_radius+
                           self.map.spatial['path_tolerance']+.003)
            close_pair = (group.get('stationary_yield') and len(live) == 2 and
                          math.dist(*(self.coordinator.robots[k].pose for k in live)) < center_mask)
            if close_pair and self._try_pair_backup(live, now):
                return
            from warehouse_udp_bridge.factory.traffic.yielding import preferred_leader
            leader = preferred_leader(self, live, now) if group.get('stationary_yield') else None
            stalled = group.get('stalled_candidates', {})
            fingerprint = self._pair_stall_fingerprint()
            choices = sorted((k for k in live if k not in group['tried']
                              and (k == group.get('preferred_runner') or stalled.get(k) != fingerprint)),
                             key=lambda k: (k != group.get('preferred_runner') if group.get('preferred_runner') else False,
                                            k == group.get('deferred_runner'),
                                            leader is not None and k != leader,
                                            self.coordinator.robots[k].sequence))
            if choices:
                self._pair_plan(choices[0], now)
                return
            if len(live) == 2:
                if self._try_pair_backup(live, now):
                    return
            self._pair_wait(now)
        elif group['phase'] == 'passing':
            key = group['runner']
            mission, robot = self.missions[key], self.coordinator.robots[key]
            permitted = self.coordinator.is_permitted(key, now)
            pending = getattr(self, '_first_path_pending', lambda *args: False)(key, mission, now)
            if self.map.spatial.get('factory_coordination'):
                previous = group.setdefault('runner_progress', {}).get(key, robot.pose)
                if math.dist(previous, robot.pose) >= .05:
                    group.setdefault('runner_checks', {})[key] = 0
                    previous = robot.pose
                group['runner_progress'][key] = previous
            if group.get('stationary_yield'):
                from warehouse_udp_bridge.factory.traffic.yielding import stalled
                near_goal = math.dist(robot.pose, mission.original_target) <= .08
                if stalled(group, robot.pose, self.coordinator._spatial_yaws.get(key, 0.),
                           now, pending=pending, near_goal=near_goal):
                    # Có permit không đồng nghĩa xe đã tiến. Dừng có bằng
                    # chứng rồi thử peer trước, không chờ cả chuỗi BT phục hồi.
                    if self.map.spatial.get('factory_coordination'):
                        # Một lần dừng/quay chưa chứng minh hết đường: kiểm
                        # lại cùng xe trước khi cho phép đổi lượt.
                        checks = group.setdefault('runner_checks', {})
                        checks[key] = checks.get(key, 0)+1
                        if checks[key] < 2:
                            group['preferred_runner'] = key
                            group['last_error'] = 'confirming_runner_path'
                            self._stop_pair(now)
                            return
                        group['preferred_runner'] = None
                    group['deferred_runner'] = key
                    group['last_error'] = 'stationary_no_progress'
                    # Giữ bằng chứng qua _stop_pair. Thử lại đúng runner tại
                    # đúng hình học không làm nó có thêm quỹ đạo hợp lệ; phải
                    # thử peer hoặc bước lùi đã kiểm tra trước khi thử lại.
                    group.setdefault('stalled_candidates', {})[key] = self._pair_stall_fingerprint()
                    self._stop_pair(now)
                    return
            elif permitted and (mission.path_valid or pending):
                group['budget'].reset()
            elif group['budget'].update(now) >= 3.:
                self._stop_pair(now)
                return
            moved = math.dist(robot.pose, group['runner_origin']) >= .20
            others = tuple(k for k in live if k != key)
            if group.get('stationary_yield'):
                moved = moved and self._stationary_pass_cleared(group, key, others, now)
            if (now >= group['retry_at'] and others and
                    (mission.record['state'] in TERMINAL or moved and all(
                        math.dist(robot.pose, self.coordinator.robots[k].pose) >
                        2*self.coordinator.spatial_radius+.05 for k in others))):
                try:
                    self._pair_plan(others[0], now, releasing=True)
                except TrafficError:
                    pass
        elif group['phase'] == 'waiting' and now >= group['retry_at']:
            changed = self._pair_fingerprint() != group['fingerprint']
            group.update(retry_at=now+2., tried=set())
            if changed:
                group['steps'] = {k: 0 for k in group['robots']}
                group['distance'] = {k: 0. for k in group['robots']}
                group['backup_attempts'] = {k: 0 for k in group['robots']}
                group['rejected'].clear()
                group['fingerprint'] = self._pair_fingerprint()
            # Thử lại planner hữu hạn; chưa có thay đổi thì không lùi thêm.
            group['phase'] = 'ready'

    def snapshot(self, key, offset=0):
        result = super().snapshot(key, offset)
        group = getattr(self, 'pair_recovery', None)
        if group and key in group['robots'] and key != group.get('runner'):
            moving = (getattr(self, 'pair_backup', None) is not None
                      and self.pair_backup['key'] == key and self.pair_backup['phase'] == 'moving')
            result.update(state='moving' if moving else 'blocked',
                          reason='backing_up' if moving else 'waiting_for_region')
        return result

@dataclass
class WaitBudget:
    """Chỉ cộng thời gian khi nguồn dữ liệu hợp lệ; khoảng mất TF được tạm ngưng."""

    elapsed: float = 0.
    last: object = None
    valid: bool = False

    def update(self, now, valid=True):
        if valid and self.valid and self.last is not None:
            self.elapsed += max(0., now - self.last)
        self.last, self.valid = now, valid
        return self.elapsed

    def reset(self):
        self.elapsed, self.last, self.valid = 0., None, False

class RecoverySearch:
    """BFS trên lưới tự do để tìm đường vòng tới hốc, không bắt robot bám line."""

    # KHỞI TẠO: chuẩn bị dữ liệu, subscription/client/timer cần dùng; đọc phần này trước để biết đối tượng giữ những trạng thái nào.
    def __init__(self, coordinator, robot_id, now):
        self.coordinator, self.robot_id = coordinator, robot_id
        self.start = coordinator.robots[robot_id].pose
        self.step = max(.05, coordinator.map.occupancy.resolution * 2)
        self.radius = coordinator.map.spatial['recovery_search_max_radius']
        self.queue, self.parents = deque([(0, 0)]), {(0, 0): None}
        self.edges, self.checked = {}, 0
        self.roomy = {}
        self.spent, self.done, self.route = 0., False, None

    def point(self, cell):
        return (self.start[0] + cell[0]*self.step, self.start[1] + cell[1]*self.step)

    def advance(self, now, budget=.003):
        """Mỗi tick chỉ dùng khoảng 3 ms; kết quả luôn được kiểm lại trước cấp quyền."""
        from warehouse_udp_bridge.factory.traffic.validation import TrafficError
        from warehouse_udp_bridge.factory.traffic.validation import Zone
        c, identity = self.coordinator, self.robot_id
        started = time.monotonic()
        deadline = started + budget
        while self.queue and not self.done and time.monotonic() < deadline:
            cell = self.queue.popleft()
            point = self.point(cell)
            self.checked += 1
            if self.checked > 5000 or self.spent + time.monotonic()-started > 4.:
                self.done = True
                break
            if math.dist(point, self.start) >= .40 and c.recovery_target_clear(identity, point):
                chain, current = [], cell
                while current is not None:
                    chain.append(self.point(current))
                    current = self.parents[current]
                chain.reverse()
                try:
                    route = c.map.route_from_polyline(chain)
                    if c.recovery_route_clear(identity, route, now):
                        self.route, self.done = route, True
                        break
                except TrafficError:
                    pass  # Ứng viên không hợp lệ không được gửi tới Nav2.
            for dx, dy in ((-1, 0), (0, -1), (0, 1), (1, 0),
                           (-1, -1), (-1, 1), (1, -1), (1, 1)):
                nxt = (cell[0]+dx, cell[1]+dy)
                if nxt in self.parents:
                    continue
                target = self.point(nxt)
                if math.dist(target, self.start) > self.radius:
                    continue
                if nxt not in self.roomy:
                    corridor = any(s.kind == 'corridor' and Zone(s.id, s.rect).contains(
                        target, c.map.navigation_radius) for s in c.map.critical_sections)
                    # Trong lối hẹp vẫn dùng biên 23 cm. Ngoài lối hẹp,
                    # điểm rẽ phải rộng 28 cm để controller có chỗ căn góc;
                    # tránh waypoint sát góc khiến gate chỉ cho quay tại chỗ.
                    self.roomy[nxt] = (math.dist(target, self.start) <= .2 or corridor or
                                       c.map.occupancy.valid(target, c.map.maneuver_radius))
                if not self.roomy[nxt]:
                    continue
                edge = tuple(sorted((cell, nxt)))
                if edge not in self.edges:
                    self.edges[edge] = c.map.navigation_segment_clear(point, target)
                if (not self.edges[edge] or c._spatial_blockers(identity, (point, target), now)):
                    continue
                self.parents[nxt] = cell
                self.queue.append(nxt)
        if not self.queue:
            self.done = True
        # Mất TF không chạy advance nên không tiêu thời gian tìm kiếm.
        self.spent += time.monotonic()-started
        return self.done

# 3. Liên kết nội bộ sau định nghĩa để tránh vòng import.
from warehouse_udp_bridge.factory.robot.state import TERMINAL
from warehouse_udp_bridge.factory.traffic.validation import TrafficError
from warehouse_udp_bridge.factory.traffic.recovery.backup import pair_rear_path
from warehouse_udp_bridge.factory.traffic.geometry import paths_conflict
from warehouse_udp_bridge.factory.traffic.obstacles import peer_costmap_data
