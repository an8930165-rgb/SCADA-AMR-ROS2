"""Tìm và kiểm tra đoạn lùi; giới hạn quãng đường, tốc độ và thời gian."""

# CÁCH ĐỌC CHO NGƯỜI MỚI
# 1. Đọc lớp/hàm chính để biết đầu vào và trạng thái được lưu.
# 2. Đọc các callback/tick để theo dõi dữ liệu và quyết định.
# 3. Đọc nhánh chờ/lỗi cuối cùng; tọa độ dùng mét, góc ROS dùng radian.

# 1. Phụ thuộc và kiểu dữ liệu.
from rclpy.action import ActionClient
from nav2_msgs.action import BackUp
from nav2_msgs.srv import GetCostmap
from copy import deepcopy
import math
import time
import uuid

# 2. Luồng xử lý và các khối chức năng.
class NativeBackupMixin:
    """Timer chỉ điều phối action; không phát Twist trực tiếp tới Gazebo."""

    def _init_native_backup(self):
        self.backup_clients = {key: ActionClient(context, BackUp,
            context._robot_namespace+'/backup') for key, context in self.contexts.items()}
        self.backup_costmaps = {key: [context.create_client(GetCostmap,
            context._robot_namespace+'/'+kind+'_costmap/get_costmap')
            for kind in ('local', 'global')] for key, context in self.contexts.items()}

    def _request_native_backup(self, key, mission, reason):
        """Chỉ lỗi planner thật ở sát kệ mới kích hoạt; chờ peer không kích hoạt."""
        if getattr(mission, 'native_backup', None) is not None:
            return True
        cfg = self.map.spatial['native_backup']
        now = time.monotonic()
        if (getattr(mission, 'floor_escape', None) is not None or
                self.missions.get(key) is not mission or not cfg['enabled'] or self.frozen or mission.cancel_requested or mission.fault
                or mission.record['state'] in TERMINAL or self.switch is not None
                or getattr(self, 'yield_group', None) is not None
                or mission.yielding or mission.pending_result is not None
                or getattr(mission, 'backup_steps', 0) >= 3
                or getattr(mission, 'backup_distance', 0.)+cfg['step'] > cfg['max_distance']+1e-6
                or now-getattr(mission, 'backup_started', now) >= cfg['timeout']):
            return False
        robot = self.coordinator.robots[key]
        yaw = self.coordinator._spatial_yaws.get(key)
        if yaw is None or not self.coordinator.status(key, now)['fresh']:
            return False
        try:
            path = backup_motion.rear_path(self.map, (*robot.pose, yaw), cfg['step'])
        except TrafficError:
            return False
        if self.coordinator._spatial_blockers(key, path, now):
            return False
        # Từ đây tick không gửi goal thường. Đợi kết quả terminal của goal
        # cũ và odom mới chứng minh dừng trước khi đổi sang quyền đường lùi.
        mission.native_backup = dict(id=uuid.uuid4().hex, phase='stopping',
            requested=now, baseline=robot.version, handle=None, pending=None,
            result=None, error=None, path=path, yaw=yaw, origin=robot.pose)
        mission.switching, mission.path_valid = True, False
        mission.planning, mission.plan_handle = False, None
        mission.record['reason'] = 'backup_waiting_for_stop'
        if key in self.coordinator.routes:
            self.coordinator.pause_for_replan((key,), now)
        if mission.handle is not None:
            self._cancel_handle(key)
        self.gateway.get_logger().info(f'Native backup requested {key}: {reason}')
        return True

    def _backup_plan_failure(self, key, mission, serial, reason):
        if (self.missions.get(key) is mission and mission.plan_serial == serial
                and mission.plan_purpose in ('initial', 'resume')
                and reason == 'planner_failed' and mission.initial_attempts >= 2):
            return self._request_native_backup(key, mission, reason)
        return False

    def _backup_native_failure(self, key, mission, reason):
        if reason == 'native_planner_failed':
            mission.backup_plan_failures = getattr(mission, 'backup_plan_failures', 0)+1
            if mission.backup_plan_failures >= 2:
                self._request_native_backup(key, mission, reason)

    def _backup_stop(self, key, mission, error):
        state = mission.native_backup
        if state['error'] is None:
            state['error'] = error
        if state['phase'] != 'settling':
            state['phase'] = 'settling'
            state['baseline'] = self.coordinator.robots[key].version
            self.coordinator.complete(key)
        handle = state['handle']
        if handle is not None and not state.get('cancel_sent'):
            state['cancel_sent'] = True
            handle.cancel_goal_async()
        if mission.handle is not None:
            self._cancel_handle(key)
        mission.record['reason'] = 'backup_stopping'

    def _backup_accepted(self, key, mission, state, future):
        try:
            handle = future.result()
            if self.missions.get(key) is not mission or getattr(mission, 'native_backup', None) is not state:
                if handle.accepted:
                    handle.cancel_goal_async()
                return
            state['pending'] = None
            if not handle.accepted:
                self._backup_stop(key, mission, 'backup_rejected')
                return
            state['handle'] = handle
            handle.get_result_async().add_done_callback(
                lambda done: self._backup_result(key, mission, state, done))
            if state['phase'] == 'settling' or mission.cancel_requested or mission.fault:
                self._backup_stop(key, mission, state['error'] or 'backup_canceled')
            else:
                state['phase'] = 'moving'
                mission.record['reason'] = 'backing_up'
        except Exception:
            # Không chắc server nhận action chưa: thu hồi quyền, giữ khóa
            # nhiệm vụ ở unknown; không nhận chuyến mới chỉ vì hết timeout.
            state['error'] = 'backup_result_unknown'
            mission.record.update(state='unknown', reason='backup_result_unknown')
            state['phase'] = 'uncertain'

    def _backup_result(self, key, mission, state, future):
        if self.missions.get(key) is not mission or getattr(mission, 'native_backup', None) is not state:
            return
        try:
            status = future.result().status
            if status not in (4, 5, 6):
                raise ValueError('Nonterminal backup result')
            state['handle'] = None
            state['result'] = status
            self._backup_stop(key, mission, None if status == 4 else 'backup_failed')
        except Exception:
            state['error'], state['phase'] = 'backup_result_unknown', 'uncertain'
            mission.record.update(state='unknown', reason=state['error'])

    def _native_backup_tick(self, now, fresh, external):
        for key, mission in tuple(self.missions.items()):
            state = getattr(mission, 'native_backup', None)
            if state is None:
                continue
            cfg, robot, context = self.map.spatial['native_backup'], self.coordinator.robots[key], self.contexts[key]
            started = getattr(mission, 'backup_started', state['requested'])
            if (mission.cancel_requested or mission.fault or not fresh or external or self.frozen
                    or now-started >= cfg['timeout']):
                error = ('backup_timeout' if now-started >= cfg['timeout'] else
                         'backup_canceled' if mission.cancel_requested else 'backup_source_unavailable')
                self._backup_stop(key, mission, error)
            if (state['phase'] == 'moving' and
                    getattr(mission, 'backup_distance', 0.)+math.dist(robot.pose, state['origin'])
                    > cfg['max_distance']):
                self._backup_stop(key, mission, 'backup_distance_limit')
            if state['phase'] == 'uncertain':
                continue
            no_nav = (mission.handle is None and not mission.sending and
                      not context._active_status and not context._through_status and
                      not context._waypoints_status)
            stopped = fresh and robot.stopped and robot.version > state['baseline'] and no_nav
            if state['phase'] == 'settling':
                # ACK hủy không đủ: phải có terminal BackUp, terminal Nav2
                # trước đó và mẫu odom dừng MỚI. Action gửi trễ vẫn bị hủy.
                if state['pending'] is not None or state['handle'] is not None or not stopped:
                    continue
                mission.native_backup = None
                mission.switching, mission.path_valid = False, False
                if mission.cancel_requested:
                    self._finish_cancel(key)
                elif state['error'] or state['result'] != 4:
                    self._finish(key, 'aborted', state['error'] or 'backup_failed')
                else:
                    travelled = math.dist(robot.pose, state['origin'])
                    if travelled < cfg['step']-.025 or travelled > cfg['step']+.015:
                        self._finish(key, 'aborted', 'backup_motion_unconfirmed')
                        continue
                    mission.backup_distance = getattr(mission, 'backup_distance', 0.)+travelled
                    mission.route, mission.pending_result = None, None
                    mission.initial_attempts, mission.backup_plan_failures = 0, 0
                    mission.backup_replan_at = now
                    # Đích và command_id giữ nguyên; UUID Nav2 cũ đã terminal.
                    mission.sent_at = 0.
                    mission.record['goal_id'] = None
                    mission.record['reason'] = 'backup_replanning'
                    self._plan(key, 'initial')
                continue
            if state['phase'] == 'stopping':
                if not stopped:
                    continue
                try:
                    if key in self.coordinator.routes:
                        self.coordinator.clear_active_leg(key, now)
                    yaw = self.coordinator._spatial_yaws[key]
                    path = backup_motion.rear_path(self.map, (*robot.pose, yaw), cfg['step'])
                    if self.coordinator._spatial_blockers(key, path, now):
                        raise TrafficError('backup_peer_blocked')
                    if (not self.backup_clients[key].server_is_ready() or
                            not all(c.service_is_ready() for c in self.backup_costmaps[key])):
                        raise TrafficError('backup_not_ready')
                    state.update(path=path, yaw=yaw, origin=robot.pose, phase='validating',
                        maps=[c.call_async(GetCostmap.Request()) for c in self.backup_costmaps[key]])
                except (TrafficError, KeyError):
                    self._backup_stop(key, mission, 'backup_rear_unavailable')
                continue
            if state['phase'] == 'validating' and all(f.done() for f in state['maps']):
                try:
                    if not all(backup_motion.costmap_clear(f.result().map, state['path'],
                            context._state._clock_stamp, age)
                            for f, age in zip(state['maps'], (.6, 1.5))):
                        raise TrafficError('backup_costmap_blocked')
                    if self.coordinator._spatial_blockers(key, state['path'], now):
                        raise TrafficError('backup_peer_blocked')
                    route = self.map.route_from_polyline(state['path'], start=robot.pose, nav2_owned=True)
                    if key in self.coordinator.routes:
                        self.coordinator.replace_routes({key: route}, now, kind='native_backup')
                    else:
                        self.coordinator.request(key, route, now)
                    state['phase'] = 'permission'
                except Exception:
                    self._backup_stop(key, mission, 'backup_rear_unavailable')
                continue
            if state['phase'] == 'permission' and self.coordinator.is_permitted(key, now):
                goal = BackUp.Goal()
                goal.target.x, goal.speed = cfg['step'], cfg['speed']
                remaining = max(.1, cfg['timeout']-(now-started))
                goal.time_allowance.sec = int(remaining)
                goal.time_allowance.nanosec = int((remaining-int(remaining))*1e9)
                mission.backup_started = getattr(mission, 'backup_started', now)
                mission.backup_steps = getattr(mission, 'backup_steps', 0)+1
                state['phase'] = 'sending'
                try:
                    state['pending'] = self.backup_clients[key].send_goal_async(goal)
                    state['pending'].add_done_callback(
                        lambda done, k=key, m=mission, s=state: self._backup_accepted(k, m, s, done))
                except Exception:
                    self._backup_stop(key, mission, 'backup_not_ready')

    def _finish(self, key, result, reason=None):
        # Bất kỳ nhánh kết thúc nào cũng phải đợi BackUp terminal; nếu
        # không chuyến mới có thể nhận vận tốc còn sót của action lùi cũ.
        mission = self.missions[key]
        if getattr(mission, 'native_backup', None) is not None:
            self._backup_stop(key, mission, reason or 'backup_interrupted')
            return
        super()._finish(key, result, reason)

    def _finish_cancel(self, key):
        # Lệnh điều hướng cũ có thể đã hết handle, nhưng BackUp vẫn chạy.
        # Chỉ tick phục hồi được chốt hủy sau terminal và odom dừng mới.
        if getattr(self.missions[key], 'native_backup', None) is None:
            super()._finish_cancel(key)

    def _native_backup_payload(self, key):
        mission = self.missions.get(key)
        state = getattr(mission, 'native_backup', None)
        if state is None:
            return None
        return dict(id=state['id'], origin=state['origin'], yaw=state['yaw'],
                    distance=self.map.spatial['native_backup']['step'],
                    speed=self.map.spatial['native_backup']['speed'])

    def _native_backup_allowed(self, key, fresh, external):
        mission = self.missions[key]
        state = getattr(mission, 'native_backup', None)
        return bool(state and state['phase'] == 'moving' and fresh and not external
            and not self.frozen and not mission.fault and not mission.cancel_requested
            and self.coordinator.is_permitted(key))

    def snapshot(self, robot_id, offset=0):
        view = super().snapshot(robot_id, offset)
        mission = self.missions.get(robot_id)
        if getattr(mission, 'native_backup', None) is not None:
            view.update(state='moving' if mission.native_backup['phase'] == 'moving' else 'blocked',
                        reason=mission.record.get('reason') or 'backup_stopping')
        return view

def settings(values):
    """Giới hạn cứng bảo vệ cả khi người dùng nhập nhầm thông số YAML."""
    defaults = dict(enabled=True, step=.05, max_distance=.15, speed=.04, timeout=6.)
    if not isinstance(values, dict) or set(values)-set(defaults):
        raise TrafficError('Invalid native_backup configuration')
    result = dict(defaults, **values)
    if type(result['enabled']) is not bool:
        raise TrafficError('native_backup.enabled must be boolean')
    for name, maximum in dict(step=.05, max_distance=.15, speed=.05, timeout=6.).items():
        value = result[name]
        if type(value) not in (int, float) or not math.isfinite(value) or not 0 < value <= maximum:
            raise TrafficError('Invalid native_backup.'+name)
    if result['step'] > result['max_distance'] or result['speed'] < .02:
        raise TrafficError('Invalid native_backup step/speed')
    return result

def rear_path(topology, pose, distance):
    """Chỉ lùi thẳng nếu khoảng hở kệ không giảm; Nav2 vẫn kiểm footprint."""
    x, y, yaw = pose
    gap = clearance(topology, (x, y))
    if not 0 < gap < topology.navigation_radius+.10:
        raise TrafficError('backup_not_near_obstacle')
    # Chừa thêm 2,5 cm cho dự đoán/phanh; toàn dải này cũng phải được cấp quyền.
    travel = distance+.025
    points = tuple((x-d*math.cos(yaw), y-d*math.sin(yaw))
                   for d in (travel*i/40 for i in range(41)))
    best = gap
    for point in points:
        following = clearance(topology, point)
        if following < best-.001 or not topology.occupancy.valid(point, 0.):
            raise TrafficError('backup_rear_blocked')
        best = max(best, following)
    if clearance(topology, points[-1]) < gap+.002:
        raise TrafficError('backup_does_not_increase_clearance')
    return (points[0], points[-1])

def costmap_clear(message, points, clock_ns, max_age):
    """Đọc costmap Nav2 thật; ô cấm/unknown hoặc snapshot cũ đều từ chối."""
    info = message.metadata
    stamp = info.update_time.sec*10**9+info.update_time.nanosec
    if clock_ns is None or not -.2 <= (clock_ns-stamp)/1e9 <= max_age:
        return False
    if (info.size_x <= 0 or info.size_y <= 0 or info.resolution <= 0
            or len(message.data) != info.size_x*info.size_y):
        return False
    a, b = points
    count = max(1, math.ceil(math.dist(a, b)/.005))
    for i in range(count+1):
        x, y = (a[j]+(b[j]-a[j])*i/count for j in (0, 1))
        gx = math.floor((x-info.origin.position.x)/info.resolution)
        gy = math.floor((y-info.origin.position.y)/info.resolution)
        if (not 0 <= gx < info.size_x or not 0 <= gy < info.size_y
                or message.data[gy*info.size_x+gx] >= 253):
            return False
    return True

def validate_permit(value):
    """Gói quyền nội bộ chỉ nhận một hướng lùi và giới hạn cố định."""
    from warehouse_udp_bridge.factory.traffic.validation import _point
    if not isinstance(value, dict) or set(value) != {'id', 'origin', 'yaw', 'distance', 'speed'}:
        raise TrafficError('Invalid backup permit')
    identity = value['id']
    if (not isinstance(identity, str) or len(identity) != 32
            or any(c not in '0123456789abcdef' for c in identity)):
        raise TrafficError('Invalid backup identity')
    origin = _point(value['origin'])
    for field in ('yaw', 'distance', 'speed'):
        if type(value[field]) not in (int, float) or not math.isfinite(value[field]):
            raise TrafficError('Invalid backup motion')
    if not 0 < value['distance'] <= .15 or not .02 <= value['speed'] <= .05:
        raise TrafficError('Invalid backup limits')
    return dict(value, origin=origin)

def motion_clear(topology, permit, pose, points, linear, angular):
    """Gate chỉ cho lùi trong dải ngắn; không tự tạo thêm vận tốc."""
    if not -permit['speed']-1e-6 <= linear <= 1e-6 or abs(angular) > .02:
        return False
    origin, yaw = permit['origin'], permit['yaw']
    if abs(math.atan2(math.sin(pose[2]-yaw), math.cos(pose[2]-yaw))) > .08:
        return False
    best = clearance(topology, origin)
    for x, y in points:
        dx, dy = x-origin[0], y-origin[1]
        along = -dx*math.cos(yaw)-dy*math.sin(yaw)
        cross = abs(-dx*math.sin(yaw)+dy*math.cos(yaw))
        if along < -.002 or along > permit['distance']+.025 or cross > .015:
            return False
        gap = clearance(topology, (x, y))
        if gap < best-.001:
            return False
        best = max(best, gap)
    return True

def receding_scan(scan, transform, remaining, body_radius, outer_radius=.18):
    """Không xóa điểm nếu bất kỳ tâm nào trên đoạn lùi tới gần nó quá mức."""
    result = deepcopy(scan)
    q = transform.rotation
    yaw = math.atan2(2*(q.w*q.z+q.x*q.y), 1-2*(q.y*q.y+q.z*q.z))
    tx, ty = transform.translation.x, transform.translation.y
    travel = max(0., remaining)+.025
    ranges = list(result.ranges)
    for i, distance in enumerate(scan.ranges):
        if not math.isfinite(distance) or not scan.range_min <= distance <= scan.range_max:
            continue
        angle = scan.angle_min+i*scan.angle_increment+yaw
        x, y = tx+distance*math.cos(angle), ty+distance*math.sin(angle)
        initial = math.hypot(x, y)
        # Tâm xe chạy từ (0,0) tới (-travel,0). Khoảng cách nhỏ nhất đến
        # toàn đoạn bảo vệ cả vật cản phía sau và điểm ở hai bên thân.
        closest_x = min(0., max(-travel, x))
        minimum = math.hypot(x-closest_x, y)
        final = math.hypot(x+travel, y)
        if (body_radius+.002 <= initial <= outer_radius and
                minimum >= body_radius+.002 and final >= initial+.002):
            ranges[i] = math.inf
    result.ranges = ranges
    return result

def pair_rear_path(topology, pose, distance=.05):
    """Lùi trên nền trống cũng được, nhưng không tiến gần tường hoặc cắt vật cản."""
    if (type(distance) not in (int, float) or not math.isfinite(distance)
            or not 0 < distance <= .05 or len(pose) != 3
            or any(type(v) not in (int, float) or not math.isfinite(v) for v in pose)):
        raise TrafficError('Invalid pair backup geometry')
    x, y, yaw = pose
    travel = distance+.025  # Cấp cả phần dự đoán/phanh giống cổng vận tốc.
    target = (x-travel*math.cos(yaw), y-travel*math.sin(yaw))
    if not topology.navigation_segment_clear((x, y), target):
        raise TrafficError('pair_backup_static_blocked')
    best = clearance(topology, (x, y))
    for i in range(41):
        point = (x-travel*math.cos(yaw)*i/40, y-travel*math.sin(yaw)*i/40)
        following = clearance(topology, point)
        if following < best-.001:
            raise TrafficError('pair_backup_wall_clearance')
        best = max(best, following)
    return ((x, y), target)

class PairBackupMixin:
    """Một action BackUp tại một thời điểm; kết quả không kết thúc chuyến gốc."""

    def _init_pair_backup(self):
        self.pair_backup = None
        self._pair_backup_result_ready = None

    def _pair_backup_owned(self, state):
        mission = state['mission']
        return (self.missions.get(state['key']) is mission
                and mission.serial == state['serial'])

    def _pair_backup_no_nav(self, state):
        mission, context = state['mission'], self.contexts[state['key']]
        return (mission.handle is None and not mission.sending and not mission.planning
                and getattr(mission, 'plan_handle', None) is None
                and not context._active_status and not context._through_status
                and not context._waypoints_status)

    def _pair_backup_mask_peers(self, key, now):
        """Chỉ bỏ đệm planner của peer bị giữ dừng trong đúng bước lùi này.

        Thân peer vẫn được vẽ đầy đủ. Gate/collision monitor tiếp tục kiểm
        khoảng cách thật; đây không phải quyền bỏ qua robot khác.
        """
        state = self.pair_backup
        if (state is None or state['key'] != key or not self._pair_backup_owned(state)
                or state['phase'] == 'settling' or self.frozen
                or state['mission'].fault or state['mission'].cancel_requested):
            return frozenset()
        return frozenset(peer for peer in state.get('peers', ())
                         if self.coordinator._held_peer_stopped(key, peer, now))

    def _start_pair_backup(self, key, now):
        """Nhóm gọi sau terminal Nav2, mẫu dừng mới và bảo vệ các xe đang chờ."""
        if self.pair_backup is not None or self._pair_backup_result_ready is not None:
            return False
        mission = self.missions.get(key)
        cfg = self.map.spatial['native_backup']
        if (mission is None or not cfg['enabled'] or self.frozen
                or mission.cancel_requested or mission.fault
                or mission.record['state'] in TERMINAL
                or getattr(mission, 'pending_result', None) is not None
                or any(getattr(m, 'native_backup', None) is not None
                       for m in self.missions.values())):
            return False
        robot = self.coordinator.robots[key]
        state = dict(key=key, mission=mission, serial=mission.serial)
        baseline = self.coordinator._spatial_paused.get(key)
        if (baseline is None or robot.version <= baseline or not robot.stopped
                or robot.active is not None or not self._pair_backup_no_nav(state)
                or not all(self.coordinator.status(peer, now)['fresh']
                           for peer in self.coordinator.robots)):
            return False
        try:
            yaw = self.coordinator._spatial_yaws[key]
            path = pair_rear_path(self.map, (*robot.pose, yaw), cfg['step'])
            if self.coordinator._spatial_blockers(key, path, now):
                return False
            if (not self.backup_clients[key].server_is_ready()
                    or not all(c.service_is_ready() for c in self.backup_costmaps[key])):
                return False
            prepare = bool(getattr(self, 'stationary_body_publishers', {}))
            maps = ([] if prepare else
                    [c.call_async(GetCostmap.Request()) for c in self.backup_costmaps[key]])
        except (TrafficError, KeyError, RuntimeError):
            return False
        state.update(id=uuid.uuid4().hex, phase='preparing' if prepare else 'validating', requested=now,
                     baseline=robot.version, path=path, yaw=yaw, origin=robot.pose,
                     peers=tuple(self.coordinator._yield_waiters.get(key, ())) if prepare else (),
                     mask_published_at=None, mask_stamp=None,
                     maps=maps, pending=None, handle=None, submitted=False,
                     terminal=False, status=None, error=None, cancel_sent=False)
        self.pair_backup = state
        return True

    def _pair_backup_stop(self, state, error=None, now=None):
        """Thu quyền trước, rồi đợi terminal thực và mẫu dừng sau terminal."""
        if self.pair_backup is not state:
            return
        now = time.monotonic() if now is None else now
        if error is not None and state['error'] is None:
            state['error'] = error
        if state['phase'] != 'settling':
            state['phase'] = 'settling'
            group = getattr(self, 'pair_recovery', None)
            if group is not None and state.get('mask_published_at') is not None:
                # Khôi phục đệm trước khi tính đường bình thường, kể cả
                # BackUp chưa dịch xe nên fingerprint pose không đổi.
                group['mask_ready_at'] = max(group.get('mask_ready_at', now), now+1.7)
            state['baseline'] = self.coordinator.robots[state['key']].version
            if state['key'] in self.coordinator.routes:
                try:
                    self.coordinator.pause_for_replan((state['key'],), now)
                except TrafficError:
                    pass  # Gate đã đóng theo phase; vẫn giữ khóa cũ nếu chưa thu được.
        handle = state['handle']
        if handle is not None and not state['cancel_sent']:
            state['cancel_sent'] = True
            try:
                handle.cancel_goal_async()
            except Exception:
                state['error'] = 'pair_backup_result_unknown'

    def _cancel_pair_backup(self):
        state = self.pair_backup
        if state is not None:
            self._pair_backup_stop(state, 'pair_backup_canceled')

    def _pair_backup_accepted(self, state, future):
        try:
            handle = future.result()
            if self.pair_backup is not state:
                if handle.accepted:
                    handle.cancel_goal_async()
                return
            state['pending'] = None
            if not handle.accepted:
                state['terminal'] = True  # Server từ chối: không có action đang chạy.
                self._pair_backup_stop(state, 'pair_backup_rejected')
                return
            state['handle'] = handle
            handle.get_result_async().add_done_callback(
                lambda done: self._pair_backup_result(state, done))
            if state['terminal']:
                return  # Result đến ngay sau ACK vẫn là kết quả thật của bước này.
            mission = state['mission']
            if (state['phase'] == 'settling' or not self._pair_backup_owned(state)
                    or mission.cancel_requested or mission.fault or self.frozen):
                self._pair_backup_stop(state, state['error'] or 'pair_backup_canceled')
            else:
                state['phase'] = 'moving'
        except Exception:
            # ACK/kết quả không rõ không phải bằng chứng đã dừng. Giữ nhóm
            # đóng quyền cho tới khi có kết quả xác định, không tự báo thành công.
            if self.pair_backup is state:
                state['pending'] = None
                self._pair_backup_stop(state, 'pair_backup_result_unknown')

    def _pair_backup_result(self, state, future):
        if self.pair_backup is not state:
            return
        try:
            status = future.result().status
            if status not in (4, 5, 6):
                raise ValueError('Nonterminal BackUp result')
            state['terminal'], state['status'], state['handle'] = True, status, None
            self._pair_backup_stop(state, None if status == 4 else 'pair_backup_failed')
            # Mẫu zero đến trước terminal chưa đủ để bàn giao lại quyền.
            state['baseline'] = self.coordinator.robots[state['key']].version
        except Exception:
            self._pair_backup_stop(state, 'pair_backup_result_unknown')

    def _pair_backup_tick(self, now, fresh, external):
        state = self.pair_backup
        if state is None:
            return
        key, mission = state['key'], state['mission']
        robot, cfg = self.coordinator.robots[key], self.map.spatial['native_backup']
        if (not self._pair_backup_owned(state) or mission.cancel_requested or mission.fault
                or mission.record['state'] in TERMINAL or self.frozen or not fresh or external
                or now-state['requested'] >= cfg['timeout']):
            error = ('pair_backup_timeout' if now-state['requested'] >= cfg['timeout'] else
                     'pair_backup_canceled' if mission.cancel_requested else
                     'pair_backup_source_unavailable')
            self._pair_backup_stop(state, error, now)
        if state['phase'] == 'moving':
            if (math.dist(robot.pose, state['origin']) > cfg['step']+.015
                    or self.coordinator._spatial_blockers(key, state['path'], now)):
                self._pair_backup_stop(state, 'pair_backup_motion_blocked', now)
        if state['phase'] == 'settling':
            if (state['pending'] is not None or state['handle'] is not None
                    or state['submitted'] and not state['terminal']
                    or not fresh or not robot.stopped or robot.version <= state['baseline']
                    or not self._pair_backup_no_nav(state)):
                return
            try:
                if key in self.coordinator.routes:
                    self.coordinator.clear_active_leg(key, now)
                    self.coordinator.trim_stopped_reservations((key,), now)
            except TrafficError:
                return
            travelled = math.dist(robot.pose, state['origin'])
            success = state['terminal'] and state['status'] == 4 and state['error'] is None
            dx, dy = (robot.pose[i]-state['origin'][i] for i in (0, 1))
            along = -dx*math.cos(state['yaw'])-dy*math.sin(state['yaw'])
            cross = abs(-dx*math.sin(state['yaw'])+dy*math.cos(state['yaw']))
            yaw = self.coordinator._spatial_yaws.get(key)
            heading_ok = yaw is not None and abs(math.atan2(
                math.sin(yaw-state['yaw']), math.cos(yaw-state['yaw']))) <= .08
            if success and not (cfg['step']-.025 <= along <= cfg['step']+.015
                                and cross <= .015 and heading_ok):
                success, state['error'] = False, 'pair_backup_motion_unconfirmed'
            self._pair_backup_result_ready = dict(
                key=key, id=state['id'], success=success,
                error=state['error'], distance=travelled)
            self.pair_backup = None
            return
        if state['phase'] == 'preparing':
            # Chờ mask thân thật đã phát và ít nhất một chu kỳ global 1 Hz.
            # Đọc costmap ngay sau publish sẽ vẫn thấy đệm cũ phủ lên xe.
            published = state['mask_published_at']
            if published is None or now-published < 1.2:
                return
            try:
                state['maps'] = [c.call_async(GetCostmap.Request())
                                 for c in self.backup_costmaps[key]]
            except Exception:
                self._pair_backup_stop(state, 'pair_backup_costmap_unavailable', now)
                return
            state['phase'] = 'validating'
            return
        if state['phase'] == 'validating' and all(f.done() for f in state['maps']):
            try:
                if (math.dist(robot.pose, state['origin']) > .01
                        or abs(math.atan2(math.sin(self.coordinator._spatial_yaws[key]-state['yaw']),
                                         math.cos(self.coordinator._spatial_yaws[key]-state['yaw']))) > .03):
                    raise TrafficError('pair_backup_pose_changed')
                context = self.contexts[key]
                stamp = state.get('mask_stamp')
                if stamp is not None and any(
                        f.result().map.metadata.update_time.sec*10**9+
                        f.result().map.metadata.update_time.nanosec < stamp
                        for f in state['maps']):
                    # Map trả lời còn cũ: yêu cầu mẫu mới trong cùng ngân
                    # sách 6 s, không coi đệm cũ là vật cản thật phía sau.
                    state['maps'] = [c.call_async(GetCostmap.Request())
                                     for c in self.backup_costmaps[key]]
                    return
                if not all(backup_motion.costmap_clear(f.result().map, state['path'],
                        context._state._clock_stamp, age)
                        for f, age in zip(state['maps'], (.6, 1.5))):
                    raise TrafficError('pair_backup_costmap_blocked')
                if self.coordinator._spatial_blockers(key, state['path'], now):
                    raise TrafficError('pair_backup_peer_blocked')
                route = self.map.route_from_polyline(state['path'], start=robot.pose, nav2_owned=True)
                self.coordinator.replace_routes({key: route}, now, kind='pair_backup')
                state['phase'] = 'permission'
            except Exception:
                self._pair_backup_stop(state, 'pair_backup_rear_unavailable', now)
            return
        if state['phase'] == 'permission' and self.coordinator.is_permitted(key, now):
            if (not self._pair_backup_no_nav(state)
                    or self.coordinator._spatial_blockers(key, state['path'], now)):
                self._pair_backup_stop(state, 'pair_backup_peer_blocked', now)
                return
            goal = BackUp.Goal()
            goal.target.x, goal.speed = cfg['step'], cfg['speed']
            remaining = max(.1, cfg['timeout']-(now-state['requested']))
            goal.time_allowance.sec = int(remaining)
            goal.time_allowance.nanosec = int((remaining-int(remaining))*1e9)
            state['phase'], state['submitted'] = 'sending', True
            try:
                state['pending'] = self.backup_clients[key].send_goal_async(goal)
                state['pending'].add_done_callback(
                    lambda done: self._pair_backup_accepted(state, done))
            except Exception:
                # Không có ACK rõ ràng: không kết luận action chưa tồn tại.
                self._pair_backup_stop(state, 'pair_backup_result_unknown', now)

    def _take_pair_backup_result(self):
        result, self._pair_backup_result_ready = self._pair_backup_result_ready, None
        return result

    def _pair_backup_payload(self, key):
        state = self.pair_backup
        if state is None or state['key'] != key:
            return None
        cfg = self.map.spatial['native_backup']
        return dict(id=state['id'], origin=state['origin'], yaw=state['yaw'],
                    distance=cfg['step'], speed=cfg['speed'])

    def _pair_backup_allowed(self, key, fresh, external):
        state = self.pair_backup
        return bool(state is not None and state['key'] == key
                    and state['phase'] == 'moving' and self._pair_backup_owned(state)
                    and fresh and not external and not self.frozen
                    and not state['mission'].fault and not state['mission'].cancel_requested
                    and self.coordinator.is_permitted(key))

# 3. Liên kết nội bộ sau định nghĩa để tránh vòng import.
from warehouse_udp_bridge.factory.robot.state import TERMINAL
from warehouse_udp_bridge.factory.traffic.validation import TrafficError
import warehouse_udp_bridge.factory.traffic.recovery.backup as backup_motion
from warehouse_udp_bridge.factory.traffic.geometry import padding_escape_clearance as clearance
