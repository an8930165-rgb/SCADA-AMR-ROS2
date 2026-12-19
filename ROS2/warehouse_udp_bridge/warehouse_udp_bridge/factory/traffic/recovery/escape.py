"""Phục hồi lỗi nguồn/biên đệm; không cho phép đi vào vùng sàn bị cấm."""

# CÁCH ĐỌC CHO NGƯỜI MỚI
# 1. Đọc lớp/hàm chính để biết đầu vào và trạng thái được lưu.
# 2. Đọc các callback/tick để theo dõi dữ liệu và quyết định.
# 3. Đọc nhánh chờ/lỗi cuối cùng; tọa độ dùng mét, góc ROS dùng radian.

# 1. Phụ thuộc và kiểu dữ liệu.
from rclpy.task import Future
from std_msgs.msg import String
import json
import math
import time

# 2. Luồng xử lý và các khối chức năng.
class FloorEscapeMixin:
    def _floor_escape_tick(self, now, fresh, external):
        for key, mission in tuple(self.missions.items()):
            state = getattr(mission, 'floor_escape', None)
            if state is not None:
                continue
            robot = self.coordinator.robots[key]
            if (not fresh or external or self.frozen or self.switch is not None or
                    getattr(self, 'yield_group', None) is not None or mission.switching or
                    mission.cancel_requested or mission.fault or mission.yielding or
                    mission.record['state'] in TERMINAL or not robot.stopped or
                    getattr(mission, 'native_backup', None) is not None or
                    getattr(mission, 'floor_escape_attempts', 0) >= 2 or
                    not floor_escape.floor_escape_eligible(self.map, robot.pose)):
                continue
            route = floor_escape.floor_escape_find_route(self.coordinator, key, now)
            if route is None:
                continue
            # Không giải phóng thân/quyền trước bằng chứng terminal + odom dừng mới.
            mission.floor_escape = dict(phase='stopping', requested=now,
                baseline=robot.version, route=route, origin=robot.pose, target=route.target,
                started=None, best=floor_escape.floor_escape_clearance(floor_escape.navigation_grid(self.map), robot.pose))
            mission.floor_escape_attempts = getattr(mission, 'floor_escape_attempts', 0)+1
            mission.switching, mission.path_valid = True, False
            mission.record['reason'] = 'floor_escape_waiting_for_stop'
            mission.plan_serial += 1
            if mission.plan_handle is not None:mission.plan_handle.cancel_goal_async()
            mission.planning = False
            if key in self.coordinator.routes:self.coordinator.pause_for_replan((key,), now)
            if mission.handle is not None:self._cancel_handle(key)

    def _padding_escape_motion(self, key, now, fresh, external):
        mission = self.missions[key];state = getattr(mission, 'floor_escape', None)
        if state is None:
            return super()._padding_escape_motion(key, now, fresh, external)
        payload = dict(origin=list(state['origin']), target=list(state['target']), linear=0., angular=0.)
        robot = self.coordinator.robots[key];context = self.contexts[key]
        if mission.record['state'] in TERMINAL:
            mission.floor_escape = None
            return None
        if mission.cancel_requested or mission.fault:
            self.coordinator.complete(key, now)
            return payload
        if not fresh or external:
            return payload
        if now-state['requested'] > floor_escape.floor_escape_TIMEOUT+5.:
            self._fault(key, 'floor_escape_timeout');return payload
        no_nav = (mission.handle is None and not mission.sending and
                  not context._active_status and not context._through_status and not context._waypoints_status)
        if state['phase'] == 'stopping':
            if not (no_nav and robot.stopped and robot.version > state['baseline']):return payload
            route = floor_escape.floor_escape_find_route(self.coordinator, key, now)
            if route is None:
                self._fault(key, 'floor_escape_unavailable');return payload
            try:
                if key in self.coordinator.routes:
                    self.coordinator.clear_active_leg(key, now)
                    self.coordinator.replace_routes({key: route}, now, kind='floor_escape')
                else:self.coordinator.request(key, route, now)
            except TrafficError:
                self._fault(key, 'floor_escape_permission_unavailable')
                return payload
            state.update(route=route, origin=robot.pose, target=route.target,
                         phase='moving', started=now,
                         best=floor_escape.floor_escape_clearance(floor_escape.navigation_grid(self.map), robot.pose))
            mission.route = route;mission.index = len(route.points)-1
            mission.record['state'] = 'executing'
            self.coordinator._continuous_waiting.discard(key)
            payload.update(origin=list(state['origin']), target=list(state['target']))
        if state['phase'] == 'settling':
            if robot.state == 'idle' and robot.stopped and robot.version > state['baseline']:
                mission.floor_escape = None
                mission.switching = mission.path_valid = False
                mission.route = mission.pending_result = None
                mission.native_last_plan = None
                mission.native_final_since = None
                mission.initial_attempts = 0
                mission.backup_replan_at = now
                mission.record['reason'] = 'floor_escape_replanning'
                self._plan(key, 'initial')
                return None
            return payload
        gap = floor_escape.floor_escape_clearance(floor_escape.navigation_grid(self.map), robot.pose)
        reason = ('floor_escape_motion_timeout' if now-state['started'] > floor_escape.floor_escape_TIMEOUT else
                  'floor_escape_distance_limit' if math.dist(robot.pose, state['origin']) > floor_escape.floor_escape_MAX_TRAVEL else
                  'floor_escape_clearance_regressed' if gap < state['best']-.001 else None)
        if reason:
            self._fault(key, reason);return payload
        state['best'] = max(state['best'], gap)
        if gap >= self.map.navigation_radius+.02:
            state.update(phase='settling', baseline=robot.version)
            self.coordinator.complete(key, now)
            mission.record['reason'] = 'floor_escape_stopping'
            return payload
        if not self.coordinator.is_permitted(key, now):return payload
        yaw = self.coordinator._spatial_yaws.get(key)
        if yaw is not None:
            linear, angular = floor_escape.floor_escape_motion((*robot.pose, yaw), state['target'], state['origin'])
            payload.update(linear=linear, angular=angular)
        mission.record['reason'] = 'floor_escape'
        return payload

    def _finish_cancel(self, key):
        mission = self.missions[key];state = getattr(mission, 'floor_escape', None)
        if state is not None:
            robot = self.coordinator.robots[key]
            if not state.get('cancel_stopping'):
                state.update(cancel_stopping=True, baseline=robot.version)
                self.coordinator.complete(key)
            if not (robot.stopped and robot.version > state['baseline'] and
                    mission.handle is None and not mission.sending):
                return
        super()._finish_cancel(key)

SOURCE_FAULTS = frozenset(('native_source_timeout', 'native_source_unstable'))

SOURCE_RECOVERY_LIMIT = 2

def stopped_after(coordinator, key, baseline, now):
    """Mẫu 0 cũ hoặc ACK hủy không thay thế được bằng chứng xe đã dừng."""
    robot = coordinator.robots[key]
    return (coordinator.status(key, now)['fresh'] and robot.stopped
            and robot.version > baseline)

class NativeRecoveryMixin:
    def _source_recovery_state(self, key, mission, now):
        state = getattr(mission, 'native_source_recovery', None)
        if state is None or state['serial'] != mission.serial:
            state = mission.native_source_recovery = dict(
                serial=mission.serial, goal_id=mission.record.get('goal_id'),
                baseline=self.coordinator.robots[key].version,
                started=now, fresh_since=None, phase='waiting_data')
        return state

    def _fault(self, key, reason):
        mission = self.missions.get(key)
        if (mission is not None and mission.record['state'] not in TERMINAL
                and reason in SOURCE_FAULTS):
            state = self._source_recovery_state(key, mission, time.monotonic())
            state.update(fresh_since=None, phase='waiting_data')
        # Giữ cách hủy đúng handle và thu quyền của lõi, không giả fault đã hết.
        super()._fault(key, reason)

    def _note_native_source_health(self, now, fresh, external):
        for mission in self.missions.values():
            if mission.fault not in SOURCE_FAULTS or mission.record['state'] in TERMINAL:
                continue
            state = getattr(mission, 'native_source_recovery', None)
            if state is None:
                continue
            if not fresh or external or self.frozen or mission.cancel_requested:
                state.update(fresh_since=None, phase='waiting_data')
            else:
                state['fresh_since'] = state['fresh_since'] or now
                state['phase'] = 'stable'

    def _settle_recovery_faults(self, now):
        super()._settle_recovery_faults(now)
        for key, mission in tuple(self.missions.items()):
            if (mission.fault not in SOURCE_FAULTS or self.frozen
                    or mission.cancel_requested or mission.finishing
                    or mission.record['state'] in TERMINAL):
                continue
            state = self._source_recovery_state(key, mission, now)
            since = state['fresh_since']
            if since is None or now-since < 1.:
                continue
            context = self.contexts[key]
            terminal = (getattr(mission, 'terminal_serial', None) == state['serial']
                        and getattr(mission, 'terminal_goal_id', None) == state['goal_id']
                        and state['goal_id'] is not None
                        and mission.serial == state['serial']
                        and mission.record.get('goal_id') == state['goal_id'])
            no_active = (not context._active_status and not context._through_status
                         and not context._waypoints_status and not context._external_active())
            if (not terminal or not no_active or mission.handle is not None
                    or mission.sending or mission.planning or mission.plan_handle is not None
                    or mission.pending_result is not None
                    or getattr(mission, 'native_backup', None) is not None
                    or getattr(mission, 'floor_escape', None) is not None
                    or getattr(self, 'pair_backup', None) is not None
                    or key in self.native_busy
                    or not stopped_after(self.coordinator, key, state['baseline'], now)):
                state['phase'] = 'stopping'
                continue
            count = getattr(mission, 'native_source_recovery_attempts', 0)
            if count >= SOURCE_RECOVERY_LIMIT:
                state['phase'] = 'exhausted'
                reason = mission.fault
                # Đã có terminal + dừng mới: lỗi được ghi vào kết quả ABORTED.
                # Bỏ latch nội bộ để một thành viên terminal không khóa mãi
                # nhóm cặp; không coi đây là một lượt phục hồi thành công.
                mission.fault = None
                self._finish(key, 'aborted', 'source_recovery_exhausted:'+reason)
                continue
            # Chỉ một xe được bắt đầu phục hồi mỗi nhịp để không tạo burst
            # planner cùng lúc. Các xe khác vẫn giữ thân và chờ đủ điều kiện.
            mission.native_source_recovery_attempts = count+1
            state['phase'] = 'replanning'
            # Bác mọi feedback/callback cũ đã nằm trong hàng đợi trước khi
            # bỏ fault, kể cả khi kết quả terminal đã tới trên kênh khác.
            mission.serial += 1
            mission.fault = None
            mission.path_valid = False
            mission.native_last_plan = None
            mission.native_final_since = None
            mission.pending_result = None
            mission.canceling_handle = None
            mission.backup_replan_at = now
            mission.record.update(state='executing', reason='source_recovering')
            context._path.clear()
            context._feedback = None
            group = getattr(self, 'pair_recovery', None)
            if group is not None and key in group['robots']:
                # Quay lại cùng giao thức dừng cặp; không gửi một goal đơn
                # bên ngoài bộ phân lượt đang giữ xe còn lại. _pair_stopped
                # đòi odom mới sau baseline này, không dựa vào ACK hủy cũ.
                self._stop_pair(now)
                break
            mission.route = None
            self._plan(key, 'source_resume')
            break

    async def _hold_for_native_replan(self, key, handle, mission, serial, deadline):
        """Dừng qua gate rồi chờ odom mới; vẫn cùng action xin Path và goal Nav2."""
        ready = Future()
        baseline = self.coordinator.robots[key].version
        old_reason = mission.record.get('reason')
        marker = dict(baseline=baseline, started=time.monotonic(), serial=serial,
                      old_reason=old_reason, ready=False)
        mission.native_replan_hold = marker
        mission.record['reason'] = 'replanning_from_stop'

        def poll():
            if ready.done():
                return
            fresh, external = self._observe_fleet(time.monotonic())
            if external:
                ready.set_exception(TrafficError('External navigation owns robot'))
            elif fresh and stopped_after(self.coordinator, key, baseline, time.monotonic()):
                ready.set_result(True)

        timer = self.contexts[key].create_timer(
            .05, poll, clock=self.native_clock, callback_group=self.native_group)
        try:
            await self._wait_native(key, ready, handle, mission, serial,
                                    min(time.monotonic()+1.5, deadline))
            # Giữ cờ tới khi Path mới đã được kiểm/commit. Nếu mở gate ngay
            # sau mẫu dừng, xe có thể tiến lại trong lúc planner đang tính.
            marker['ready'] = True
            return marker
        finally:
            timer.cancel()
            self.contexts[key].destroy_timer(timer)
            if not marker['ready']:
                self._release_native_replan_hold(key, mission, serial, marker)

    def _release_native_replan_hold(self, key, mission, serial, marker):
        # Token + serial của request cũ: callback cũ không được xóa cờ hold
        # mới. Vẫn dọn cờ cũ khi mission.serial đã đổi để không khóa vĩnh viễn.
        if (getattr(mission, 'native_replan_hold', None) is marker
                and marker['serial'] == serial):
            mission.native_replan_hold = None
        if (self.missions.get(key) is mission and mission.serial == serial
                and not mission.fault and not mission.cancel_requested
                and mission.record.get('reason') == 'replanning_from_stop'):
            mission.record['reason'] = marker['old_reason']

class SpatialRecoveryMixin:
    """Mọi thay quyền chạy trên executor ROS; tìm hốc được chia thành nhiều tick."""

    def _init_recovery(self):
        self.yield_group = None
        self._recovery_diagnostic_at = 0.
        self.recovery_publishers = {key: context.create_publisher(
            String, context._robot_namespace + '/traffic_recovery_state', 1)
            for key, context in self.contexts.items()}

    def readiness(self, selected=None):
        reason = super().readiness(selected)
        group = getattr(self, 'yield_group', None)
        if (reason is None and selected is not None and group and
                selected._state.robot_id in group['robots']):
            # Không thay Mission của một robot đã hủy trong khi nhóm cũ
            # vẫn đang xác nhận dừng/phục hồi các thành viên còn lại.
            return 'traffic_settling'
        return reason

    @staticmethod
    def _wait_budget(mission):
        if not hasattr(mission, 'wait_budget'):
            mission.wait_budget = WaitBudget()
        return mission.wait_budget

    def _pause_traffic_timers(self, now):
        # TF chậm chỉ ngưng tính giờ; không làm mất thời gian chờ đã tích lũy.
        for mission in self.missions.values():
            self._wait_budget(mission).update(now, False)
            mission.progress_watch = None
        if getattr(self, 'yield_group', None):
            self.yield_group['budget'].update(now, False)
            if 'passage_budget' in self.yield_group:
                self.yield_group['passage_budget'].update(now, False)
        if getattr(self, 'switch', None) is not None and 'budget' in self.switch:
            self.switch['budget'].update(now, False)

    def _install_traffic_hold(self, key, now):
        """Goal đã terminal: giữ nhiệm vụ, xếp lại phần đường còn lại để chờ quyền."""
        mission = self.missions[key]
        rows, _, _ = self.coordinator._remaining(key, len(mission.route.points)-1)
        if rows is None:
            raise TrafficError('Cannot hold an unconfirmed route')
        route = self.map.route_from_polyline(rows, nav2_owned=mission.route.nav2_owned)
        if len(route.points) < 2:
            from warehouse_udp_bridge.factory.traffic.validation import Route
            route = Route((route.target, route.target), route.resources, route.length,
                          nav2_owned=route.nav2_owned)
        budget = self._wait_budget(mission)
        self.coordinator.trim_stopped_reservations((key,), now)
        self.coordinator.replace_routes({key: route}, now, kind='replan')
        yielding = mission.yielding
        self._install(key, route, yielding=yielding)
        mission.wait_budget = budget
        mission.traffic_held = True
        mission.record['reason'] = 'yielding' if yielding else 'waiting_for_region'

    def _begin_yield_group(self, keys, now):
        if getattr(self, 'yield_group', None) is not None:
            return False
        if not self._begin_switch(tuple(keys), 'coordinated_yield'):
            return False
        # Ưu tiên robot đang đi nhường; nếu chưa có thì robot nhận chuyến sau
        # đi nhường trước. Giữ lựa chọn này đến khi phương án thành công/thất bại.
        candidates = sorted(keys, key=lambda k: (
            self.missions[k].yielding, self.coordinator.robots[k].sequence), reverse=True)
        sections = set()
        for key in keys:
            sections |= self.coordinator._sections_for(
                self.coordinator.spatial_paths.get(key, (self.coordinator.robots[key].pose,)))
        self.yield_group = dict(
            robots=tuple(keys), candidates=candidates, candidate=0, mover=None,
            phase='stopping', search=None, trimmed=False, released=set(), sections=sections,
            originals={k: self.missions[k].route for k in keys}, budget=WaitBudget(),
            marks={k: self.coordinator.robots[k].pose for k in keys}, attempts=0,
            retry_at=0.)
        return True

    def _fail_yield_group(self):
        group, self.yield_group = self.yield_group, None
        if group is None:
            return
        self.coordinator._yield_waiters.clear()
        for key in group['robots']:
            if self.missions[key].record['state'] not in TERMINAL:
                self._fault(key, 'no_safe_recovery')
        self.switch = None

    def _retry_yield_group(self, now):
        """Đi tới hốc bị kẹt: dừng lại rồi tìm đường mới, giữ đích SCADA gốc."""
        group = self.yield_group
        retries = group.get('navigation_retries', 0)
        if retries >= self.map.spatial['max_recovery_attempts']-1:
            self._fail_yield_group()
            return
        if self._begin_switch(group['robots'], 'coordinated_yield'):
            group.update(candidate=0, mover=None, trimmed=False, search=None,
                         phase='stopping', retry_at=now+self.map.spatial['recovery_cooldown'],
                         navigation_retries=retries+1, released=set(),
                         passage_budget=WaitBudget())
            group['budget'].reset()

    def _yield_passage_blocked(self, group, waiter, now):
        """Kiểm tra hốc theo pose đỗ THẬT và tuyến hiện tại của xe cần đi qua."""
        mover = group['mover']
        route = self.coordinator.routes.get(waiter)
        if route is None:
            return False
        remaining, _, _ = self.coordinator._remaining(waiter, len(route.points)-1)
        if remaining is None:
            return True
        clearance = self.map.spatial.get(
            'recovery_path_clearance', 2*self.coordinator.spatial_radius)
        return paths_conflict(
            (self.coordinator.robots[mover].pose,), remaining, clearance)

    def _yield_group_switch(self, now):
        group = self.yield_group
        keys = tuple(k for k in group['robots']
                     if self.missions[k].record['state'] not in TERMINAL)
        if len(keys) < 2:
            # Hủy một thành viên: chỉ phục hồi peer sau terminal + mẫu dừng.
            if keys:
                self.switch.update(robots=keys, kind='coordinated_resume', routes=None)
                group['phase'] = 'releasing'
            else:
                self.switch = self.yield_group = None
            return
        if not group['trimmed']:
            self.coordinator.trim_stopped_reservations(keys, now)
            group['trimmed'], group['phase'] = True, 'searching'
        if now < group['retry_at']:
            return
        if group['candidate'] >= len(group['candidates']):
            group['attempts'] += 1
            if group['attempts'] >= self.map.spatial['max_recovery_attempts']:
                self._fail_yield_group()
                return
            group.update(candidate=0, search=None,
                         retry_at=now+self.map.spatial['recovery_cooldown'])
            return
        mover = group['candidates'][group['candidate']]
        if mover not in keys:
            group['candidate'] += 1
            return
        waiters = tuple(k for k in keys if k != mover)
        if group['search'] is None:
            self.coordinator._yield_waiters.clear()
            self.coordinator.trim_stopped_reservations(keys, now)
            self.coordinator.protect_yield_departure(mover, waiters, now)
            route = self.coordinator.propose_recovery(mover, now)
            if route is None:
                group['search'] = self.coordinator.begin_recovery_search(mover, now)
                return
        else:
            if not group['search'].advance(now):
                return
            route = group['search'].route
            group['search'] = None
            if route is not None:
                self.coordinator._recovery_attempts[mover] = (
                    self.coordinator._recovery_attempts.get(mover, 0)+1)
                self.coordinator._recovery_last[mover] = now
        if route is None or not self.coordinator.recovery_route_clear(mover, route, now):
            group['candidate'] += 1
            return
        try:
            self.coordinator.replace_routes({mover: route}, now, kind='yield')
        except TrafficError:
            # Pose/peer có thể đổi trong khi tìm kiếm; giữ dừng và thử ứng
            # viên tiếp theo, không để ngoại lệ làm chết gateway.
            group['candidate'] += 1
            return
        self._install(mover, route, yielding=True)
        self.missions[mover].yield_blockers = waiters
        for key in waiters:
            self.missions[key].record['reason'] = 'waiting_for_yield'
        group.update(mover=mover, phase='yielding')
        self.switch = None
        self.gateway.get_logger().info(
            f'Coordinated yield: mover={mover}, waiters={waiters}, waitpoint={route.target}')

    def _search_single_recovery(self, key, now):
        """Không có hốc thẳng thì thử đường vòng; mỗi lần tìm đều có giới hạn."""
        switch = self.switch
        if now < switch.get('retry_at', 0.):
            return None
        if 'search' not in switch:
            route = self.coordinator.propose_recovery(key, now)
            if route is not None:
                return route
            switch['search'] = self.coordinator.begin_recovery_search(key, now)
            return None
        search = switch['search']
        if not search.advance(now):
            return None
        route = search.route
        del switch['search']
        if route is not None and self.coordinator.recovery_route_clear(key, route, now):
            self.coordinator._recovery_attempts[key] = (
                self.coordinator._recovery_attempts.get(key, 0)+1)
            self.coordinator._recovery_last[key] = now
            return route
        switch['attempts'] = switch.get('attempts', 0)+1
        if switch['attempts'] >= self.map.spatial['max_recovery_attempts']:
            switch['failed'] = True
        switch['retry_at'] = now+self.map.spatial['recovery_cooldown']
        return None

    def _yield_waiters_clear(self, group, now, keys=None):
        mover = group['mover']
        for key in group['robots'] if keys is None else keys:
            if key == mover:
                continue
            robot = self.coordinator.robots[key]
            if not self.coordinator.status(key, now)['fresh']:
                return False
            if self.missions[key].record['state'] in TERMINAL:
                if robot.state != 'idle' or not robot.stopped:
                    return False
                continue
            if key not in group['released']:
                return False
            path = self.coordinator.spatial_paths.get(key, (robot.pose,))
            occupied = {s.id for s in self.map.critical_sections
                        if Zone(s.id, s.rect).contains(
                            robot.pose, self.coordinator.spatial_radius)}
            if (group['sections'] & (occupied | self.coordinator._sections_for(path)) or
                    math.dist(robot.pose, self.coordinator.robots[mover].pose) <= 1.2 or
                    paths_conflict(path, group['originals'][mover].points,
                                   2*self.coordinator.spatial_radius)):
                return False
        return True

    def _waiter_order(self, group):
        """Ưu tiên peer có đường thoát không bị thân robot đang dừng chắn."""
        def priority(key):
            route = self.coordinator.routes.get(key)
            rows = None if route is None else self.coordinator._remaining(
                key, len(route.points)-1)[0]
            blocked = rows is None or any(paths_conflict(
                rows, (robot.pose,), self.coordinator.spatial_radius+self.map.robot_radius)
                for peer, robot in self.coordinator.robots.items() if peer != key)
            return blocked, self.coordinator.robots[key].sequence
        return sorted((k for k in group['robots'] if k != group['mover']), key=priority)

    def _yield_group_tick(self, now):
        group = getattr(self, 'yield_group', None)
        if group is None:
            return
        # Tiến triển vị trí thật gia hạn thời gian xử lý; giữ im quá hạn phải
        # kết thúc lỗi xác định, không giữ robot executing vô thời hạn.
        elapsed = group['budget'].update(now)
        for key, mark in tuple(group['marks'].items()):
            point = self.coordinator.robots[key].pose
            if math.dist(mark, point) >= .05:
                group['marks'][key] = point
                group['budget'].reset()
                elapsed = 0.
        heading_marks = group.setdefault('heading_marks', {})
        for key in group['robots']:
            watch = getattr(self.missions[key], 'progress_watch', None)
            if watch:
                for phase, values in watch['heading'].items():
                    identity = (key, watch['serial'], watch['index'], phase)
                    old = heading_marks.setdefault(identity, values['best'])
                    if old-values['best'] >= .10-1e-9:
                        # Căn góc có tiến triển thật cũng gia hạn; đổi pha
                        # hoặc quay qua lại không tự xóa thời gian bị kẹt.
                        heading_marks[identity] = values['best']
                        group['budget'].reset()
                        elapsed = 0.
        if elapsed >= self.map.spatial['recovery_wait_timeout']:
            self._fail_yield_group()
            return
        if self.switch is not None or group['mover'] is None:
            return
        mover = group['mover']
        for key in group['robots']:
            if key != mover and key in self.coordinator._spatial_paused:
                self._wait_budget(self.missions[key]).update(now)
        mission, robot = self.missions[mover], self.coordinator.robots[mover]
        if mission.fault:
            self._fail_yield_group()
            return
        finished = mission.record['state'] in TERMINAL or mission.yield_wait_at is not None
        if finished:
            self._wait_budget(mission).update(now)
            if not robot.stopped:
                return
            if mission.record['state'] not in TERMINAL:
                try:
                    self.coordinator.hold_yield_position(mover, now)
                except TrafficError:
                    return
            elif robot.state != 'idle':
                return
            group['phase'] = 'releasing'
            waiters = self._waiter_order(group)
            # Đường Nav2 có thể đổi sau khi xe nhường đã đỗ. Nếu xe đi qua
            # lại bị hốc này chặn, dừng cả cặp và đổi hốc trước hạn lỗi chung.
            blocked = any(
                k in group['released'] and self.missions[k].record['state'] not in TERMINAL
                and not self.coordinator.status(k, now)['permitted']
                and self._yield_passage_blocked(group, k, now) for k in waiters)
            passage = group.setdefault('passage_budget', WaitBudget())
            if blocked:
                if passage.update(now) >= self.map.spatial.get(
                        'yield_recheck_wait', self.map.spatial['yield_min_wait']):
                    self._retry_yield_group(now)
                    return
            else:
                passage.reset()
            for key in waiters:
                if key == mover or key in group['released']:
                    continue
                other = self.missions[key]
                if other.record['state'] in TERMINAL:
                    if self.coordinator.robots[key].state != 'idle':
                        return
                    group['released'].add(key)
                elif key not in self.coordinator._spatial_paused:
                    group['released'].add(key)
                else:
                    if (mission.record['state'] not in TERMINAL
                            and self._yield_passage_blocked(group, key, now)):
                        self._retry_yield_group(now)
                        return
                    # Với vòng ba robot, cho peer ưu tiên thoát vùng chung
                    # trước khi mở peer tiếp theo, tránh tạo vòng chờ mới.
                    if not self._yield_waiters_clear(group, now, group['released']):
                        group['phase'] = 'passing'
                        return
                    held = tuple(k for k in group['robots'] if k != key
                                 and k in self.coordinator._spatial_paused)
                    if held:
                        try:
                            self.coordinator.trim_stopped_reservations((key, *held), now)
                            self.coordinator.protect_yield_departure(key, held, now)
                        except TrafficError:
                            return
                    self._begin_switch((key,), 'coordinated_resume')
                    return
            group['phase'] = 'passing'
            if mission.record['state'] in TERMINAL:
                self.coordinator._yield_waiters.clear()
                self.yield_group = None
            elif (now-mission.yield_wait_at >= self.map.spatial['yield_min_wait']
                  and self._yield_waiters_clear(group, now)):
                try:
                    self.coordinator.release_yield_position(mover, now)
                except TrafficError:
                    return
                self.coordinator._yield_waiters.clear()
                mission.yielding, mission.yield_wait_at = False, None
                self.yield_group = None
                self._plan(mover, 'resume')
            return
        status = self.coordinator.status(mover, now)
        if status['permitted'] and (mission.handle is None or mission.path_valid):
            self._wait_budget(mission).reset()
            if self._progress_stalled(mover, mission, status, now):
                self._retry_yield_group(now)
            return
        if (mission.handle is not None and
                now-mission.sent_at < self.map.spatial['traffic_hold_delay']):
            return
        elapsed = self._wait_budget(mission).update(now)
        if (mission.handle is not None and elapsed >= self.map.spatial['traffic_hold_delay']
                and now-mission.sent_at >= self.map.spatial['traffic_hold_delay']):
            self._begin_switch((mover,), 'traffic_hold')
        elif elapsed >= self.map.spatial['yield_replan_wait'] and mission.replans < 2:
            self._begin_switch((mover,), 'replan')

    def _publish_recovery_diagnostics(self, now):
        if now - getattr(self, '_recovery_diagnostic_at', 0.) < 1.:
            return
        self._recovery_diagnostic_at = now
        group = getattr(self, 'yield_group', None)
        pair = getattr(self, 'pair_recovery', None)
        for key, publisher in getattr(self, 'recovery_publishers', {}).items():
            mission = self.missions.get(key)
            path = self.coordinator.spatial_paths.get(key, ())
            message = String()
            message.data = json.dumps(dict(
                state=(pair['phase'] if pair and key in pair['robots'] else
                       group['phase'] if group and key in group['robots'] else 'normal'),
                mover=(pair.get('runner') if pair and key in pair['robots'] else
                       group['mover'] if group and key in group['robots'] else None),
                pair_candidate=pair.get('candidate') if pair else None,
                pair_error=pair.get('last_error') if pair else None,
                pair_paused=key in self.coordinator._spatial_paused if pair else None,
                pair_waiters=list(self.coordinator._yield_waiters.get(key, ())) if pair else [],
                pair_stop_ready=(self._pair_stopped(key, pair['baselines'].get(key, -1), now)
                                 if pair and key in pair['robots'] else None),
                blockers=self.coordinator.blocking_details(key, path, now),
                wait_s=round(self._wait_budget(mission).elapsed, 2) if mission else 0.,
                replans=mission.replans if mission else 0,
                resume_plans=mission.resume_plans if mission else 0,
                waitpoint=list(mission.route.target) if mission and mission.yielding else None,
                fault=mission.fault if mission else None), separators=(',', ':'))
            publisher.publish(message)

class SpatialEscapeMixin:
    """Không gửi goal Nav2 từ một start đã bị kiểm tra hình học từ chối."""

    def snapshot(self, robot_id, offset=0):
        view = super().snapshot(robot_id, offset)
        mission = self.missions.get(robot_id)
        if (mission and getattr(mission, 'padding_escape', None)
                and mission.record['state'] not in TERMINAL and not mission.fault):
            view['reason'] = mission.record.get('reason') or 'padding_escape'
            view['state'] = ('moving' if self.coordinator.is_permitted(robot_id)
                             and not mission.cancel_requested else 'blocked')
        return view

    def _start_padding_escape(self, key, purpose, now):
        mission, context = self.missions[key], self.contexts[key]
        robot = self.coordinator.robots[key]
        # Chỉ chạy khi handle cũ đã terminal và có mẫu odom mới chứng minh dừng.
        if (mission.handle is not None or mission.sending or mission.planning
                or context._active_status or context._through_status or context._waypoints_status
                or not robot.stopped or not self.coordinator.status(key, now)['fresh']):
            mission.record['reason'] = 'waiting_for_stop'
            mission.plan_at = now
            return False
        group = getattr(self, 'yield_group', None)
        if group and key in group['robots']:
            # Không phá bằng chứng dừng/quyền chung của một nhóm nhường đang hoạt động.
            return False
        if getattr(mission, 'padding_escape_attempts', 0) >= self.map.spatial[
                'max_recovery_attempts']:
            self._fault(key, 'padding_escape_unavailable')
            return False
        # Thử lại sau cập nhật AMCL vẫn dùng hạn của lần thoát đầu tiên;
        # không reset 15 giây bằng cách đổi origin hoặc cấp heartbeat mới.
        deadline = getattr(mission, 'padding_escape_retry_deadline', None)
        if deadline is not None and now >= deadline:
            self._fault(key, 'padding_escape_timeout')
            return False
        # Ghi riêng bằng chứng chưa từng gửi action Nav2 cho lần thoát này.
        # Khi timeout ở chuyến đầu, không đợi status của một UUID chưa tồn tại.
        mission.padding_escape_attempted = True
        route = padding_escape.padding_escape_find_route(self.coordinator, key, now)
        if route is None:
            self._fault(key, 'padding_escape_unavailable')
            return False
        try:
            if key in self.coordinator.routes:
                self.coordinator.replace_routes({key: route}, now, kind='padding_escape')
            else:
                self.coordinator.request(key, route, now, continuation=purpose != 'initial')
            self._install(key, route)
        except TrafficError:
            mission.record['reason'] = 'padding_escape_waiting'
            mission.plan_at = now
            return False
        mission.padding_escape_retry_deadline = None
        started = now if deadline is None else deadline-padding_escape.padding_escape_TIMEOUT
        mission.padding_escape = dict(origin=route.escape_start, target=route.target,
                                      started=started, phase='moving', purpose=purpose,
                                      best=padding_escape.padding_escape_clearance(self.map, robot.pose))
        # Nhiễu AMCL không được tạo vô hạn chặng thoát trong cùng một chuyến.
        mission.padding_escape_attempts = getattr(mission, 'padding_escape_attempts', 0)+1
        mission.record['reason'] = 'padding_escape'
        # Chặng này không có action Nav2. Quyền hình học và gate độc lập vẫn bảo vệ nó.
        mission.path_valid = True
        self.gateway.get_logger().info(
            f'Padding escape {key}: start={route.escape_start}, target={route.target}')
        return True

    def _padding_escape_motion(self, key, now, fresh, external):
        mission = self.missions[key]
        escape = getattr(mission, 'padding_escape', None)
        if escape is None:
            return None
        if mission.record['state'] in TERMINAL:
            # Thu hồi trường escape ở heartbeat kế tiếp; không kết thúc lại
            # cùng một lệnh cancel ở mọi nhịp timer khi đang chờ odom dừng.
            mission.padding_escape = None
            mission.padding_escape_retry_deadline = None
            return None
        payload = dict(origin=list(escape['origin']), target=list(escape['target']),
                       linear=0., angular=0.)
        if mission.fault or mission.cancel_requested:
            return payload
        if now-escape['started'] > padding_escape.padding_escape_TIMEOUT:
            self._fault(key, 'padding_escape_timeout')
            return payload
        if not fresh or external:
            mission.record['reason'] = 'peer_pose_stale' if not fresh else 'external_navigation'
            return payload
        robot = self.coordinator.robots[key]
        gap = padding_escape.padding_escape_clearance(self.map, robot.pose)
        # Khi đang xác nhận dừng để thử lại, không kiểm tiếp origin cũ đã
        # bị AMCL cập nhật. Vận tốc ở phase này luôn 0 và quyền chưa nhả cho
        # robot khác cho tới khi coordinator có mẫu odom dừng mới.
        retry_stopping = escape['phase'] == 'stopping' and escape.get('retry', False)
        # Cùng ngưỡng nhiễu với gate. best chỉ tăng, không trôi theo từng
        # mẫu pose; robot lùi sâu hơn 1 mm phải dừng phục hồi.
        drifted = gap < escape['best']-padding_escape.POSE_TOLERANCE
        travelled_too_far = math.dist(robot.pose, escape['origin']) > padding_escape.padding_escape_MAX_TRAVEL
        if travelled_too_far or (not retry_stopping and drifted):
            if (drifted and not travelled_too_far and padding_escape.padding_escape_eligible(self.map, robot.pose)
                    and mission.padding_escape_attempts <
                    self.map.spatial['max_recovery_attempts']):
                # Không biết đây là nhiễu định vị hay trượt thật: dừng trước,
                # kiểm lại khoảng hở/quyền rồi mới nhận một origin cố định mới.
                escape['phase'], escape['retry'] = 'stopping', True
                mission.record['reason'] = 'padding_escape_stopping'
                self.coordinator.complete(key, now)
            else:
                self._fault(key, 'padding_escape_unavailable')
            return payload
        escape['best'] = max(escape['best'], gap)
        if escape['phase'] == 'stopping':
            mission.record['reason'] = 'padding_escape_stopping'
            if robot.state == 'idle' and robot.stopped:
                mission.padding_escape_retry_deadline = None
                if retry_stopping:
                    if padding_escape.padding_escape_eligible(self.map, robot.pose):
                        mission.padding_escape_retry_deadline = escape['started']+padding_escape.padding_escape_TIMEOUT
                    elif not self.map.navigation_segment_clear(robot.pose, robot.pose):
                        self._fault(key, 'padding_escape_unavailable')
                        return payload
                # Coordinator chỉ về idle sau mẫu dừng mới; không dùng ACK/timeout để nhả.
                mission.padding_escape = None
                mission.route = None
                mission.path_valid = False
                mission.yielding = False
                mission.yield_wait_at = None
                mission.record['reason'] = 'padding_escape_replanning'
                self._plan(key, 'initial' if escape['purpose'] == 'initial' else 'resume')
                restarted = getattr(mission, 'padding_escape', None)
                if restarted is not None:
                    # _plan có thể tạo quyền thoát mới ngay trong cùng tick.
                    # Trả payload mới để tick không coi đây là chặng Nav2 và
                    # gửi nhầm action tới điểm thoát trước khi thoát xong.
                    return dict(origin=list(restarted['origin']),
                                target=list(restarted['target']), linear=0., angular=0.)
                return None
            return payload
        if gap >= self.map.navigation_radius+.005 and self.map.navigation_segment_clear(
                robot.pose, robot.pose):
            escape['phase'] = 'stopping'
            mission.record['reason'] = 'padding_escape_stopping'
            self.coordinator.complete(key, now)
            return payload
        if not self.coordinator.is_permitted(key, now):
            mission.record['reason'] = 'padding_escape_waiting'
            return payload
        yaw = self.coordinator._spatial_yaws.get(key)
        if yaw is None:
            return payload
        linear, angular = padding_escape.padding_escape_motion(self.map, (*robot.pose, yaw), escape['target'])
        payload.update(linear=linear, angular=angular)
        mission.record['reason'] = 'padding_escape'
        return payload

# 3. Liên kết nội bộ sau định nghĩa để tránh vòng import.
from warehouse_udp_bridge.factory.robot.state import TERMINAL
from warehouse_udp_bridge.factory.traffic.validation import TrafficError
from warehouse_udp_bridge.factory.traffic.validation import Zone
import warehouse_udp_bridge.factory.traffic.geometry as floor_escape
import warehouse_udp_bridge.factory.traffic.geometry as padding_escape
from warehouse_udp_bridge.factory.traffic.geometry import paths_conflict
from warehouse_udp_bridge.factory.traffic.recovery.detection import WaitBudget
