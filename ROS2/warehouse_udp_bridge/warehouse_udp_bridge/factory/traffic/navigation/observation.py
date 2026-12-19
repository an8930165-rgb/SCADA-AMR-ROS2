"""Theo dõi tiến độ, nguồn dữ liệu và nhịp điều phối; không tạo socket UDP."""

# CÁCH ĐỌC CHO NGƯỜI MỚI
# 1. Đọc lớp/hàm chính để biết đầu vào và trạng thái được lưu.
# 2. Đọc các callback/tick để theo dõi dữ liệu và quyết định.
# 3. Đọc nhánh chờ/lỗi cuối cùng; tọa độ dùng mét, góc ROS dùng radian.

# 1. Phụ thuộc và kiểu dữ liệu.
from std_msgs.msg import String
import json
import math
import time

# 2. Luồng xử lý và các khối chức năng.
class NavigationObservation:
    """Các phương thức nội bộ được lớp chính gọi lại; không tự tạo node."""

    def _manage(self, now):
        self._switch_tick(now)
        # Giữ trạng thái tránh phải đủ lâu để SCADA quan sát được. Chỉ xóa
        # khi cả hai đã vượt nhau; một ACK đổi chặng chưa kết thúc lần tránh.
        for key, mission in self.missions.items():
            self._refresh_maneuver_reason(key, mission)
        if (self.switch is not None or getattr(self, 'yield_group', None) is not None
                or now < self._maneuver_cooldown or self.frozen):
            return
        eligible = {key for key, mission in self.missions.items()
                    if mission.record['state'] not in TERMINAL and not mission.fault
                    and not mission.cancel_requested and not mission.planning
                    and mission.pending_result is None
                    and mission.route is not None and mission.yield_wait_at is None
                    and getattr(mission, 'padding_escape', None) is None
                    and getattr(mission, 'floor_escape', None) is None
                    and getattr(mission, 'native_backup', None) is None
                    and getattr(mission, 'native_replan_hold', None) is None
                    and getattr(mission, 'pair_outside_hold', None) is None
                    and not self._wait_at_departure(key, mission, now)}
        cyclic = set()
        for keys in self.coordinator.wait_cycles():
            if not set(keys) <= eligible:
                continue
            cyclic.update(keys)
            for key in keys:
                self._wait_budget(self.missions[key]).update(now)
            delay = self.map.spatial['yield_replan_wait' if any(
                self.missions[k].yielding for k in keys) else 'replan_wait']
            if all(getattr(self.coordinator.robots[k], 'stopped', False) for k in keys):
                delay = min(delay, self.map.spatial.get('deadlock_wait', delay))
            waited = all(self._wait_budget(self.missions[k]).elapsed >= delay for k in keys)
            if set(keys) <= eligible and waited:
                if self._begin_yield_group(keys, now):
                    return
                if self.map.spatial.get('factory_coordination'):
                    # Vòng chờ đã hết hạn nhưng không đủ proof nhường cặp:
                    # vẫn cho nhánh kiểm tiến triển/replan riêng xử lý. Không
                    # loại hai xe khỏi mọi lối phục hồi vô thời hạn.
                    cyclic.difference_update(keys)
        # Factory nhường tại chỗ, không cài đường keep_right tổng hợp rồi
        # để lần replan native ghi đè quyết định tránh như trước.
        passing_pairs = (() if self.map.spatial.get('stationary_yield') else
                         self.coordinator.head_on_pairs(now))
        for first, second in passing_pairs:
            if first not in eligible or second not in eligible:
                continue
            proposal = self.coordinator.propose_passing(first, second, now)
            if proposal and self._begin_switch((first, second), 'keep_right',
                                               proposal['routes'], proposal):
                return
        # Thành viên vòng chờ phải theo quyết định chung. Không cho một bên
        # replan trước vài tick và phá việc chọn ưu tiên của cả cặp.
        eligible -= cyclic
        for key in sorted(eligible, key=lambda item: self.coordinator.robots[item].sequence,
                          reverse=True):
            mission = self.missions[key]
            status = self.coordinator.status(key, now)
            parked_handler = getattr(self, '_manage_parked_blocker', None)
            if parked_handler is not None and parked_handler(key, mission, status, now):
                continue
            if (not self.map.spatial.get('native_navigation')
                    and padding_escape.padding_escape_eligible(self.map, self.coordinator.robots[key].pose)
                    and self._begin_switch((key,), 'padding_escape')):
                return
            from warehouse_udp_bridge.factory.traffic.geometry import peers
            from warehouse_udp_bridge.factory.traffic.geometry import speed_limit
            flow_rows = peers(self.coordinator, key, now)
            following = any(row['role'] == 'follower' for row in flow_rows)
            if following:
                cap = speed_limit(self.map.spatial['same_direction'], self.coordinator.spatial_radius,
                                  self.coordinator.robots[key].pose, flow_rows)
                if cap < .01:
                    since = getattr(mission, 'following_stop_since', None)
                    mission.following_stop_since = now if since is None else since
                    if (mission.handle is not None and not getattr(mission, 'traffic_held', False)
                            and now-mission.following_stop_since >= self.map.spatial['traffic_hold_delay']):
                        if self._begin_switch((key,), 'traffic_hold'):
                            return
                else:
                    mission.following_stop_since = None
                mission.blocked_at = None
                self._wait_budget(mission).reset()
                continue
            mission.following_stop_since = None
            if self._progress_stalled(key, mission, status, now):
                seen, reason = self.gate_reasons.get(key, (0., 'not_observed'))
                wall = (now-seen <= 2. and not status['blockers'] and reason in (
                    'static_clearance_or_inflation', 'outside_permitted_corridor',
                    'rotation_only_static_clearance', 'rotation_only_permitted_corridor',
                    'speed_limited_static_clearance', 'speed_limited_permitted_corridor'))
                kind = 'replan' if wall and mission.replans < 2 else 'recovery_pending'
                if self._begin_switch((key,), kind):
                    if kind == 'replan':
                        self.switch['wall_replan'] = True
                    else:
                        self.switch['recovery_blockers'] = tuple(status['blockers'])
                    return
            if (status['permitted'] and (mission.handle is None or mission.path_valid)
                    and self._can_run_prefix(key, mission)):
                # Được phép chạy thì giao cho kiểm tra tiến triển của Nav2/
                # adapter. Odom bằng 0 lúc căn yaw/đợi callback không phải
                # một lần chờ giao thông và không được tự sinh chuyến nhường.
                mission.blocked_at = None
                self._wait_budget(mission).reset()
                continue
            if (mission.handle is not None and
                    now-mission.sent_at < self.map.spatial['traffic_hold_delay']):
                # Cho plan mới một khoảng nhận qua DDS trước khi hủy/replan.
                # Gate vẫn chặn ngay nếu quyền hoặc đường chưa hợp lệ.
                continue
            if status['blockers'] or status['deadlock'] or mission.handle is not None:
                if mission.blocked_at is None:
                    mission.blocked_at = now
                kind = self.coordinator._spatial_maneuvers.get(key, ('', ''))[1]
                if kind == 'keep_right' and now - mission.blocked_at < 12:
                    # Đã chốt hai bên tránh: cho các chặng/động tác quay hoàn
                    # tất, không phá quyết định vì một khoảng chờ ngắn.
                    continue
                elapsed = self._wait_budget(mission).update(now)
                # Dừng goal nội bộ trước khi Nav2 kết luận thiếu tiến triển.
                # Chuyến SCADA và đích gốc vẫn được giữ trong hàng chờ.
                if (mission.handle is not None and not getattr(mission, 'traffic_held', False) and
                        not (status['permitted'] and mission.path_valid) and
                        now - mission.sent_at >= self.map.spatial['traffic_hold_delay'] and
                        elapsed >= self.map.spatial['traffic_hold_delay']):
                    if self._begin_switch((key,), 'traffic_hold'):
                        return
                delay = self.map.spatial['yield_replan_wait' if mission.yielding
                                         else 'replan_wait']
                if elapsed >= delay:
                    recovery = self.coordinator.propose_recovery(key, now)
                    if recovery and self._begin_switch((key,), 'yield', {key: recovery}):
                        mission.yield_blockers = tuple(status['blockers'])
                        return
                    if mission.replans < 2:
                        if self._begin_switch((key,), 'replan'):
                            return
                    elif (not mission.yielding and 0 < mission.resume_plans <
                          self.map.spatial['max_recovery_attempts']):
                        if self._begin_switch((key,), 'resume_replan'):
                            return
                    elif self._begin_switch((key,), 'recovery_pending'):
                        # Hết replan vẫn có bước tìm hốc đường vòng có hạn;
                        # không để executing chờ mãi mà không còn nhánh xử lý.
                        self.switch['recovery_blockers'] = tuple(status['blockers'])
                        return

    def observe_path(self, context, points):
        key = context._state.robot_id
        mission = self.missions.get(key)
        if mission is None:
            return False
        if (mission.handle is None or mission.fault or mission.switching
                or mission.pending_result is not None):
            return True
        # Path không có UUID. Plan của chặng vừa kết thúc có thể đến muộn
        # cùng tick /clock của chặng mới; endpoint khác thì bỏ gói cũ, không
        # tiêu ngân sách tìm lại đường và không cấp thêm quyền từ gói đó.
        if (not points or math.dist(points[-1], mission.route.points[mission.index]) > .25):
            return True
        # Một plan được phát lại lúc đang chờ peer không phải một lần thất
        # bại của planner. Giữ vận tốc bị chặn, kiểm lại khi có quyền mới.
        if not self.coordinator.is_permitted(key):
            mission.path_valid = False
            return True
        checked = self._remaining_path(context, mission, points)
        if (self.coordinator.path_admissible(key, checked) or
                self.coordinator.adopt_path(key, checked)):
            mission.path_valid = True
            context._path.update(list(mission.route.points), context._path_goal)
        else:
            mission.path_valid = False
            if self.switch is None:
                self.gateway.get_logger().warning(
                    f'Traffic plan rejected {key}: index={mission.index}, '
                    f'completed={mission.completed_index}, '
                    f'goal={mission.route.points[mission.index]}, '
                    f'plan={checked}, held={self.coordinator.spatial_paths.get(key)}')
                self._begin_switch((key,), 'replan')
        return True

    def _observe_fleet(self, now):
        # Result action có thể đến ngay sau mẫu pose, trước timer kế tiếp.
        # Dùng cùng mẫu mới cho kiểm tra gần đích và coordinator.advance;
        # đọc lại odom vẫn không tăng sample_id/version để giả bằng chứng dừng.
        agreement = getattr(self.gateway, 'layout_agreement', None)
        fresh = not self.frozen and (agreement is None or agreement.readiness() == 'ready')
        external = False
        # Ý định chuyến có trước path đầu tiên, để planner không lập đường
        # vòng peer cùng chiều rồi chính đường vòng làm mất nhận diện bám đuôi.
        self.coordinator._flow_targets = {key: tuple(mission.original_target)
            for key, mission in self.missions.items()
            if mission.record['state'] not in TERMINAL and not mission.cancel_requested
            and not mission.fault and not mission.yielding
            and getattr(mission, 'native_backup', None) is None}
        if not hasattr(self.coordinator, '_motion'):
            self.coordinator._motion = {}
        for key, context in self.contexts.items():
            pose = context._state.pose.snapshot(('x', 'y', 'yaw'), now, .6)
            velocity = context._state.velocity.snapshot(('linear', 'angular'), now, .6)
            clock = context._state._clock_advanced_at
            valid = (pose['state'] == velocity['state'] == 'fresh' and clock is not None
                     and now - clock <= .6)
            stopped = (valid and abs(velocity['linear']) <= .015
                       and abs(velocity['angular']) <= .03
                       and context._stopped_since is not None
                       and now - context._stopped_since >= .4)
            self.coordinator.update_robot(
                key, pose['x'], pose['y'], fresh=valid,
                stopped=stopped, now=now, yaw=pose.get('yaw'),
                sample_id=context._state.velocity.stamp)
            if valid:
                self.coordinator._motion[key] = (velocity['linear'], velocity['angular'], pose['yaw'], now)
            else:
                self.coordinator._motion.pop(key, None)
            fresh &= valid
            external |= context._external_active()
        return fresh, external

    def tick(self):
        now = time.monotonic()
        if now - self._last_tick < .05:
            return
        self._last_tick = now
        fresh, external = self._observe_fleet(now)
        self._confirm_pending_results(now)
        self.coordinator.tick(now)
        operator = getattr(self.gateway, 'operator', None)
        operational = operator is None or not operator.stopped
        pair_tick = getattr(self, '_pair_recovery_tick', None)
        if pair_tick is not None:
            pair_tick(now, fresh, external)
        backup_tick = getattr(self, '_native_backup_tick', None)
        if backup_tick is not None:
            backup_tick(now, fresh, external)
        floor_tick = getattr(self, '_floor_escape_tick', None)
        if floor_tick is not None:
            floor_tick(now, fresh, external)
        if fresh and not external and operational:
            self._settle_recovery_faults(now)
            self._yield_group_tick(now)
            self._manage(now)
        else:
            self._pause_traffic_timers(now)
        self._publish_recovery_diagnostics(now)
        for key, context in self.contexts.items():
            mission = self.missions.get(key)
            allow = False
            backup = (self._native_backup_payload(key) if backup_tick is not None else None)
            if backup is not None:
                allow = self._native_backup_allowed(key, fresh, external)
            pair_backup = (self._pair_backup_payload(key) if pair_tick is not None else None)
            if pair_backup is not None:
                backup = pair_backup
                allow = self._pair_backup_allowed(key, fresh, external)
            escape = self._padding_escape_motion(key, now, fresh, external) if mission else None
            if escape is not None and mission.cancel_requested:
                self._finish_cancel(key)
            if escape is not None:
                allow = (fresh and not external and not mission.fault and
                         not mission.cancel_requested and mission.record['state'] not in TERMINAL
                         and self.coordinator.is_permitted(key, now))
            if (mission and mission.record['state'] not in TERMINAL
                    and escape is None and backup is None):
                if (mission.planning and mission.plan_purpose != 'pair_resume'
                        and now - mission.plan_at > 8):
                    mission.plan_serial += 1
                    if mission.plan_handle is not None:
                        mission.plan_handle.cancel_goal_async()
                    self._plan_failed(key, mission, mission.plan_serial, 'planner_timeout')
                if (mission.route is None and not mission.planning and not mission.fault
                        and not mission.cancel_requested and now - getattr(
                            mission, 'backup_replan_at', mission.started_at) > 10):
                    self._finish(key, 'aborted', 'planner_unavailable')
                    continue
                if mission.cancel_requested and mission.handle is None and not mission.sending:
                    if mission.planning:
                        mission.plan_serial += 1
                        if mission.plan_handle is not None:
                            mission.plan_handle.cancel_goal_async()
                        mission.planning = False
                    self._finish_cancel(key)
                elif not mission.fault and fresh and not external and not mission.switching and operational:
                    if mission.pending_plan in ('resume', 'source_resume'):
                        if now - mission.pending_since > 10:
                            self._plan_failed(key, mission, mission.plan_serial,
                                              'planner_unavailable')
                        elif now - mission.plan_at > 1:
                            self._plan(key, mission.pending_plan)
                    elif mission.yield_wait_at is not None:
                        group = getattr(self, 'yield_group', None)
                        peers_clear = not (group and group['mover'] == key) and all(
                            peer not in self.coordinator.routes or
                            math.dist(self.coordinator.robots[peer].pose,
                                      self.coordinator.robots[key].pose) > 1.2
                            for peer in mission.yield_blockers)
                        if (peers_clear and now - mission.yield_wait_at >=
                                self.map.spatial['yield_min_wait']
                                and self.coordinator.robots[key].state == 'idle'):
                            mission.yielding = False
                            mission.yield_wait_at = None
                            self._plan(key, 'resume')
                    elif (mission.route is None and not mission.planning
                          and now - mission.plan_at > 1):
                        self._plan(key, 'initial')
                    elif (self.coordinator.is_permitted(key, now)
                          and self._can_run_prefix(key, mission)):
                        if (not mission.sending and mission.handle is None
                                and not mission.finishing):
                            self._send_leg(key)
                        allow = mission.handle is not None and mission.path_valid
                if mission.sending and mission.handle is None and now - mission.sent_at > 10:
                    self._fault(key, 'unknown_goal')
            # Dừng ngắn phục vụ lập lại đường: chỉ đóng gate, không tự phát
            # cmd_vel và không bỏ kiểm tra thân hay dải quyền hiện hữu.
            if mission is not None and getattr(mission, 'native_replan_hold', None) is not None:
                allow = False
            from warehouse_udp_bridge.factory.traffic.geometry import peers
            from warehouse_udp_bridge.factory.traffic.geometry import speed_limit
            flow_rows = peers(self.coordinator, key, now)
            cfg = self.map.spatial.get('same_direction', {})
            if cfg.get('enabled'):
                from nav2_msgs.msg import SpeedLimit
                publishers = getattr(self, '_flow_speed_publishers', None)
                if publishers is None:
                    publishers = self._flow_speed_publishers = {rid: ctx.create_publisher(
                        SpeedLimit, ctx._robot_namespace+'/speed_limit', 1)
                        for rid, ctx in self.contexts.items()}
                cap = speed_limit(cfg, self.coordinator.spatial_radius,
                    self.coordinator.robots[key].pose or (0., 0.), flow_rows)
                limit = SpeedLimit()
                limit.percentage = False
                # SpeedLimit=0 nghĩa là bỏ giới hạn ở Nav2; cap=0 do gate dừng.
                limit.speed_limit = max(.001, cap) if flow_rows else 0.
                sent = getattr(self, '_flow_speed_sent', None)
                if sent is None:
                    sent = self._flow_speed_sent = {}
                old = sent.get(key)
                if (old is None or now-old[0] >= 1. or now-old[0] >= .2 and
                        abs(limit.speed_limit-old[1]) >= .005):
                    publishers[key].publish(limit)
                    sent[key] = (now, limit.speed_limit)
            if mission is not None and getattr(mission, 'factory_path_hold', False):
                allow = False
            corridor = self.coordinator.permit_path(key, now)
            if not operational:
                allow = False
            message = String()
            message.data = json.dumps(dict(
                allow=bool(allow),
                resources=sorted(self.coordinator.reserved_resources(key)),
                epoch=context._state.bridge_id, mode='spatial',
                path=list(corridor['points']) if corridor else [],
                tolerance=self.map.spatial['path_tolerance']), separators=(',', ':'))
            # Mode mới trao quyền theo vùng đang giữ, không dùng sai số bám tuyến.
            if self.map.spatial.get('native_navigation'):
                payload = json.loads(message.data)
                from warehouse_udp_bridge.factory.traffic.geometry import region_permit
                payload.update(region_permit(self.coordinator, key, now))
                message.data = json.dumps(payload, separators=(',', ':'))
            if backup is not None:
                payload = json.loads(message.data)
                payload['backup'] = backup
                message.data = json.dumps(payload, separators=(',', ':'))
            if escape is not None:
                payload = json.loads(message.data)
                payload['escape'] = escape
                message.data = json.dumps(payload, separators=(',', ':'))
            # Nhánh factory mới chỉ bổ sung trạng thái, giữ giao thức layout cũ.
            decorate = getattr(self, '_decorate_permit', None)
            if decorate is not None:
                message.data = json.dumps(decorate(key, json.loads(message.data), now,
                    fresh and not external and operational), separators=(',', ':'))
            self.publishers[key].publish(message)

# 3. Liên kết nội bộ sau định nghĩa để tránh vòng import.
from warehouse_udp_bridge.factory.robot.state import TERMINAL
import warehouse_udp_bridge.factory.traffic.geometry as padding_escape
