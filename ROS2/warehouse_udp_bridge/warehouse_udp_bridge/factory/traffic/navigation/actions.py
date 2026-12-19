"""Gửi/lắp đường và xử lý kết quả action; giữ nguyên goal và quy tắc chuyển chặng."""

# CÁCH ĐỌC CHO NGƯỜI MỚI
# 1. Đọc lớp/hàm chính để biết đầu vào và trạng thái được lưu.
# 2. Đọc các callback/tick để theo dõi dữ liệu và quyết định.
# 3. Đọc nhánh chờ/lỗi cuối cùng; tọa độ dùng mét, góc ROS dùng radian.

# 1. Phụ thuộc và kiểu dữ liệu.
from rclpy.action import ActionClient
from nav2_msgs.action import ComputePathToPose
from std_msgs.msg import String
import json
import math
import time

# 2. Luồng xử lý và các khối chức năng.
def recovery_fault(reason):
    """Lỗi chỉ được chốt sau khi có bằng chứng Nav2 terminal và xe đã dừng."""
    return (reason in ('no_safe_recovery', 'goal_pose_unconfirmed',
                       'padding_escape_unavailable', 'padding_escape_timeout')
            or isinstance(reason, str) and reason.startswith('parked_robot_blocking:'))

class NavigationActions:
    """Các phương thức nội bộ được lớp chính gọi lại; không tự tạo node."""

    def __init__(self, gateway, config, map_path):
        super().__init__(gateway, config, map_path)
        self.rolling = True
        self.planners = {key: ActionClient(context, ComputePathToPose,
                         context._robot_namespace + (
                             '/compute_path_to_pose' if self.map.spatial.get('native_navigation')
                             else '/compute_safe_path_to_pose'))
                         for key, context in self.contexts.items()}
        self.switch = None
        self._plan_sequence = 0
        self._submission_sequence = 0
        self._maneuver_cooldown = 0.
        self.gate_reasons = {}
        self._init_recovery()
        self._planner_errors = {}
        self.planner_state_subscriptions = [context.create_subscription(
            String, context._robot_namespace + '/safe_path_state',
            lambda msg, key=key: self._planner_state(key, msg), 10)
            for key, context in self.contexts.items()]
        self.gate_subscriptions = [context.create_subscription(
            String, context._robot_namespace + '/traffic_gate_state',
            lambda msg, key=key: self._gate_state(key, msg), 1)
            for key, context in self.contexts.items()]

    def _planner_state(self, key, message):
        try:
            value = json.loads(message.data)
            identity, reason = value['goal_id'], value['reason']
            if (not isinstance(identity, str) or len(identity) != 32
                    or any(char not in '0123456789abcdef' for char in identity)
                    or reason not in PLANNER_FAILURE_REASONS):
                return
            now = time.monotonic()
            errors = self._planner_errors.setdefault(key, {})
            errors[identity] = (now, reason)
            # Cache ngắn và hữu hạn; topic đến muộn không sửa journal hiện tại.
            self._planner_errors[key] = {uuid: entry for uuid, entry in
                                         tuple(errors.items())[-32:] if now-entry[0] <= 15.}
        except (ValueError, TypeError, KeyError, AttributeError):
            pass

    def _planner_failure_reason(self, key, handle):
        try:
            identity = bytes(handle.goal_id.uuid).hex()
            seen, reason = self._planner_errors.get(key, {}).pop(identity)
            if time.monotonic()-seen <= 15.:
                return reason
        except (AttributeError, TypeError, KeyError, ValueError):
            pass
        return 'planner_failed'

    def _gate_state(self, key, message):
        try:
            value = json.loads(message.data)
            reason = value.get('reason')
            if isinstance(reason, str) and len(reason) <= 80:
                self.gate_reasons[key] = (time.monotonic(), reason)
                if not hasattr(self, 'gate_sources'):
                    self.gate_sources = {}
                self.gate_sources[key] = value.get('source')
        except (ValueError, TypeError, AttributeError):
            pass

    def submit(self, context, record):
        robot_id = context._state.robot_id
        target = (record['target']['x'], record['target']['y'])
        # Kiểm lại khi nhận navigate: bản xem trước không giữ chỗ hoặc miễn kiểm tra.
        if not self.map.navigation_segment_clear(target, target):
            record.update(state='rejected', reason='destination_blocked')
            return
        mission = Mission(record, None)
        # FIFO theo lúc nhận lệnh SCADA, không theo planner nào trả lời nhanh hơn.
        self._submission_sequence += 1
        mission.arrival_order = self._submission_sequence
        mission.planning = False
        mission.plan_handle = None
        mission.plan_serial = 0
        mission.plan_at = 0.
        mission.plan_purpose = 'initial'
        mission.replans = 0
        mission.resume_plans = 0
        mission.pending_plan = None
        mission.pending_since = None
        mission.pending_result = None
        mission.initial_attempts = 0
        mission.switching = False
        mission.switch_cancel_sent = False
        mission.blocked_at = None
        mission.progress_watch = None
        mission.yielding = False
        mission.yield_wait_at = None
        mission.yield_blockers = ()
        mission.original_target = target
        context._own = record
        context._goal_handle = context._cancel_record = None
        context._feedback = None
        context._path.clear()
        context._path_goal = None
        record.update(state='accepted', reason='planning_route')
        self.missions[robot_id] = mission
        if self.map.spatial.get('native_navigation'):
            # Đã nhận chuyến dù planner chưa trả path: không còn là xe đỗ.
            self.coordinator._operator_active.add(robot_id)
        self._plan(robot_id, 'initial')

    def _plan(self, robot_id, purpose):
        mission, context = self.missions[robot_id], self.contexts[robot_id]
        mission.plan_purpose = purpose
        if purpose == 'initial' and self.map.spatial.get('same_direction', {}).get('enabled'):
            now = time.monotonic()
            self._observe_fleet(now)
            # Một cửa sổ ngắn gom yêu cầu đồng thời, không thêm waypoint.
            if not hasattr(mission, 'flow_collect_until'):
                mission.flow_collect_until = now+.4
            from warehouse_udp_bridge.factory.traffic.geometry import peers
            following = any(row['role'] == 'follower' for row in peers(self.coordinator, robot_id, now))
            if following and not hasattr(mission, 'flow_mask_until'):
                # Cho global_costmap 1 Hz nhận mask cùng chiều trước ComputePath.
                mission.flow_mask_until = now+1.5
            if now < max(mission.flow_collect_until, getattr(mission, 'flow_mask_until', 0.)):
                mission.pending_plan, mission.plan_at = purpose, now
                mission.record['reason'] = 'planning_route'
                return
        pose = context._state.pose.snapshot(('x', 'y', 'yaw'), time.monotonic(), .6)
        if pose['state'] != 'fresh' or not self.planners[robot_id].server_is_ready():
            mission.record['reason'] = 'planner_not_ready'
            mission.plan_at = time.monotonic()
            mission.pending_plan = purpose
            if mission.pending_since is None:
                mission.pending_since = mission.plan_at
            return
        mission.pending_plan = mission.pending_since = None
        start = (pose['x'], pose['y'])
        if (not self.map.spatial.get('native_navigation')
                and padding_escape.padding_escape_eligible(self.map, start)):
            # Start lấn nhẹ biên đệm phải thoát bằng quyền ngắn trước, không
            # gửi lại vô hạn các yêu cầu Nav2 chắc chắn bị start_static_blocked.
            self._start_padding_escape(robot_id, purpose, time.monotonic())
            return
        if purpose == 'parked_replan':
            mission.parked_replans = getattr(mission, 'parked_replans', 0)+1
        elif purpose == 'replan':
            if mission.replans >= 2:
                self._plan_failed(robot_id, mission, mission.plan_serial, 'replan_limit')
                return
            mission.replans += 1
        elif purpose == 'source_resume':
            # Mất nguồn có ngân sách riêng (native_source_recovery_attempts),
            # không tiêu lại lượt nhường đường đã dùng của cùng nhiệm vụ.
            pass
        elif purpose in ('resume', 'resume_replan', 'coordinated_resume'):
            # Mỗi lần nhường phải có một đường quay về nhiệm vụ gốc. Ngân
            # sách này tách khỏi replan trước nhường, vẫn tối đa hai lần.
            if mission.resume_plans >= self.map.spatial['max_recovery_attempts']:
                self._plan_failed(robot_id, mission, mission.plan_serial, 'resume_limit')
                return
            mission.resume_plans += 1
        elif purpose != 'pair_resume':
            mission.initial_attempts += 1
        goal = ComputePathToPose.Goal()
        goal.goal.header.frame_id = context._map_frame
        goal.goal.header.stamp = context.get_clock().now().to_msg()
        goal.goal.pose.position.x, goal.goal.pose.position.y = self._plan_target(mission, purpose)
        goal.goal.pose.orientation.z = math.sin(navigation_target(mission)['yaw'] / 2)
        goal.goal.pose.orientation.w = math.cos(navigation_target(mission)['yaw'] / 2)
        goal.start.header = goal.goal.header
        goal.start.pose.position.x, goal.start.pose.position.y = pose['x'], pose['y']
        goal.start.pose.orientation.z = math.sin(pose['yaw'] / 2)
        goal.start.pose.orientation.w = math.cos(pose['yaw'] / 2)
        goal.use_start = True
        goal.planner_id = 'GridBased'
        mission.planning = True
        mission.plan_purpose = purpose
        mission.plan_at = time.monotonic()
        self._plan_sequence += 1
        serial = mission.plan_serial = self._plan_sequence
        mission.record['reason'] = 'planning_route' if purpose == 'initial' else 'replanning'
        try:
            future = self.planners[robot_id].send_goal_async(goal)
            future.add_done_callback(
                lambda done: self._plan_accepted(robot_id, mission, serial, done))
        except Exception:
            self._plan_failed(robot_id, mission, serial, 'planner_unavailable')

    def _plan_accepted(self, robot_id, mission, serial, future):
        try:
            handle = future.result()
            if (self.missions.get(robot_id) is not mission or mission.plan_serial != serial
                    or mission.cancel_requested or mission.fault):
                if handle.accepted:
                    handle.cancel_goal_async()
                return
            if not handle.accepted:
                self._plan_failed(robot_id, mission, serial, 'planner_rejected')
                return
            mission.plan_handle = handle
            handle.get_result_async().add_done_callback(
                lambda done: self._planned(robot_id, mission, serial, done))
        except Exception:
            self._plan_failed(robot_id, mission, serial, 'planner_unavailable')

    def _planned(self, robot_id, mission, serial, future):
        if self.missions.get(robot_id) is not mission or mission.plan_serial != serial:
            return
        mission.planning = False
        plan_handle, mission.plan_handle = mission.plan_handle, None
        if mission.cancel_requested or mission.fault:
            return
        try:
            result = future.result()
            if result.status != 4:
                raise TrafficError(self._planner_failure_reason(robot_id, plan_handle))
            path = result.result.path
            if path.header.frame_id != self.contexts[robot_id]._map_frame:
                raise TrafficError('planner_wrong_frame')
            pose = self.contexts[robot_id]._state.pose.snapshot(
                ('x', 'y', 'yaw'), time.monotonic(), .6)
            if pose['state'] != 'fresh':
                raise TrafficError('peer_pose_stale')
            route = self._planned_route(
                [(point.pose.position.x, point.pose.position.y) for point in path.poses],
                (pose['x'], pose['y']), self._plan_target(mission, mission.plan_purpose))
            if len(route.points) == 1:
                route = Route((route.points[0], route.points[0]), route.resources, route.length,
                              nav2_owned=route.nav2_owned)
            if mission.plan_purpose in ('initial', 'resume', 'source_resume'):
                self.coordinator.request(
                    robot_id, route, continuation=mission.plan_purpose != 'initial')
                if (mission.plan_purpose == 'initial' and hasattr(mission, 'arrival_order')
                        and getattr(mission, 'dock_stage_index', 0) == 0):
                    self.coordinator.robots[robot_id].sequence = mission.arrival_order
                    self.coordinator.tick(time.monotonic())
                self._install(robot_id, route)
            else:
                if self.switch is None or self.switch['robots'] != (robot_id,):
                    return
                self.switch['routes'] = {robot_id: route}
        except (TrafficError, ValueError, AttributeError) as error:
            self._plan_failed(robot_id, mission, serial, str(error))

    @staticmethod
    def _plan_target(mission, purpose):
        # Lập lại đường tới hốc nhường vẫn phải tới hốc đó. Chỉ bước resume
        # sau khi chờ xong mới trở về đích SCADA, không đổi journal gốc.
        if purpose == 'replan' and mission.yielding:
            return mission.route.target
        return mission.original_target

    def _planned_route(self, points, start, requested_target):
        # Dùng chung cách kiểm/sửa snap với server Nav2, tránh hai nơi có
        # hợp đồng hình học khác nhau. Không tự sửa vật cản giữa tuyến.
        from warehouse_udp_bridge.factory.traffic.validation import normalize_path
        return normalize_path(self.map, points, start, requested_target)

    def _plan_failed(self, robot_id, mission, serial, reason):
        if self.missions.get(robot_id) is not mission or mission.plan_serial != serial:
            return
        mission.planning = False
        mission.plan_handle = None
        mission.plan_at = time.monotonic()
        mission.pending_plan = mission.pending_since = None
        self.gateway.get_logger().warning(
            f'Traffic planner failed {robot_id}: purpose={mission.plan_purpose}, reason={reason}')
        if mission.plan_purpose == 'initial':
            # Costmap vừa kích hoạt có thể chưa nhận đủ scan/peer. Thử lại có
            # giới hạn, luôn đứng yên; không cho qua tuyến bị kiểm tra từ chối.
            if mission.initial_attempts < 3:
                mission.record['reason'] = 'replanning'
            else:
                self._finish(robot_id, 'aborted', reason[:100])
        elif (mission.plan_purpose == 'replan' and self.switch is not None
              and self.switch.get('wall_replan')
              and self.switch.get('robots') == (robot_id,)):
            # Giữ chính switch đã chứng minh dừng và quyền cũ trong hai lần thử.
            # Callback lỗi trễ đã bị chặn bởi mission/serial ở đầu hàm.
            mission.record['reason'] = 'replanning'
            self.switch['routes'] = None
            if mission.replans >= 2:
                self.switch.update(kind='recovery_pending', recovery_blockers=())
        else:
            mission.record['reason'] = 'no_safe_recovery'
            if self.switch is not None:
                self.switch['failed'] = True
            else:
                self._fault(robot_id, 'no_safe_recovery')

    def _install(self, robot_id, route, yielding=False):
        mission = self.missions[robot_id]
        mission.route = route
        mission.completed_index, mission.index = 0, 1
        mission.serial += 1
        mission.sending = mission.path_valid = mission.finishing = False
        mission.switching = mission.switch_cancel_sent = False
        mission.pending_result = None
        mission.blocked_at = mission.yield_wait_at = None
        mission.progress_watch = None
        mission.wait_budget = WaitBudget()
        mission.traffic_held = False
        mission.yielding = yielding
        mission.record.update(state='executing', reason='yielding' if yielding else None)
        context = self.contexts[robot_id]
        context._feedback = None
        context._path.clear()
        if context._path_goal is not None:
            context._path.update(list(route.points), context._path_goal)

    def _straight_endpoint(self, points, start, authorized):
        from warehouse_udp_bridge.factory.traffic.geometry import _projection
        endpoint = start + 1
        for candidate in range(endpoint + 1, authorized + 1):
            a, b = points[start], points[candidate]
            if (any(_projection(point, a, b) > .025
                    for point in points[start + 1:candidate]) or
                    # Gộp chặng dùng thân Nav2 + biên tường và mask cùng
                    # planner; không dùng đĩa peer lớn hơn làm thân tránh kệ.
                    not self.map.navigation_segment_clear(a, b)):
                break
            endpoint = candidate
        return endpoint

    def _refresh_maneuver_reason(self, robot_id, mission):
        if (mission.record['state'] in TERMINAL or mission.cancel_requested
                or mission.fault or mission.switching or mission.planning):
            return
        kind = self.coordinator._spatial_maneuvers.get(robot_id, ('', ''))[1]
        if kind == 'keep_right':
            mission.record['reason'] = 'passing_right'
        elif mission.yielding:
            mission.record['reason'] = 'yielding'
        elif mission.record.get('reason') == 'passing_right':
            mission.record['reason'] = None

    def _send_leg(self, robot_id):
        self.missions[robot_id].progress_watch = None
        self.missions[robot_id].traffic_held = False
        super()._send_leg(robot_id)
        self._refresh_maneuver_reason(robot_id, self.missions[robot_id])

    def _feedback(self, robot_id, mission, serial, message):
        super()._feedback(robot_id, mission, serial, message)
        if self.missions.get(robot_id) is mission and mission.serial == serial:
            self._refresh_maneuver_reason(robot_id, mission)

    def _begin_switch(self, robots, kind, routes=None, proposal=None):
        if self.switch is not None:
            return False
        if kind == 'parked_replan' and any(
                getattr(self.missions[key], 'parked_replans', 0) >=
                self.map.spatial['max_recovery_attempts'] for key in robots):
            return False
        if kind == 'replan' and any(self.missions[key].replans >= 2 for key in robots):
            for key in robots:
                self._fault(key, 'no_safe_recovery')
            return False
        if kind == 'resume_replan' and any(
                self.missions[key].yielding or not 0 < self.missions[key].resume_plans <
                self.map.spatial['max_recovery_attempts'] for key in robots):
            return False
        if any(self.missions[key].planning or self.missions[key].cancel_requested
               or self.missions[key].fault for key in robots):
            return False
        self.coordinator.pause_for_replan(robots)
        self.switch = dict(robots=tuple(robots), kind=kind, routes=routes,
                           proposal=proposal, started=time.monotonic(), failed=False,
                           budget=WaitBudget())
        self.gateway.get_logger().info(
            f'Traffic maneuver {kind}: robots={tuple(robots)}, '
            f'offsets={(proposal or {}).get("offsets", {})}')
        for key in robots:
            mission = self.missions[key]
            mission.switching = True
            mission.path_valid = False
            mission.progress_watch = None
            mission.record['reason'] = 'passing_right' if kind == 'keep_right' else 'replanning'
            if mission.handle is not None:
                mission.switch_cancel_sent = True
                self._cancel_handle(key)
        return True

    def _accepted(self, robot_id, mission, serial, future):
        super()._accepted(robot_id, mission, serial, future)
        if (self.missions.get(robot_id) is mission and mission.serial == serial
                and mission.switching and mission.handle is not None
                and not mission.switch_cancel_sent):
            mission.switch_cancel_sent = True
            self._cancel_handle(robot_id)

    def _cancel_handle(self, robot_id):
        mission = self.missions[robot_id]
        handle = mission.handle
        if mission.pending_result is not None:
            # Nav2 đã kết thúc: chờ xác nhận pose, không hủy lại UUID terminal.
            return
        if handle is None or getattr(mission, 'canceling_handle', None) is handle:
            return
        # Switch đã hủy chặng có thể gặp lệnh hủy của người vận hành ngay sau
        # đó. Gửi lặp cùng UUID khi Nav2 đang CANCELING có thể bị từ chối;
        # chỉ gửi một yêu cầu và tiếp tục đợi kết quả terminal của handle đó.
        mission.canceling_handle = handle
        super()._cancel_handle(robot_id)

    def _cancel_response(self, robot_id, mission, handle, future):
        pending = mission.pending_result
        if (self.missions.get(robot_id) is mission and mission.handle is handle
                and pending is not None and pending[0] == mission.serial):
            try:
                if pending[1].result().status in (4, 5, 6):
                    # ACK hủy đã gửi trước kết quả có thể báo không còn goal
                    # để hủy. Đúng handle này đã terminal: chỉ chờ xác nhận
                    # pose, không biến phản hồi muộn thành cancel_rejected.
                    return
            except Exception:
                pass  # Chưa chứng minh terminal thì vẫn kiểm tra ACK như cũ.
        super()._cancel_response(robot_id, mission, handle, future)

    def _result(self, robot_id, mission, serial, future, *, wait_for_pose=True):
        if self.missions.get(robot_id) is not mission or mission.serial != serial:
            return
        # Chỉ kết quả terminal của đúng serial/UUID đang sở hữu mới là bằng
        # chứng kết thúc. ACK hủy và timeout không đủ để mở robot cho chuyến mới.
        try:
            if future.result().status in (4, 5, 6):
                mission.terminal_serial = serial
                mission.terminal_goal_id = mission.record.get('goal_id')
        except Exception:
            pass
        if (self.missions.get(robot_id) is mission and mission.serial == serial
                and mission.switching and not mission.cancel_requested):
            try:
                status = future.result().status
                if status not in (4, 5, 6):
                    raise ValueError('Nonterminal result')
                context = self.contexts[robot_id]
                context._retire_owned_goal(mission.record.get('goal_id'))
                context._active_status.pop(mission.record.get('goal_id'), None)
                mission.handle = context._goal_handle = None
                mission.sending = mission.path_valid = False
            except Exception:
                self._fault(robot_id, 'unknown_goal')
            return
        try:
            status = future.result().status
        except Exception:
            status = None
        if (mission.cancel_requested and (mission.yielding or intermediate_goal(mission))
                and status in (4, 5, 6)):
            # Điểm cuối tuyến nhường chỉ là điểm chờ, chưa phải đích SCADA.
            # Người vận hành hủy đúng lúc chặng này SUCCESS vẫn hủy nhiệm vụ
            # gốc; không trả succeeded/too_late chỉ vì đã tới điểm nhường.
            context = self.contexts[robot_id]
            goal_id = mission.record.get('goal_id')
            context._retire_owned_goal(goal_id)
            context._active_status.pop(goal_id, None)
            mission.handle = context._goal_handle = None
            mission.sending = mission.path_valid = False
            mission.pending_result = None
            self._finish_cancel(robot_id)
            return
        need_pose = (not mission.cancel_requested or
                     not mission.yielding and not intermediate_goal(mission)
                     and mission.index == len(mission.route.points) - 1)
        if (wait_for_pose and status == 4 and need_pose and not mission.fault
                and not self._pose_confirmed(self.contexts[robot_id], mission)):
            # Action result và TF đến trên hai kênh DDS độc lập. Giữ nguyên
            # khóa và chặn vận tốc tối đa 5 s để đợi pose thật xác nhận;
            # không suy ra robot đã đến nơi chỉ từ trạng thái SUCCEEDED.
            mission.pending_result = (serial, future, time.monotonic())
            mission.path_valid = False
            context = self.contexts[robot_id]
            goal_id = mission.record.get('goal_id')
            context._active_status.pop(goal_id, None)
            context._retire_owned_goal(goal_id)
            return
        self._observe_fleet(time.monotonic())
        previous = mission.completed_index
        super()._result(robot_id, mission, serial, future)
        if self.missions.get(robot_id) is mission and mission.completed_index > previous:
            # Một chặng đã hoàn thành là tiến triển thật, không mang thời gian
            # chờ của chặng cũ sang để lập lại đường ngay lúc gửi chặng mới.
            mission.blocked_at = None
            mission.progress_watch = None

    def _confirm_pending_results(self, now):
        for key, mission in tuple(self.missions.items()):
            pending = mission.pending_result
            if pending is None:
                continue
            serial, future, received_at = pending
            cancel_intermediate = (mission.cancel_requested and
                                   (mission.yielding or intermediate_goal(mission) or
                                    mission.index < len(mission.route.points) - 1))
            if (cancel_intermediate or mission.fault or
                    self._pose_confirmed(self.contexts[key], mission) or
                    now - received_at >= 5.):
                mission.pending_result = None
                self._result(key, mission, serial, future, wait_for_pose=False)

    def _finish(self, robot_id, state, reason=None):
        mission = self.missions[robot_id]
        mission.progress_watch = None
        if (state == 'succeeded' and getattr(mission, 'yielding', False)
                and not mission.cancel_requested):
            # Đến điểm nhường chưa phải đến đích SCADA. Giữ journal ở executing.
            mission.yield_wait_at = time.monotonic()
            mission.path_valid = False
            mission.record.update(state='executing', reason='yielding')
            self.coordinator.complete(robot_id)
            return
        super()._finish(robot_id, state, reason)
        if state in TERMINAL:
            getattr(self.coordinator, '_operator_active', set()).discard(robot_id)

    def _fault(self, robot_id, reason):
        mission = self.missions.get(robot_id)
        if mission is None or mission.record['state'] in TERMINAL:
            return
        if recovery_fault(reason) and mission.fault is None:
            mission.recovery_stop_version = self.coordinator.robots[robot_id].version
            seen, gate = self.gate_reasons.get(robot_id, (0., 'not_observed'))
            if time.monotonic() - seen > 2:
                gate = 'not_observed'
            self.gateway.get_logger().warning(
                f'Recovery failed {robot_id}: gate={gate}, '
                f'pose={self.coordinator.robots[robot_id].pose}, '
                f'active_goal={mission.record.get("goal_id")}')
        super()._fault(robot_id, reason)

    def _settle_recovery_faults(self, now):
        for key, mission in tuple(self.missions.items()):
            if (not recovery_fault(mission.fault)
                    or mission.cancel_requested
                    or mission.finishing or mission.record['state'] in TERMINAL
                    or mission.handle is not None or mission.sending
                    or mission.planning or mission.plan_handle is not None):
                continue
            robot, context = self.coordinator.robots[key], self.contexts[key]
            terminal = (getattr(mission, 'terminal_serial', None) == mission.serial
                        and getattr(mission, 'terminal_goal_id', None) ==
                        mission.record.get('goal_id'))
            no_active = (not context._active_status and not context._through_status
                         and not context._waypoints_status)
            if (robot.state == 'idle' and robot.stopped and no_active
                    and robot.version > getattr(mission, 'recovery_stop_version', robot.version)
                    and self.coordinator.status(key, now)['fresh']
                    and (terminal or recovery_fault(mission.fault)
                         and mission.fault != 'goal_pose_unconfirmed'
                         and (self._idle_proven(context, mission) or
                              getattr(mission, 'padding_escape_attempted', False)
                              and mission.sent_at == 0.
                              and mission.record.get('goal_id') is None
                              # Chưa từng gửi goal Nav2 thì không đòi một
                              # status terminal của UUID không tồn tại.
                              or mission.fault.startswith('parked_robot_blocking:')
                              and mission.sent_at == 0.
                              and mission.record.get('goal_id') is None))):
                # Phục hồi thất bại có kết quả xác định: báo ABORTED, giữ lý do,
                # không giữ UNKNOWN mãi. Vùng footprint thật vẫn được chiếm.
                self._finish(key, 'aborted', mission.fault)

# 3. Liên kết nội bộ sau định nghĩa để tránh vòng import.
from warehouse_udp_bridge.factory.traffic.missions import Mission
from warehouse_udp_bridge.factory.traffic.validation import PLANNER_FAILURE_REASONS
from warehouse_udp_bridge.factory.traffic.validation import Route
from warehouse_udp_bridge.factory.robot.state import TERMINAL
from warehouse_udp_bridge.factory.traffic.validation import TrafficError
from warehouse_udp_bridge.factory.traffic.recovery.detection import WaitBudget
from warehouse_udp_bridge.factory.traffic.missions import intermediate_goal
from warehouse_udp_bridge.factory.traffic.missions import navigation_target
import warehouse_udp_bridge.factory.traffic.geometry as padding_escape
