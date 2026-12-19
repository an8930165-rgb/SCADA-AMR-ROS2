"""Đăng ký đường Nav2 và xác nhận đường trước khi trả cho Behavior Tree."""

# CÁCH ĐỌC CHO NGƯỜI MỚI
# 1. Đọc lớp/hàm chính để biết đầu vào và trạng thái được lưu.
# 2. Đọc các callback/tick để theo dõi dữ liệu và quyết định.
# 3. Đọc nhánh chờ/lỗi cuối cùng; tọa độ dùng mét, góc ROS dùng radian.

# 1. Phụ thuộc và kiểu dữ liệu.
from rclpy.action import ActionServer
from rclpy.action import CancelResponse
from rclpy.clock import Clock
from rclpy.clock import ClockType
from nav2_msgs.action import ComputePathToPose
from rclpy.task import Future
from nav2_msgs.srv import IsPathValid
from nav_msgs.msg import Path
from geometry_msgs.msg import PoseStamped
from rclpy.callback_groups import ReentrantCallbackGroup
from std_msgs.msg import String
from copy import deepcopy
import json
import math
from functools import partial
import time
from warehouse_udp_bridge.factory.production.stations import DockNavigationMixin
from warehouse_udp_bridge.factory.traffic.yielding import FactoryCoordinationMixin
from warehouse_udp_bridge.factory.traffic.recovery.escape import FloorEscapeMixin
from warehouse_udp_bridge.factory.traffic.recovery.backup import NativeBackupMixin
from warehouse_udp_bridge.factory.traffic.recovery.escape import NativeRecoveryMixin
from warehouse_udp_bridge.factory.traffic.recovery.backup import PairBackupMixin
from warehouse_udp_bridge.factory.traffic.recovery.detection import PairRecoveryMixin
from warehouse_udp_bridge.factory.traffic.recovery.detection import ParkedNavigationMixin
from warehouse_udp_bridge.factory.traffic.yielding import StationaryYieldMixin
from warehouse_udp_bridge.factory.traffic.navigation.continuous import ContinuousSpatialFleetTraffic

# 2. Luồng xử lý và các khối chức năng.
class PermissionFleetTraffic(
        NativeRecoveryMixin, FloorEscapeMixin, FactoryCoordinationMixin, DockNavigationMixin, StationaryYieldMixin, PairRecoveryMixin, PairBackupMixin,
        NativeBackupMixin,
        ParkedNavigationMixin, ContinuousSpatialFleetTraffic):
    """Giữ một chuyến SCADA, cho phép nhiều lần tính đường trên cùng UUID Nav2."""

    # KHỞI TẠO: chuẩn bị dữ liệu, subscription/client/timer cần dùng; đọc phần này trước để biết đối tượng giữ những trạng thái nào.
    def __init__(self, gateway, config, map_path):
        super().__init__(gateway, config, map_path)
        self._init_parked_navigation()
        self._init_factory_coordination()
        self._init_native_backup()
        from warehouse_udp_bridge.factory.traffic.geometry import navigation_grid
        navigation_grid(self.map)
        for server in self.registered_servers:
            server.destroy()
        self.registered_servers = []
        self.native_group = ReentrantCallbackGroup()
        self.native_clock = Clock(clock_type=ClockType.STEADY_TIME)
        self.native_busy = set()
        self.coordinator._native_previous_paths = {}
        self.native_diagnostics = {}
        self.native_validators = {}
        self.source_wait_timeout = gateway.declare_parameter('source_wait_timeout', 8.).value
        if (type(self.source_wait_timeout) not in (float, int) or
                not math.isfinite(self.source_wait_timeout) or
                not 1. <= self.source_wait_timeout <= 15.):
            raise ValueError('source_wait_timeout must be between 1 and 15 seconds')
        for key, context in self.contexts.items():
            self.native_validators[key] = context.create_client(
                IsPathValid, context._robot_namespace+'/is_path_valid')
            self.native_diagnostics[key] = context.create_publisher(
                String, context._robot_namespace+'/navigation_diagnostic', 10)
            # partial giữ callback async để executor nhường cho TF, UDP và cancel.
            self.registered_servers.append(ActionServer(
                context, ComputePathToPose,
                context._robot_namespace+'/compute_registered_path_to_pose',
                partial(self._registered_path, key),
                cancel_callback=lambda _: CancelResponse.ACCEPT,
                callback_group=self.native_group))

    def _planned_route(self, points, start, requested_target):
        # Chỉ giản lược hình học để tính quyền. Ở factory, bước xử lý/kiểm
        # đường đã hoàn tất trước khi gọi hàm này; FollowPath nhận cùng tuyến.
        from warehouse_udp_bridge.factory.traffic.geometry import reservation_polyline
        # NavFn xuất nhiều điểm cách nhau vài cm. Tính mọi cặp cạnh ở mỗi
        # nhịp 20 Hz rất tốn CPU; chỉ giản hình học dành cho quyền. Path gửi
        # FollowPath vẫn nguyên bản. Sai số 3 mm nằm trong phần biên còn lại
        # sau tracking tolerance, không tăng bề rộng vùng cấp quyền.
        tolerance = min(
            .003, (self.map.spatial['safety_margin'] - self.map.spatial['path_tolerance'])/2)
        points = reservation_polyline(points, tolerance=max(0., tolerance))
        route = self.map.route_from_polyline(points, start=start, target=requested_target,
                                             nav2_owned=True)
        if len(route.points) == 1:
            route = Route((route.target, route.target), route.resources, route.length,
                          nav2_owned=True)
        return route

    def _progress_stalled(self, key, mission, status, now):
        # Nav2 đã có progress_checker và BT phục hồi. Không tự sinh chuyến
        # tới hốc nhường chỉ vì quay tại góc kệ; nhường chỉ do peer/blocker.
        return False

    def _send_leg(self, key):
        super()._send_leg(key)
        mission = self.missions[key]
        if mission.sending or mission.handle is not None:
            # ACK NavigateToPose không có nghĩa là BT đã nhận Path đầu tiên.
            # Gate vẫn đóng cho tới path_valid, nhưng chưa vội hủy goal chỉ
            # vì DDS/planner mất hơn một giây để trả đường đầu.
            mission.native_start_serial = mission.serial
            mission.native_start_done = False
            mission.native_start_budget = WaitBudget(last=mission.sent_at, valid=True)

    def _first_path_pending(self, key, mission, now):
        if ((getattr(mission, 'native_waiting_for_data', False) or
                 getattr(mission, 'native_replan_hold', None) is not None or
                 getattr(mission, 'floor_escape', None) is not None)
                and not mission.cancel_requested and not mission.fault
                and mission.record['state'] not in TERMINAL):
            return True
        budget = getattr(mission, 'native_start_budget', None)
        if (budget is None or getattr(mission, 'native_start_serial', None) != mission.serial
                or getattr(mission, 'native_start_done', False) or mission.path_valid
                or mission.cancel_requested or mission.fault or mission.switching
                or mission.record['state'] in TERMINAL
                or not (mission.sending or mission.handle is not None)):
            return False
        if not self.coordinator.is_permitted(key, now):
            budget.update(now, False)
            return False  # Mất quyền thật vẫn dùng cơ chế dừng giao thông.
        return budget.update(now) < 5.

    def _pause_traffic_timers(self, now):
        super()._pause_traffic_timers(now)
        for mission in self.missions.values():
            budget = getattr(mission, 'native_start_budget', None)
            if budget is not None:
                budget.update(now, False)

    def _wait_at_departure(self, key, mission, now):
        if self.map.spatial.get('factory_coordination') and getattr(mission, 'factory_path_hold', False):
            mission.record['reason'] = 'waiting_intermediate_clear'
            mission.blocked_at = None
            self._wait_budget(mission).reset()
            return True
        if self._first_path_pending(key, mission, now):
            if not getattr(mission, 'native_waiting_for_data', False):
                mission.record['reason'] = 'planning_route'
            mission.blocked_at = None
            self._wait_budget(mission).reset()
            return True
        # Chờ trước xuất phát chỉ hợp lệ khi peer có thể đi tiếp. Thành viên
        # vòng chờ phải được xử lý chung, không đặt lại bộ đếm rồi loại khỏi
        # tập eligible khiến deadlock_waiting kéo dài vô hạn.
        if any(key in cycle for cycle in self.coordinator.wait_cycles()):
            return False
        # Không gửi/hủy goal hay chọn hốc chỉ vì robot khác đang giữ đường
        # phía trước. Nếu thân xe thực sự cản một peer đang chờ, để nguyên
        # cơ chế nhường/cặp phục hồi xử lý, tránh tạo một vòng chờ mới.
        if (mission.handle is not None or mission.sending or mission.yielding
                or self._can_run_prefix(key, mission)):
            return False
        robot = self.coordinator.robots[key]
        if not robot.stopped or self.coordinator.body_blocks_waiter(key, now):
            return False
        if robot.blockers and all(self.coordinator.parked(peer, now) for peer in robot.blockers):
            return False  # Xe đỗ chắn đường: vẫn thử đường vòng tới đích gốc.
        mission.record['reason'] = 'waiting_for_region'
        mission.blocked_at = None
        self._wait_budget(mission).reset()
        return True

    def _observe_fleet(self, now):
        fresh, external = super()._observe_fleet(now)
        # Cung cấp dữ liệu trước readiness NAV, không chờ /warehouse/nav_layout.
        # Quyền đi vẫn phụ thuộc fresh/external như cũ ở phần dưới.
        self._publish_parked_obstacles(now)
        if fresh and not external:
            for key, mission in self.missions.items():
                cached = getattr(mission, 'native_last_plan', None)
                if cached is None or cached[0] != mission.serial or mission.route is None:
                    continue
                distance = math.dist(self.coordinator.robots[key].pose, mission.route.target)
                # Ghi nhận ở nhịp pose 20 Hz, không chỉ ở nhịp planner 1 Hz;
                # nếu không có thể bỏ lỡ lúc robot vừa vào ngưỡng căn hướng.
                if distance <= arrival_tolerances(self.map, mission)[0]:
                    if getattr(mission, 'native_final_since', None) is None:
                        mission.native_final_since = now
                elif distance > arrival_tolerances(self.map, mission)[0]:
                    mission.native_final_since = None
        self._note_native_source_health(now, fresh, external)
        return fresh, external

    def _plan_failed(self, key, mission, serial, reason):
        if mission.plan_purpose == 'pair_resume' and getattr(self, 'pair_recovery', None):
            # Phục hồi cặp tự xử lý kế hoạch của nó, không đi qua nhánh
            # lùi sát kệ hay báo lỗi planner của điều hướng thông thường.
            return super()._plan_failed(key, mission, serial, reason)
        if self.missions.get(key) is mission and mission.plan_serial == serial:
            # Kế hoạch đầu tiên có thể thất bại trước khi NavigateToPose được
            # gửi. Vẫn chụp costmap thay vì chỉ dựa vào action ABORTED của Nav2.
            message = String()
            message.data = json.dumps(dict(reason=reason, phase=mission.plan_purpose,
                                           command_id=mission.record['id']))
            self.native_diagnostics[key].publish(message)
        if self._backup_plan_failure(key, mission, serial, reason):
            return
        if (self.missions.get(key) is mission and mission.plan_serial == serial
                and mission.plan_purpose == 'parked_replan'):
            mission.planning = False
            mission.plan_handle = None
            blockers = (tuple(self.coordinator.robots[key].blockers)
                        or getattr(mission, 'parked_blockers', ()))
            if self.switch is not None and self.switch['robots'] == (key,):
                self.switch = None
            self._fault(key, 'parked_robot_blocking:'+','.join(blockers))
            return
        super()._plan_failed(key, mission, serial, reason)

    async def _wait_native(self, key, future, handle, mission, serial, deadline):
        context = self.contexts[key]
        done = Future()
        heartbeat_at = time.monotonic()

        def poll():
            nonlocal heartbeat_at
            if done.done():
                return
            if (self.missions.get(key) is not mission or mission.serial != serial
                    or mission.switching or mission.cancel_requested or mission.fault
                    or mission.pending_result is not None
                    or mission.record['state'] in TERMINAL or self.frozen
                    or handle.is_cancel_requested):
                done.set_exception(TrafficError('native_plan_obsolete'))
            elif future.done():
                try:
                    done.set_result(future.result())
                except Exception as error:
                    done.set_exception(error)
            elif deadline is not None and time.monotonic() >= deadline:
                done.set_exception(TrafficError('native_planner_timeout'))
            elif time.monotonic()-heartbeat_at >= .5:
                # Planner còn đang xử lý: báo sống cho proxy, không giả trả
                # đường thành công. Deadline và kiểm tra hủy vẫn giữ nguyên.
                handle.publish_feedback(ComputePathToPose.Feedback())
                heartbeat_at = time.monotonic()
        timer = context.create_timer(.02, poll, clock=self.native_clock,
                                     callback_group=self.native_group)
        try:
            return await done
        finally:
            timer.cancel()
            context.destroy_timer(timer)

    async def _validate_native(self, key, path, handle, mission, serial, deadline):
        validator = self.native_validators[key]
        if not validator.service_is_ready():
            raise TrafficError('native_endpoint_validator_unavailable')
        request = IsPathValid.Request()
        request.path = path
        valid = (await self._wait_native(key, validator.call_async(request), handle,
                                        mission, serial, deadline)).is_valid
        if not valid:
            from warehouse_udp_bridge.factory.traffic.geometry import flow_validation_parts
            from nav_msgs.msg import Path
            points = [(p.pose.position.x, p.pose.position.y) for p in path.poses]
            # Không hủy chỉ vì path đi qua chỗ peer cùng chiều đang đứng.
            # Vẫn kiểm costmap ở mọi phần ngoài vùng peer, kể cả vật cản
            # động chưa có trong PGM. Gate/local giữ toàn bộ thân thực.
            parts = flow_validation_parts(self.coordinator, key, points, time.monotonic())
            if parts is not None:
                valid = True
                for indexes in parts:
                    section = Path();section.header = path.header
                    section.poses = [path.poses[index] for index in indexes]
                    check = IsPathValid.Request();check.path = section
                    if not (await self._wait_native(key, validator.call_async(check), handle,
                            mission, serial, deadline)).is_valid:
                        valid = False
                        break
        return valid

    async def _await_native_sources(self, key, handle, mission, serial, deadline):
        """
        Nguồn có hạn chờ riêng, không tiêu mất ngân sách tính đường Nav2.

        Một khoảng trễ cảm biến ngắn không phải lỗi không tìm được đường.
        Không trả ABORT ngay để BT chạy spin/backup trong lúc nguồn chưa mới.
        Hủy, đổi mission và mất quyền sở hữu vẫn được _wait_native kiểm tra.
        """
        ready = Future()
        wait = SourceWait(self.source_wait_timeout)
        old_reason = mission.record.get('reason')
        heartbeat_at = 0.

        def poll():
            nonlocal heartbeat_at
            if ready.done():
                return
            if (self.missions.get(key) is not mission or mission.serial != serial
                    or mission.cancel_requested or mission.fault or mission.switching
                    or mission.record['state'] in TERMINAL or handle.is_cancel_requested):
                return  # _wait_native sẽ kết thúc đúng request đã obsolete.
            fresh, external = self._observe_fleet(time.monotonic())
            if external:
                ready.set_exception(TrafficError('External navigation owns robot'))
                return
            now = time.monotonic()
            receiver = getattr(self.gateway, '_tf_receiver', None)
            advancing = (receiver.clock_advancing(now) if receiver is not None else any(
                c._state._clock_advanced_at is not None and
                now-c._state._clock_advanced_at <= .6 for c in self.contexts.values()))
            try:
                if wait.update(now, fresh, advancing):
                    ready.set_result(wait.waited)
                    return
            except TimeoutError:
                ready.set_exception(TrafficError('native_source_timeout'))
                return
            mission.native_waiting_for_data = True
            mission.record['reason'] = 'waiting_for_data'
            # Feedback rỗng vẫn là heartbeat hợp lệ của action chuẩn Humble.
            # Proxy không timeout nhầm khi coordinator còn sống và đang chờ.
            if now-heartbeat_at >= .5:
                handle.publish_feedback(ComputePathToPose.Feedback())
                heartbeat_at = now

        poll()
        timer = self.contexts[key].create_timer(
            .05, poll, clock=self.native_clock, callback_group=self.native_group)
        try:
            return await self._wait_native(key, ready, handle, mission, serial, None)
        finally:
            timer.cancel()
            self.contexts[key].destroy_timer(timer)
            mission.native_waiting_for_data = False
            if (self.missions.get(key) is mission and mission.serial == serial
                    and not mission.cancel_requested and not mission.fault
                    and mission.record['state'] not in TERMINAL
                    and mission.record.get('reason') == 'waiting_for_data'):
                mission.record['reason'] = old_reason

    def _publish_native(self, key, mission, result):
        context = self.contexts[key]
        context._sync_path_goal()
        if context._path_goal is not None:
            context._path.update(list(mission.route.points), context._path_goal)
            mission.native_published_route = mission.route
            mission.native_published_path_id = context._path.path_id
        self.path_publishers[key].publish(result.path)

    def _commit_native_route(self, key, mission, route, now):
        """Một callback executor cập nhật route/quyền; không hủy goal đang chạy."""
        coordinator, robot = self.coordinator, self.coordinator.robots[key]
        previous = tuple(coordinator.spatial_paths.get(key, (robot.pose,)))
        # Giữ tối đa 8 dải cũ trong 1 s để lệnh/path cũ đang trên DDS vẫn
        # được bảo vệ. Gate cũng chặn mọi lần vào giao lộ chưa sở hữu.
        legacy = coordinator._native_previous_paths.setdefault(key, [])
        legacy[:] = [(expires, points) for expires, points in legacy if expires > now][-7:]
        legacy.append((now+1., previous))
        coordinator.routes[key] = route
        coordinator._spatial_adopted.pop(key, None)
        robot.progress = robot.authorized = 0
        robot.active = None
        robot.unsafe = False
        robot.state = 'queued'
        coordinator.spatial_paths[key] = (robot.pose,)
        mission.route = route
        mission.index = len(route.points)-1
        mission.completed_index = 0
        # FIFO, serial Nav2, token và journal SCADA không đổi khi cập nhật path.
        coordinator.tick(now)
        mission.path_valid = True
        mission.native_start_done = True
        if getattr(mission, 'native_source_recovery', None) is not None:
            mission.native_source_recovery = None

    # YÊU CẦU ĐƯỜNG: nhận yêu cầu từ BT, kiểm tra và đăng ký quyền trước khi trả đường cho Nav2.
    async def _registered_path(self, key, handle):
        """BT gọi mỗi giây: lấy path mới từ Nav2 rồi mới cập nhật quyền."""
        result = ComputePathToPose.Result()
        context, mission = self.contexts[key], self.missions.get(key)
        backend = pending = None
        acquired = False
        hold_marker = None
        try:
            if (key in self.native_busy or mission is None or mission.route is None
                    or mission.switching or mission.cancel_requested or mission.fault
                    or mission.pending_result is not None
                    or mission.record['state'] in TERMINAL or self.frozen
                    or not (mission.sending or mission.handle is not None)):
                raise TrafficError('No owned native mission')
            target = handle.request.goal
            if (target.header.frame_id != context._map_frame
                    or math.dist((target.pose.position.x, target.pose.position.y),
                                 mission.route.target) > 1e-6):
                raise TrafficError('Path request differs from owned target')
            serial = mission.serial
            self.native_busy.add(key)
            acquired = True
            request_deadline = time.monotonic()+4.
            await self._await_native_sources(key, handle, mission, serial, request_deadline)
            now = time.monotonic()
            request_deadline = now+4.
            cached = getattr(mission, 'native_last_plan', None)
            distance = math.dist(self.coordinator.robots[key].pose, mission.route.target)
            if cached is not None and cached[0] == serial:
                since = getattr(mission, 'native_final_since', None)
                if since is None and distance <= arrival_tolerances(self.map, mission)[0]:
                    since = mission.native_final_since = now
                if (since is not None and now-since <= 12.
                        and distance <= arrival_tolerances(self.map, mission)[0]):
                    # Đã vào vùng căn hướng: giữ nguyên Path (kể cả stamp)
                    # để BT không gửi FollowPath mới mỗi giây và reset trạng
                    # thái RotateToGoal/goal checker. Vẫn kiểm costmap mỗi lần,
                    # gate vẫn kiểm quyền/peer và giới hạn hold tối đa 12 s.
                    if await self._validate_native(key, cached[1].path, handle,
                                                   mission, serial,
                                                   min(now+1.5, request_deadline)):
                        result = cached[1]
                        self._publish_native(key, mission, result)
                        handle.succeed()
                        return result
                    mission.native_last_plan = None
                elif distance > arrival_tolerances(self.map, mission)[0]:
                    mission.native_final_since = None
            await self._await_factory_target(key, handle, mission, serial)
            await self._await_factory_mask(key, handle, mission, serial)
            # Nếu mất nguồn trong lúc Nav2 tính đường, đợi nguồn rồi tính
            # lại bằng pose mới; không commit một Path được tính trước khoảng
            # mất dữ liệu. Số lần lặp hữu hạn để không tạo vòng replan vô tận.
            planning_deadline = time.monotonic()+6.
            retry_error = 'native_source_unstable'
            start_mismatches = 0
            for refresh_attempt in range(3):
                backend = pending = None
                # Các lần thử dùng chung ngân sách tính đường. Thời gian
                # chờ nguồn có giới hạn riêng, không kéo dài planner vô hạn.
                request_deadline = planning_deadline
                pass
                request = ComputePathToPose.Goal()
                request.goal = target
                request.planner_id = 'GridBased'
                # Mỗi action chỉ lập đường tới đúng đích CHẶNG, không nối tay
                # thêm đường tới các chặng chưa chạy và không bo đường sau Nav2.
                if time.monotonic() >= planning_deadline:
                    raise TrafficError('native_planner_timeout')
                deadline = min(time.monotonic()+3.5, planning_deadline)
                pending = self.planners[key].send_goal_async(request)
                backend = await self._wait_native(key, pending, handle, mission, serial, deadline)
                if not backend.accepted:
                    raise TrafficError('native_planner_rejected')
                answer = await self._wait_native(
                    key, backend.get_result_async(), handle, mission, serial, deadline)
                if answer.status != 4 or answer.result.path.header.frame_id != context._map_frame:
                    raise TrafficError('native_planner_failed')
                approved_path, tail = exact_endpoint(answer.result.path, target)
                catalog = getattr(self.map, 'dock_routes', None)
                if catalog is not None and catalog.enabled:
                    points = [(p.pose.position.x, p.pose.position.y) for p in approved_path.poses]
                    if not all(catalog.clear(a, b) for a, b in zip(points, points[1:])):
                        raise TrafficError('native_stage_path_static_blocked')
                    checked = approved_path
                else:
                    checked = tail
                if checked.poses and not await self._validate_native(
                        key, checked, handle, mission, serial, deadline):
                    raise TrafficError('native_stage_path_blocked' if catalog is not None
                                       and catalog.enabled else 'native_exact_endpoint_blocked')
                source_wait_started = time.monotonic()
                waited = await self._await_native_sources(
                    key, handle, mission, serial, request_deadline)
                planning_deadline += time.monotonic()-source_wait_started
                if waited:
                    retry_error = 'native_source_unstable'
                    continue
                pose = self.coordinator.robots[key].pose
                try:
                    route = self._planned_route(
                        [(p.pose.position.x, p.pose.position.y) for p in approved_path.poses],
                        pose, mission.route.target)
                except TrafficError as error:
                    if str(error) != 'Nav2 path start does not match robot pose':
                        raise
                    # Robot đã tiến trong lúc planner/IsPathValid xử lý.
                    # Xin Nav2 tính lại từ TF mới trong CÙNG action, không
                    # nới 0,25 m, nối tay hay trả lại một đường cache chưa kiểm.
                    retry_error = 'native_start_pose_unstable'
                    start_mismatches += 1
                    handle.publish_feedback(ComputePathToPose.Feedback())
                    if start_mismatches == 2 and refresh_attempt < 2:
                        hold_marker = await self._hold_for_native_replan(
                            key, handle, mission, serial, planning_deadline)
                    continue
                break
            else:
                raise TrafficError(retry_error)
            if self.map.spatial.get('factory_coordination'):
                from warehouse_udp_bridge.factory.traffic.geometry import paths_conflict
                if any(paths_conflict(route.points, points, 2*self.coordinator.spatial_radius+.003)
                       for _, points in self._factory_paths(key, time.monotonic())):
                    raise TrafficError('native_reserved_route_blocked')
            self._commit_native_route(key, mission, route, time.monotonic())
            result = answer.result
            result.path = approved_path
            mission.backup_plan_failures = 0
            mission.native_last_plan = (serial, result)
            mission.native_final_since = None
            self._publish_native(key, mission, result)
            handle.succeed()
        except Exception as error:
            # Hủy đúng request lập đường; lỗi/ACK muộn không được ghi đè một
            # mission khác hoặc mở quyền cho chuyến đã bị người dùng hủy.
            if acquired and self.missions.get(key) is mission and mission.serial == serial:
                # Planner đã trả lỗi rõ ràng: kết thúc khoảng chờ Path đầu,
                # không che lỗi bằng cách gia hạn chờ thêm năm giây.
                mission.native_start_done = True
            if backend is not None and backend.accepted:
                backend.cancel_goal_async()
            elif pending is not None:
                def cancel_late(future):
                    try:
                        late = future.result()
                        if late.accepted:
                            late.cancel_goal_async()
                    except Exception:
                        pass
                pending.add_done_callback(cancel_late)
            if (str(error) in ('native_source_timeout', 'native_source_unstable') and
                    self.missions.get(key) is mission and mission.serial == serial
                    and not mission.cancel_requested):
                # Lỗi nguồn kéo dài: dừng/hủy đúng goal một lần, giữ UNKNOWN
                # để người vận hành đối soát; không cho BT lặp clear/spin/backup.
                self._fault(key, str(error))
            if (self.map.spatial.get('factory_coordination') and mission is not None
                    and str(error) in ('native_planner_failed', 'native_reserved_route_blocked',
                                       'native_stage_path_blocked')
                    and self._factory_paths(key, time.monotonic())):
                mission.factory_dynamic_failure = True
            if mission is not None and str(error) not in ('native_source_timeout', 'native_source_unstable'):
                self._backup_native_failure(key, mission, str(error))
            if str(error) != 'native_plan_obsolete':
                # BT có thể hủy request lập đường đúng lúc goal hoàn tất.
                # Callback cũ bị loại là bình thường, không báo thành lỗi map.
                message = String()
                message.data = json.dumps(dict(
                    reason=str(error), command_id=mission.record['id'] if mission else None,
                    goal_id=mission.record.get('goal_id') if mission else None))
                self.native_diagnostics[key].publish(message)
                context.get_logger().warning('Lập lại đường Nav2: '+str(error))
            if handle.is_cancel_requested:
                handle.canceled()
            else:
                handle.abort()
        finally:
            if hold_marker is not None:
                self._release_native_replan_hold(key, mission, serial, hold_marker)
            if acquired:
                self.native_busy.discard(key)
        return result

def exact_endpoint(path, goal):
    """Trả path và đoạn nối cần Nav2 kiểm; không tự sửa phần giữa tuyến."""
    if not path.poses or path.header.frame_id != goal.header.frame_id:
        raise TrafficError('native_path_empty_or_wrong_frame')
    result, tail = deepcopy(path), Path()
    tail.header = result.header
    last = result.poses[-1].pose.position
    x, y = goal.pose.position.x, goal.pose.position.y
    distance = math.hypot(x-last.x, y-last.y)
    if not math.isfinite(distance) or distance > .10:
        raise TrafficError('native_path_endpoint_too_far')
    if distance > 1e-6:
        tail.poses.append(deepcopy(result.poses[-1]))
        # Bước 1 cm nhỏ hơn ô 5 cm: service IsPathValid phải thấy cả đoạn
        # nối, không chỉ hai endpoint đứng ở hai phía một ô bị chặn.
        steps = max(1, math.ceil(distance/.01))
        start_x, start_y = last.x, last.y
        for index in range(1, steps+1):
            pose = PoseStamped()
            pose.header = result.header
            pose.pose.position.x = start_x+(x-start_x)*index/steps
            pose.pose.position.y = start_y+(y-start_y)*index/steps
            pose.pose.orientation = goal.pose.orientation
            result.poses.append(pose)
            tail.poses.append(deepcopy(pose))
    result.poses[-1].pose.position.x = x
    result.poses[-1].pose.position.y = y
    result.poses[-1].pose.orientation = deepcopy(goal.pose.orientation)
    # Đích là tọa độ cố định trong map. Goal checker và DWB phải dùng TF
    # mới nhất khi đổi đích sang odom, không dùng map->odom ở thời điểm
    # planner tạo path (AMCL vẫn hiệu chỉnh trong lúc robot căn hướng).
    # Chỉ pose cuối dùng Time(0); header của Path vẫn giữ stamp để SCADA
    # kiểm độ mới. Tách Header để không vô tình đổi stamp của cả Path.
    result.poses[-1].header = deepcopy(result.header)
    result.poses[-1].header.stamp.sec = 0
    result.poses[-1].header.stamp.nanosec = 0
    return result, tail

# 3. Liên kết nội bộ sau định nghĩa để tránh vòng import.
from warehouse_udp_bridge.factory.traffic.validation import Route
from warehouse_udp_bridge.factory.traffic.recovery.detection import SourceWait
from warehouse_udp_bridge.factory.robot.state import TERMINAL
from warehouse_udp_bridge.factory.traffic.validation import TrafficError
from warehouse_udp_bridge.factory.traffic.recovery.detection import WaitBudget
from warehouse_udp_bridge.factory.traffic.missions import arrival_tolerances
