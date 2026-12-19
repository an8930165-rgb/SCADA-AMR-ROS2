"""Luồng factory đang dùng: đi, giảm nửa tốc độ, chờ và lập lại đường khi cần."""

# CÁCH ĐỌC CHO NGƯỜI MỚI
# 1. Đọc lớp/hàm chính để biết đầu vào và trạng thái được lưu.
# 2. Đọc các callback/tick để theo dõi dữ liệu và quyết định.
# 3. Đọc nhánh chờ/lỗi cuối cùng; tọa độ dùng mét, góc ROS dùng radian.

# 1. Phụ thuộc và kiểu dữ liệu.
import json
import math
import time
from copy import deepcopy
from action_msgs.msg import GoalStatusArray
from geometry_msgs.msg import PoseStamped
from nav_msgs.msg import Path
from nav2_msgs.action import ComputePathToPose
from std_msgs.msg import String
from warehouse_udp_bridge.factory.robot.state import TERMINAL
from warehouse_udp_bridge.factory.traffic.navigation.native import PermissionFleetTraffic
from warehouse_udp_bridge.factory.traffic.navigation.spatial import SpatialFleetTraffic
from warehouse_udp_bridge.factory.traffic.missions import arrival_tolerances
from warehouse_udp_bridge.factory.traffic.validation import TrafficError
from warehouse_udp_bridge.factory.traffic.recovery.detection import parked_bodies
from warehouse_udp_bridge.factory.traffic.coordinator import HorizonCoordinator
from warehouse_udp_bridge.factory.traffic.yielding import priority_order
from warehouse_udp_bridge.factory.traffic.policy import DEADLOCK_SECONDS, MotionPolicy, length, needs_replan, REPLAN_INTERVAL, WAIT_BODY_CLEARANCE

# 2. Luồng xử lý và các khối chức năng.
class SimpleFactoryTraffic(PermissionFleetTraffic):
    """Một chính sách cho giao cắt; phục hồi cặp chỉ chạy khi kẹt thật."""

    def __init__(self, gateway, config, map_path):
        super().__init__(gateway, config, map_path)
        self.coordinator = HorizonCoordinator(self.map, list(self.contexts))
        self.coordinator._native_previous_paths = {}
        self.motion = {k: MotionPolicy() for k in self.contexts}
        self.wait_proofs, self.moving_actions, self.wait_baselines = {}, {}, {}
        self.deadlocks, self.control_publishers, self.simple_subs = {}, {}, []
        for key, ctx in self.contexts.items():
            ctx._discovery_period = 1.  # Chỉ discovery nền; không giảm nhịp nguồn/permit.
            self.control_publishers[key] = ctx.create_publisher(String, ctx._robot_namespace+'/traffic_motion', 1)
            self.simple_subs.append(ctx.create_subscription(String, ctx._robot_namespace+'/traffic_wait_state',
                lambda msg, k=key: self._wait_ack(k, msg), 1))
            for action in ('follow_path', 'spin', 'backup'):
                self.simple_subs.append(ctx.create_subscription(GoalStatusArray,
                    ctx._robot_namespace+'/'+action+'/_action/status',
                    lambda msg, k=key, a=action: self._motion_status(k, a, msg), 10))

    def _motion_status(self, key, action, msg):
        self.moving_actions[key, action] = any(row.status in (1, 2, 3) for row in msg.status_list)

    def _wait_ack(self, key, msg):
        try:
            row = json.loads(msg.data)
            if isinstance(row.get('token'), str) and row.get('held') is True:
                self.wait_proofs[key] = row['token']
        except (ValueError, TypeError):
            pass

    def _token(self, key):
        m = self.missions.get(key)
        return (str(m.record['id'])+':'+str(m.serial)+':'+str(self.motion[key].generation)
                if m else '')

    def _stopped_waiter(self, key):
        """NavigateToPose còn sống; chứng minh các action TẠO CHUYỂN ĐỘNG đã dừng."""
        r = self.coordinator.robots[key]
        return (r.stopped and r.version > self.wait_baselines.get(key, r.version)
                and self.wait_proofs.get(key) == self._token(key)
                and not any(self.moving_actions.get((key, a), False) for a in ('follow_path', 'spin', 'backup')))

    def _observe_fleet(self, now):
        self.coordinator.recovering = bool(getattr(self, 'pair_recovery', None)
                                           or getattr(self, 'pair_backup', None)
                                           or any(getattr(m, 'native_backup', None)
                                                  or getattr(m, 'floor_escape', None) for m in self.missions.values()))
        return super()._observe_fleet(now)

    def _factory_paths(self, key, now):
        return ()  # Dải tương lai được xét ở cửa sổ gần, không chặn planner toàn tuyến.

    def _publish_factory_masks(self, now):
        return  # Launch factory cũng bỏ layer mask quyền tương lai khỏi global costmap.

    def _commit_native_route(self, key, mission, route, now):
        self.coordinator.last_allocation = -math.inf
        super()._commit_native_route(key, mission, route, now)
        mission.simple_refreshed = now

    def _publish_native(self, key, mission, result):
        # Lưu chứng cứ ngay cả khi Path được tái dùng/cắt từ tuyến hiện hành.
        # UDP chỉ đọc chứng cứ này, không tự làm mới nguồn khi được truy vấn.
        mission.native_last_plan = (mission.serial, result)
        super()._publish_native(key, mission, result)
        cache = self.contexts[key]._path
        mission.simple_path_proof = (mission.serial, mission.route, cache.path_id, cache.goal_id)

    def _scene(self, key, now):
        """Thay đổi xe đứng gần là sự kiện cần lập lại; pose nhiễu mm không tính."""
        own = self.coordinator.robots[key].pose
        return tuple((peer, round(p[0]/.10), round(p[1]/.10))
                     for peer, p in parked_bodies(self.coordinator, key, now)
                     if own is not None and math.dist(own, p) <= 3.)

    def _refresh_turn(self, key, now):
        """Một cặp chỉ có một xe tìm đường vòng, tránh cả hai đổi đường cùng lúc."""
        keys = {key}
        for peer in self.coordinator.robots[key].blockers:
            m = self.missions.get(peer)
            if m and m.record['state'] not in TERMINAL and not m.fault and not m.cancel_requested:
                keys.add(peer)
        # Xe đã được đi phải được tìm đường vòng; không bắt nó chờ một xe
        # đã WAIT chỉ vì xe WAIT có sequence nhỏ hơn.
        runners = {k for k in keys if self.motion[k].mode != 'WAIT'}
        return priority_order(self.coordinator, runners or keys, now)[0] == key

    def _waiter_path_clear(self, key, points, now):
        """Không nhận đường còn cắt qua biên xe WAIT khi costmap chưa kịp cập nhật."""
        from warehouse_udp_bridge.factory.traffic.geometry import paths_conflict
        return not any(peer in self.coordinator.yielded
                       and paths_conflict(points, (point,), WAIT_BODY_CLEARANCE)
                       for peer, point in parked_bodies(self.coordinator, key, now))

    async def _validate_native(self, key, path, handle, mission, serial, deadline):
        valid = await super()._validate_native(key, path, handle, mission, serial, deadline)
        return valid and self._waiter_path_clear(key,
            [(p.pose.position.x, p.pose.position.y) for p in path.poses], time.monotonic())

    def _can_run_prefix(self, key, mission):
        if self.coordinator.recovering:
            return super()._can_run_prefix(key, mission)
        return self.motion[key].mode != 'WAIT'

    def _blocking_edges(self, now):
        """Ghép chặn quyền với chặn vận tốc thực; không đổi quyền đang giữ.

        Có đường hình học chưa chắc DWB bám được góc đó. Nếu gate chặn
        một xe đã dừng cạnh xe đang nhường, vẫn phải phát hiện vòng kẹt.
        Không suy ra xung đột chỉ từ hai đường xa nhau trên bản đồ.
        """
        robots = self.coordinator.robots
        edges = {key: set(r.blockers) for key, r in robots.items()}
        limit = self.map.robot_radius+self.coordinator.spatial_radius+.15
        for key, robot in robots.items():
            seen, reason = getattr(self, 'gate_reasons', {}).get(key, (-math.inf, ''))
            if (not robot.stopped or now-seen > 2. or reason != 'peer_region_occupied'
                    or not self.coordinator._fresh(robot, now)):
                continue
            for peer, other in robots.items():
                if (peer != key and other.stopped and self.coordinator._fresh(other, now)
                        and robot.pose is not None and other.pose is not None
                        and math.dist(robot.pose, other.pose) <= limit):
                    edges[key].add(peer)
        return edges

    def _manage(self, now):
        if self.pair_recovery:
            self._manage_outside_pair(now)
            return  # Máy phục hồi lùi giữ độc quyền trong nhánh hiếm này.
        for key in priority_order(self.coordinator, self.missions, now):
            mission = self.missions[key]
            if mission.record['state'] in TERMINAL or mission.fault or mission.cancel_requested:
                self.wait_baselines.pop(key, None)
                continue
            if getattr(mission, 'switching', False) or getattr(mission, 'native_backup', None) or getattr(mission, 'floor_escape', None):
                continue
            window = self.coordinator.windows.get(key)
            if mission.route is None or window is None:
                continue
            r, policy = self.coordinator.robots[key], self.motion[key]
            previous = policy.mode
            policy.update(*window, now)
            if policy.mode == 'WAIT':
                r.state = 'queued'
                if previous != 'WAIT' or key not in self.wait_baselines:
                    self.wait_baselines[key] = r.version
                    self.wait_proofs.pop(key, None)
                    mission.simple_wait_since = now
                if self._stopped_waiter(key):
                    self.coordinator.yielded.add(key)
                    self.coordinator.spatial_paths[key] = (r.pose,)
                mission.record['reason'] = 'waiting_for_region'
                # Xe đỗ lâu có thể chắn tuyến cũ dù còn đường vòng. Chỉ thử
                # lại sau khi FollowPath dừng; giữ nguyên NavigateToPose.
                stable_body = r.blockers and all(self.coordinator.stationary_peer(key, p, now)
                                                 for p in r.blockers)
                if (stable_body and self._stopped_waiter(key) and not mission.planning
                        and key not in self.native_busy and self._refresh_turn(key, now)
                        and now-getattr(mission, 'simple_wait_since', now) >= .3
                        and now-getattr(mission, 'simple_refresh_at', -math.inf) >= REPLAN_INTERVAL
                        and not self._factory_blocked(key, mission, now)):
                    mission.simple_refresh_at = now
                    SpatialFleetTraffic._plan(self, key, 'traffic_refresh')
            else:
                was_yielded = key in self.coordinator.yielded
                self.coordinator.yielded.discard(key)
                candidate = self.coordinator.available.get(key)
                held = self.coordinator.spatial_paths.get(key, ())
                if candidate and (was_yielded or length(candidate)+1e-6 >= length(held)):
                    # Hai xe cùng chờ có thể cùng thấy đường trống. Cấp lại
                    # tuần tự và kiểm một lần nữa sau xe vừa nhận quyền.
                    blockers = self.coordinator._spatial_blockers(key, candidate, now)
                    if blockers:
                        policy.stop()
                        if was_yielded:
                            self.coordinator.yielded.add(key)
                        r.blockers, r.state = tuple(sorted(blockers)), 'queued'
                        mission.record['reason'] = 'waiting_for_region'
                        continue
                    self.coordinator.spatial_paths[key] = candidate
                    r.state = 'granted'
                self.wait_baselines.pop(key, None)
                mission.record['reason'] = None
        # Chỉ phục hồi khi cả cặp có cạnh chặn thật và cùng đứng ổn định 8 s.
        # Cạnh từ gate bổ sung trường hợp có Path nhưng controller cắt sát peer.
        edges = self._blocking_edges(now)
        present = set()
        for key, m in self.missions.items():
            if m.record['state'] in TERMINAL or m.cancel_requested or m.fault:
                continue
            r = self.coordinator.robots[key]
            for peer in edges[key]:
                if peer not in self.missions or key not in edges[peer]:
                    continue
                other = self.missions[peer]
                if other.record['state'] in TERMINAL or other.cancel_requested or other.fault:
                    continue
                pair = tuple(sorted((key, peer)))
                if not all(self.coordinator.robots[k].stopped for k in pair):
                    continue
                present.add(pair)
                since = self.deadlocks.setdefault(pair, now)
                if now-since >= DEADLOCK_SECONDS and self._begin_pair_recovery(pair, now):
                    self.coordinator.recovering = True
                    return
        self.deadlocks = {p: t for p, t in self.deadlocks.items() if p in present}

    def _planned(self, key, mission, serial, future):
        if mission.plan_purpose != 'traffic_refresh':
            return super()._planned(key, mission, serial, future)
        if (self.missions.get(key) is not mission or mission.plan_serial != serial
                or mission.cancel_requested or mission.fault):
            return
        mission.planning, mission.plan_handle = False, None
        try:
            result = future.result()
            if result.status != 4 or result.result.path.header.frame_id != self.contexts[key]._map_frame:
                return  # Giữ chờ và ngân sách thử giãn cách khi chưa có đường vòng.
            pose = self.contexts[key]._state.pose.snapshot(('x', 'y', 'yaw'), time.monotonic(), .6)
            if pose['state'] != 'fresh':
                return
            route = self._planned_route([(p.pose.position.x, p.pose.position.y)
                for p in result.result.path.poses], (pose['x'], pose['y']), mission.original_target)
            if not self._waiter_path_clear(key, route.points, time.monotonic()):
                return  # Giữ goal/chờ, thử lại có giới hạn khi costmap đã thấy xe WAIT.
            self._commit_native_route(key, mission, route, time.monotonic())
        except (TrafficError, ValueError, AttributeError):
            return

    def _plan_failed(self, key, mission, serial, reason):
        if mission.plan_purpose == 'traffic_refresh':
            if self.missions.get(key) is mission and mission.plan_serial == serial:
                mission.planning, mission.plan_handle = False, None
                mission.pending_plan = mission.pending_since = None
            return
        return super()._plan_failed(key, mission, serial, reason)

    def _decorate_permit(self, key, payload, now, healthy):
        """Gate dùng hệ số tốc độ; BT dùng WAIT để tạm dừng FollowPath."""
        mission = self.missions.get(key)
        policy = self.motion[key]
        active = mission is not None and mission.record['state'] not in TERMINAL
        mode = policy.mode
        if not healthy or not active or mission.fault or mission.cancel_requested:
            mode = 'WAIT'
        if self.coordinator.recovering or payload.get('escape') is not None or payload.get('backup') is not None:
            # BT phải được lấy Path đầu dù gate còn đóng. Nếu buộc BT đợi
            # allow=true sẽ tạo vòng chờ: allow lại cần Path từ chính BT.
            wants_path = (active and not mission.switching and not mission.fault
                          and not mission.cancel_requested and (mission.handle is not None or mission.sending)
                          and self.coordinator.is_permitted(key, now))
            mode = 'RUN' if healthy and (payload['allow'] or wants_path) else 'WAIT'
        payload['traffic_control'] = {'state': mode, 'factor': {'RUN': 1., 'SLOW': .5, 'WAIT': 0.}[mode]}
        if mission is not None:
            mission.simple_effective_mode = mode
        if mode == 'WAIT':
            payload['allow'] = False
        target = (mission.route.target if active and mission.route is not None else (0., 0.))
        msg = String()
        msg.data = json.dumps(dict(state=mode, token=self._token(key), goal=list(target)), separators=(',', ':'))
        self.control_publishers[key].publish(msg)
        return payload

    async def _registered_path(self, key, handle):
        """Tái dùng tuyến đã kiểm trong giao cắt; định kỳ kiểm lại bằng Nav2."""
        m = self.missions.get(key)
        if (m is None or m.route is None or m.switching or m.cancel_requested or m.fault
                or m.record['state'] in TERMINAL or self.frozen or key in self.native_busy):
            handle.abort()
            return ComputePathToPose.Result()
        # Kiểm đích request để callback cũ không lấy đường của chuyến mới.
        goal = handle.request.goal
        if (goal.header.frame_id != self.contexts[key]._map_frame
                or math.dist((goal.pose.position.x, goal.pose.position.y), m.route.target) > 1e-6):
            handle.abort()
            return ComputePathToPose.Result()
        now = time.monotonic()
        fresh, external = self._observe_fleet(now)
        if not fresh or external:
            return await super()._registered_path(key, handle)
        cached = getattr(m, 'native_last_plan', None)
        if (cached is not None and cached[0] == m.serial
                and math.dist(self.coordinator.robots[key].pose, m.route.target)
                    <= arrival_tolerances(self.map, m)[0]):
            # Giữ stamp Path khi quay tại đích; không reset RotateToGoal 1 Hz.
            return await super()._registered_path(key, handle)
        scene = self._scene(key, now)
        changed = scene != getattr(m, 'simple_scene', ())
        elapsed = now-getattr(m, 'simple_refreshed', now)
        seen, reason = self.gate_reasons.get(key, (-math.inf, ''))
        obstructed = now-seen <= 1.5 and reason in ('peer_region_occupied', 'static_clearance_or_inflation')
        # Có thay đổi: tối đa 1 Hz. Thông thoáng: tái dùng, kiểm lại mỗi 5 s.
        refresh = needs_replan(elapsed, changed, obstructed)
        ctx = self.contexts[key]
        remaining, _, _ = self.coordinator._remaining(key, len(m.route.points)-1)
        if remaining is None or any(not self.map.navigation_segment_clear(a, b)
                                    for a, b in zip(remaining, remaining[1:])):
            return await super()._registered_path(key, handle)
        path = Path()
        path.header.frame_id = ctx._map_frame
        path.header.stamp = ctx.get_clock().now().to_msg()
        rows = remaining if len(remaining) > 1 else (remaining[0], remaining[0])
        for index, point in enumerate(rows):
            p = PoseStamped()
            p.header = deepcopy(path.header)
            p.pose.position.x, p.pose.position.y = point
            following = rows[min(index+1, len(rows)-1)]
            yaw = math.atan2(following[1]-point[1], following[0]-point[0])
            p.pose.orientation.z, p.pose.orientation.w = math.sin(yaw/2), math.cos(yaw/2)
            path.poses.append(p)
        path.poses[-1].pose.orientation = deepcopy(goal.pose.orientation)
        path.poses[-1].header.stamp.sec = path.poses[-1].header.stamp.nanosec = 0
        if (refresh and not m.planning and not self.pair_recovery
                and self._refresh_turn(key, now)):
            m.simple_refreshed = now
            m.simple_scene = scene
            # Kiểm lại tuyến hiện hành trước. Có một xe WAIT mới không có
            # nghĩa tuyến của mình bị chặn; tránh lập lại vô ích rồi đổi quyền.
            serial, route = m.serial, m.route
            self.native_busy.add(key)
            try:
                valid = (not obstructed and await self._validate_native(
                    key, path, handle, m, serial, now+1.5))
            except (TrafficError, TimeoutError):
                valid = False  # Nguồn trễ/đường không xác nhận: thử nhánh planner có kiểm soát.
            finally:
                self.native_busy.discard(key)
            # await nhường cho callback ROS: chuyến có thể đã đổi/hủy hoặc
            # vừa bước sang dock khác. Không gắn Path cũ vào chứng cứ chặng mới.
            if (self.missions.get(key) is not m or m.serial != serial or m.route is not route
                    or m.switching or m.cancel_requested or m.fault or m.record['state'] in TERMINAL
                    or getattr(handle, 'is_cancel_requested', False)):
                if getattr(handle, 'is_cancel_requested', False):handle.canceled()
                else:handle.abort()
                return ComputePathToPose.Result()
            if not valid:
                return await super()._registered_path(key, handle)
        m.path_valid, m.native_start_done = True, True
        if not hasattr(m, 'simple_refreshed'):
            m.simple_refreshed = now
        answer = ComputePathToPose.Result()
        answer.path = path
        self._publish_native(key, m, answer)
        handle.succeed()
        return answer
