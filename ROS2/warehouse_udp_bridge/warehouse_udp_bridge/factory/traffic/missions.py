"""Vòng đời nhiệm vụ Nav2: gửi goal, nhận feedback, theo dõi kết quả và hủy; mục tiêu gốc không bị mất khi nhường."""

# CÁCH ĐỌC CHO NGƯỜI MỚI
# 1. Đọc lớp/hàm chính để biết đầu vào và trạng thái được lưu.
# 2. Đọc các callback/tick để theo dõi dữ liệu và quyết định.
# 3. Đọc nhánh chờ/lỗi cuối cùng; tọa độ dùng mét, góc ROS dùng radian.

# 1. Phụ thuộc và kiểu dữ liệu.
from nav2_msgs.action import NavigateToPose
from std_msgs.msg import String
from dataclasses import dataclass
from dataclasses import field
import json
import math
import time

# 2. Luồng xử lý và các khối chức năng.
def navigation_target(mission):
    """Đích Nav2 của chặng hiện tại, khác target cuối bất biến trên SCADA."""
    return getattr(mission, 'navigation_target', None) or mission.record['target']

def intermediate_goal(mission):
    """Đích trung gian không được báo thành công cả chuyến khi người dùng hủy."""
    return not getattr(mission, 'navigation_stage_final', True)

def arrival_tolerances(topology, mission):
    """Chỉ điểm trung gian có sai số rộng hơn; đích phục vụ giữ mức chính xác cũ."""
    if not getattr(mission, 'yielding', False):
        value = getattr(mission, 'navigation_tolerances', None)
        if value is not None:
            return value
    settings = getattr(topology, 'spatial', {})
    return settings.get('arrival_xy_tolerance', .05), settings.get('arrival_yaw_tolerance', .05)

@dataclass
class Mission:
    """One operator command can own several sequential internal Nav2 goals."""

    # record là bản ghi journal gốc; handle là goal Nav2 của chặng hiện tại, có thể chưa có.
    record: dict
    route: object
    index: int = 1
    # completed_index là điểm đã đến; index là đích của chặng Nav2 đang chạy.
    # Một chặng có thể gộp nhiều điểm thẳng hàng trong cửa sổ đã được cấp quyền.
    completed_index: int = 0
    serial: int = 0
    sending: bool = False
    path_valid: bool = False
    cancel_requested: bool = False
    cancel_record: object = None
    fault: object = None
    sent_at: float = 0.
    handle: object = None
    finishing: bool = False
    started_at: float = field(default_factory=time.monotonic)

class FleetTraffic:
    """Execute granted route prefixes while preserving the operator's one mission."""

    # Nạp graph/vùng rồi tạo publisher traffic_permit cho từng robot đã đăng ký.
    # KHỞI TẠO: chuẩn bị dữ liệu, subscription/client/timer cần dùng; đọc phần này trước để biết đối tượng giữ những trạng thái nào.
    def __init__(self, gateway, config, map_path):
        self.gateway = gateway
        self.contexts = gateway.contexts
        self.map = TrafficMap.load(config, map_path or None)
        self.coordinator = TrafficCoordinator(self.map, list(self.contexts))
        self.rolling = getattr(self.map, 'policy', 'whole_route_atomic') == 'rolling_horizon'
        self.missions = {}
        self.frozen = False
        self.publishers = {}
        self._last_tick = 0.
        for robot_id, context in self.contexts.items():
            context._traffic = self
            self.publishers[robot_id] = context.create_publisher(
                String, context._robot_namespace + '/traffic_permit', 1)
        description = {
            'spatial_horizon': 'Nav2 paths with geometric rolling permits',
            'rolling_horizon': 'rolling route prefixes',
            'whole_route_atomic': 'atomic whole-route reservations',
        }[self.map.policy]
        gateway.get_logger().info(
            f'Traffic enabled: {len(self.map.zones)} display regions; {description}')

    # Chỉ nhận nhiệm vụ khi mọi robot có pose/vận tốc mới và không có goal ngoài bridge.
    def readiness(self, selected=None):
        """Do not admit routes before every configured peer is observed."""
        if self.frozen:
            return 'coordinator_reset'
        now = time.monotonic()
        if (selected is not None and
                self.coordinator.status(selected._state.robot_id, now)['state'] != 'idle'):
            return 'traffic_settling'
        for context in self.contexts.values():
            if context._state.pose.snapshot(('x', 'y', 'yaw'), now, .6)['state'] != 'fresh':
                return 'peer_pose_stale'
            velocity = context._state.velocity.snapshot(('linear', 'angular'), now, .6)
            if velocity['state'] != 'fresh':
                return 'peer_pose_stale'
            if (context._state._clock_advanced_at is None
                    or now - context._state._clock_advanced_at > .6):
                return 'peer_pose_stale'
            if context._external_active():
                return 'external_navigation'
        return None

    # Tìm tuyến tránh robot đang đứng; nếu chỉ tạm bị chắn thì giữ tuyến tĩnh để xếp hàng.
    def submit(self, context, record):
        """Validate a route before acknowledging a mission; never send direct fallback goals."""
        robot_id = context._state.robot_id
        pose = context._state.pose.snapshot(('x', 'y', 'yaw'), time.monotonic(), .6)
        try:
            start = (pose['x'], pose['y'])
            target = (record['target']['x'], record['target']['y'])
            peers = [peer._state.pose.values[:2] for key, peer in self.contexts.items()
                     if key != robot_id and peer._state.pose.values is not None]
            try:
                route = self.map.route(start, target, occupied=peers)
            except TrafficError:
                # A temporarily occupied route can wait; no unchecked direct-goal fallback.
                route = self.map.route(start, target)
            self.coordinator.request(robot_id, route, time.monotonic())
        except (TrafficError, ValueError, TypeError) as error:
            record.update(state='rejected', reason=str(error)[:100])
            return
        context._own = record
        context._goal_handle = None
        context._cancel_record = None
        context._feedback = None
        context._path.clear()
        context._path_goal = None
        record.update(state='accepted', reason='waiting_for_region')
        self.missions[robot_id] = Mission(record, route)
        self.gateway.get_logger().info(
            f'Traffic request {robot_id}: {len(route.points) - 1} legs, '
            f'{len(route.resources)} regions; command={record["id"]}')

    # Nhịp khoảng 20 Hz cập nhật chiếm vùng và heartbeat; không phụ thuộc SCADA có hỏi UDP hay
    # không.
    # VÒNG TRẠNG THÁI: mỗi lượt xét dữ liệu hiện có rồi tiến một bước; robot vẫn được Nav2 điều khiển qua action/topic.
    def tick(self):
        """Refresh physical occupancy and emit permits independent of UDP polling."""
        now = time.monotonic()
        if now - self._last_tick < .05:
            return
        self._last_tick = now
        all_fresh = not self.frozen
        external = False
        for robot_id, context in self.contexts.items():
            pose = context._state.pose.snapshot(('x', 'y', 'yaw'), now, .6)
            velocity = context._state.velocity.snapshot(('linear', 'angular'), now, .6)
            clock = context._state._clock_advanced_at
            fresh = (pose['state'] == 'fresh' and velocity['state'] == 'fresh'
                     and clock is not None and now - clock <= .6)
            stopped = (velocity['state'] == 'fresh' and abs(velocity['linear']) <= .015
                       and abs(velocity['angular']) <= .03
                       and context._stopped_since is not None
                       and now - context._stopped_since >= .4)
            self.coordinator.update_robot(robot_id, pose['x'], pose['y'],
                                          fresh=fresh, stopped=stopped, now=now)
            all_fresh &= fresh
            external |= context._external_active()
        self.coordinator.tick(now)
        for robot_id, context in self.contexts.items():
            mission = self.missions.get(robot_id)
            allow = False
            if mission is not None and mission.record['state'] not in TERMINAL:
                if mission.sending and mission.handle is None and now - mission.sent_at > 10:
                    self._fault(robot_id, 'unknown_goal')
                if (not mission.fault and not mission.cancel_requested and not self.frozen
                        and all_fresh and not external
                        and self.coordinator.is_permitted(robot_id, now)):
                    if not mission.sending and mission.handle is None and not mission.finishing:
                        self._send_leg(robot_id)
                    allow = mission.handle is not None and mission.path_valid
                if (self.rolling and not mission.fault and not mission.cancel_requested
                        and not mission.finishing):
                    if mission.handle is None and not mission.sending:
                        # Chờ ngay tại cuối đoạn đã được cấp: chưa gửi goal xa hơn nên
                        # Nav2 không bị progress_checker kết luận robot bị kẹt.
                        mission.record['reason'] = 'waiting_for_region'
                    if context._path_goal is not None:
                        # Đường xem trước là toàn tuyến của chuyến, không đổi sau mỗi
                        # heartbeat; UUID goal vẫn là UUID Nav2 thật của chặng gần nhất.
                        context._path.update(list(mission.route.points), context._path_goal)
                if (mission.cancel_requested and mission.handle is None and not mission.sending
                        and (not mission.fault or self._idle_proven(context, mission))):
                    self._finish_cancel(robot_id)
            resources = [key for key, owner in self.coordinator.holders.items()
                         if owner == robot_id]
            message = String()
            # Heartbeat ROS là String chứa JSON allow/resources/epoch; khác với gói UDP gửi SCADA.
            message.data = json.dumps(dict(allow=bool(allow), resources=resources,
                                           epoch=context._state.bridge_id), separators=(',', ':'))
            self.publishers[robot_id].publish(message)

    # Gửi một chặng bất đồng bộ; chặng cuối mới dùng yaw mà người vận hành yêu cầu.
    def _send_leg(self, robot_id):
        context, mission = self.contexts[robot_id], self.missions[robot_id]
        if self.rolling and not getattr(self, 'continuous', False):
            endpoint = self.coordinator.next_target(robot_id)
            if endpoint is None:
                return
            mission.index = self._straight_endpoint(
                mission.route.points, mission.completed_index, endpoint)
            # Khóa đoạn sắp gửi trước lời gọi bất đồng bộ; callback/tick kế tiếp
            # không được thu hồi phần đường mà goal Nav2 này vẫn đang sử dụng.
            try:
                self.coordinator.begin_leg(robot_id, mission.index)
            except TrafficError:
                self._fault(robot_id, 'traffic_prefix_invalid')
                return
        # A succeeded leg is not sufficient: require a fresh pose near its end.
        if mission.index >= len(mission.route.points):
            self._finish(robot_id, 'succeeded')
            return
        point = mission.route.points[mission.index]
        final = mission.index == len(mission.route.points) - 1
        if final:
            yaw = navigation_target(mission)['yaw']
            if getattr(mission, 'yielding', False):
                # Hốc tạm chỉ cần dừng theo hướng tới hốc, tránh quay thêm
                # về hướng của đích giao hàng khi đang cần nhường nhanh.
                for previous in reversed(mission.route.points[:mission.index]):
                    if math.dist(previous, point) > .01:
                        yaw = math.atan2(point[1]-previous[1], point[0]-previous[0])
                        break
        else:
            following = mission.route.points[mission.index + 1]
            yaw = math.atan2(following[1] - point[1], following[0] - point[0])
        goal = NavigateToPose.Goal()
        goal.pose.header.frame_id = context._map_frame
        goal.pose.header.stamp = context.get_clock().now().to_msg()
        goal.pose.pose.position.x, goal.pose.pose.position.y = point
        goal.pose.pose.orientation.z = math.sin(yaw / 2)
        goal.pose.pose.orientation.w = math.cos(yaw / 2)
        if intermediate_goal(mission) and not getattr(mission, 'yielding', False):
            goal.behavior_tree = self.map.dock_routes.waypoint_behavior_tree
        mission.serial += 1
        serial = mission.serial
        mission.sending = True
        mission.path_valid = False
        mission.sent_at = time.monotonic()
        context._goal_sent_at = mission.sent_at
        context._path.clear()
        context._path_goal = None
        context._path_min_stamp = context._state._clock_stamp or 0
        mission.record.update(state='executing', reason=None)
        # Đăng ký UUID trước khi gửi: status có thể đến trước callback ACK.
        goal_uuid = context._prepare_owned_goal(mission.record)
        try:
            future = context._nav_client.send_goal_async(
                goal, goal_uuid=goal_uuid,
                feedback_callback=lambda msg: self._feedback(robot_id, mission, serial, msg))
            context._send_future = future
            future.add_done_callback(lambda done: self._accepted(robot_id, mission, serial, done))
        except Exception:
            mission.sending = False
            self._fault(robot_id, 'unknown_goal')

    # Gộp điểm thẳng hàng để robot không dừng mỗi 0,3 m; không cắt tắt qua góc rẽ.
    @staticmethod
    def _straight_endpoint(points, start, authorized):
        endpoint = start + 1
        if endpoint >= authorized:
            return authorized
        a, b = points[start], points[endpoint]
        dx, dy = b[0] - a[0], b[1] - a[1]
        length = math.hypot(dx, dy)
        if length < 1e-9:
            return endpoint
        for index in range(endpoint + 1, authorized + 1):
            x, y = points[index][0] - a[0], points[index][1] - a[1]
            if abs(dx * y - dy * x) > 1e-6 * length or dx * x + dy * y < 0:
                break
            endpoint = index
        return endpoint

    # Cộng quãng đường còn lại của các chặng để SCADA hiển thị tiến độ toàn chuyến.
    def _feedback(self, robot_id, mission, serial, message):
        if (self.missions.get(robot_id) is mission and mission.serial == serial
                and not mission.fault):
            context = self.contexts[robot_id]
            context._on_feedback(mission.record, message)
            if context._feedback is not None:
                points = mission.route.points
                remaining = sum(math.dist(a, b) for a, b in
                                zip(points[mission.index:], points[mission.index + 1:]))
                context._feedback['distance'] = round(context._feedback['distance'] + remaining, 3)
                context._feedback['elapsed'] = round(time.monotonic() - mission.started_at, 3)
                # ETA phần chưa chạy là ước lượng theo 0,15 m/s, không phải thời gian đến đích bảo
                # đảm.
                context._feedback['eta'] = round(context._feedback['eta'] + remaining / .15, 3)

    # Goal được nhận mới có handle để hủy/đọc kết quả; đây chưa phải xác nhận đến đích.
    def _accepted(self, robot_id, mission, serial, future):
        context = self.contexts[robot_id]
        try:
            handle = future.result()
            # Callback tới muộn của chặng cũ không được ghi đè chặng mới.
            if self.missions.get(robot_id) is not mission or mission.serial != serial:
                if handle.accepted:
                    handle.cancel_goal_async()
                return
            mission.sending = False
            if not handle.accepted:
                context._retire_owned_goal(mission.record.get('goal_id'))
                if mission.cancel_requested:
                    self._finish_cancel(robot_id)
                else:
                    self._finish(robot_id, 'aborted', 'nav2_rejected')
                return
            if not context._owned_goal_matches(mission.record, handle):
                handle.cancel_goal_async()
                self._fault(robot_id, 'unknown_goal')
                return
            mission.handle = context._goal_handle = handle
            mission.record['goal_id'] = bytes(handle.goal_id.uuid).hex()
            context._sync_path_goal()
            result = handle.get_result_async()
            context._result_future = result
            result.add_done_callback(lambda done: self._result(robot_id, mission, serial, done))
            if mission.cancel_requested or mission.fault or self.frozen:
                self._cancel_handle(robot_id)
        except Exception:
            mission.sending = False
            self._fault(robot_id, 'unknown_goal')

    # Xét kết quả đúng chặng; chỉ tăng index khi Nav2 báo thành công và pose xác nhận.
    def _result(self, robot_id, mission, serial, future):
        if self.missions.get(robot_id) is not mission or mission.serial != serial:
            return
        context = self.contexts[robot_id]
        old_goal = mission.record['goal_id']
        mission.handle = context._goal_handle = None
        mission.sending = mission.path_valid = False
        context._active_status.pop(old_goal, None)
        if not self.rolling:
            context._path.clear()
        context._feedback = None
        try:
            status = future.result().status
        except Exception:
            self._fault(robot_id, 'unknown_goal')
            return
        if status in (4, 5, 6):
            context._retire_owned_goal(old_goal)
        if mission.cancel_requested:
            if (status == 4 and mission.index == len(mission.route.points) - 1
                    and not intermediate_goal(mission)):
                if not self._pose_confirmed(context, mission):
                    self._fault(robot_id, 'goal_pose_unconfirmed')
                    return
                self._finish(robot_id, 'succeeded')
                if mission.cancel_record is not None:
                    mission.cancel_record.update(state='rejected', reason='too_late')
            else:
                self._finish_cancel(robot_id)
            return
        if mission.fault:
            # Preserve unknown mission state until explicit operator cancellation.
            self.coordinator.cancel(robot_id, time.monotonic())
            return
        if status != 4:
            self._finish(robot_id, 'aborted', 'nav2_failed')
            return
        if not self._pose_confirmed(context, mission):
            self._fault(robot_id, 'goal_pose_unconfirmed')
            return
        if self.rolling:
            try:
                if getattr(self, 'continuous', False):
                    if intermediate_goal(mission) and not getattr(mission, 'yielding', False):
                        self.coordinator.confirm_continuous_goal(
                            robot_id, time.monotonic(),
                            xy_tolerance=arrival_tolerances(self.map, mission)[0])
                    else:
                        self.coordinator.confirm_continuous_goal(robot_id, time.monotonic())
                else:
                    self.coordinator.advance(robot_id, mission.index, time.monotonic())
            except TrafficError:
                self._fault(robot_id, 'goal_pose_unconfirmed')
                return
            mission.completed_index = mission.index
        mission.index += 1
        if mission.index >= len(mission.route.points):
            self._finish(robot_id, 'succeeded')

    # Pose mới phải ở gần điểm cuối chặng; tránh kết luận thành công từ trạng thái đơn lẻ.
    def _pose_confirmed(self, context, mission):
        pose = context._state.pose.snapshot(('x', 'y', 'yaw'), time.monotonic(), .6)
        point = mission.route.points[mission.index]
        if (mission.index == len(mission.route.points)-1
                and not getattr(mission, 'yielding', False)
                and getattr(getattr(self, 'map', None), 'policy', 'spatial_horizon')
                == 'spatial_horizon'):
            # Đối chiếu đích chặng chính xác; đích SCADA chỉ dùng ở chặng final.
            return pose_matches(pose, navigation_target(mission),
                                *arrival_tolerances(getattr(self, 'map', None), mission))
        return (pose['state'] == 'fresh'
                and math.hypot(pose['x'] - point[0], pose['y'] - point[1]) <= .25)

    # Kiểm tra plan Nav2 thật; đường lệch sang vùng chưa giữ làm quyền chạy bị thu hồi.
    def observe_path(self, context, points):
        """An unreserved Nav2 detour is stopped; it never acquires new regions implicitly."""
        robot_id = context._state.robot_id
        mission = self.missions.get(robot_id)
        if mission is None:
            return False
        if mission.handle is None or mission.fault:
            return True
        try:
            held = {key for key, owner in self.coordinator.holders.items() if owner == robot_id}
            checked = self._remaining_path(context, mission, points) if self.rolling else points
            # Phép <= giữa hai tập hợp kiểm tra mọi vùng của plan đều nằm trong tập đã giữ.
            if not checked or not self.map.resources_for_polyline(checked) <= held:
                self._fault(robot_id, 'path_outside_reservation')
            else:
                mission.path_valid = True
                if self.rolling:
                    context._path.update(list(mission.route.points), context._path_goal)
                else:
                    remaining = mission.route.points[mission.index + 1:]
                    context._path.update(list(points) + list(remaining), context._path_goal)
        except (ValueError, TrafficError):
            self._fault(robot_id, 'path_outside_reservation')
        return True

    # Nav2 có thể phát lại global plan chứa đoạn robot đã đi qua và đã nhả vùng.
    # Chỉ bỏ phần đầu đã nằm trên lịch sử tuyến gốc của cùng chuyến đi; phần
    # phía trước vẫn phải nằm trong holders. Cổng vận tốc kiểm tra chuyển động thật.
    @staticmethod
    def _remaining_path(context, mission, points):
        if len(points) < 2:
            return points
        pose = context._state.pose.snapshot(('x', 'y', 'yaw'), time.monotonic(), .6)
        if pose['state'] != 'fresh':
            return points
        current = (pose['x'], pose['y'])
        a, b = (mission.route.points[mission.completed_index],
                mission.route.points[mission.index])
        dx, dy = b[0] - a[0], b[1] - a[1]
        square = dx * dx + dy * dy
        if square < 1e-12:
            return [current] + list(points)
        best = None
        for index, (left, right) in enumerate(zip(points, points[1:])):
            sx, sy = right[0] - left[0], right[1] - left[1]
            denominator = sx * sx + sy * sy
            fraction = (0. if denominator < 1e-12 else max(0., min(1.,
                        ((current[0] - left[0]) * sx +
                         (current[1] - left[1]) * sy) / denominator)))
            projected = (left[0] + fraction * sx, left[1] + fraction * sy)
            distance = math.dist(current, projected)
            if best is None or distance < best[0]:
                best = (distance, index, projected)
        if best is None or best[0] > .35:
            return [current] + list(points)
        _, index, projected = best
        if not FleetTraffic._historical_prefix(
                mission, list(points[:index + 1]) + [projected], current):
            return [current] + list(points)
        return [current, projected] + list(points[index + 1:])

    # Global plan có thể giữ cả các chặng cũ, không chỉ đầu chặng Nav2 hiện tại.
    # Đo chiều dài dọc tuyến gốc để xác minh phần bị bỏ là lịch sử đã đi qua:
    # mọi mẫu phải gần tuyến, không đi ngược thứ tự và không vượt pose hiện tại.
    @staticmethod
    def _historical_prefix(mission, prefix, current):
        route = mission.route.points[:mission.index + 1]
        segments, total = [], 0.
        for a, b in zip(route, route[1:]):
            length = math.dist(a, b)
            if length > 1e-9:
                segments.append((a, b, length, total))
            total += length
        if not segments:
            return False

        def projections(point):
            for a, b, length, offset in segments:
                dx, dy = b[0] - a[0], b[1] - a[1]
                fraction = max(0., min(1., (
                    (point[0] - a[0]) * dx + (point[1] - a[1]) * dy) / length ** 2))
                projected = (a[0] + fraction * dx, a[1] + fraction * dy)
                yield math.dist(point, projected), offset + fraction * length

        # Ưu tiên đoạn quanh chặng hiện tại để một tuyến có quay lại cùng tọa
        # độ không nhầm pose hiện tại với vị trí thuộc một vòng đi trước đó.
        begin = max(0, mission.completed_index - 2)
        lower = sum(math.dist(a, b) for a, b in zip(route[:begin], route[1:begin + 1]))
        candidates = [(distance, arc) for distance, arc in projections(current)
                      if arc >= lower - 1e-6]
        if not candidates:
            return False
        distance, current_arc = min(candidates)
        if distance > .35:
            return False
        prefix_length = sum(math.dist(a, b) for a, b in zip(prefix, prefix[1:]))
        if prefix_length > current_arc + 1.:
            return False
        samples = [prefix[0]]
        for a, b in zip(prefix, prefix[1:]):
            count = max(1, math.ceil(math.dist(a, b) / .1))
            samples.extend((a[0] + (b[0] - a[0]) * step / count,
                            a[1] + (b[1] - a[1]) * step / count)
                           for step in range(1, count + 1))
        previous = -math.inf
        for point in samples:
            choices = [(distance, arc) for distance, arc in projections(point)
                       if previous - .05 <= arc <= current_arc + .05]
            if not choices:
                return False
            distance, arc = min(choices)
            if distance > .35:
                return False
            previous = max(previous, arc)
        return True

    # Chỉ client sở hữu lệnh đang hoạt động được yêu cầu hủy lệnh đó.
    def can_cancel(self, context, client_id):
        record = context._own
        return bool(record is not None and record['state'] not in TERMINAL
                    and record['client'] == client_id and record['state'] != 'canceling')

    # Lệnh còn trong hàng chờ có thể hủy mà chưa cần một goal handle Nav2.
    def cancel(self, context, cancel, target_id):
        robot_id = context._state.robot_id
        target = context._ledger.get(target_id, cancel['client'])
        mission = self.missions.get(robot_id)
        if target is None or target['kind'] != 'navigate':
            cancel.update(state='rejected', reason='not_owned_goal')
        elif target['state'] in TERMINAL:
            cancel.update(state='succeeded' if target['state'] == 'canceled' else 'rejected',
                          reason=('target_canceled' if target['state'] == 'canceled'
                                  else 'too_late'))
        elif mission is None or mission.record is not target:
            cancel.update(state='rejected', reason='not_owned_goal')
        elif mission.cancel_requested:
            cancel.update(state='rejected', reason='cancel_pending')
        else:
            mission.cancel_requested = True
            mission.cancel_record = cancel
            mission.path_valid = False
            target.update(state='canceling')
            cancel.update(state='canceling', goal_id=target['goal_id'])
            self.coordinator.cancel(robot_id, time.monotonic())
            if mission.handle is not None:
                self._cancel_handle(robot_id)
            elif (not mission.sending
                  and (not mission.fault or self._idle_proven(context, mission))):
                self._finish_cancel(robot_id)

    # Yêu cầu hủy đúng goal hiện tại; không dùng lệnh hủy toàn bộ goal của robot.
    def _cancel_handle(self, robot_id):
        mission = self.missions[robot_id]
        if mission.handle is None:
            return
        try:
            handle = mission.handle
            future = handle.cancel_goal_async()
            future.add_done_callback(
                lambda done: self._cancel_response(robot_id, mission, handle, done))
        except Exception:
            self._fault(robot_id, 'unknown_goal')

    # Phản hồi phải chứa đúng UUID; ACK hủy chưa thay thế kết quả kết thúc action.
    def _cancel_response(self, robot_id, mission, handle, future):
        if mission.handle is not handle:
            return  # A terminal result already settled this exact leg.
        try:
            goal_id = bytes(handle.goal_id.uuid).hex()
            if not any(bytes(goal.goal_id.uuid).hex() == goal_id
                       for goal in future.result().goals_canceling):
                self._fault(robot_id, 'cancel_rejected')
        except Exception:
            self._fault(robot_id, 'unknown_goal')

    # Khi kết quả gửi không rõ, cần status sau thời điểm gửi và odom dừng để đối soát.
    @staticmethod
    def _idle_proven(context, mission):
        now = time.monotonic()
        return (context._status_observed_at > mission.sent_at
                and context._status_discovered is not None
                and now - context._status_discovered >= 2
                and not context._active_status and not context._through_status
                and not context._waypoints_status
                and context._stopped_since is not None
                and now - context._stopped_since >= .4
                and context._state.velocity.snapshot(
                    ('linear', 'angular'), now, .6)['state'] == 'fresh')

    # Đánh dấu nhiệm vụ bị hủy và bản ghi lệnh cancel hoàn thành riêng biệt.
    def _finish_cancel(self, robot_id):
        mission = self.missions[robot_id]
        self._finish(robot_id, 'canceled')
        if mission.cancel_record is not None:
            mission.cancel_record.update(state='succeeded', reason='target_canceled')

    # Chốt trạng thái lệnh SCADA; coordinator tiếp tục giữ vùng robot đang chiếm.
    def _finish(self, robot_id, state, reason=None):
        mission = self.missions[robot_id]
        mission.record.update(state=state, reason=reason)
        mission.finishing = True
        mission.path_valid = False
        self.coordinator.complete(robot_id, time.monotonic())
        context = self.contexts[robot_id]
        context._goal_handle = None
        context._path.clear()
        context._feedback = None

    # Không chắc kết quả thì dùng unknown, thu hồi quyền và yêu cầu hủy handle đã biết.
    def _fault(self, robot_id, reason):
        mission = self.missions.get(robot_id)
        if mission is None:
            return
        first = mission.fault is None
        mission.fault = reason
        mission.path_valid = False
        mission.record.update(state='unknown', reason=reason)
        if first:
            self.gateway.get_logger().warning(f'Traffic stopped {robot_id}: {reason}')
            if mission.handle is not None:
                self._cancel_handle(robot_id)
            elif not mission.sending:
                self.coordinator.cancel(robot_id, time.monotonic())

    # Clock quay lại làm cả bộ điều phối đóng băng; không tự phát lại lệnh cũ.
    def invalidate(self):
        """A simulation rewind cannot automatically replay operator missions."""
        self.frozen = True
        for robot_id, mission in self.missions.items():
            if mission.record['state'] not in TERMINAL:
                self._fault(robot_id, 'coordinator_reset')

    # Chia dữ liệu vùng thành trang tối đa 4 vùng để giữ phản hồi UDP dưới 1024 byte.
    def snapshot(self, robot_id, offset=0):
        """Bound the optional UDP traffic view to four rectangles per datagram."""
        now = time.monotonic()
        status = self.coordinator.status(robot_id, now)
        mission = self.missions.get(robot_id)
        active = mission is not None and mission.record['state'] not in TERMINAL
        reason = status.get('reason')
        state = 'idle'
        if self.frozen or (active and mission.fault):
            state, reason = 'unknown', 'coordinator_reset' if self.frozen else mission.fault
        elif active:
            if (status.get('permitted') and mission.handle is not None
                    and mission.path_valid):
                # Vùng xa hơn có thể đang bận, nhưng robot vẫn được tiến trên
                # đoạn đã cấp tới điểm chờ; SCADA không gọi đó là đứng chờ.
                state = 'moving'
            elif (not status.get('fresh') or status.get('blockers')
                    or status.get('deadlock') or status['state'] == 'stopping'):
                state = 'blocked'
            elif status['state'] == 'granted':
                state = 'moving' if mission.handle is not None else 'queued'
            elif status['state'] in ('stale', 'stopping') or status.get('deadlock'):
                state = 'blocked'
            else:
                state = 'queued'
        blockers = status.get('blockers') or []
        owned = sorted(key for key, owner in self.coordinator.holders.items() if owner == robot_id)
        # At most 120 cells are possible; return held IDs in pages, not a huge unbounded array.
        rows = self.map.zone_rows
        zones = []
        for zone in rows[offset:offset + 4]:
            owner = self.coordinator.holders.get(zone.id)
            zone_state = 'reserved' if owner else 'free'
            for peer_id, context in self.contexts.items():
                pose = context._state.pose.snapshot(('x', 'y', 'yaw'), now, .6)
                if pose['state'] != 'fresh':
                    zone_state = 'unknown'
                elif zone.contains((pose['x'], pose['y']), self.map.robot_radius):
                    zone_state, owner = 'occupied', peer_id
                    break
            zones.append(dict(id=zone.id, rect=list(zone.rect), owner=owner, state=zone_state))
        route = self.coordinator.routes.get(robot_id)
        if route is not None and self.rolling:
            # Không báo nhầm một vùng phía sau robot là vùng đang chờ ở phía trước.
            desired = sorted(status.get('pending_resources', ()))
        else:
            desired = sorted(route.resources) if route is not None else []
        waiting = next((key for key in desired
                        if self.coordinator.holders.get(key) not in (None, robot_id)), None)
        return dict(enabled=True, state=state, reason=reason, waiting_for=waiting,
                    blocking_robot=blockers[0] if blockers else None,
                    wait_ms=min(2147483647, max(0, int(status.get('wait_s', 0.) * 1000))),
                    owned=[zone['id'] for zone in zones if zone['id'] in owned],
                    zones=zones, offset=offset, total=len(rows))

    # Hình học tải một lần; trạng thái thay đổi được gửi riêng để giảm số gói UDP.
    def geometry_snapshot(self, robot_id, offset=0):
        from warehouse_udp_bridge.factory.communication.snapshots import geometry_snapshot
        return geometry_snapshot(self, robot_id, offset)

    def state_snapshot(self, robot_id, offset=0, client_id=None):
        from warehouse_udp_bridge.factory.communication.snapshots import state_snapshot
        return state_snapshot(self, robot_id, offset, client_id=client_id)

# 3. Liên kết nội bộ sau định nghĩa để tránh vòng import.
from warehouse_udp_bridge.factory.robot.state import TERMINAL
from warehouse_udp_bridge.factory.traffic.coordination.state import TrafficCoordinator
from warehouse_udp_bridge.factory.traffic.validation import TrafficError
from warehouse_udp_bridge.factory.traffic.topology import TrafficMap
from warehouse_udp_bridge.factory.traffic.validation import pose_matches
