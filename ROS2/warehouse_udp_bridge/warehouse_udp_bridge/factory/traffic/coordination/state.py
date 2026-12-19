"""Kho trạng thái robot và vòng đời quyền; factory dùng HorizonCoordinator ở lớp ngoài."""

# CÁCH ĐỌC CHO NGƯỜI MỚI
# 1. Đọc lớp/hàm chính để biết đầu vào và trạng thái được lưu.
# 2. Đọc các callback/tick để theo dõi dữ liệu và quyết định.
# 3. Đọc nhánh chờ/lỗi cuối cùng; tọa độ dùng mét, góc ROS dùng radian.

# 1. Phụ thuộc và kiểu dữ liệu.
from dataclasses import dataclass
import math
import time
import uuid
from warehouse_udp_bridge.factory.traffic.coordination.routes import SpatialTrafficMixin

# 2. Luồng xử lý và các khối chức năng.
@dataclass
class _Robot:
    pose: tuple = None
    observed: float = -math.inf
    fresh: bool = False
    stopped: bool = False
    version: int = 0
    state: str = 'idle'
    token: str = ''
    requested: float = 0.0
    sequence: int = 0
    stop_version: int = -1
    blockers: tuple = ()
    reason: str = ''
    deadlock: bool = False
    # progress chỉ tăng khi Nav2 xác nhận chặng và adapter kiểm tra lại pose.
    progress: int = 0
    authorized: int = 0
    active: object = None
    released_version: int = -1
    unsafe: bool = False
    waiting_since: object = None
    pending_resources: frozenset = frozenset()
    # Chỉ giao lộ đang chiếm lúc nhận chuyến được phép rời dần từng chặng.
    entry_exempt: frozenset = frozenset()

class TrafficCoordinator(SpatialTrafficMixin):
    """Coordinate whole routes or rolling prefixes while retaining occupancy."""

    # Danh sách robot phải đầy đủ để cả robot đang đỗ cũng được theo dõi.
    # KHỞI TẠO: chuẩn bị dữ liệu, subscription/client/timer cần dùng; đọc phần này trước để biết đối tượng giữ những trạng thái nào.
    def __init__(self, traffic_map, robot_ids, freshness_timeout=None,
                 blocked_timeout=None):
        identities = tuple(robot_ids)
        if not identities or len(set(identities)) != len(identities):
            raise TrafficError('Traffic robot IDs must be nonempty and unique')
        self.map = traffic_map
        self.robots = {identity: _Robot() for identity in identities}
        self.freshness_timeout = _positive(
            freshness_timeout or traffic_map.freshness_timeout,
            'freshness_timeout')
        self.blocked_timeout = _positive(
            blocked_timeout or traffic_map.blocked_timeout, 'blocked_timeout')
        self.holders, self.routes = {}, {}
        # Khóa ẩn bảo vệ cả đoạn hẹp/giao lộ; bảng holders vẫn chỉ chứa zone thật.
        self.section_holders = {}
        self._sequence = 0
        self._init_spatial()

    # Truy cập robot đã đăng ký; id lạ là lỗi cấu hình hoặc yêu cầu.
    def _robot(self, identity):
        if identity not in self.robots:
            raise TrafficError('Unknown traffic robot: ' + str(identity))
        return self.robots[identity]

    # Độ mới đo theo monotonic; dữ liệu robot cũ không được dùng để cấp quyền.
    def _fresh(self, robot, now):
        return (robot.fresh and robot.pose is not None and
                0 <= now - robot.observed <= self.freshness_timeout)

    # Cập nhật quan sát; version tăng để phân biệt mẫu trước và sau yêu cầu dừng.
    def update_robot(self, robot_id, x, y, fresh=True, stopped=True, now=None, yaw=None,
                     sample_id=None):
        """Update physical occupancy using monotonic reception time."""
        now = time.monotonic() if now is None else now
        robot = self._robot(robot_id)
        # A bridge starts before the first TF sample. Missing stale coordinates
        # must never become a fictitious (0, 0) occupancy or abort the gateway.
        if fresh or x is not None and y is not None:
            robot.pose = _point((x, y))
        robot.observed = now
        robot.fresh = bool(fresh)
        robot.stopped = bool(stopped) and x is not None and y is not None
        # Adapter ROS truyền stamp odom: đọc lại cùng mẫu không chứng minh
        # robot đã dừng sau lúc hủy. Các bài kiểm tra thuần gọi mỗi mẫu riêng.
        if sample_id is None or sample_id != getattr(robot, 'sample_id', None):
            robot.version += 1
        if sample_id is not None:
            robot.sample_id = sample_id
        if yaw is not None:
            if type(yaw) not in (int, float) or not math.isfinite(yaw):
                raise TrafficError('Invalid observed yaw')
            self._spatial_yaws[robot_id] = float(yaw)

    # Xếp lệnh vào hàng đợi; chưa có quyền đi nếu chưa nhận đủ vùng cần thiết.
    def request(self, robot_id, route, now=None, continuation=False):
        """Queue one mission and acquire space using its configured policy."""
        now = time.monotonic() if now is None else now
        robot = self._robot(robot_id)
        if robot.state != 'idle':
            raise TrafficError('Robot already has a traffic task')
        if not isinstance(route, Route) or not route.points:
            raise TrafficError('Expected a nonempty Route')
        margin = self.map.robot_radius + self.map.reservation_margin
        if self.map.policy == 'spatial_horizon':
            # Không tin Route tự dựng: kiểm tra lại vật cản trước lần cấp quyền đầu.
            self.map.route_from_polyline(route.points, escape_start=route.escape_start,
                                         nav2_owned=route.nav2_owned)
        if route.resources != self.map._resources(route.points, margin):
            raise TrafficError('Route resources do not match its swept path')
        if (self._fresh(robot, now) and
                traffic_distance(robot.pose, route.points[0]) > 0.25):
            raise TrafficError('Route start no longer matches robot position')
        # Rời điểm nhường vẫn thuộc lệnh gốc: giữ FIFO và ngân sách phục hồi.
        if not continuation:
            self._recovery_attempts.pop(robot_id, None)
            self._recovery_last.pop(robot_id, None)
            self._sequence += 1
            robot.token = uuid.uuid4().hex
            robot.requested, robot.sequence = now, self._sequence
        robot.state = 'queued'
        robot.progress = robot.authorized = 0
        robot.active = None
        robot.entry_exempt = frozenset(
            section.id for section in self.map.critical_sections
            if section.kind == 'intersection' and self._fresh(robot, now) and
            Zone(section.id, section.rect).contains(robot.pose, margin))
        robot.waiting_since = now
        self.routes[robot_id] = route
        self.tick(now)
        return robot.token

    # Lệnh đã chạy chuyển sang stopping và chờ quan sát dừng mới để nhả vùng.
    def _finish(self, robot_id, now):
        robot = self._robot(robot_id)
        if self.map.policy in ('rolling_horizon', 'spatial_horizon') and robot.state != 'idle':
            # Robot từng được cấp đoạn tiếp cận có thể còn đang trôi; luôn đợi
            # mẫu dừng mới kể cả trạng thái hiện tại là queued.
            robot.state, robot.stop_version = 'stopping', robot.version
            robot.active = None
            self.tick(now)
            return
        if robot.state == 'queued':
            robot.state = 'idle'
            self.routes.pop(robot_id, None)
            robot.blockers, robot.reason, robot.deadlock = (), '', False
        elif robot.state == 'granted':
            robot.state, robot.stop_version = 'stopping', robot.version
        self.tick(now)

    # Bỏ lệnh chờ hoặc yêu cầu nhả tuyến sau khi dừng; vẫn giữ vùng đang đứng.
    def cancel(self, robot_id, now=None):
        """Remove queued work or stop without freeing occupied regions."""
        self._finish(robot_id, time.monotonic() if now is None else now)

    # Đến đích cũng phải xác nhận robot dừng trước khi giải phóng phần tuyến trống.
    def complete(self, robot_id, now=None):
        """Require a new stopped observation before releasing a route."""
        self._finish(robot_id, time.monotonic() if now is None else now)

    # Một nhịp xét dữ liệu, nhả vùng trống, cấp vùng FIFO rồi phát hiện vòng chờ.
    def _tick_whole(self, now=None):
        """Grant FIFO requests and compute conservative blockers."""
        now = time.monotonic() if now is None else now
        stale = {identity for identity, robot in self.robots.items()
                 if not self._fresh(robot, now)}
        occupied = {identity: self.map.resources_at(robot.pose)
                    for identity, robot in self.robots.items()
                    if robot.pose is not None}
        for identity, robot in self.robots.items():
            if (identity not in stale and robot.stopped and
                    (robot.state == 'idle' or
                     robot.state == 'stopping' and
                     robot.version > robot.stop_version)):
                for region in tuple(self.holders):
                    if (self.holders[region] == identity and
                            region not in occupied[identity]):
                        del self.holders[region]
                if robot.state == 'stopping':
                    robot.state = 'idle'
                    self.routes.pop(identity, None)
            robot.blockers, robot.reason, robot.deadlock = (), '', False
        # FIFO áp dụng khi các tuyến dùng chung vùng; tuyến không giao nhau vẫn được chạy song
        # song.
        earlier = []
        pending = sorted(
            (identity for identity, robot in self.robots.items()
             if robot.state == 'queued'),
            key=lambda identity: self.robots[identity].sequence)
        for identity in pending:
            robot, route = self.robots[identity], self.routes[identity]
            # Dữ liệu bất kỳ robot nào cũ thì chưa cấp thêm vùng; không đoán robot đã rời đi.
            blockers = set(stale)
            blockers.update(owner for region, owner in self.holders.items()
                            if owner != identity and region in route.resources)
            blockers.update(peer for peer, regions in occupied.items()
                            if peer != identity and regions & route.resources)
            blockers.update(peer for peer in earlier
                            if self.routes[peer].resources & route.resources)
            if not robot.stopped:
                blockers.add(identity)
            if blockers:
                robot.blockers = tuple(sorted(blockers))
                timed_out = now - robot.requested >= self.blocked_timeout
                robot.reason = ('stale_fleet' if stale else
                                'waiting_too_long' if timed_out
                                else 'waiting_for_region')
                earlier.append(identity)
            else:
                for region in route.resources:
                    self.holders[region] = identity
                robot.state, robot.reason = 'granted', ''
        for identity, robot in self.robots.items():
            if robot.state != 'granted':
                continue
            resources = self.routes[identity].resources
            blockers = set(stale)
            blockers.update(peer for peer, regions in occupied.items()
                            if peer != identity and regions & resources)
            robot.blockers = tuple(sorted(blockers))
            robot.reason = ('stale_fleet' if stale else
                            'route_occupied' if blockers else '')
        graph = {identity: robot.blockers
                 for identity, robot in self.robots.items()}

        # Đồ thị chờ: A chờ B, B chờ A tạo vòng bế tắc và cần người vận hành xử lý.
        def cycle(node, trail):
            if node in trail:
                return set(trail[trail.index(node):])
            found = set()
            for peer in graph.get(node, ()):
                if peer != node:
                    found.update(cycle(peer, trail + [node]))
            return found

        deadlocked = set()
        if not stale:
            for identity in graph:
                deadlocked.update(cycle(identity, []))
        for identity in deadlocked:
            self.robots[identity].deadlock = True
            self.robots[identity].reason = 'deadlock_requires_operator'
        return {identity: self.status(identity, now)
                for identity in self.robots}

    # VÒNG TRẠNG THÁI: mỗi lượt xét dữ liệu hiện có rồi tiến một bước; robot vẫn được Nav2 điều khiển qua action/topic.
    def tick(self, now=None):
        """Select the configured policy without silently changing old fixtures."""
        if self.map.policy == 'spatial_horizon':
            return self._tick_spatial(time.monotonic() if now is None else now)
        if self.map.policy == 'rolling_horizon':
            return self._tick_rolling(time.monotonic() if now is None else now)
        return self._tick_whole(now)

    def next_target(self, robot_id, now=None):
        """Return the farthest endpoint whose complete approach is authorized."""
        robot = self._robot(robot_id)
        if not self.is_permitted(robot_id, now):
            return None
        if self.map.policy == 'whole_route_atomic':
            route = self.routes.get(robot_id)
            return len(route.points) - 1 if route else None
        return robot.authorized if robot.authorized > robot.progress else None

    def begin_leg(self, robot_id, target_index, now=None):
        """Pin a sent goal so waiting for a later region cannot revoke it."""
        robot = self._robot(robot_id)
        if self.map.policy == 'whole_route_atomic':
            return
        if (type(target_index) is not int or robot.active is not None or
                not robot.progress < target_index <= robot.authorized or
                not self.is_permitted(robot_id, now)):
            raise TrafficError('Leg is outside the authorized traffic prefix')
        robot.active = target_index

    def advance(self, robot_id, completed_index, now=None):
        """Confirm one owned goal, then make the next rolling prefix available."""
        robot = self._robot(robot_id)
        if self.map.policy == 'whole_route_atomic':
            return
        now = time.monotonic() if now is None else now
        route = self.routes.get(robot_id)
        if (route is None or type(completed_index) is not int or
                completed_index != robot.active or
                not robot.progress < completed_index <= robot.authorized or
                not self._fresh(robot, now) or
                traffic_distance(robot.pose, route.points[completed_index]) >
                self.map.goal_tolerance):
            raise TrafficError('Leg completion has no matching fresh pose')
        robot.progress, robot.active = completed_index, None
        self.tick(now)

    def _remaining(self, identity, endpoint):
        """Trim passed vertices using a nearby projection of the actual pose."""
        robot, route = self.robots[identity], self.routes[identity]
        points = route.points
        start = max(0, robot.progress - 1)
        endpoint = max(endpoint, robot.progress)
        best = None
        # Goal đang chạy có thể còn căn yaw dù tâm đã gần đoạn kế tiếp.
        # Chỉ chiếu tới endpoint của goal đó; không nhả đích đang chạy bằng
        # cách chiếu lên một đoạn tương lai chưa được action xác nhận.
        projection_end = endpoint
        if self.map.policy == 'spatial_horizon' and robot.active is not None:
            projection_end = min(endpoint, robot.active)
        for index in range(start, projection_end):
            a, b = points[index:index + 2]
            dx, dy = b[0] - a[0], b[1] - a[1]
            square = dx * dx + dy * dy
            dot = (robot.pose[0] - a[0]) * dx + (robot.pose[1] - a[1]) * dy
            fraction = (0.0 if square < 1e-16 else
                        max(0.0, min(1.0, dot / square)))
            projected = (a[0] + fraction * dx, a[1] + fraction * dy)
            choice = (traffic_distance(projected, robot.pose), index, fraction)
            if best is None or choice < best:
                best = choice
        if best is None:
            return (robot.pose, points[endpoint]), robot.progress, 0.0
        distance, index, fraction = best
        # Xa tuyến có thể do pose nhảy hoặc goal ngoài bridge: giữ khóa cũ và
        # dừng, không nhả vùng dựa trên một phép chiếu không còn đáng tin.
        if distance > 0.45:
            return None, index, fraction
        remaining = (robot.pose,) + points[index + 1:endpoint + 1]
        if self.map.policy == 'spatial_horizon':
            remaining = self.adopted_remaining(identity, endpoint, remaining)
        return remaining, index, fraction

    def _bundle_end(self, identity, endpoint):
        """Extend through a critical section and its clear stopping exit."""
        route = self.routes[identity]
        pose = self.robots[identity].pose
        margin = (self.spatial_radius if self.map.policy == 'spatial_horizon' else
                  self.map.robot_radius + self.map.reservation_margin)
        limit = len(route.points) - 1
        departure_cap = limit
        _, first, _ = self._remaining(identity, endpoint)
        for section in self.map.critical_sections:
            # Đường Nav2 có thể nhấp nhô vài mm qua biên hình chữ nhật. Chỉ
            # xem là đã rời lần chiếm ban đầu khi có cả khoảng dừng lối thoát;
            # nếu không, cap có thể mắc ở một goal ngắn hơn sai số đến đích.
            departure_margin = margin + (section.exit_distance
                                         if self.map.policy == 'spatial_horizon' else 0)
            if (section.id not in self.robots[identity].entry_exempt or
                    not Zone(section.id, section.rect).contains(pose, departure_margin)):
                continue
            clear = next((index for index in range(first + 1, limit + 1)
                          if not Zone(section.id, section.rect).contains(
                              route.points[index], departure_margin)), None)
            if clear is not None and any(
                    _segment_rect(route.points[index], route.points[index + 1],
                                  section.rect, margin)
                    for index in range(clear, limit)):
                # Ngoại lệ chỉ cho lần rời ban đầu. Nếu tuyến có quay lại,
                # chưa cấp trước lần vào lại khi thân robot vẫn chưa rời vùng.
                # Tuyến chỉ đi ra thông thường không bị rút ngắn bởi giới hạn này.
                departure_cap = min(departure_cap, clear)
        endpoint = min(endpoint, departure_cap)
        # Mở rộng qua giao lộ và đủ chỗ dừng phía sau; nếu lối thoát chạm
        # giao lộ kế tiếp thì bảo vệ luôn lối thoát của giao lộ kế tiếp.
        for _ in range(len(self.map.critical_sections) + 1):
            previous = endpoint
            path, first, _ = self._remaining(identity, endpoint)
            if path is None:
                return endpoint
            for section in self.map.critical_sections:
                # Đoạn hẹp giữ một mutex cho cả đoạn, chặn phía đối diện;
                # vẫn cho chủ mutex tiến tới trước giao lộ rồi chờ. Chỉ giao
                # lộ bắt buộc đặt cả lối thoát trước khi cho robot đi vào.
                if section.kind == 'corridor' and self.map.policy != 'spatial_horizon':
                    continue
                # Robot bắt đầu chuyến ngay trong giao lộ đã chiếm cần được
                # rời dần trên phần đường trống. Quy tắc xin đủ lối thoát chỉ
                # áp dụng trước lần đi VÀO mới; khóa đang có vẫn được giữ.
                departure_margin = margin + (section.exit_distance
                                             if self.map.policy == 'spatial_horizon' else 0)
                if (section.id in self.robots[identity].entry_exempt and
                        Zone(section.id, section.rect).contains(pose, departure_margin)):
                    continue
                if not any(_segment_rect(a, b, section.rect, margin)
                           for a, b in zip(path, path[1:])):
                    continue
                # Chỉ lần đi qua sắp tới; một tuyến vòng quay lại giao lộ về
                # sau phải xin quyền lại, không giữ giao lộ suốt cả vòng.
                entered, exit_index = False, None
                for index in range(first, limit):
                    # Đoạn đầu bắt đầu ở pose thật, không ở đỉnh đã đi qua.
                    # Nếu dùng đỉnh cũ trong giao lộ, một lần quay lại có thể
                    # bị nhầm thành lần đi ra trước đó và bỏ sót lối thoát mới.
                    start = pose if index == first else route.points[index]
                    intersects = _segment_rect(
                        start, route.points[index + 1],
                        section.rect, margin)
                    if intersects:
                        entered = True
                    elif entered:
                        exit_index = index
                        break
                if not entered:
                    continue
                required = limit if exit_index is None else exit_index
                cleared = 0.0
                while required < limit and cleared < section.exit_distance:
                    cleared += traffic_distance(route.points[required],
                                         route.points[required + 1])
                    required += 1
                if required > departure_cap:
                    # Hai ràng buộc không thể cùng thỏa: giữ đoạn đã cấp, không
                    # cắt lối thoát của một giao lộ khác chỉ để đạt điểm giới hạn.
                    return self.robots[identity].authorized
                endpoint = max(endpoint, required)
            if endpoint == previous:
                break
        return endpoint

    def _sections_for(self, points):
        margin = (self.spatial_radius if self.map.policy == 'spatial_horizon' else
                  self.map.robot_radius + self.map.reservation_margin)
        pairs = tuple(zip(points, points[1:]))
        if not pairs:
            return set()
        bounds = _bounds(points, margin + 1e-12)
        return {section.id for section in self.map.critical_sections
                if _bounds_overlap(bounds, section.rect) and
                any(_segment_rect(a, b, section.rect, margin) for a, b in pairs)}

    def _tick_rolling(self, now):
        """Release passed space, then acquire the longest safe local prefix."""
        margin = self.map.robot_radius + self.map.reservation_margin
        stale = {key for key, robot in self.robots.items()
                 if not self._fresh(robot, now)}
        occupied = {key: self.map.resources_at(robot.pose, margin)
                    for key, robot in self.robots.items() if robot.pose is not None}
        sections = {section.id: section for section in self.map.critical_sections}
        physical_sections = {
            key: {section.id for section in sections.values()
                  if Zone(section.id, section.rect).contains(robot.pose, margin)}
            for key, robot in self.robots.items() if robot.pose is not None}
        for identity, robot in self.robots.items():
            robot.blockers, robot.reason, robot.deadlock = (), '', False
            robot.pending_resources = frozenset()
            robot.unsafe = identity in stale
            if stale:
                continue
            # Quyền ngoại lệ chỉ có lúc bắt đầu chuyến và mất vĩnh viễn khi
            # toàn bộ thân đã rời giao lộ; pose nhảy vào vùng mới không tạo quyền.
            robot.entry_exempt = robot.entry_exempt & physical_sections[identity]
            settled = (robot.stopped and
                       (robot.state == 'idle' or robot.state == 'stopping' and
                        robot.version > robot.stop_version))
            if robot.state == 'stopping' and not settled:
                continue
            if settled and robot.state == 'stopping':
                robot.state = 'idle'
                robot.active = None
                self.routes.pop(identity, None)
            keep = occupied[identity]
            keep_sections = physical_sections[identity]
            if identity in self.routes:
                path, _, _ = self._remaining(identity, robot.authorized)
                if path is None:
                    robot.unsafe, robot.reason = True, 'route_deviation'
                    continue
                keep = keep | self.map._resources(path, margin)
                keep_sections = keep_sections | self._sections_for(path)
            elif not settled:
                continue
            # Nhả chỉ bằng mẫu pose mới; không nhả vì timeout hoặc vì Nav2
            # báo thành công khi chưa biết thân robot đã ra khỏi vùng chưa.
            if robot.version > robot.released_version:
                for region, owner in tuple(self.holders.items()):
                    if owner == identity and region not in keep:
                        del self.holders[region]
                for section, owner in tuple(self.section_holders.items()):
                    if owner == identity and section not in keep_sections:
                        del self.section_holders[section]
                robot.released_version = robot.version

        earlier = []
        pending = sorted((identity for identity in self.routes
                          if self.robots[identity].state != 'stopping'),
                         key=lambda identity: self.robots[identity].sequence)
        for identity in pending:
            robot, route = self.robots[identity], self.routes[identity]
            if robot.unsafe or stale:
                robot.unsafe = True
                robot.blockers = tuple(sorted(stale))
                robot.reason = 'stale_fleet' if stale else 'route_deviation'
                continue
            # Cửa sổ tính từ pose hiện tại, không tính từ vị trí xuất phát.
            path, projected_index, fraction = self._remaining(
                identity, max(robot.authorized, robot.progress + 1)
                if robot.progress < len(route.points) - 1 else robot.progress)
            if path is None:
                robot.unsafe, robot.reason = True, 'route_deviation'
                continue
            next_index = min(projected_index + 1, len(route.points) - 1)
            arc = -fraction * traffic_distance(route.points[projected_index],
                                        route.points[next_index])
            horizon = projected_index
            while horizon < len(route.points) - 1:
                step = traffic_distance(route.points[horizon], route.points[horizon + 1])
                if arc + step > self.map.lookahead_distance and horizon > robot.progress:
                    break
                arc += step
                horizon += 1
            first_candidate = max(robot.progress + 1, robot.authorized + 1)
            future_blockers = set()
            for candidate in range(first_candidate, horizon + 1):
                endpoint = self._bundle_end(identity, candidate)
                path, _, _ = self._remaining(identity, endpoint)
                if path is None:
                    break
                required = self.map._resources(path, margin)
                required_sections = self._sections_for(path)
                blockers = {owner for region, owner in self.holders.items()
                            if owner != identity and region in required}
                blockers.update(peer for peer, regions in occupied.items()
                                if peer != identity and regions & required)
                blockers.update(owner for section, owner in self.section_holders.items()
                                if owner != identity and section in required_sections)
                blockers.update(peer for peer, regions in physical_sections.items()
                                if peer != identity and regions & required_sections)
                blockers.update(peer for peer, regions, critical in earlier
                                if regions & required or critical & required_sections)
                if blockers:
                    future_blockers = blockers
                    robot.pending_resources = required - frozenset(
                        region for region, owner in self.holders.items()
                        if owner == identity)
                    earlier.append((identity, required, required_sections))
                    break
                for region in required:
                    self.holders[region] = identity
                for section in required_sections:
                    self.section_holders[section] = identity
                robot.authorized = max(robot.authorized, endpoint)
            has_prefix = robot.authorized > robot.progress or robot.active is not None
            robot.state = 'granted' if has_prefix else 'queued'
            # Một vùng xa còn bận không được chặn đoạn tiếp cận đã cấp.
            # Chỉ robot xâm nhập đoạn đang được cấp mới dừng chuyển động.
            current_path, _, _ = self._remaining(identity, robot.authorized)
            current_resources = (self.map._resources(current_path, margin)
                                 if current_path is not None else frozenset())
            intruders = {peer for peer, regions in occupied.items()
                         if peer != identity and regions & current_resources}
            robot.unsafe = bool(intruders)
            robot.blockers = tuple(sorted(intruders or future_blockers))
            if intruders:
                robot.reason = 'route_occupied'
            elif future_blockers:
                robot.reason = 'waiting_for_region'
            if not has_prefix:
                if robot.waiting_since is None:
                    robot.waiting_since = now
                if now - robot.waiting_since >= self.blocked_timeout:
                    robot.reason = 'waiting_too_long'
            else:
                robot.waiting_since = None

        # Vòng chờ chỉ xét robot đã hết đoạn có quyền; các robot còn đang đi
        # tới điểm chờ không bị đánh dấu bế tắc sớm rồi bị đóng băng.
        graph = {identity: robot.blockers for identity, robot in self.robots.items()
                 if robot.state == 'queued'}

        def cycle(node, trail):
            if node in trail:
                return set(trail[trail.index(node):])
            found = set()
            for peer in graph.get(node, ()):
                if peer != node:
                    found.update(cycle(peer, trail + [node]))
            return found

        if not stale:
            for identity in graph:
                for member in cycle(identity, []):
                    self.robots[member].deadlock = True
                    self.robots[member].reason = 'deadlock_requires_operator'
        return {identity: self.status(identity, now) for identity in self.robots}

    # Gom trạng thái cho bridge/SCADA; đọc trạng thái không tự cấp thêm quyền.
    def status(self, robot_id, now=None):
        """Expose reservations, task state and motion permission."""
        now = time.monotonic() if now is None else now
        robot = self._robot(robot_id)
        resources = self.reserved_resources(robot_id)
        waiting_since = (robot.waiting_since if robot.waiting_since is not None
                         else robot.requested)
        return {'state': robot.state, 'token': robot.token,
                'resources': resources, 'blockers': robot.blockers,
                'reason': robot.reason, 'deadlock': robot.deadlock,
                'fresh': self._fresh(robot, now),
                'authorized_index': robot.authorized,
                'progress_index': robot.progress,
                'pending_resources': robot.pending_resources,
                'wait_s': (max(0.0, now - waiting_since)
                           if robot.state == 'queued' else 0.0),
                'permitted': self.is_permitted(robot_id, now)}

    # Chỉ cho đi khi đã granted, không bị chặn và mọi robot đều có dữ liệu mới.
    def is_permitted(self, robot_id, now=None):
        """Fail closed on stale data, blockers, cancellation and deadlock."""
        now = time.monotonic() if now is None else now
        robot = self._robot(robot_id)
        if self.map.policy == 'spatial_horizon':
            return (robot_id not in self._spatial_paused and
                    robot.state == 'granted' and not robot.unsafe and
                    not robot.deadlock and
                    all(self._fresh(peer, now) for peer in self.robots.values()))
        if self.map.policy == 'rolling_horizon':
            return (robot.state == 'granted' and not robot.unsafe and
                    not robot.deadlock and
                    all(self._fresh(peer, now) for peer in self.robots.values()))
        return (robot.state == 'granted' and not robot.blockers and
                not robot.deadlock and
                all(self._fresh(peer, now) for peer in self.robots.values()))

# 3. Liên kết nội bộ sau định nghĩa để tránh vòng import.
from warehouse_udp_bridge.factory.traffic.validation import Route
from warehouse_udp_bridge.factory.traffic.validation import TrafficError
from warehouse_udp_bridge.factory.traffic.validation import Zone
from warehouse_udp_bridge.factory.traffic.geometry import _bounds
from warehouse_udp_bridge.factory.traffic.geometry import _bounds_overlap
from warehouse_udp_bridge.factory.traffic.validation import _point
from warehouse_udp_bridge.factory.traffic.validation import _positive
from warehouse_udp_bridge.factory.traffic.validation import _segment_rect
from warehouse_udp_bridge.factory.traffic.validation import _distance as traffic_distance
