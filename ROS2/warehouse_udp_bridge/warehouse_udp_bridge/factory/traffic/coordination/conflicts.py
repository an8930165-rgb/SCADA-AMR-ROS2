"""Kiểm tra xung đột và các thao tác phục hồi hình học còn được tái sử dụng."""

# CÁCH ĐỌC CHO NGƯỜI MỚI
# 1. Đọc lớp/hàm chính để biết đầu vào và trạng thái được lưu.
# 2. Đọc các callback/tick để theo dõi dữ liệu và quyết định.
# 3. Đọc nhánh chờ/lỗi cuối cùng; tọa độ dùng mét, góc ROS dùng radian.

# 1. Phụ thuộc và kiểu dữ liệu.
import math
import time
import uuid

# 2. Luồng xử lý và các khối chức năng.
class ConflictChecks:
    """Các phương thức nội bộ được lớp chính gọi lại; không tự tạo node."""

    def _tick_spatial(self, now):
        """Nhả dải đã đi qua bằng pose mới, cấp prefix không giao nhau theo FIFO."""
        from warehouse_udp_bridge.factory.traffic.validation import Zone
        self._flow_tick_at = now
        stale = {identity for identity, robot in self.robots.items()
                 if not self._fresh(robot, now)}
        if not stale:
            self._release_completed_passing()
        for identity, robot in self.robots.items():
            robot.blockers, robot.reason, robot.deadlock = (), '', False
            robot.pending_resources = frozenset()
            robot.unsafe = identity in stale
            if stale:
                continue
            # Ngoại lệ rời giao lộ chỉ tồn tại một lần. Giữ cùng biên lối
            # thoát với _bundle_end để nhiễu đường/pose sát biên không biến
            # một lần rời vùng thành nhiều lần vào lại; không nới dải cấp quyền.
            robot.entry_exempt = frozenset(
                section.id for section in self.map.critical_sections
                if section.id in robot.entry_exempt and Zone(section.id, section.rect).contains(
                    robot.pose, self.spatial_radius + section.exit_distance))
            settled = (robot.stopped and robot.state == 'stopping' and
                       robot.version > robot.stop_version)
            if settled:
                robot.state, robot.active = 'idle', None
                self.routes.pop(identity, None)
                self.spatial_paths.pop(identity, None)
                self._spatial_paused.pop(identity, None)
                self._spatial_maneuvers.pop(identity, None)
                self._spatial_adopted.pop(identity, None)
            if robot.state == 'stopping' or identity in self._spatial_paused:
                continue
            if identity in self.routes:
                path, _, _ = self._remaining(identity, robot.authorized)
                if path is None:
                    robot.unsafe, robot.reason = True, 'route_deviation'
                    continue
                # Không nhả phần cuối đã cấp dựa trên timeout hay goal ACK.
                if robot.version > robot.released_version:
                    from warehouse_udp_bridge.factory.traffic.geometry import clipped
                    self.spatial_paths[identity] = clipped(self, identity, path, now)
                    robot.released_version = robot.version
            elif robot.stopped and identity not in getattr(self, '_manual_paths', {}):
                self.spatial_paths.pop(identity, None)
            # Jog không giả action Nav2: giữ cửa sổ hình học riêng. Khi
            # hết lệnh vẫn giữ dải cũ cho tới odom MỚI chứng minh đã dừng.
            manual = getattr(self, '_manual_paths', {}).get(identity)
            if manual is not None:
                if (manual['expires'] <= now and robot.stopped
                        and robot.version > manual['baseline']):
                    self._manual_paths.pop(identity, None)
                    self.spatial_paths.pop(identity, None)
                    self._operator_active.discard(identity)
                else:
                    self.spatial_paths[identity] = manual['points']
            if self.parked(identity, now):
                # Goal terminal + mẫu dừng mới: đường DDS cũ không còn quyền.
                getattr(self, '_native_previous_paths', {}).pop(identity, None)
            keep = self._sections_for(self.spatial_paths.get(identity, (robot.pose,)))
            previous = getattr(self, '_native_previous_paths', {})
            if identity in previous:
                previous[identity] = [(expires, path) for expires, path in previous[identity]
                                      if expires > now]
                for _, path in previous[identity]:
                    keep |= self._sections_for(path)
            keep |= {section.id for section in self.map.critical_sections
                     if Zone(section.id, section.rect).contains(
                            robot.pose, self.spatial_radius)}
            for section, owner in tuple(self.section_holders.items()):
                if owner == identity and section not in keep:
                    del self.section_holders[section]
        pending = sorted(self.routes, key=lambda identity: self.robots[identity].sequence)
        if self.map.spatial.get('factory_coordination'):
            from warehouse_udp_bridge.factory.traffic.yielding import priority_order
            pending = priority_order(self, pending, now)
        for identity in pending:
            robot, route = self.robots[identity], self.routes[identity]
            if robot.state == 'stopping':
                continue
            if stale or robot.unsafe:
                robot.unsafe = True
                robot.blockers = tuple(sorted(stale))
                robot.reason = 'stale_fleet' if stale else 'route_deviation'
                continue
            if identity in self._spatial_paused:
                robot.reason = 'stopping_for_replan'
                continue
            # Cửa sổ tính từ pose thực, không giữ trước toàn bộ tuyến tới đích.
            _, projected, fraction = self._remaining(
                identity, max(robot.progress, robot.authorized))
            next_index = min(projected + 1, len(route.points) - 1)
            arc = -fraction * traffic_spatial_distance(route.points[projected], route.points[next_index])
            horizon = projected
            while horizon < len(route.points) - 1:
                step = traffic_spatial_distance(route.points[horizon], route.points[horizon + 1])
                if arc + step > self.map.lookahead_distance and horizon > robot.progress:
                    break
                arc += step
                horizon += 1
            future = set()
            for candidate in range(max(robot.progress + 1, robot.authorized + 1), horizon + 1):
                endpoint = self._bundle_end(identity, candidate)
                path, _, _ = self._remaining(identity, endpoint)
                if path is None:
                    break
                blockers = self._spatial_blockers(identity, path, now)
                if blockers:
                    future = blockers
                    robot.pending_resources = self.map._resources(path, self.spatial_radius)
                    break
                from warehouse_udp_bridge.factory.traffic.geometry import clipped
                self.spatial_paths[identity] = clipped(self, identity, path, now)
                for section in self._sections_for(path):
                    self.section_holders[section] = identity
                robot.authorized = max(robot.authorized, endpoint)
            if (identity in getattr(self, '_continuous_waiting', ())
                    and robot.stopped and robot.active is None and future
                    and robot.authorized < len(route.points)-1):
                prefix_path, _, _ = self._remaining(identity, robot.authorized)
                length = sum(traffic_spatial_distance(a, b) for a, b in _pairs(prefix_path))
                minimum = (self.departure_distance()
                           if self.map.spatial.get('native_navigation') else .25)
                if length < minimum:
                    # Chỉ robot đã terminal + có bằng chứng dừng mới vào tập
                    # này. Bỏ mẩu quyền chưa đủ để đi tiếp, giữ thân thật và
                    # khóa vùng đang chiếm; peer có thể đi qua phần vừa nhả.
                    self.spatial_paths[identity] = (robot.pose,)
                    robot.authorized = robot.progress
                    occupied = {section.id for section in self.map.critical_sections
                                if Zone(section.id, section.rect).contains(
                                    robot.pose, self.spatial_radius)}
                    for section, owner in tuple(self.section_holders.items()):
                        if owner == identity and section not in occupied:
                            del self.section_holders[section]
            prefix = robot.authorized > robot.progress or robot.active is not None
            robot.state = 'granted' if prefix else 'queued'
            current = self.spatial_paths.get(identity, (robot.pose,))
            intruders = self._spatial_blockers(identity, current, now, include_reservations=False)
            robot.unsafe = bool(intruders)
            robot.blockers = tuple(sorted(intruders or future))
            robot.reason = (
                'route_occupied' if intruders else 'waiting_for_region' if future else '')
            if (self.map.spatial.get('native_navigation') and robot.blockers
                    and all(self.parked(peer, now) for peer in robot.blockers)):
                robot.reason = 'parked_robot_blocking'
            if not prefix:
                if robot.waiting_since is None:
                    robot.waiting_since = now
                if now - robot.waiting_since >= self.blocked_timeout:
                    robot.reason = 'waiting_too_long'
            else:
                robot.waiting_since = None
        # holders chỉ để tương thích hiển thị zones; an toàn dùng spatial_paths.
        # Một zone lớn có thể chứa hai dải riêng; không dùng owner này để khóa đường.
        self.holders = {}
        for identity in pending:
            for resource in self.reserved_resources(identity):
                self.holders.setdefault(resource, identity)
        if not stale:
            for group in self.wait_cycles():
                for member in group:
                    self.robots[member].deadlock = True
                    self.robots[member].reason = 'deadlock_waiting'
        return {identity: self.status(identity, now) for identity in self.robots}

    def _route_direction(self, identity):
        robot, route = self._robot(identity), self.routes.get(identity)
        if route is None or robot.pose is None:
            return None
        for point in route.points[min(robot.progress + 1, len(route.points) - 1):]:
            distance = traffic_spatial_distance(robot.pose, point)
            if distance > 0.15:
                return ((point[0] - robot.pose[0]) / distance,
                        (point[1] - robot.pose[1]) / distance)
        return None

    def _passing_direction(self, first, second):
        # Ưu tiên hướng tuyến Nav2 như trước. Khi planner đã uốn tuyến vòng
        # qua peer, tiếp tuyến đầu có thể chéo dù hai nhiệm vụ đối đầu cùng
        # lối; khi đó xét thêm ý định của HAI đích, không đổi hướng recovery.
        a, b = self._robot(first), self._robot(second)
        if a.pose is None or b.pose is None:
            return None
        delta = (b.pose[0] - a.pose[0], b.pose[1] - a.pose[1])
        distance = traffic_spatial_distance(a.pose, b.pose)
        if distance < 1e-9 or distance > self.map.spatial['headon_distance']:
            return None
        u, v = self._route_direction(first), self._route_direction(second)
        if u is not None and v is not None:
            along = delta[0] * u[0] + delta[1] * u[1]
            lateral = abs(delta[0] * u[1] - delta[1] * u[0])
            if (u[0] * v[0] + u[1] * v[1] < -.75 and along > 0 and
                    lateral < 2 * self.spatial_radius):
                return u
        axis = (delta[0] / distance, delta[1] / distance)
        tail = self.spatial_radius + self.map.spatial['holding_clearance']
        for identity, sign in ((first, 1), (second, -1)):
            route = self.routes.get(identity)
            if route is None:
                return None
            pose = self._robot(identity).pose
            target = (route.target[0] - pose[0], route.target[1] - pose[1])
            along = sign * (target[0] * axis[0] + target[1] * axis[1])
            lateral = abs(target[0] * axis[1] - target[1] * axis[0])
            # Cả hai đích phải ở qua vị trí peer đủ khoảng thoát và gần cùng
            # trục. Hai tuyến cắt nhau ở ngã tư không thỏa cả hai điều kiện.
            if along < distance + tail or lateral > self.spatial_radius:
                return None
        # Trục chỉ cho phép THỬ đường tránh; static map, peer thứ ba, mutex
        # và dải quét vẫn phải được kiểm chứng trong propose_passing.
        return axis

    def head_on_pairs(self, now=None):
        """Dự báo đối đầu từ tuyến, không chỉ dựa vào góc quay hiện tại khi robot dừng."""
        now = time.monotonic() if now is None else now
        identities = sorted(self.routes)
        result = []
        if any(not self._fresh(robot, now) for robot in self.robots.values()):
            return result
        for index, first in enumerate(identities):
            if self._robot(first).state == 'stopping':
                continue
            for second in identities[index + 1:]:
                if self._robot(second).state == 'stopping':
                    continue
                from warehouse_udp_bridge.factory.traffic.geometry import candidate
                # Tiếp tuyến đầu có thể quay ngược vài mm vì snap Nav2;
                # heading/ý định cùng chiều mới phải được xét trước đối đầu.
                if candidate(self, first, second, now) is not None:
                    continue
                if self._passing_direction(first, second) is not None:
                    result.append((first, second))
        return result

    def propose_passing(self, robot_a, robot_b, now=None):
        """Đề xuất tránh phải; adapter phải dừng/hủy chặng trước replace_routes."""
        from warehouse_udp_bridge.factory.traffic.validation import TrafficError
        now = time.monotonic() if now is None else now
        pair = tuple(sorted((robot_a, robot_b)))
        if pair not in self.head_on_pairs(now):
            return None
        if any(
                identity in self._spatial_maneuvers and
                self._spatial_maneuvers[identity][1] == 'keep_right' for identity in pair):
            return None  # Không đổi bên khi một lần vượt vẫn đang thực hiện.
        first, second = pair
        a, b = self._robot(first), self._robot(second)
        direction = self._passing_direction(first, second)
        right = (direction[1], -direction[0])
        distance = traffic_spatial_distance(a.pose, b.pose)
        if distance <= 2 * self.spatial_radius + 0.35:
            return None  # Quá sát: cần lùi có kiểm chứng, không bẻ lái ép qua.
        preferred_lead = min(0.50, distance / 4)
        tail = self.spatial_radius + self.map.spatial['holding_clearance']
        preferred = self.map.spatial['passing_offset']
        maximum = self.map.spatial['passing_max_offset']
        # Thử hai độ lệch bằng nhau trước để giữ hành vi đã kiểm chứng.
        symmetric = [(preferred + index * .05,) * 2
                     for index in range(math.floor((maximum - preferred + 1e-9) / .05) + 1)]
        offsets = sorted({preferred, maximum} | {
            round(index * .05, 10) for index in range(1, math.floor(maximum / .05) + 1)})
        # Lối thực tế không đối xứng: một bên có thể né ít hơn, bên kia né nhiều
        # hơn. Cả hai vẫn sang phải, tổng khoảng tách phải giữ nguyên biên thân.
        asymmetric = [(left, right) for left in offsets for right in offsets
                      if abs(left - right) > 1e-9 and
                      left + right > 2 * self.spatial_radius + .025]
        asymmetric.sort(key=lambda pair: (
            abs(pair[0] - preferred) + abs(pair[1] - preferred),
            max(abs(pair[0] - preferred), abs(pair[1] - preferred)), pair))
        # Cache hình học trong lần đề xuất này, tránh kiểm tra map lặp lại cho
        # cùng robot/độ lệch khi thử nhiều cách phân bổ khoảng trống.
        checked_routes = {}
        # Khoảng nối ngắn hơn tránh kéo merge vượt qua đích gần trạm sạc.
        # Giữ nguyên tail, bán kính và mọi kiểm tra cặp; chỉ thử hữu hạn.
        leads = dict.fromkeys((preferred_lead, min(preferred_lead, .20),
                               min(preferred_lead, .10)))
        for lead in leads:
            for first_offset, second_offset in symmetric + asymmetric:
                routes = {}
                good = True
                for identity, other, sign in ((first, second, 1), (second, first, -1)):
                    offset = first_offset if identity == first else second_offset
                    cache_key = (identity, offset, lead)
                    if cache_key in checked_routes:
                        route = checked_routes[cache_key]
                        if route is None:
                            good = False
                            break
                        routes[identity] = route
                        continue
                    checked_routes[cache_key] = None
                    start, peer = self._robot(identity).pose, self._robot(other).pose
                    forward = (direction[0] * sign, direction[1] * sign)
                    normal = (right[0] * sign, right[1] * sign)
                    entry = (start[0] + forward[0] * lead + normal[0] * offset,
                             start[1] + forward[1] * lead + normal[1] * offset)
                    passed = (peer[0] + forward[0] * tail + normal[0] * offset,
                              peer[1] + forward[1] * tail + normal[1] * offset)
                    merge = (passed[0] + forward[0] * lead - normal[0] * offset,
                             passed[1] + forward[1] * lead - normal[1] * offset)
                    synthetic = (start, entry, passed, merge)
                    # Đoạn tránh tự dựng phải giữ cùng clearance với global
                    # planner. Phần đuôi Nav2 kế thừa vẫn dùng hợp đồng hiện có;
                    # không tự đẩy một điểm mới vào sát tường hơn footprint.
                    if any(not self.map.navigation_segment_clear(a, b) or
                           not self.map.occupancy.segment_clear(a, b, self.map.maneuver_radius)
                           for a, b in _pairs(synthetic)):
                        good = False
                        break
                    original = self.routes[identity]
                    # Giữ toàn bộ đích cuối; chọn điểm nối phía sau đối phương.
                    candidates = [i for i in range(
                                  self._robot(identity).progress + 1, len(original.points))
                                  if ((original.points[i][0] - merge[0]) * forward[0] +
                                      (original.points[i][1] - merge[1]) * forward[1]) >= -0.03]
                    if not candidates:
                        good = False
                        break
                    reconnect = min(candidates, key=lambda i: traffic_spatial_distance(original.points[i], merge))
                    raw = (start, entry, passed, merge) + original.points[reconnect:]
                    try:
                        route = self.map.route_from_polyline(
                            raw, start=start, target=original.target)
                    except TrafficError:
                        good = False
                        break
                    # Robot thứ ba được xem như đứng yên; thêm dải đã được cấp của nó.
                    if self._spatial_blockers(identity, route.points, now, excluded=set(pair)):
                        good = False
                        break
                    routes[identity] = route
                    checked_routes[cache_key] = route
                if good:
                    # Entry/exit cùng chạy không được cắt nhau; hai làn giữa phải tách đủ.
                    entries = [(self._robot(identity).pose, routes[identity].points[1])
                               for identity in pair]
                    # Kiểm tra thời gian danh định; prefix thực bảo vệ khi tốc độ khác nhau.
                    if (not paths_conflict(entries[0], entries[1], 2 * self.spatial_radius) and
                            self._paired_traversal_clear(
                                routes[first].points, routes[second].points)):
                        identity = self._passing_cache.get(pair, {}).get('id', uuid.uuid4().hex)
                        proposal = {'id': identity, 'kind': 'keep_right', 'routes': routes,
                                    'offset': max(first_offset, second_offset), 'robots': pair,
                                    'offsets': {first: first_offset, second: second_offset},
                                    'origins': {identity: self._robot(identity).pose
                                                for identity in pair},
                                    'directions': {first: direction,
                                                   second: (-direction[0], -direction[1])}}
                        self._passing_cache[pair] = proposal
                        return proposal
        return None

    def _release_completed_passing(self):
        # Giữ cùng một quyết định tránh đến khi CẢ HAI thân đã vượt vị trí ban đầu
        # của đối phương; sau đó cho phép xử lý một cuộc gặp mới trên cùng chuyến.
        for pair, proposal in tuple(self._passing_cache.items()):
            active = [identity for identity in pair if
                      self._spatial_maneuvers.get(identity) == (proposal['id'], 'keep_right')]
            if not active:
                self._passing_cache.pop(pair, None)
                continue
            passed = True
            for identity in active:
                peer = pair[1] if identity == pair[0] else pair[0]
                direction = proposal['directions'][identity]
                pose, origin = self._robot(identity).pose, proposal['origins'][peer]
                along = (pose[0] - origin[0]) * direction[0] + (pose[1] - origin[1]) * direction[1]
                passed &= along > self.spatial_radius
            if passed:
                for identity in pair:
                    self._spatial_maneuvers.pop(identity, None)
                self._passing_cache.pop(pair, None)

    def _paired_traversal_clear(self, first, second):
        # Đây chỉ là kiểm tra đề xuất. An toàn runtime vẫn xét mọi prefix được giữ.
        def position(points, distance):
            for a, b in zip(points, points[1:]):
                length = traffic_spatial_distance(a, b)
                if distance <= length:
                    fraction = 0 if length < 1e-12 else distance / length
                    return (a[0] + (b[0] - a[0]) * fraction,
                            a[1] + (b[1] - a[1]) * fraction)
                distance -= length
            return points[-1]
        maximum = max(sum(traffic_spatial_distance(a, b) for a, b in zip(points, points[1:]))
                      for points in (first, second))
        count = max(1, math.ceil(maximum / 0.025))
        # Tăng biên nửa bước lấy mẫu để không bỏ sót va chạm giữa hai lần đo.
        return all(traffic_spatial_distance(position(first, maximum * i / count),
                             position(second, maximum * i / count)) >
                   2 * self.spatial_radius + maximum / count
                   for i in range(count + 1))

    def propose_recovery(self, robot_id, now=None):
        """Tìm chặng lùi/né có giới hạn; không tạo teleport và không đổi đích SCADA."""
        from warehouse_udp_bridge.factory.traffic.validation import TrafficError
        now = time.monotonic() if now is None else now
        robot = self._robot(robot_id)
        if (self.map.policy != 'spatial_horizon' or not self._fresh(robot, now) or
                not robot.stopped or robot_id not in self.routes or
                any(not self._fresh(peer, now) for peer in self.robots.values())):
            return None
        if self._recovery_attempts.get(robot_id, 0) >= self.map.spatial['max_recovery_attempts']:
            return None
        if (now - self._recovery_last.get(robot_id, -math.inf) <
                self.map.spatial['recovery_cooldown']):
            return None
        direction = self._route_direction(robot_id)
        if direction is None:
            return None
        # Điểm nhường phải tránh cả phần tuyến peer CHƯA xin quyền. Nếu chỉ
        # tránh prefix hiện tại, robot có thể đứng chắn đoạn tiếp theo rồi hai
        # bên cùng đợi nhau: peer đợi đường trống, robot nhường đợi peer đi xa.
        peer_futures = []
        for peer, route in self.routes.items():
            if peer == robot_id:
                continue
            remaining, _, _ = self._remaining(peer, len(route.points) - 1)
            if remaining is None:
                return None  # Không suy đoán tuyến còn lại khi pose lệch quá xa.
            peer_futures.append(remaining)
        backwards = math.atan2(-direction[1], -direction[0])
        distances = (0.45, 0.65, self.map.spatial['recovery_search_radius'])
        turns = (0,) + tuple(sign * index * math.pi / 12
                             for index in range(1, 7) for sign in (-1, 1))
        candidates = []
        for distance in distances:
            for turn in turns:
                angle = backwards + turn
                point = (robot.pose[0] + distance * math.cos(angle),
                         robot.pose[1] + distance * math.sin(angle))
                # Điểm nhường phải nằm ngoài giao lộ/lối thoát, kể cả biên thân.
                if not self.recovery_target_clear(robot_id, point):
                    continue
                if any(paths_conflict(
                        (point,), future, self.map.spatial.get(
                            'recovery_path_clearance', 2*self.spatial_radius) + 1e-9)
                        for future in peer_futures):
                    continue
                try:
                    route = self.map.route_from_polyline((robot.pose, point))
                except TrafficError:
                    continue
                # Đích hốc phải rộng hơn hợp đồng đi bình thường, để điểm
                # cuối Nav2 snap sang tâm ô vẫn còn đủ biên tường cho controller.
                if not self.map.occupancy.valid(route.target, self.map.maneuver_radius):
                    continue
                if any(not self.map.navigation_segment_clear(a, b)
                       for a, b in _pairs(route.points)):
                    continue
                if not self._spatial_blockers(robot_id, route.points, now):
                    candidates.append(route)
        self._recovery_last[robot_id] = now
        if not candidates:
            return None
        self._recovery_attempts[robot_id] = self._recovery_attempts.get(robot_id, 0) + 1
        return min(candidates, key=lambda route: route.length)

    def choose_safe_waitpoint(self, robot_id, now=None):
        route = self.propose_recovery(robot_id, now)
        return None if route is None else route.target

# 3. Liên kết nội bộ sau định nghĩa để tránh vòng import.
from warehouse_udp_bridge.factory.traffic.geometry import _pairs
from warehouse_udp_bridge.factory.traffic.geometry import paths_conflict
from warehouse_udp_bridge.factory.traffic.geometry import _distance as traffic_spatial_distance
