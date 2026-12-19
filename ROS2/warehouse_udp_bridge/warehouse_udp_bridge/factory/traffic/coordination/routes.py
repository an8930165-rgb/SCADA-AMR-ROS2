"""Trạng thái tuyến và quyền, theo dõi pose và thay tuyến có kiểm tra."""

# CÁCH ĐỌC CHO NGƯỜI MỚI
# 1. Đọc lớp/hàm chính để biết đầu vào và trạng thái được lưu.
# 2. Đọc các callback/tick để theo dõi dữ liệu và quyết định.
# 3. Đọc nhánh chờ/lỗi cuối cùng; tọa độ dùng mét, góc ROS dùng radian.

# 1. Phụ thuộc và kiểu dữ liệu.
from warehouse_udp_bridge.factory.traffic.coordination.conflicts import ConflictChecks
import math
import time

# 2. Luồng xử lý và các khối chức năng.
class SpatialTrafficMixin(ConflictChecks):
    'Các helper riêng; hai chính sách cũ vẫn giữ nguyên thuật toán.'

    @property
    def navigation_radius(self):
        """Bán kính tránh tường thống nhất với footprint của planner fleet."""
        if self.policy == 'spatial_horizon':
            # Local/global dùng thân điều hướng + biên tường; phong bì peer
            # lớn hơn vẫn được giữ riêng trong spatial_radius của coordinator.
            return self.navigation_robot_radius + self.spatial['wall_margin']
        return self.robot_radius

    @property
    def nav2_inscribed_radius(self):
        """Ngưỡng sinh ô cost 253, tách khỏi đĩa kiểm khoảng hở tới tường."""
        if self.policy == 'spatial_horizon':
            # Fleet launch sinh footprint tròn từ đúng hai tham số này.
            # Giữ đĩa navigation_radius để kiểm thân; chỉ mask dùng bán kính
            # nội tiếp thật, tránh đánh dấu nhầm ô cost mềm 246 thành ô cấm.
            return _nav2_circle_inscribed_radius(
                self.navigation_robot_radius, self.spatial['wall_margin'])
        return self.navigation_radius

    @property
    def maneuver_radius(self):
        # Điểm nhường/đoạn tránh tự tạo giữ thêm một ô cho sai số snap của
        # planner. Điểm bắt đầu có thể sát hơn vì robot đang cần thoát ra.
        return self.navigation_radius + self.occupancy.resolution

    def navigation_segment_clear(self, start, end):
        # Đĩa vật lý + biên tường kiểm theo hình vuông ô PGM. Mask inflation
        # lại kiểm theo khoảng cách tâm ô như Nav2: hai phép kiểm bổ sung nhau.
        # Bán kính nội tiếp của footprint đa giác Nav2 khác thân+biên tường;
        # không dùng tổng này để dựng lại mask và chặn nhầm chi phí mềm.
        radius = self.navigation_radius
        return (self.occupancy.segment_clear(start, end, radius) and
                self.occupancy.inflation_clear(start, end, self.nav2_inscribed_radius))

    def configure_spatial(self, values):
        from warehouse_udp_bridge.factory.traffic.validation import TrafficError
        from warehouse_udp_bridge.factory.traffic.validation import _positive
        if not isinstance(values, dict):
            raise TrafficError('spatial_horizon must be a mapping')
        defaults = {
            'safety_margin': 0.06, 'wall_margin': 0.05,
            'corner_rounding_distance': 0.30,
            'path_tolerance': 0.06, 'headon_distance': 2.8,
            'passing_offset': 0.40, 'passing_max_offset': 0.70,
            'holding_clearance': 0.25, 'recovery_search_radius': 0.9,
            'recovery_cooldown': 5.0, 'max_recovery_attempts': 2,
            'normal_path_deviation': 0.30, 'passing_path_deviation': 0.12,
            'progress_timeout': 20.0,
            # Cùng ngưỡng với controller, planner và kiểm kết quả cuối ở bridge.
            'arrival_xy_tolerance': 0.05, 'arrival_yaw_tolerance': 0.05,
            'replan_wait': 10.0, 'yield_replan_wait': 15.0,
            'yield_min_wait': 5.0, 'traffic_hold_delay': 1.0,
            'recovery_wait_timeout': 60.0, 'recovery_search_max_radius': 2.0}
        continuous = values.get('continuous_tracking', False)
        if type(continuous) is not bool:
            raise TrafficError('continuous_tracking must be a boolean')
        native = values.get('native_navigation', False)
        if type(native) is not bool or native and not continuous:
            raise TrafficError('native_navigation requires continuous_tracking=true')
        self.spatial = {'continuous_tracking': continuous, 'native_navigation': native}
        stationary = values.get('stationary_yield', False)
        if type(stationary) is not bool or stationary and not native:
            raise TrafficError('stationary_yield requires native_navigation=true')
        self.spatial['stationary_yield'] = stationary
        factory = values.get('factory_coordination', False)
        if type(factory) is not bool or factory and not (native and stationary):
            raise TrafficError('factory_coordination requires native stationary_yield')
        self.spatial['factory_coordination'] = factory
        simple = values.get('simple_traffic', False)
        if type(simple) is not bool or simple and not factory:
            raise TrafficError('simple_traffic requires factory_coordination')
        self.spatial['simple_traffic'] = simple
        from warehouse_udp_bridge.factory.traffic.geometry import settings as flow_settings
        try:
            self.spatial['same_direction'] = flow_settings(
                values.get('same_direction', {}), 2*(self.robot_radius+values.get('safety_margin', .06)))
        except (ValueError, TypeError) as error:
            raise TrafficError(str(error)) from error
        for name, default in (('yield_detection_distance', 2.0), ('yield_conflict_delay', .4)):
            self.spatial[name] = _positive(values.get(name, default), name)
        from warehouse_udp_bridge.factory.traffic.recovery.backup import settings
        self.spatial['native_backup'] = settings(values.get('native_backup', {}))
        for name, default in defaults.items():
            self.spatial[name] = _positive(values.get(name, default), name)
        # Vòng chờ đã được xác nhận dừng được phép xử lý nhanh hơn chờ replan
        # thông thường. Cấu hình cũ vẫn giữ đúng thời gian chờ cũ.
        self.spatial['deadlock_wait'] = _positive(
            values.get('deadlock_wait', self.spatial['replan_wait']), 'deadlock_wait')
        self.spatial['yield_recheck_wait'] = _positive(
            values.get('yield_recheck_wait', self.spatial['yield_min_wait']), 'yield_recheck_wait')
        # Khoảng cách từ TÂM điểm đỗ nhường tới đường còn lại của peer.
        # Mặc định giữ nguyên 2 bán kính quyền của các cấu hình cũ. Nhà máy
        # rộng có thể yêu cầu hốc xa hơn để chừa sai số tới đích của Nav2.
        if 'recovery_path_clearance' in values:
            minimum = 2*(self.robot_radius+self.spatial['safety_margin'])
            self.spatial['recovery_path_clearance'] = _positive(
                values['recovery_path_clearance'], 'recovery_path_clearance')
            if self.spatial['recovery_path_clearance'] < minimum:
                raise TrafficError('recovery_path_clearance is below reservation separation')
        attempts = self.spatial['max_recovery_attempts']
        if attempts != int(attempts) or attempts > 10:
            raise TrafficError('max_recovery_attempts must be an integer 1..10')
        if self.spatial['passing_offset'] > self.spatial['passing_max_offset']:
            raise TrafficError('passing_offset exceeds passing_max_offset')
        # Biên cho bám đường không được lớn hơn biên đã dùng khi giữ chỗ.
        if self.spatial['path_tolerance'] > self.spatial['safety_margin']:
            raise TrafficError('path_tolerance exceeds safety_margin')
        if (self.spatial['traffic_hold_delay'] >= self.spatial['replan_wait'] or
                self.spatial['deadlock_wait'] >= self.spatial['recovery_wait_timeout'] or
                self.spatial['yield_recheck_wait'] >= self.spatial['recovery_wait_timeout'] or
                self.spatial['replan_wait'] > self.spatial['yield_replan_wait'] or
                self.spatial['yield_replan_wait'] >= self.spatial['recovery_wait_timeout'] or
                self.spatial['recovery_search_radius'] >
                self.spatial['recovery_search_max_radius']):
            raise TrafficError('Invalid traffic wait/search limits')

    def route_from_polyline(self, points, start=None, target=None, occupied=(),
                            escape_start=None, nav2_owned=False):
        """Kiểm tra tuyến Nav2 rồi chia chặng; không chuyển qua graph waypoint."""
        from warehouse_udp_bridge.factory.traffic.validation import Route
        from warehouse_udp_bridge.factory.traffic.validation import TrafficError
        from warehouse_udp_bridge.factory.traffic.validation import _point
        from warehouse_udp_bridge.factory.traffic.validation import _point_segment_distance
        rows = [_point(point) for point in points]
        if not rows:
            raise TrafficError('Nav2 path is empty')
        if start is not None:
            start = _point(start)
            if traffic_spatial_distance(start, rows[0]) > 0.25:
                raise TrafficError('Nav2 path start does not match robot pose')
            if traffic_spatial_distance(start, rows[0]) > 1e-8:
                rows.insert(0, start)
        if target is not None:
            target = _point(target)
            if traffic_spatial_distance(target, rows[-1]) > 0.25:
                raise TrafficError('Nav2 path does not reach requested target')
            if traffic_spatial_distance(target, rows[-1]) > 1e-8:
                rows.append(target)
        # Nav2 đã kiểm map/lidar/footprint tại planner; coordinator chỉ kiểm
        # hình học quyền. Các tuyến tự tạo để né/nhường vẫn kiểm PGM như cũ.
        native = nav2_owned and self.spatial.get('native_navigation', False)
        radius = self.navigation_radius
        area = getattr(self, 'operating_area', None)
        if area is not None and any(not area.segment_clear(a, b, radius) for a, b in _pairs(rows)):
            raise TrafficError('Nav2 path leaves permitted operating floor')
        # Giảm thân tránh tường không giảm khoảng cách tới peer đã được bảo vệ.
        peer_envelope = self.robot_radius + (
            self.spatial['wall_margin'] if self.policy == 'spatial_horizon' else 0)
        escaping = escape_start is not None
        if escaping:
            from warehouse_udp_bridge.factory.traffic.geometry import padding_escape_validate as validate
            validate(self, rows, _point(escape_start))
        if not native and not escaping and any(
                not self.occupancy.valid(point, radius) for point in rows):
            raise TrafficError('Nav2 path touches static obstacle or map boundary')
        peers = []
        for row in occupied:
            point = _point(row[:2])
            peer_radius = self.robot_radius if len(row) == 2 else float(row[2])
            if not math.isfinite(peer_radius) or peer_radius <= 0:
                raise TrafficError('Invalid peer radius')
            peers.append((point, peer_radius))
        if any((not native and not escaping and not self.occupancy.segment_clear(a, b, radius)) or
               any(_point_segment_distance(p, a, b) <= peer_envelope + r
                   for p, r in peers) for a, b in _pairs(rows)):
            raise TrafficError('Nav2 path crosses unavailable space')
        # Gộp điểm thẳng hàng trước khi chia chặng; Nav2 thường xuất nhiều điểm sát nhau.
        compact = []
        for point in rows:
            if compact and traffic_spatial_distance(compact[-1], point) < 1e-8:
                continue
            while len(compact) >= 2 and _projection(compact[-1], compact[-2], point) < 1e-8:
                compact.pop()
            compact.append(point)
        dense = [compact[0]]
        length = 0.0
        for a, b in zip(compact, compact[1:]):
            distance = traffic_spatial_distance(a, b)
            length += distance
            steps = max(1, math.ceil(distance / self.max_leg_length))
            dense.extend((a[0] + (b[0] - a[0]) * i / steps,
                          a[1] + (b[1] - a[1]) * i / steps)
                         for i in range(1, steps + 1))
        if len(dense) > 1024:
            raise TrafficError('Nav2 route exceeds 1024 constrained legs')
        resources = self._resources(dense, self.robot_radius + self.reservation_margin)
        if not resources:
            raise TrafficError('Nav2 route is outside configured traffic regions')
        return Route(tuple(dense), resources, length, escape_start=escape_start,
                     nav2_owned=bool(native))

    def _init_spatial(self):
        self.spatial_paths = {}
        self._spatial_adopted = {}
        self._spatial_paused = {}
        self._spatial_yaws = {}
        self._spatial_maneuvers = {}
        self._passing_cache = {}
        self._recovery_attempts = {}
        self._recovery_last = {}
        self._yield_waiters = {}
        self._operator_active = set()

    def wait_cycles(self):
        """Tìm vòng chờ cả khi robot đã giữ prefix, không chỉ khi state=queued."""
        graph = {key: set(robot.blockers) & self.routes.keys()
                 for key, robot in self.robots.items() if key in self.routes
                 and robot.state != 'stopping' and (robot.unsafe or robot.state == 'queued')}
        # Xe trước không chờ dải đặt trước của xe sau khi cùng chiều và
        # còn khoảng cách thân an toàn; giữ cạnh xe sau -> xe trước để bám.
        from warehouse_udp_bridge.factory.traffic.geometry import candidate
        for key, blockers in graph.items():
            for peer in tuple(blockers):
                row = candidate(self, key, peer, time.monotonic() if not hasattr(self, '_flow_tick_at') else self._flow_tick_at)
                if row is not None and row['role'] == 'leader':
                    blockers.discard(peer)
        groups = set()
        for origin in graph:
            reachable, pending = set(), [origin]
            while pending:
                key = pending.pop()
                if key in reachable:
                    continue
                reachable.add(key)
                pending.extend(graph.get(key, ()))
            group = {origin}
            for other in reachable - {origin}:
                seen, pending = set(), [other]
                while pending:
                    key = pending.pop()
                    if key in seen:
                        continue
                    seen.add(key)
                    pending.extend(graph.get(key, ()))
                if origin in seen:
                    group.add(other)
            if len(group) > 1:
                groups.add(tuple(sorted(group)))
        return tuple(sorted(groups))

    def trim_stopped_reservations(self, identities, now):
        """Thu quyền xa sau terminal + mẫu odom dừng mới; giữ toàn bộ thân thật."""
        from warehouse_udp_bridge.factory.traffic.validation import TrafficError
        from warehouse_udp_bridge.factory.traffic.validation import Zone
        for key in identities:
            robot = self._robot(key)
            baseline = self._spatial_paused.get(key)
            if (baseline is None or not self._fresh(robot, now) or not robot.stopped
                    or robot.active is not None or robot.version <= baseline):
                raise TrafficError('Cannot trim without terminal and new stopped proof')
        for key in identities:
            robot = self._robot(key)
            self.spatial_paths[key] = (robot.pose,)
            self._spatial_adopted.pop(key, None)
            occupied = {section.id for section in self.map.critical_sections
                        if Zone(section.id, section.rect).contains(
                            robot.pose, self.spatial_radius)}
            robot.entry_exempt = frozenset(occupied)
            for section, owner in tuple(self.section_holders.items()):
                if owner == key and section not in occupied:
                    del self.section_holders[section]

    def hold_yield_position(self, identity, now):
        """Giữ xe đã tới hốc bằng quyền điểm; giữ được bằng chứng dừng để đổi hốc."""
        from warehouse_udp_bridge.factory.traffic.validation import TrafficError
        robot = self._robot(identity)
        if (not self._fresh(robot, now) or not robot.stopped or robot.active is not None):
            raise TrafficError('Yield parking requires a fresh stopped robot')
        if identity in self.routes:
            # Quyền điểm đã được tạo ở tick trước; không thay một tuyến còn đang chạy.
            if identity not in self._spatial_paused or self.routes[identity].length > 1e-9:
                raise TrafficError('Yield parking cannot replace an active route')
            self.trim_stopped_reservations((identity,), now)
            return
        if robot.state != 'idle' or robot.version <= robot.stop_version:
            raise TrafficError('Yield parking requires terminal and a new stopped sample')
        self.routes[identity] = self.map.route_from_polyline((robot.pose, robot.pose))
        self.spatial_paths[identity] = (robot.pose,)
        # Dùng version tại terminal thật, không tự tăng version để giả mẫu odom mới.
        self._spatial_paused[identity] = robot.stop_version
        robot.progress = robot.authorized = 0
        robot.state = 'queued'

    def hold_recovery_position(self, identity, now):
        """Sau terminal và odom dừng mới, giữ thân thật thay cho tuyến chưa dùng."""
        from warehouse_udp_bridge.factory.traffic.validation import TrafficError
        if identity not in self.routes:
            self.hold_yield_position(identity, now)
            return
        robot = self._robot(identity)
        baseline = self._spatial_paused.get(identity)
        if (baseline is None or not self._fresh(robot, now) or not robot.stopped
                or robot.active is not None or robot.version <= baseline):
            raise TrafficError('Recovery hold requires terminal and new stopped proof')
        self.trim_stopped_reservations((identity,), now)
        self.routes[identity] = self.map.route_from_polyline((robot.pose, robot.pose))
        robot.progress = robot.authorized = 0
        robot.state, robot.unsafe = 'queued', False
        getattr(self, '_native_previous_paths', {}).pop(identity, None)

    def release_yield_position(self, identity, now):
        """Rời trạng thái đỗ nhường trước khi xin tiếp tuyến tới đích gốc."""
        from warehouse_udp_bridge.factory.traffic.validation import TrafficError
        robot = self._robot(identity)
        route = self.routes.get(identity)
        if (route is None or route.length > 1e-9 or identity not in self._spatial_paused
                or not self._fresh(robot, now) or not robot.stopped
                or robot.active is not None
                or robot.version <= self._spatial_paused[identity]):
            raise TrafficError('Cannot resume without a confirmed yield parking hold')
        self.routes.pop(identity)
        self._spatial_paused.pop(identity)
        self.spatial_paths.pop(identity, None)
        self._spatial_maneuvers.pop(identity, None)
        robot.state = 'idle'

    def protect_yield_departure(self, mover, waiters, now):
        """Chỉ một robot được rời vùng chung; các peer đã hủy goal và bị giữ dừng."""
        from warehouse_udp_bridge.factory.traffic.validation import TrafficError
        keys = (mover, *waiters)
        if any(key not in self._spatial_paused or not self._fresh(self._robot(key), now)
               or not self._robot(key).stopped or self._robot(key).active is not None
               or self._robot(key).version <= self._spatial_paused.get(key, math.inf)
               or self.spatial_paths.get(key) != (self._robot(key).pose,)
               for key in keys):
            raise TrafficError('Yield departure requires all participants stopped')
        self._yield_waiters[mover] = tuple(waiters)

    def _held_peer_stopped(self, mover, peer, now):
        robot = self._robot(peer)
        return (peer in self._yield_waiters.get(mover, ()) and
                peer in self._spatial_paused and self._fresh(robot, now)
                and robot.stopped and robot.active is None)

    def parked(self, identity, now):
        """Xe đỗ chỉ khi đã terminal và có odom mới xác nhận dừng; thiếu TF không tính."""
        robot = self._robot(identity)
        return (self._fresh(robot, now) and robot.stopped and robot.state == 'idle'
                and identity not in self.routes and identity not in self._spatial_paused
                and identity not in self._operator_active
                and robot.active is None)

    def stationary_peer(self, mover, peer, now):
        """Chỉ hạ biên đặt chỗ khi peer đã đỗ hoặc bị giữ dừng trong nhóm nhường."""
        return (self.map.spatial.get('native_navigation', False)
                and (self.parked(peer, now) or self._held_peer_stopped(mover, peer, now)))

    def blocking_details(self, identity, path, now):
        """Chẩn đoán tách thân thật, dải đặt trước và khóa khu vực; không cấp quyền."""
        from warehouse_udp_bridge.factory.traffic.validation import Zone
        details = []
        required = self._sections_for(path) if path else set()
        for peer, robot in self.robots.items():
            if peer == identity:
                continue
            if not self._fresh(robot, now):
                details.append(dict(robot=peer, kind='stale_pose'))
                continue
            if paths_conflict(path, (robot.pose,), self.spatial_radius+self.map.robot_radius):
                details.append(dict(robot=peer, kind='body'))
            if paths_conflict(path, self.spatial_paths.get(peer, ()), 2*self.spatial_radius):
                details.append(dict(robot=peer, kind='reservation'))
            if self._held_peer_stopped(identity, peer, now):
                continue
            for section in self.map.critical_sections:
                if section.id in required and (
                        self.section_holders.get(section.id) == peer or
                        Zone(section.id, section.rect).contains(robot.pose, self.spatial_radius)):
                    details.append(dict(robot=peer, kind='section', section=section.id))
        return details

    def recovery_target_clear(self, identity, point):
        """Hốc phải rộng, nằm ngoài lối hẹp và ngoài phần tuyến peer chưa đi qua."""
        from warehouse_udp_bridge.factory.traffic.validation import Zone
        margin = self.spatial_radius + self.map.spatial['holding_clearance']
        if (not self.map.occupancy.valid(point, self.map.maneuver_radius) or
                any(Zone(s.id, s.rect).contains(point, margin)
                    for s in self.map.critical_sections)):
            return False
        for peer, route in self.routes.items():
            if peer == identity:
                continue
            remaining, _, _ = self._remaining(peer, len(route.points)-1)
            if remaining is None or paths_conflict(
                    (point,), remaining,
                    self.map.spatial.get('recovery_path_clearance', 2*self.spatial_radius)):
                return False
        return True

    def recovery_route_clear(self, identity, route, now):
        return (self.recovery_target_clear(identity, route.target) and
                all(self.map.navigation_segment_clear(a, b) for a, b in _pairs(route.points))
                and not self._spatial_blockers(identity, route.points, now))

    def begin_recovery_search(self, identity, now):
        from warehouse_udp_bridge.factory.traffic.recovery.detection import RecoverySearch
        search = RecoverySearch(self, identity, now)
        if (self._recovery_attempts.get(identity, 0) >=
                self.map.spatial['max_recovery_attempts']):
            search.done = True
        return search

    @property
    def spatial_radius(self):
        return self.map.robot_radius + self.map.spatial['safety_margin']

    def continuous_mark(self, robot_id):
        """Mốc cung theo đúng đối tượng route, tự đặt lại khi đổi tuyến."""
        if not hasattr(self, '_continuous_marks'):
            self._continuous_marks = {}
        route = self.routes.get(robot_id)
        mark = self._continuous_marks.get(robot_id)
        if mark is None or mark['route'] is not route:
            mark = dict(route=route, arc=0., version=-1, pose=self.robots[robot_id].pose)
            self._continuous_marks[robot_id] = mark
        return mark

    def track_continuous_progress(self, robot_id, now=None):
        """Giải phóng phần đã qua bằng pose mới, chỉ trong prefix đã cấp."""
        from warehouse_udp_bridge.factory.traffic.geometry import project_progress
        now = time.monotonic() if now is None else now
        robot, route = self._robot(robot_id), self.routes.get(robot_id)
        if (route is None or not self._fresh(robot, now)
                or robot_id in self._spatial_paused):
            return
        mark = self.continuous_mark(robot_id)
        if robot.version == mark['version']:
            return
        limit = sum(traffic_spatial_distance(a, b) for a, b in zip(
            route.points[:robot.authorized], route.points[1:robot.authorized+1]))
        movement = traffic_spatial_distance(robot.pose, mark['pose'])
        projected = project_progress(route.points, robot.pose, previous=mark['arc'],
                                     maximum=limit, step=max(.05, movement*2+.02))
        mark.update(version=robot.version, pose=robot.pose)
        # Tiến độ chỉ giúp nhả quyền, không ép controller bám đường 5 cm.
        # Nhảy pose quá 45 cm vẫn bị chặn; đường mới sẽ nối từ pose thật.
        tolerance = (.45 if self.map.spatial.get('native_navigation')
                     else self.map.spatial['path_tolerance'])
        if projected is None or projected[0] > tolerance:
            return
        mark['arc'] = max(mark['arc'], projected[1])
        distance, passed = 0., 0
        for index, (a, b) in enumerate(zip(route.points, route.points[1:]), 1):
            distance += traffic_spatial_distance(a, b)
            if distance > mark['arc']+1e-8:
                break
            passed = index
        # Đỉnh cuối vẫn chờ terminal đúng goal và pose thật; không hoàn tất
        # chuyến SCADA chỉ nhờ chiếu điểm lên đoạn cuối.
        robot.progress = max(robot.progress, min(passed, robot.authorized, len(route.points)-2))

    def confirm_continuous_goal(self, robot_id, now=None, *, xy_tolerance=None):
        """Kết quả Nav2 chỉ hợp lệ khi robot đã tới endpoint trong quyền thật."""
        from warehouse_udp_bridge.factory.traffic.validation import TrafficError
        now = time.monotonic() if now is None else now
        robot, route = self._robot(robot_id), self.routes.get(robot_id)
        tolerance = (self.map.spatial['arrival_xy_tolerance']
                     if xy_tolerance is None else xy_tolerance)
        # Chỉ waypoint truyền sai số riêng; không nới tham số map dùng chung.
        if xy_tolerance is not None and (
                type(tolerance) not in (int, float) or not math.isfinite(tolerance)
                or not 0 < tolerance <= .25):
            raise TrafficError('Invalid continuous endpoint tolerance')
        if (route is None or not self._fresh(robot, now)
                or robot_id in self._spatial_paused
                or robot.authorized != len(route.points)-1
                or traffic_spatial_distance(robot.pose, route.target) > tolerance):
            raise TrafficError('Continuous goal is not confirmed by pose/grant')
        robot.progress, robot.active = len(route.points)-1, None

    def reserved_resources(self, robot_id):
        if self.map.policy == 'spatial_horizon':
            path = self.spatial_paths.get(robot_id, ())
            return self.map._resources(path, self.spatial_radius) if path else frozenset()
        return frozenset(key for key, owner in self.holders.items() if owner == robot_id)

    def permit_path(self, robot_id, now=None):
        """Cổng vận tốc dùng hành lang hình học đã cấp, thay vì ô zone thô."""
        now = time.monotonic() if now is None else now
        if self.map.policy != 'spatial_horizon' or not self.is_permitted(robot_id, now):
            return None
        return {'points': tuple(self.spatial_paths.get(robot_id, ())),
                'radius': self.spatial_radius,
                'tolerance': self.map.spatial['path_tolerance'],
                'robot_radius': self.map.robot_radius}

    def departure_distance(self):
        # Biên dừng của goal liên tục là 18 cm. Đợi tối thiểu 45 cm trước
        # khi xuất phát để tránh gửi/hủy ngay; kho có lookahead nhỏ dùng
        # tối đa chính lookahead, không bắt buộc giữ trước toàn tuyến.
        return min(.45, self.map.lookahead_distance)

    def departure_ready(self, robot_id, now=None):
        """Chỉ gửi goal khi phần đường đầu đã được cấp đủ để đi tiếp."""
        now = time.monotonic() if now is None else now
        if not self.is_permitted(robot_id, now):
            return False
        robot, route = self._robot(robot_id), self.routes.get(robot_id)
        if route is None:
            return False
        from warehouse_udp_bridge.factory.traffic.geometry import peers
        following = any(p['role'] == 'follower' for p in peers(self, robot_id, now))
        if following:
            path = self.spatial_paths.get(robot_id, ())
            return sum(traffic_spatial_distance(a, b) for a, b in _pairs(path)) >= .10
        if not robot.blockers or robot.authorized == len(route.points)-1:
            return True  # Đích ở gần vẫn được đi và căn yaw như bình thường.
        path, _, _ = self._remaining(robot_id, robot.authorized)
        return (path is not None and sum(traffic_spatial_distance(a, b) for a, b in _pairs(path))
                >= self.departure_distance()-1e-9)

    def body_blocks_waiter(self, robot_id, now):
        """Phân biệt thân xe cản lối với phần đường chỉ mới đặt trước."""
        from warehouse_udp_bridge.factory.traffic.validation import Zone
        robot = self._robot(robot_id)
        if not self._fresh(robot, now) or not robot.stopped:
            return False
        for peer, route in self.routes.items():
            other = self._robot(peer)
            if (peer == robot_id or robot_id not in other.blockers
                    or not self._fresh(other, now) or self.is_permitted(peer, now)):
                continue
            # Xét phần đường kế tiếp peer đang xin, không xét mọi vị trí
            # trên tuyến xa để bắt robot đang đỗ an toàn phải đi nhường.
            endpoint = min(len(route.points)-1, max(other.progress+1, other.authorized+1))
            endpoint = self._bundle_end(peer, endpoint)
            path, _, _ = self._remaining(peer, endpoint)
            if path is None:
                continue
            if paths_conflict(path, (robot.pose,), self.spatial_radius+self.map.robot_radius):
                return True
            required = self._sections_for(path)
            if any(s.id in required and Zone(s.id, s.rect).contains(
                    robot.pose, self.spatial_radius) for s in self.map.critical_sections):
                return True
        return False

    def path_admissible(self, robot_id, points, now=None):
        """Đường Nav2 thật phải nằm trong dải đã cấp và tránh mọi robot khác."""
        from warehouse_udp_bridge.factory.traffic.validation import _point
        now = time.monotonic() if now is None else now
        allowed = self.permit_path(robot_id, now)
        if not allowed or not allowed['points']:
            return False
        try:
            rows = tuple(_point(point) for point in points)
        except (TypeError, ValueError):
            return False
        if not rows:
            return False
        for a, b in _pairs(rows):
            steps = max(1, math.ceil(traffic_spatial_distance(a, b) / 0.02))
            for index in range(steps + 1):
                point = (a[0] + (b[0] - a[0]) * index / steps,
                         a[1] + (b[1] - a[1]) * index / steps)
                if (min(_projection(point, c, d) for c, d in _pairs(allowed['points'])) >
                        allowed['tolerance'] + 1e-9):
                    return False
        # Đường thật đã nằm trong tube được giữ (thân + sai số bám đường).
        # Kiểm thân thật ở đây; cộng safety_margin lần nữa vào đường đã
        # lệch trong tube sẽ chặn oan một phép bám đường hợp lệ.
        return not self._spatial_blockers(
            robot_id, rows, now, include_reservations=True, own_radius=self.map.robot_radius)

    def adopted_remaining(self, robot_id, endpoint, original):
        # Giữ đường Nav2 đã kiểm tra trong suốt chặng đang chạy. Không quay về
        # đường cũ ở tick kế tiếp, vì như vậy cổng vận tốc sẽ dừng robot đột ngột.
        record = self._spatial_adopted.get(robot_id)
        robot = self._robot(robot_id)
        if not record or robot.active != record['active'] or endpoint < record['active']:
            return original
        points = record['points']
        best = None
        for index, (a, b) in enumerate(_pairs(points)):
            choice = (_projection(robot.pose, a, b), -index)
            if best is None or choice < best:
                best = choice
        index = -best[1]
        remaining = (robot.pose,) + points[index + 1:]
        active = record['active']
        tail = self.routes[robot_id].points[active + 1:endpoint + 1]
        return remaining + tail

    def adopt_path(self, robot_id, points, now=None):
        """Nhận đường Nav2 lệch vừa phải sau kiểm tra; thất bại không đổi khóa cũ."""
        from warehouse_udp_bridge.factory.traffic.validation import TrafficError
        from warehouse_udp_bridge.factory.traffic.validation import _point
        now = time.monotonic() if now is None else now
        robot = self._robot(robot_id)
        if (self.map.policy != 'spatial_horizon' or robot.active is None or
                robot_id in self._spatial_paused or not self.is_permitted(robot_id, now)):
            return False
        try:
            rows = tuple(_point(point) for point in points)
            if not rows or len(rows) > 4096:
                return False
            # Bỏ phần plan đã đi qua; nối pose thật vào phần phía trước bằng đoạn kiểm tra được.
            best = min((_projection(robot.pose, a, b), -index)
                       for index, (a, b) in enumerate(_pairs(rows)))
            if best[0] > 0.25:
                return False
            start_index = -best[1]
            if len(rows) > 1:
                rows = (robot.pose,) + rows[start_index + 1:]
            else:
                rows = (robot.pose,) + rows
            target = self.routes[robot_id].points[robot.active]
            checked = self.map.route_from_polyline(rows, start=robot.pose, target=target)
            route = self.routes[robot_id]
            original = route.points[max(0, robot.progress - 1):robot.active + 1]
            if not original:
                return False
            maneuver = self._spatial_maneuvers.get(robot_id, ('', ''))[1]
            limit = self.map.spatial['passing_path_deviation' if maneuver == 'keep_right'
                                     else 'normal_path_deviation']
            for a, b in _pairs(checked.points):
                count = max(1, math.ceil(traffic_spatial_distance(a, b) / 0.02))
                for index in range(count + 1):
                    point = (a[0] + (b[0] - a[0]) * index / count,
                             a[1] + (b[1] - a[1]) * index / count)
                    if min(_projection(point, c, d) for c, d in _pairs(original)) > limit:
                        return False
            tail = self.routes[robot_id].points[robot.active + 1:robot.authorized + 1]
            path = checked.points + tail
            if any(not self.map.occupancy.segment_clear(
                    a, b, self.map.navigation_radius)
                    for a, b in _pairs(path)):
                return False
            owned = {key for key, owner in self.section_holders.items() if owner == robot_id}
            if not self._sections_for(path) <= owned:
                return False
            if self._spatial_blockers(robot_id, path, now):
                return False
        except (TrafficError, ValueError, TypeError, IndexError):
            return False
        # Thay đổi chỉ sau khi TẤT CẢ kiểm tra đã thành công; active index không đổi.
        self._spatial_adopted[robot_id] = {'points': checked.points, 'active': robot.active}
        self.spatial_paths[robot_id] = path
        return True

    def pause_for_replan(self, robot_ids, now=None):
        """Giữ khóa cũ, ngắt quyền đi và ghi version trước khi adapter hủy goal."""
        from warehouse_udp_bridge.factory.traffic.validation import TrafficError
        if self.map.policy != 'spatial_horizon':
            raise TrafficError('Replanning requires spatial_horizon')
        for identity in robot_ids:
            robot = self._robot(identity)
            if identity not in self.routes or robot.state == 'stopping':
                raise TrafficError('Robot has no replaceable traffic mission')
        for identity in robot_ids:
            if identity not in self._spatial_paused:
                self._spatial_paused[identity] = self._robot(identity).version

    def clear_active_leg(self, robot_id, now=None):
        """Chỉ xóa chặng sau ACK hủy và mẫu dừng mới; adapter chịu trách nhiệm ACK."""
        from warehouse_udp_bridge.factory.traffic.validation import TrafficError
        now = time.monotonic() if now is None else now
        robot = self._robot(robot_id)
        baseline = self._spatial_paused.get(robot_id)
        if (baseline is None or not self._fresh(robot, now) or not robot.stopped or
                robot.version <= baseline):
            raise TrafficError('A new fresh stopped observation is required')
        robot.active = None

    def replace_routes(self, routes, now=None, maneuver_id='', kind='replan'):
        """Đổi tuyến nguyên tử sau dừng; token và thứ tự nhiệm vụ được giữ nguyên."""
        from warehouse_udp_bridge.factory.traffic.validation import TrafficError
        from warehouse_udp_bridge.factory.traffic.validation import Route
        now = time.monotonic() if now is None else now
        if not routes or self.map.policy != 'spatial_horizon':
            raise TrafficError('Expected spatial replacement routes')
        if any(not self._fresh(robot, now) for robot in self.robots.values()):
            raise TrafficError('Cannot replace routes with stale fleet data')
        trial = {}
        for identity, route in routes.items():
            robot = self._robot(identity)
            baseline = self._spatial_paused.get(identity)
            if (not isinstance(route, Route) or baseline is None or
                    not robot.stopped or robot.version <= baseline or robot.active is not None):
                raise TrafficError('Replacement requires stopped proof and cleared active leg')
            checked = self.map.route_from_polyline(
                route.points, start=robot.pose, escape_start=route.escape_start,
                nav2_owned=route.nav2_owned)
            if (checked.resources != route.resources or
                    traffic_spatial_distance(route.points[0], robot.pose) > 0.25):
                raise TrafficError('Replacement geometry/start is invalid')
            # Chỉ chặng đầu được đặt ngay. Phần xa sẽ xin tiếp khi robot đã tiến.
            trial[identity] = (robot.pose, route.points[min(1, len(route.points) - 1)])
        for identity, path in trial.items():
            # Replan đơn có thể nhận tuyến rồi CHỜ quyền như một chuyến mới.
            # Chưa cấp đoạn đầu ở đây: tick chỉ cấp prefix không xung đột.
            # Nếu buộc đoạn đầu trống trước khi cài tuyến, adapter sẽ chờ
            # 12 s rồi báo lỗi thay vì cho thuật toán nhường xử lý tiếp.
            queued_replan = kind == 'replan' and len(routes) == 1
            if (not queued_replan and
                    self._spatial_blockers(identity, path, now, excluded=set(routes))):
                raise TrafficError('Replacement entry is occupied')
            for peer, other in trial.items():
                if peer != identity and paths_conflict(path, other, 2 * self.spatial_radius):
                    raise TrafficError('Replacement entries conflict')
        for identity, route in routes.items():
            robot = self._robot(identity)
            self.routes[identity] = route
            self._spatial_adopted.pop(identity, None)
            robot.progress = robot.authorized = 0
            robot.active = None
            robot.unsafe = False
            robot.state = 'queued'
            robot.waiting_since = now
            self.spatial_paths[identity] = (robot.pose,)
            self._spatial_paused.pop(identity, None)
            self._spatial_maneuvers[identity] = (maneuver_id, kind)
        # Bỏ mutex cũ chỉ khi đã có pose dừng mới; vùng thân thật vẫn được kiểm tra bên dưới.
        for section, owner in tuple(self.section_holders.items()):
            if owner in routes:
                del self.section_holders[section]
        self.tick(now)

    def _spatial_blockers(self, identity, path, now, excluded=(),
                          include_reservations=True, own_radius=None):
        blockers = set()
        excluded = set(excluded)
        own_radius = self.spatial_radius if own_radius is None else own_radius
        for peer, robot in self.robots.items():
            if peer == identity or peer in excluded:
                continue
            if not self._fresh(robot, now):
                blockers.add(peer)
                continue
            from warehouse_udp_bridge.factory.traffic.geometry import relation
            from warehouse_udp_bridge.factory.traffic.geometry import clipped
            flow = relation(self, identity, peer, now)
            if flow is None:
                from warehouse_udp_bridge.factory.traffic.geometry import candidate
                possible = candidate(self, identity, peer, now)
                if possible is not None and possible['role'] == 'leader':
                    flow = possible
            checked_path = clipped(self, identity, path, now) if flow else path
            held = self.spatial_paths.get(peer, ())
            stationary = self.stationary_peer(identity, peer, now)
            legacy = getattr(self, '_native_previous_paths', {}).get(peer, [])
            if include_reservations and not stationary and not flow and any(
                    expires > now and paths_conflict(path, prior, own_radius+self.spatial_radius)
                    for expires, prior in legacy):
                blockers.add(peer)
            # Peer có nhiệm vụ đã được bảo vệ bởi held tube bên dưới. Pose
            # của nó dùng thân thật, tránh cộng lại biên tracking đã giữ.
            # Peer đứng độc lập không có tube vẫn giữ biên bảo thủ như trước.
            peer_radius = (self.map.robot_radius if stationary or peer in self.routes and held
                           else self.spatial_radius)
            # Luôn giữ thân peer; chỉ thu đoạn tương lai của xe sau.
            if flow:
                peer_radius = self.map.robot_radius
            if paths_conflict(checked_path, (robot.pose,), own_radius + peer_radius):
                blockers.add(peer)
            # Khi peer đã chứng minh dừng, held chỉ còn điểm pose. Không
            # cộng biên tracking lần hai để chặn mọi đường rời vùng chung.
            # Odom dừng vẫn có nhiễu nhỏ. Một quyền điểm không được biến trở lại
            # thành dải rộng chỉ vì tọa độ mới lệch vài phần nghìn mét.
            point_only = (held and all(traffic_spatial_distance(p, held[0]) <= 1e-9 for p in held)
                          and traffic_spatial_distance(held[0], robot.pose) <=
                          self.map.spatial['arrival_xy_tolerance'])
            if (include_reservations and held and not flow and not (stationary and point_only) and
                    paths_conflict(path, held, own_radius + self.spatial_radius)):
                blockers.add(peer)
        required = self._sections_for(path)
        blockers.update(owner for key, owner in self.section_holders.items()
                        if owner != identity and owner not in excluded and key in required
                        and not self._held_peer_stopped(identity, owner, now))
        from warehouse_udp_bridge.factory.traffic.validation import Zone
        for peer, robot in self.robots.items():
            if peer == identity or peer in excluded or robot.pose is None:
                continue
            if (not self._held_peer_stopped(identity, peer, now) and
                    any(section.id in required and Zone(section.id, section.rect).contains(
                    robot.pose, self.spatial_radius) for section in self.map.critical_sections)):
                blockers.add(peer)
        return blockers

# 3. Liên kết nội bộ sau định nghĩa để tránh vòng import.
from warehouse_udp_bridge.factory.traffic.geometry import _nav2_circle_inscribed_radius
from warehouse_udp_bridge.factory.traffic.geometry import _pairs
from warehouse_udp_bridge.factory.traffic.geometry import _projection
from warehouse_udp_bridge.factory.traffic.geometry import paths_conflict
from warehouse_udp_bridge.factory.traffic.geometry import _distance as traffic_spatial_distance
