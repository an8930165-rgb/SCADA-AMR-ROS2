"""Phát hiện xung đột, chọn xe đi trước/xe chờ và xác nhận điều kiện trả quyền; không tự đổi nhiệm vụ sản xuất."""

# CÁCH ĐỌC CHO NGƯỜI MỚI
# 1. Đọc lớp/hàm chính để biết đầu vào và trạng thái được lưu.
# 2. Đọc các callback/tick để theo dõi dữ liệu và quyết định.
# 3. Đọc nhánh chờ/lỗi cuối cùng; tọa độ dùng mét, góc ROS dùng radian.

# 1. Phụ thuộc và kiểu dữ liệu.
from rclpy.qos import DurabilityPolicy
from rclpy.task import Future
from nav_msgs.msg import OccupancyGrid
from rclpy.qos import QoSProfile
from rclpy.qos import ReliabilityPolicy
import math
import time

# 2. Luồng xử lý và các khối chức năng.
class StationaryYieldMixin:
    """Phát hiện sớm và dùng cơ chế terminal + odom mới có sẵn để bàn giao."""

    # ĐIỀU PHỐI: chọn bước tiếp theo từ trạng thái hiện tại, các điều kiện dừng/chờ phải được xét trước khi cho đi.
    def _manage(self, now):
        enabled = self.map.spatial.get('stationary_yield', False)
        if enabled and not self.frozen and not getattr(self, 'pair_recovery', None):
            keys = self._stationary_conflict(now)
            if keys and self._begin_pair_recovery(keys, now):
                self.pair_recovery.update(stationary_yield=True, yield_started=now)
                return
        super()._manage(now)

    def _begin_yield_group(self, keys, now):
        if self.map.spatial.get('factory_coordination'):
            # Nhánh xử lý deadlock chậm cũng phải qua cùng điều kiện xác nhận;
            # không được hủy goal chỉ vì bộ đếm vòng chờ cũ đã hết thời gian.
            pair = self._stationary_conflict(now)
            if not pair or not set(pair) <= set(keys):
                return False
            keys = pair
        if self.map.spatial.get('stationary_yield') and len(keys) == 2:
            if self._begin_pair_recovery(keys, now):
                self.pair_recovery.update(stationary_yield=True, yield_started=now)
                return True
            return False
        return super()._begin_yield_group(keys, now)

    # PHÁT HIỆN XUNG ĐỘT: xét xe đứng/chờ với nhiệm vụ còn hiệu lực trước khi yêu cầu nhường.
    def _stationary_conflict(self, now):
        if self.switch is not None or getattr(self, 'yield_group', None):
            return ()
        eligible = {k for k, m in self.missions.items()
                    if m.record['state'] not in TERMINAL and not m.cancel_requested
                    and not m.fault and not m.planning and not m.switching
                    and m.route is not None and m.pending_result is None
                    and not m.yielding and getattr(m, 'native_backup', None) is None}
        if self.map.spatial.get('factory_coordination'):
            return self._factory_stationary_conflict(eligible, now)
        candidates = []
        # Hai xe cùng chiều không cần dừng nhường như đối đầu. Giao cắt bình
        # thường tiếp tục chạy theo cửa sổ; chỉ can thiệp nếu có vòng chờ thật.
        for pair in self.coordinator.head_on_pairs(now):
            distance = math.dist(*[self.coordinator.robots[k].pose for k in pair])
            if set(pair) <= eligible and distance <= self.map.spatial['yield_detection_distance']:
                candidates.append(pair)
        for cycle in self.coordinator.wait_cycles():
            if set(cycle) <= eligible:
                # Một cặp tại một thời điểm. Xe thứ ba vẫn bị gate bảo vệ và
                # được giữ dừng riêng nếu nó tới biên quyền của cặp đang xử lý.
                candidates.extend(tuple(cycle[i:i+2]) for i in range(len(cycle)-1))
        if not hasattr(self, '_stationary_seen'):
            self._stationary_seen = {}
        present = {tuple(sorted(pair)) for pair in candidates}
        self._stationary_seen = {p: began for p, began in self._stationary_seen.items()
                                 if p in present}
        for pair in sorted(present, key=lambda p: min(
                self.coordinator.robots[k].sequence for k in p)):
            began = self._stationary_seen.setdefault(pair, now)
            if now-began >= self.map.spatial['yield_conflict_delay']:
                return tuple(sorted(pair, key=lambda k: self.coordinator.robots[k].sequence))
        return ()

    # XUNG ĐỘT FACTORY: theo dõi đủ lâu với dữ liệu mới; chuyển động/đổi nhiệm vụ sẽ làm lại bước xác nhận.
    def _factory_stationary_conflict(self, eligible, now):
        pass
        pairs = waiting_pairs(self, eligible, now)
        watch = getattr(self, '_factory_wait_watch', {})
        self._factory_wait_watch = {pair: row for pair, row in watch.items() if pair in pairs}
        c = self.coordinator
        for pair in sorted(pairs, key=lambda p: min(c.robots[k].sequence for k in p)):
            poses = tuple(c.robots[k].pose for k in pair)
            yaws = tuple(c._motion[k][2] for k in pair)
            missions = tuple(id(self.missions[k]) for k in pair)
            row = self._factory_wait_watch.get(pair)
            moved = row is not None and (any(math.dist(a, b) >= .02 for a, b in zip(poses, row['poses']))
                or any(abs(math.atan2(math.sin(a-b), math.cos(a-b))) >= .10 for a, b in zip(yaws, row['yaws'])))
            # Đồng hồ xác nhận reset nếu xe tiến/quay, đổi chuyến hoặc nguồn
            # bị ngắt. Không cộng cả thời gian executor/Gazebo bị khựng.
            if row is None or moved or missions != row['missions'] or not 0 <= now-row['last'] <= .6:
                row = dict(since=now, last=now, poses=poses, yaws=yaws, missions=missions)
                self._factory_wait_watch[pair] = row
            row['last'] = now
            if now-row['since'] >= self.map.spatial['yield_conflict_delay']:
                return tuple(sorted(pair, key=lambda k: c.robots[k].sequence))
        return ()

class FactoryCoordinationMixin:
    def _init_factory_coordination(self):
        self.factory_masks = {}
        self.factory_publishers = {}
        self.factory_mask_tick = -math.inf
        if not active(self.map):
            return
        qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                         durability=DurabilityPolicy.TRANSIENT_LOCAL)
        for key, context in self.contexts.items():
            self.factory_publishers[key] = context.create_publisher(
                OccupancyGrid, context._robot_namespace+'/traffic_reservation_costmap', qos)

    def _factory_paths(self, key, now):
        return reserved_paths(self.coordinator, key, now) if active(self.map) else ()

    def _publish_factory_masks(self, now):
        if not active(self.map) or now-getattr(self, 'factory_mask_tick', -math.inf) < .5:
            return
        if any(not self.coordinator._fresh(r, now) for r in self.coordinator.robots.values()):
            return  # Giữ mask cũ khi nguồn mất; gate đồng thời đóng quyền.
        self.factory_mask_tick = now
        group = getattr(self, 'pair_recovery', None) or {}
        self.coordinator._factory_runner = group.get('runner')
        grid = self.map.occupancy
        radius = 2*self.coordinator.spatial_radius+self.map.spatial['path_tolerance']+.003
        for key, publisher in getattr(self, 'factory_publishers', {}).items():
            paths = self._factory_paths(key, now)
            fingerprint = tuple((peer, tuple((round(x, 2), round(y, 2)) for x, y in rows))
                                for peer, rows in paths)
            old = self.factory_masks.get(key)
            if old and old[0] == fingerprint and now-old[1] < 2.:
                continue
            msg = OccupancyGrid()
            msg.header.frame_id = self.contexts[key]._map_frame
            msg.header.stamp = self.contexts[key].get_clock().now().to_msg()
            msg.info.resolution, msg.info.width, msg.info.height = grid.resolution, grid.width, grid.height
            x, y, yaw = grid.origin
            msg.info.origin.position.x, msg.info.origin.position.y = x, y
            msg.info.origin.orientation.z, msg.info.origin.orientation.w = math.sin(yaw/2), math.cos(yaw/2)
            msg.data = corridor_data(grid, paths, radius)
            publisher.publish(msg)
            self.factory_masks[key] = (fingerprint, now)

    def _factory_blocked(self, key, mission, now):
        """Chỉ chờ vô hạn khi có bằng chứng vật cản động, không che lỗi map."""
        if not active(self.map):
            return False
        target = mission.original_target
        clearance = (self.map.robot_radius+self.coordinator.spatial_radius+
                     self.map.spatial['path_tolerance']+.003)
        for peer, robot in self.coordinator.robots.items():
            if peer != key and self.coordinator._fresh(robot, now) and math.dist(robot.pose, target) <= clearance:
                return True
        return any(paths_conflict((target,), points, 2*self.coordinator.spatial_radius+.053)
                   for _, points in self._factory_paths(key, now))

    def _factory_retry_wait(self, key, mission, now):
        # Không sửa journal thành terminal và không cộng/trừ hàng. Planner
        # sẽ thử lại từ đúng chặng đang chạy sau mẫu odom dừng mới.
        mission.factory_wait = self.coordinator.robots[key].version
        mission.factory_retry_at = now+1.
        mission.backup_replan_at = mission.plan_at = now
        mission.pending_plan = mission.pending_since = None
        mission.planning, mission.plan_handle = False, None
        mission.path_valid = False
        mission.record.update(state='executing', reason='waiting_intermediate_clear')

    def _plan(self, key, purpose):
        mission = self.missions[key]
        if active(self.map) and purpose != 'pair_resume':
            now = time.monotonic()
            waiting = getattr(mission, 'factory_wait', None)
            if waiting is not None:
                robot = self.coordinator.robots[key]
                mission.backup_replan_at = mission.plan_at = now
                if (now < mission.factory_retry_at or not self.coordinator._fresh(robot, now)
                        or not robot.stopped or robot.version <= waiting
                        or mission.handle is not None or mission.sending or mission.planning):
                    return
            if self._factory_blocked(key, mission, now):
                self._factory_retry_wait(key, mission, now)
                return
            self._publish_factory_masks(now)
            # Đợi một vòng global costmap sau snapshot đầu; không reset hạn
            # mỗi khi peer tiến thêm một ít, tránh chờ vô hạn vì mask đổi.
            paths = self._factory_paths(key, now)
            if paths:
                since = getattr(mission, 'factory_mask_since', None)
                if since is None:
                    mission.factory_mask_since = now
                    since = now
                if now-since < 1.2:
                    mission.backup_replan_at = mission.plan_at = now
                    return
            mission.factory_wait = None
            mission.factory_dynamic_failure = False
        return super()._plan(key, purpose)

    def _plan_failed(self, key, mission, serial, reason):
        if (active(self.map) and self.missions.get(key) is mission and mission.plan_serial == serial
                and mission.plan_purpose != 'pair_resume' and not mission.cancel_requested
                and not mission.fault and reason in ('planner_failed', 'peer_goal_blocked')):
            now = time.monotonic()
            if self._factory_blocked(key, mission, now) or self._factory_paths(key, now):
                if self.switch is None and mission.handle is None and not mission.sending:
                    mission.route = None
                    self.coordinator.complete(key, now)
                    self._factory_retry_wait(key, mission, now)
                    return
        return super()._plan_failed(key, mission, serial, reason)

    def _backup_plan_failure(self, key, mission, serial, reason):
        if active(self.map) and (self._factory_blocked(key, mission, time.monotonic()) or
                                 self._factory_paths(key, time.monotonic())):
            return False
        return super()._backup_plan_failure(key, mission, serial, reason)

    def _backup_native_failure(self, key, mission, reason):
        if active(self.map) and (getattr(mission, 'factory_dynamic_failure', False) or
                                 self._factory_blocked(key, mission, time.monotonic())):
            return  # Đích động đang bị chiếm không phải lý do để tự lùi.
        return super()._backup_native_failure(key, mission, reason)

    def _finish(self, key, state, reason=None):
        mission = self.missions[key]
        if (active(self.map) and state == 'aborted' and not mission.cancel_requested
                and not mission.fault and not getattr(self, 'pair_recovery', None)
                and reason in ('planner_failed', 'peer_goal_blocked', 'navigation_aborted',
                               'nav2_aborted', 'nav2_failed', 'aborted', 'native_planner_failed', 'native_stage_path_blocked')
                and (self._factory_blocked(key, mission, time.monotonic()) or
                     getattr(mission, 'factory_dynamic_failure', False))):
            now = time.monotonic()
            mission.serial += 1  # Loại callback của action vừa kết thúc.
            mission.plan_serial += 1
            mission.route = None
            mission.finishing = mission.switching = False
            mission.pending_result = None
            mission.native_last_plan = None
            self.coordinator.complete(key, now)
            self._factory_retry_wait(key, mission, now)
            return
        return super()._finish(key, state, reason)

    async def _await_factory_target(self, key, handle, mission, serial):
        group = getattr(self, 'pair_recovery', None)
        if group and key in group['robots']:
            return  # Cặp có ngân sách/đổi lượt riêng; không giữ peer chờ vô hạn.
        if not active(self.map) or not self._factory_blocked(key, mission, time.monotonic()):
            return
        done = Future()
        clear_since = [None]
        mission.factory_path_hold = True
        def poll():
            if done.done():
                return
            now = time.monotonic()
            if self._factory_blocked(key, mission, now):
                clear_since[0] = None
            elif clear_since[0] is None:
                clear_since[0] = now
            elif now-clear_since[0] >= 1.2:
                done.set_result(True)
                return
            from nav2_msgs.action import ComputePathToPose
            handle.publish_feedback(ComputePathToPose.Feedback())
            mission.record['reason'] = 'waiting_intermediate_clear'
        timer = self.contexts[key].create_timer(.2, poll, clock=self.native_clock,
                                               callback_group=self.native_group)
        try:
            await self._wait_native(key, done, handle, mission, serial, None)
        finally:
            timer.cancel()
            self.contexts[key].destroy_timer(timer)
            mission.factory_path_hold = False

    async def _await_factory_mask(self, key, handle, mission, serial):
        if not active(self.map):
            return
        now = time.monotonic()
        self._publish_factory_masks(now)
        mask = self.factory_masks.get(key)
        if mask is None or not mask[0] or now-mask[1] >= 1.2:
            return
        done = Future()
        end = now+1.2
        def poll():
            if not done.done() and time.monotonic() >= end:
                done.set_result(True)
            if not done.done():
                from nav2_msgs.action import ComputePathToPose
                handle.publish_feedback(ComputePathToPose.Feedback())
        timer = self.contexts[key].create_timer(.2, poll, clock=self.native_clock,
                                               callback_group=self.native_group)
        try:
            await self._wait_native(key, done, handle, mission, serial, end+1.)
        finally:
            timer.cancel()
            self.contexts[key].destroy_timer(timer)

    def _observe_fleet(self, now):
        result = super()._observe_fleet(now)
        self._publish_factory_masks(now)
        return result

def active(topology):
    return topology.spatial.get('factory_coordination', False)

def front_vehicle(c, keys, now, routes=None):
    """So vị trí dọc hướng chung, kể cả hai đường tâm song song gần nhau."""
    if len(keys) != 2:
        return None
    a, b = keys
    directions = []
    for key in keys:
        robot = c.robots[key]
        if not c._fresh(robot, now):
            return None
        motion = getattr(c, '_motion', {}).get(key)
        if motion and (now-motion[3] > .6 or motion[0] < -.005):
            return None  # Không đổi ưu tiên theo một bước lùi phục hồi.
        route = (routes or {}).get(key) or c.routes.get(key)
        if route is None or route.length < .05:
            return None
        from warehouse_udp_bridge.factory.traffic.geometry import project_progress
        p = project_progress(route.points, robot.pose)
        if p is None or p[0] > .45:
            return None
        index = p[2]
        segment = next(((x, y) for x, y in zip(route.points[index:], route.points[index+1:])
                        if math.dist(x, y) > 1e-6), None)
        if segment is None:
            return None
        x, y = segment
        length = math.dist(x, y)
        directions.append(((y[0]-x[0])/length, (y[1]-x[1])/length))
    u, v = directions
    if sum(x*y for x, y in zip(u, v)) < math.cos(math.radians(30.)):
        return None  # Đối đầu/giao cắt giữ FIFO cũ.
    length = math.hypot(u[0]+v[0], u[1]+v[1])
    heading = ((u[0]+v[0])/length, (u[1]+v[1])/length)
    delta = tuple(c.robots[b].pose[k]-c.robots[a].pose[k] for k in (0, 1))
    lateral = abs(delta[0]*heading[1]-delta[1]*heading[0])
    along = sum(delta[k]*heading[k] for k in (0, 1))
    if lateral > 2*c.spatial_radius+.05 or abs(along) <= .15:
        return None
    return b if along > 0 else a

def priority_order(c, keys, now, routes=None):
    """Sắp theo quan hệ xe trước; FIFO phá hòa/vòng quan hệ mơ hồ."""
    pending = set(keys)
    before = {k: set() for k in pending}
    rows = sorted(pending)
    for i, a in enumerate(rows):
        for b in rows[i+1:]:
            leader = front_vehicle(c, (a, b), now, routes)
            if leader:
                before[b if leader == a else a].add(leader)
    result = []
    while pending:
        ready = [k for k in pending if not before[k] & pending] or list(pending)
        key = min(ready, key=lambda k: (c.robots[k].sequence, k))
        pending.remove(key)
        result.append(key)
    return result

def reserved_paths(c, owner, now):
    """Chỉ tránh quyền thật; không lấy toàn bộ tuyến chưa được cấp của peer."""
    order = priority_order(c, c.routes, now)
    rank = {k: i for i, k in enumerate(order)}
    runner = getattr(c, '_factory_runner', None)
    own = c.spatial_paths.get(owner, ())
    owns = len(own) > 1 and any(math.dist(own[0], p) > .02 for p in own)
    result = []
    for peer, points in c.spatial_paths.items():
        if peer == owner or len(points) < 2 or not c._fresh(c.robots[peer], now):
            continue
        if max(math.dist(points[0], p) for p in points) <= .02:
            continue  # Thân đứng vẫn được giữ bởi peer_layer/parked_layer.
        if owner == runner:
            continue
        if peer != runner and owns and rank.get(owner, 999) < rank.get(peer, 999):
            continue
        result.append((peer, tuple(points)))
    return tuple(result)

def corridor_data(grid, paths, radius):
    """Raster capsule thành vùng cấm tâm; không cộng inflation lần thứ hai."""
    from warehouse_udp_bridge.factory.traffic.validation import _point_segment_distance
    data = [-1]*(grid.width*grid.height)
    ox, oy, yaw = grid.origin
    co, si = math.cos(yaw), math.sin(yaw)
    def local(p):
        x, y = p[0]-ox, p[1]-oy
        return (co*x+si*y, -si*x+co*y)
    r = radius + grid.resolution*math.sqrt(2)/2
    for _, points in paths:
        for a, b in zip(points, points[1:]):
            a, b = local(a), local(b)
            lo_x = max(0, math.floor((min(a[0], b[0])-r)/grid.resolution))
            hi_x = min(grid.width-1, math.floor((max(a[0], b[0])+r)/grid.resolution))
            lo_y = max(0, math.floor((min(a[1], b[1])-r)/grid.resolution))
            hi_y = min(grid.height-1, math.floor((max(a[1], b[1])+r)/grid.resolution))
            for y in range(lo_y, hi_y+1):
                for x in range(lo_x, hi_x+1):
                    p = ((x+.5)*grid.resolution, (y+.5)*grid.resolution)
                    if _point_segment_distance(p, a, b) <= r:
                        data[y*grid.width+x] = 100
    return data

def _can_advance(traffic, key, now):
    """Còn phần đường an toàn để chạy thì chưa phải xe bị kẹt."""
    c, mission = traffic.coordinator, traffic.missions[key]
    if not c.is_permitted(key, now):
        return False
    robot, route = c.robots[key], c.routes[key]
    if mission.handle is None or getattr(mission, 'traffic_held', False):
        return c.departure_ready(key, now)
    if robot.authorized == len(route.points)-1:
        return True  # Cho Nav2 hoàn tất đoạn cuối và căn hướng tại đích.
    path, _, _ = c._remaining(key, robot.authorized)
    # Cùng biên 18 cm với ContinuousSpatialFleetTraffic._manage.
    return path is not None and sum(math.dist(a, b) for a, b in zip(path, path[1:])) >= .18

def _next_path(c, key):
    """Xét đủ đoạn cần xuất phát, kể cả khi quyền ngắn đã thu về điểm thân."""
    robot, route = c.robots[key], c.routes[key]
    path, _, _ = c._remaining(key, len(route.points)-1)
    if path is None:
        return None
    # Coordinator bỏ prefix ngắn hơn departure_distance khi xe đã dừng.
    # Vì vậy authorized+1 không còn đại diện cho đoạn đã gây vòng chờ.
    # Cắt đúng chiều dài cần xuất phát, không xét toàn tuyến xa tới đích.
    remaining, rows = c.departure_distance(), [path[0]]
    for a, b in zip(path, path[1:]):
        length = math.dist(a, b)
        if length <= 1e-9:
            continue
        if length >= remaining:
            rows.append(tuple(a[k]+(b[k]-a[k])*remaining/length for k in (0, 1)))
            break
        rows.append(b)
        remaining -= length
    return tuple(rows)

def _blocks_now(c, path, peer):
    robot = c.robots[peer]
    if paths_conflict(path, (robot.pose,), c.spatial_radius+c.map.robot_radius):
        return True
    held = c.spatial_paths.get(peer, ())
    # Quyền điểm quanh pose dừng chỉ là thân xe, không cộng biên tracking hai lần.
    if (held and all(math.dist(p, held[0]) <= 1e-9 for p in held)
            and math.dist(held[0], robot.pose) <= c.map.spatial['arrival_xy_tolerance']):
        return False
    # Cố ý không lấy _native_previous_paths: dải cũ vẫn bảo vệ tại gate,
    # nhưng một xung đột chuyển tiếp với nó chưa chứng minh deadlock hiện tại.
    return bool(held and paths_conflict(path, held, 2*c.spatial_radius))

def waiting_pairs(traffic, eligible, now):
    """Chọn cạnh thuộc vòng chờ hình học, có odom dừng mới ở mọi thành viên."""
    c = traffic.coordinator
    if any(not c._fresh(r, now) for r in c.robots.values()):
        return set()
    waiting = set()
    for key in eligible & c.routes.keys():
        robot = c.robots[key]
        motion = getattr(c, '_motion', {}).get(key)
        if (not robot.stopped or not robot.blockers or motion is None
                or not all(math.isfinite(v) for v in motion)
                or not 0 <= now-motion[3] <= .6
                or abs(motion[0]) > .015 or abs(motion[1]) > .03
                or c.routes[key] is not traffic.missions[key].route
                or _can_advance(traffic, key, now)):
            continue
        waiting.add(key)
    graph = {}
    for key in waiting:
        path = _next_path(c, key)
        graph[key] = ({peer for peer in set(c.robots[key].blockers) & waiting
                       if peer != key and _blocks_now(c, path, peer)} if path else set())

    def reachable(origin):
        seen, pending = set(), [origin]
        while pending:
            key = pending.pop()
            if key not in seen:
                seen.add(key)
                pending.extend(graph.get(key, ()))
        return seen

    # Không giới hạn theo khoảng cách giữa hai tâm. Vòng kẹt thật trải dài
    # vẫn được xử lý nếu mọi cạnh có bằng chứng chặn tại đoạn xin quyền.
    reaches = {key: reachable(key) for key in graph}
    return {tuple(sorted((key, peer))) for key, peers in graph.items() for peer in peers
            if key in reaches[peer]}

def _angle(value):
    return math.atan2(math.sin(value), math.cos(value))

def stalled(group, pose, yaw, now, *, pending=False, near_goal=False):
    """Báo kẹt sau 3 s khỏe mà không tiến; quay hợp lệ được tối đa 6 s.

    Chỉ gọi ở nhánh stationary_yield/passing khi nguồn pose/clock còn mới.
    group['budget'] được caller tạm ngưng khi mất nguồn; không dùng thời
    gian tường riêng để tính bù khoảng mất TF. Hàm chỉ trả quyết định, không
    thu quyền, hủy action hay thay đổi nhiệm vụ. Caller vẫn phải xác nhận
    terminal + odometry dừng mới trước lần bàn giao kế tiếp.
    """
    if (len(pose) < 2 or not all(math.isfinite(v) for v in (*pose[:2], yaw, now))):
        return True
    point = tuple(pose[:2])
    runner = group.get('runner')
    route = group.get('routes', {}).get(runner)
    reference = tuple(route.points) if route is not None else ()
    origin = tuple(group.get('runner_origin', point))
    key = (runner, id(route), origin)
    budget = group['budget']
    state = group.get('_stationary_progress')
    if state is None or state['key'] != key:
        # group.routes giữ đường ứng viên của lần bàn giao này, khác với
        # coordinator.routes bị Nav2 lập lại mỗi giây. Replan thường xuyên
        # không được giả làm tiến triển hoặc gia hạn thời gian chờ vô hạn.
        state = dict(key=key, origin=origin, reference=reference, pose=point,
                     best_arc=0., credited_arc=0., best_distance=0., credited_distance=0.,
                     best_yaw_error=None, last_turn=None, healthy_time=0., near_started=None)
        group['_stationary_progress'] = state
        budget.reset()
        budget.update(now, not pending)
    if pending:
        # Khoảng chờ Path đầu được caller giới hạn riêng. Tạm ngưng, không
        # xóa thời gian chờ đã tích lũy bằng mỗi callback lập lại đường.
        budget.update(now, False)
        return False
    before = budget.elapsed
    elapsed = budget.update(now)
    state['healthy_time'] += max(0., elapsed-before)
    moved = math.dist(point, state['pose'])
    state['pose'] = point
    state['best_distance'] = max(state['best_distance'], math.dist(point, state['origin']))
    projected = None
    if len(state['reference']) >= 2:
        projected = project_progress(state['reference'], point, previous=state['best_arc'],
                                     step=max(.05, moved*2+.02))
        if projected is not None and projected[0] <= .45:
            state['best_arc'] = max(state['best_arc'], projected[1])
    progressed = (state['best_arc']-state['credited_arc'] >= .02-1e-9 or
                  state['best_distance']-state['credited_distance'] >= .02-1e-9)
    if progressed:
        state['credited_arc'] = state['best_arc']
        state['credited_distance'] = state['best_distance']
        state['best_yaw_error'], state['last_turn'] = None, None
        budget.reset()
        budget.update(now)
        elapsed = 0.
    if near_goal:
        # Giữ một hạn khỏe riêng cho căn yaw cuối. Các dao động XY nhỏ hay
        # ra/vào ngưỡng goal không được liên tục mở lại hạn 12 giây này.
        if state['near_started'] is None:
            state['near_started'] = state['healthy_time']
        return state['healthy_time']-state['near_started'] >= 12.
    target_yaw = None
    if projected is not None:
        index = projected[2]
        for a, b in zip(state['reference'][index:], state['reference'][index+1:]):
            if math.dist(a, b) > 1e-6:
                target_yaw = math.atan2(b[1]-a[1], b[0]-a[0])
                break
    if target_yaw is not None:
        error = abs(_angle(target_yaw-yaw))
        previous = state['best_yaw_error']
        if previous is None:
            state['best_yaw_error'] = error
        elif previous-error >= .03:
            # Chỉ công nhận quay thực làm giảm sai hướng tới tiếp tuyến.
            # Quay dao động hoặc output angular khác 0 nhưng thân không quay
            # không được dùng để gia hạn nhường.
            state['best_yaw_error'], state['last_turn'] = error, elapsed
    turning = (state['last_turn'] is not None and elapsed-state['last_turn'] <= 1.)
    return elapsed >= group.get('turn_timeout', 6.) or elapsed >= group.get('stall_timeout', 3.) and not turning

def capture_route(traffic, key):
    """Ghi vị trí dọc tuyến trước khi coordinator thu quyền về một điểm.

    Không chọn tùy tiện một nhánh sau của tuyến vòng. Trường hợp chiếu mơ
    hồ hoặc lệch đường sẽ giữ cách kiểm bảo thủ cũ.
    """
    mission = traffic.missions.get(key)
    point = traffic.coordinator.robots[key].pose
    if mission is None or mission.route is None or point is None:
        return None
    rows = tuple(mission.route.points)
    matches, arc = [], 0.
    for index, (a, b) in enumerate(zip(rows, rows[1:])):
        length = math.dist(a, b)
        if length < 1e-9:
            continue
        t = max(0., min(1., sum((point[k]-a[k])*(b[k]-a[k]) for k in (0, 1))/length**2))
        p = tuple(a[k]+t*(b[k]-a[k]) for k in (0, 1))
        matches.append((math.dist(point, p), arc+t*length, index))
        arc += length
    if not matches:
        return None
    distance, along, _ = min(matches)
    if distance > .15 or any(d <= distance+.015 and abs(s-along) > .6 for d, s, _ in matches):
        return None
    return dict(route=mission.route, arc=along, pose=point)

def _prefix(traffic, key, length=.6):
    snapshot = (getattr(traffic, 'pair_recovery', None) or {}).get('intent', {}).get(key)
    mission = traffic.missions.get(key)
    if snapshot is None or mission is None or snapshot['route'] is not mission.route:
        snapshot = capture_route(traffic, key)
    if snapshot is None:
        return ()
    point = traffic.coordinator.robots[key].pose
    # Chỉ phân tích phần đã ghi khi dừng; không chiếu sang nhánh khác khi lùi.
    if math.dist(point, snapshot['pose']) > .35:
        return ()
    remaining, arc = [], snapshot['arc']
    rows = snapshot['route'].points
    for a, b in zip(rows, rows[1:]):
        distance = math.dist(a, b)
        if distance < 1e-9:
            continue
        if arc > distance+1e-9:
            arc -= distance
            continue
        p = tuple(a[k]+(b[k]-a[k])*max(0., arc)/distance for k in (0, 1))
        if not remaining:
            remaining = [point]
            if math.dist(point, p) > 1e-6:
                remaining.append(p)
        remaining.append(b)
        arc = 0.
    return take(remaining, length)

def _motion(c, key, now):
    motion = getattr(c, '_motion', {}).get(key)
    if (not c._fresh(c.robots[key], now) or motion is None
            or not all(math.isfinite(v) for v in motion) or now-motion[3] > .4
            or motion[0] < -.005 or abs(motion[1]) > .35):
        return None
    return motion

def _straight(rows, heading):
    if len(rows) < 2 or sum(math.dist(a, b) for a, b in zip(rows, rows[1:])) < .10-1e-9:
        return False
    for a, b in zip(rows, rows[1:]):
        length = math.dist(a, b)
        if length <= .15 and math.dist(a, rows[0]) < .25:
            continue  # Bước snap sát thân không quyết định hướng cả tuyến.
        if length > 1e-8 and sum((b[k]-a[k])*heading[k]/length for k in (0, 1)) < math.cos(math.radians(20.)):
            return False
    return True

def preferred_leader(traffic, keys, now):
    """Chỉ đổi thứ tự thử planner; không cấp quyền, không thay FIFO chung."""
    c = traffic.coordinator
    if traffic.map.spatial.get('factory_coordination'):
        pass
        group = getattr(traffic, 'pair_recovery', None) or {}
        routes = {k: v['route'] for k, v in group.get('intent', {}).items() if v}
        routes.update({k: m.route for k, m in traffic.missions.items()
                       if k not in routes and m.route is not None})
        return front_vehicle(c, keys, now, routes)
    if len(keys) != 2 or not traffic.map.spatial.get('same_direction', {}).get('enabled'):
        return None
    a, b = keys
    motions = [_motion(c, key, now) for key in keys]
    if any(m is None for m in motions):
        return None
    if math.cos(motions[0][2]-motions[1][2]) < math.cos(math.radians(20.)):
        return None
    heading = (math.cos(motions[0][2]), math.sin(motions[0][2]))
    if not all(_straight(_prefix(traffic, key), heading) for key in keys):
        return None
    delta = tuple(c.robots[b].pose[k]-c.robots[a].pose[k] for k in (0, 1))
    along = sum(delta[k]*heading[k] for k in (0, 1))
    lateral = abs(delta[0]*heading[1]-delta[1]*heading[0])
    if lateral > traffic.map.spatial['same_direction']['lateral_tolerance'] or abs(along) <= 2*c.spatial_radius+.05:
        return None
    return b if along > 0. else a

def local_release_ready(traffic, runner, waiters, now):
    """Chỉ cho THỬ lập đường khi đoạn gần sạch; planner/gate vẫn xét quyền.

    Không miễn thân, dải đang cấp hoặc dải cũ của runner/xe thứ ba. Xe đối
    đầu còn tiến tới xe chờ không được nhả chỉ vì khoảng cách hiện tại xa.
    """
    c = traffic.coordinator
    mission = traffic.missions.get(runner)
    motion = _motion(c, runner, now)
    if (not waiters or mission is None or mission.record['state'] in TERMINAL
            or getattr(mission, 'cancel_requested', False) or getattr(mission, 'fault', None)
            or getattr(mission, 'switching', False)
            or motion is None or motion[0] < .02 or runner in c._spatial_paused
            or c.robots[runner].state == 'stopping'
            or getattr(traffic, 'frozen', False)
            or any(not c._fresh(r, now) for r in c.robots.values())):
        return False
    heading = (math.cos(motion[2]), math.sin(motion[2]))
    point = c.robots[runner].pose
    sweep = c.spatial_paths.get(runner, ())
    if not _straight(sweep, heading):
        return False
    clearance = 2*c.spatial_radius+.05
    area = getattr(traffic.map, 'operating_area', None)
    for key in waiters:
        robot = c.robots[key]
        if key not in c._spatial_paused or not robot.stopped:
            return False
        # Runner phải đang rời xa vị trí xe chờ, không phải đối đầu tiến tới.
        if sum((point[k]-robot.pose[k])*heading[k] for k in (0, 1)) <= .05:
            return False
        prefix = _prefix(traffic, key)
        if len(prefix) < 2 or sum(math.dist(a, b) for a, b in zip(prefix, prefix[1:])) < .10:
            return False
        if (paths_conflict(prefix, (point,), clearance)
                or paths_conflict(prefix, sweep, clearance)
                or c._spatial_blockers(key, prefix, now)):
            return False
        for a, b in zip(prefix, prefix[1:]):
            if (not traffic.map.navigation_segment_clear(a, b)
                    or area is not None and not area.segment_clear(a, b, traffic.map.navigation_radius)):
                return False
    return True

# 3. Liên kết nội bộ sau định nghĩa để tránh vòng import.
from warehouse_udp_bridge.factory.robot.state import TERMINAL
from warehouse_udp_bridge.factory.traffic.geometry import paths_conflict
from warehouse_udp_bridge.factory.traffic.geometry import project_progress
from warehouse_udp_bridge.factory.traffic.geometry import take
