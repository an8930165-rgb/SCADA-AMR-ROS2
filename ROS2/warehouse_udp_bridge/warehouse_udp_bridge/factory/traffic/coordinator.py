"""Cấp đoạn quyền gần 0,9 m và thu phần đã đi qua; giữ quyền cho tới khi có bằng chứng dừng."""

# CÁCH ĐỌC CHO NGƯỜI MỚI
# 1. Đọc lớp/hàm chính để biết đầu vào và trạng thái được lưu.
# 2. Đọc các callback/tick để theo dõi dữ liệu và quyết định.
# 3. Đọc nhánh chờ/lỗi cuối cùng; tọa độ dùng mét, góc ROS dùng radian.

# 1. Phụ thuộc và kiểu dữ liệu.
import math
from warehouse_udp_bridge.factory.traffic.coordination.state import TrafficCoordinator
from warehouse_udp_bridge.factory.traffic.yielding import priority_order
from warehouse_udp_bridge.factory.traffic.policy import HORIZON, length, prefix

# 2. Luồng xử lý và các khối chức năng.
class HorizonCoordinator(TrafficCoordinator):
    def __init__(self, *args, **kwargs):
        super().__init__(*args, **kwargs)
        self.recovering = False
        self.last_allocation = -math.inf
        self.windows = {}
        self.available = {}
        self.yielded = set()
        self._continuous_waiting = set()

    def stationary_peer(self, mover, peer, now):
        robot = self.robots[peer]
        return (peer in self.yielded and robot.stopped and self._fresh(robot, now)
                or super().stationary_peer(mover, peer, now))

    def _tick_spatial(self, now):
        # Phục hồi hiếm dùng các proof dừng/lùi đã có. Không trộn hai máy trạng thái.
        if self.recovering:
            return super()._tick_spatial(now)
        stale = {k for k, r in self.robots.items() if not self._fresh(r, now)}
        if stale:
            for r in self.robots.values():
                r.unsafe, r.reason, r.blockers = True, 'stale_fleet', tuple(sorted(stale))
            return {k: self.status(k, now) for k in self.robots}
        # 10 Hz tính hình học, trong khi pose và heartbeat vẫn cập nhật 20 Hz.
        if now-self.last_allocation < .1:
            return {k: self.status(k, now) for k in self.robots}
        self.last_allocation = now
        remaining = {}
        for key, robot in self.robots.items():
            robot.deadlock, robot.unsafe = False, False
            robot.pending_resources = frozenset()
            if robot.state == 'stopping' and robot.stopped and robot.version > robot.stop_version:
                robot.state, robot.active = 'idle', None
                self.routes.pop(key, None)
                self.spatial_paths.pop(key, None)
                self._spatial_paused.pop(key, None)
                self.windows.pop(key, None)
                self.available.pop(key, None)
                self.yielded.discard(key)
            if key not in self.routes:
                if robot.stopped:
                    self.spatial_paths.pop(key, None)
                continue
            if robot.state == 'stopping' or key in self._spatial_paused:
                continue  # Giữ quyền cũ tới khi có bằng chứng dừng.
            path, _, _ = self._remaining(key, len(self.routes[key].points)-1)
            if path is None:
                robot.unsafe, robot.reason = True, 'route_deviation'
                continue
            remaining[key] = path
            # Thu phần đã qua theo pose. Không xóa dải còn ở phía trước xe.
            old = self.spatial_paths.get(key, ())
            if old:
                from warehouse_udp_bridge.factory.traffic.geometry import project_progress
                mark = project_progress(old, robot.pose)
                if mark is not None and mark[0] <= .45:
                    self.spatial_paths[key] = prefix(path, max(0., length(old)-mark[1]))
        # Một dải đã cấp vẫn bảo vệ người đang đi. FIFO/xe trước chọn lượt mở rộng.
        for key in priority_order(self, remaining, now):
            robot, path = self.robots[key], remaining[key]
            goal_distance = length(path)
            horizon = min(HORIZON, goal_distance)
            granted = 0.
            available = [path[0]]
            blockers = self._spatial_blockers(key, (path[0],), now)
            # Kiểm từng cạnh mới, không kiểm lại toàn bộ prefix ở mỗi bước.
            # Chỉ chia nhỏ cạnh bị chặn để tìm đoạn an toàn cuối cùng.
            window = prefix(path, horizon)
            for a, b in zip(window, window[1:]):
                if blockers:
                    break
                conflict = self._spatial_blockers(key, (a, b), now)
                segment = math.dist(a, b)
                if not conflict:
                    granted += segment
                    available.append(b)
                    continue
                for index in range(1, math.ceil(segment/.05)+1):
                    fraction = min(1., index*.05/segment)
                    point = tuple(a[i]+(b[i]-a[i])*fraction for i in (0, 1))
                    blockers = self._spatial_blockers(key, (available[-1], point), now)
                    if blockers:
                        break
                    granted += math.dist(available[-1], point)
                    available.append(point)
                break
            available = tuple(available)
            # Chỉ mở rộng. Thu quyền xa khi BT ACK + odom mới chứng minh dừng.
            held = self.spatial_paths.get(key, ())
            if key not in self.yielded and length(available)+1e-6 >= length(held):
                self.spatial_paths[key] = available
            robot.blockers = tuple(sorted(blockers))
            robot.reason = 'waiting_for_region' if blockers else ''
            robot.state = 'granted' if granted > 0. or goal_distance <= .005 else 'queued'
            route = self.routes[key]
            # Chỉ số dành cho API cũ. Chiều dài chính xác nằm ở windows/spatial_paths.
            robot.authorized = min(len(route.points)-1, max(robot.progress, 1))
            if granted+.005 >= goal_distance:
                robot.authorized = len(route.points)-1
            if blockers and robot.waiting_since is None:
                robot.waiting_since = now
            elif not blockers:
                robot.waiting_since = None
            self.windows[key] = (granted, goal_distance, bool(blockers))
            self.available[key] = available
        self.holders = {}
        for key in self.routes:
            for resource in self.reserved_resources(key):
                self.holders.setdefault(resource, key)
        return {k: self.status(k, now) for k in self.robots}
