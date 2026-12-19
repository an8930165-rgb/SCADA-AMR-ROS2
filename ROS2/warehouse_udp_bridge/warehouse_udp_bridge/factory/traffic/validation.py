"""Đọc raster và kiểm tra đích/đường theo vật cản và vùng hoạt động."""

# CÁCH ĐỌC CHO NGƯỜI MỚI
# 1. Đọc lớp/hàm chính để biết đầu vào và trạng thái được lưu.
# 2. Đọc các callback/tick để theo dõi dữ liệu và quyết định.
# 3. Đọc nhánh chờ/lỗi cuối cùng; tọa độ dùng mét, góc ROS dùng radian.

# 1. Phụ thuộc và kiểu dữ liệu.
from types import SimpleNamespace
import heapq
import math
import time
from pathlib import Path
from dataclasses import dataclass
import yaml

# 2. Luồng xử lý và các khối chức năng.
PLANNER_FAILURE_REASONS = frozenset({
    'simulation_clock_stale', 'planner_wrong_start_frame', 'planner_start_tf_stale',
    'live_costmap_or_clock_stale', 'live_costmap_not_ready',
    'planning_canceled_or_clock_reset', 'planning_dependency_timeout',
    'planning_canceled_or_clock_stale', 'safe_search_canceled', 'safe_search_timeout',
    'start_static_blocked', 'start_live_costmap_blocked', 'destination_blocked',
    'no_safe_goal_within_tolerance', 'no_safe_path_in_live_costmap',
    'path_live_costmap_blocked', 'path_static_clearance', 'planner_internal_error',
})

def planner_failure_reason(error):
    """Rút log có tọa độ về mã hữu hạn; không dùng chuỗi ngoại lệ làm giao thức."""
    detail = str(error)
    reason = detail.split(':', 1)[0]
    if reason in PLANNER_FAILURE_REASONS:
        return reason
    if detail.startswith(('unsafe_point[', 'unsafe_segment[')):
        return ('path_live_costmap_blocked' if detail.endswith(': live_costmap')
                else 'path_static_clearance')
    return 'planner_internal_error'

def normalize_path(traffic, points, start, target, tolerance=None):
    """Chỉ sửa sai số snap ở hai đầu; không bỏ qua vật cản ở giữa đường."""
    if tolerance is None:
        tolerance = traffic.spatial['arrival_xy_tolerance']
    rows = [_point(p) for p in points]
    start, target = _point(start), _point(target)
    if not rows or math.dist(rows[-1], target) > tolerance + 1e-9:
        raise TrafficError('Nav2 path does not reach requested target tolerance')
    if not traffic.occupancy.valid(target, traffic.navigation_radius):
        raise TrafficError(f'destination_blocked: {target}')
    limit = traffic.occupancy.resolution / math.sqrt(2) + 1e-9
    if (len(rows) > 1 and math.dist(start, rows[0]) <= limit
            and not traffic.navigation_segment_clear(rows[0], rows[0])
            and traffic.navigation_segment_clear(start, rows[1])):
        rows[0] = start
    # Tâm ô cuối của Smac có thể lệch đích vài mm. Thay tâm đó bằng đích
    # gốc khi đoạn từ điểm trước vẫn đủ khoảng hở: tránh tạo thêm một chặng
    # rất ngắn khiến robot phải quay tới hướng trung gian không cần thiết.
    if math.dist(rows[-1], target) > 1e-9:
        if len(rows) > 1 and traffic.navigation_segment_clear(rows[-2], target):
            rows[-1] = target
        elif traffic.navigation_segment_clear(rows[-1], target):
            # Nếu bỏ tâm ô sẽ cắt góc vật cản, giữ nó rồi nối tới đích gốc.
            # Mọi đoạn vẫn qua validate_path, không rút đường xuyên tường.
            rows.append(target)
    if math.dist(start, rows[0]) > .25:
        raise TrafficError('Nav2 path start does not match robot pose')
    validate_path(traffic, [start, *rows])
    route = traffic.route_from_polyline(rows, start=start)
    return route

def validate_path(traffic, points, dynamic=None):
    """Báo đúng điểm/đoạn hỏng để log không chỉ còn thông báo chung chung."""
    rows = tuple(_point(p) for p in points)
    if not rows:
        raise TrafficError('empty_path')
    for i, p in enumerate(rows):
        if not traffic.navigation_segment_clear(p, p):
            raise TrafficError(f'unsafe_point[{i}]={p}: static_clearance_or_inflation')
        if dynamic is not None and not dynamic.clear(p, p):
            raise TrafficError(f'unsafe_point[{i}]={p}: live_costmap')
    for i, (a, b) in enumerate(zip(rows, rows[1:])):
        if not traffic.navigation_segment_clear(a, b):
            raise TrafficError(f'unsafe_segment[{i}]={a}->{b}: static_clearance_or_inflation')
        if dynamic is not None and not dynamic.clear(a, b):
            raise TrafficError(f'unsafe_segment[{i}]={a}->{b}: live_costmap')

def preferred_clear(traffic, a, b, start, target, margin=.025):
    """Ưu tiên thêm nửa ô ở giữa tuyến, giảm dần biên phụ gần hai đầu."""
    length = math.dist(a, b)
    near = min(math.dist(p, end) for p in (a, b) for end in (start, target))
    if near - length >= margin/.25:
        return traffic.occupancy.segment_clear(a, b, traffic.navigation_radius + margin)
    steps = max(1, math.ceil(length/.025))
    left = a
    for i in range(1, steps+1):
        right = (a[0]+(b[0]-a[0])*i/steps, a[1]+(b[1]-a[1])*i/steps)
        distance = min(math.dist(p, end) for p in (left, right) for end in (start, target))
        radius = traffic.navigation_radius + min(margin, .25*distance)
        if not traffic.occupancy.segment_clear(left, right, radius):
            return False
        left = right
    return True

class LiveCostmap:
    """Snapshot costmap Nav2: 253/254/255 không cho đi, giữ cost mềm để ưu tiên lối rộng."""
    # KHỞI TẠO: chuẩn bị dữ liệu, subscription/client/timer cần dùng; đọc phần này trước để biết đối tượng giữ những trạng thái nào.
    def __init__(self, width, height, resolution, origin, costs):
        if (type(width) is not int or type(height) is not int
                or not 1 <= width <= 2048 or not 1 <= height <= 2048
                or width * height > 1000000 or len(costs) != width * height
                or any(type(c) is not int or not 0 <= c <= 255 for c in costs)):
            raise TrafficError('invalid_live_costmap')
        if (len(origin) != 3 or
                any(type(v) not in (int, float) or not math.isfinite(v) for v in origin)):
            raise TrafficError('invalid_live_costmap_origin')
        self.costs = tuple(costs)
        self.grid = OccupancyGrid(width, height, resolution, origin,
                                  {(i % width, i // width) for i, c in enumerate(costs)
                                   if c >= 253}, radius=0.)

    def cell(self, p):
        x, y = self.grid._local(p)
        return math.floor(x / self.grid.resolution), math.floor(y / self.grid.resolution)

    def center(self, cell):
        x, y = ((v + .5) * self.grid.resolution for v in cell)
        c, s = math.cos(self.grid.origin[2]), math.sin(self.grid.origin[2])
        return (self.grid.origin[0] + c*x - s*y,
                self.grid.origin[1] + s*x + c*y)

    def cost(self, cell):
        x, y = cell
        if not 0 <= x < self.grid.width or not 0 <= y < self.grid.height:
            return 255
        return self.costs[y * self.grid.width + x]

    def clear(self, a, b):
        # Costmap đã inflation thân robot: không cộng lại bán kính thân vào cost.
        return self.grid.segment_clear(a, b, 0.)

class SafeGridSearch:
    """A* tám hướng có kiểm đoạn liên tục; không dùng graph waypoint cố định."""
    # KHỞI TẠO: chuẩn bị dữ liệu, subscription/client/timer cần dùng; đọc phần này trước để biết đối tượng giữ những trạng thái nào.
    def __init__(self, traffic):
        self.traffic = traffic
        self.static_cells = {}
        self.static_edges = {}
        self.preferred_cells = {}
        self.preferred_edges = {}

    def find_with_preference(self, live, start, target, canceled=lambda: False):
        started = time.monotonic()
        try:
            return self.find(live, start, target, timeout=2., canceled=canceled)
        except TrafficError as error:
            if str(error) not in ('no_safe_path_in_live_costmap', 'no_safe_goal_within_tolerance'):
                # Chuỗi đích có tọa độ, chỉ lỗi không có goal an toàn mới được thử lại.
                if not str(error).startswith('no_safe_goal_within_tolerance:'):
                    raise
            remaining = 2.5 - (time.monotonic()-started)
            if remaining <= 0:
                raise
            return self.find(live, start, target, timeout=remaining,
                             canceled=canceled, margin=0.)

    def _static(self, a, b):
        key = tuple(sorted((a, b)))
        if key not in self.static_edges:
            self.static_edges[key] = self.traffic.navigation_segment_clear(a, b)
        return self.static_edges[key]

    def find(self, live, start, target, timeout=2.5, canceled=lambda: False, margin=.025):
        start, target = _point(start), _point(target)
        # Cache chỉ chứa hình học tĩnh và có giới hạn cho phiên SCADA dài.
        if len(self.static_edges) > 100000:
            self.static_edges.clear()
        if len(self.static_cells) > 100000:
            self.static_cells.clear()
        if len(self.preferred_cells) > 100000:
            self.preferred_cells.clear()
        if len(self.preferred_edges) > 100000:
            self.preferred_edges.clear()
        deadline = time.monotonic() + timeout
        if not self.traffic.navigation_segment_clear(start, start):
            raise TrafficError(f'start_static_blocked: {start}')
        if not live.clear(start, start):
            raise TrafficError(f'start_live_costmap_blocked: {start}')
        if not self.traffic.occupancy.valid(target, self.traffic.navigation_radius):
            raise TrafficError(f'destination_blocked: {target}')
        # Một cache chỉ dùng cho đúng hình học lưới. Cost động không được cache.
        grid_key = (live.grid.width, live.grid.height, live.grid.resolution, live.grid.origin)

        def valid(cell):
            if live.cost(cell) >= 253:
                return False
            key = (grid_key, cell)
            if key not in self.static_cells:
                p = live.center(cell)
                self.static_cells[key] = self.traffic.navigation_segment_clear(p, p)
            if not self.static_cells[key]:
                return False
            point = live.center(cell)
            if min(math.dist(point, start), math.dist(point, target)) < margin/.25:
                return preferred_clear(self.traffic, point, point, start, target, margin)
            key = (grid_key, cell, margin)
            if key not in self.preferred_cells:
                self.preferred_cells[key] = self.traffic.occupancy.valid(
                    point, self.traffic.navigation_radius + margin)
            return self.preferred_cells[key]

        def clear(a, b):
            if not self._static(a, b) or not live.clear(a, b):
                return False
            near = min(math.dist(p, end) for p in (a, b) for end in (start, target))
            if near - math.dist(a, b) < margin/.25:
                return preferred_clear(self.traffic, a, b, start, target, margin)
            key = (tuple(sorted((a, b))), margin)
            if key not in self.preferred_edges:
                self.preferred_edges[key] = self.traffic.occupancy.segment_clear(
                    a, b, self.traffic.navigation_radius + margin)
            return self.preferred_edges[key]

        def weight(a, b):
            # Hệ số 16 như profile Smac; đường dự phòng ưu tiên xa tường,
            # không chỉ chọn số ô ít nhất rồi cắt sát góc kệ.
            cost = max(live.cost(live.cell(a)), live.cost(live.cell(b)))
            return math.dist(a, b) * (1 + 16 * (cost / 252.)**2)

        def neighbors(cell, span=1):
            x, y = cell
            return ((x+dx, y+dy) for dx in range(-span, span+1)
                    for dy in range(-span, span+1))
        # Điểm cuối dự phòng vẫn phải nằm trong cùng ngưỡng đến đích đã
        # cấu hình cho controller; đích gốc trong nhật ký luôn giữ nguyên.
        tolerance = self.traffic.spatial['arrival_xy_tolerance']
        exact = clear(target, target)
        goals = {}
        for cell in neighbors(live.cell(target), math.ceil(tolerance/live.grid.resolution)+1):
            if not valid(cell):
                continue
            p = live.center(cell)
            if math.dist(p, target) <= tolerance + 1e-9:
                if exact and clear(p, target):
                    goals[cell] = target
                elif not exact:
                    goals[cell] = p
        if not goals:
            raise TrafficError(f'no_safe_goal_within_tolerance: {target}')
        # Weighted A* ưu tiên hướng đích để không vét cả kho khi fallback.
        # Không cam kết đường ngắn nhất; mọi cạnh vẫn kiểm an toàn đầy đủ.
        heap, best, previous = [], {}, {}
        counter = 0
        for cell in neighbors(live.cell(start)):
            if valid(cell) and clear(start, live.center(cell)):
                g = weight(start, live.center(cell))
                best[cell], previous[cell] = g, None
                estimate = max(0., math.dist(live.center(cell), target)-tolerance)
                heapq.heappush(heap, (g + 8 * estimate, counter, g, cell))
                counter += 1
        found = None
        expanded = 0
        while heap:
            if expanded % 32 == 0 and (canceled() or time.monotonic() > deadline):
                raise TrafficError('safe_search_canceled' if canceled() else 'safe_search_timeout')
            _, _, g, cell = heapq.heappop(heap)
            if g != best.get(cell):
                continue
            expanded += 1
            if cell in goals:
                found = cell
                break
            a = live.center(cell)
            for nxt in neighbors(cell):
                if nxt == cell or not valid(nxt):
                    continue
                b = live.center(nxt)
                if not clear(a, b):
                    continue  # Không đi chéo xuyên góc ô hay thân robot khác.
                new = g + weight(a, b)
                if new + 1e-12 < best.get(nxt, math.inf):
                    best[nxt], previous[nxt] = new, cell
                    heapq.heappush(heap, (new + 8 * max(0., math.dist(b, target)-tolerance),
                                          counter, new, nxt))
                    counter += 1
        if found is None:
            raise TrafficError('no_safe_path_in_live_costmap')
        rows, cell = [goals[found]], found
        while cell is not None:
            rows.append(live.center(cell))
            cell = previous[cell]
        rows.append(start)
        rows.reverse()
        rows = [p for i, p in enumerate(rows) if i == 0 or math.dist(rows[i-1], p) > 1e-9]
        # Rút đường zíc zắc trong phạm vi 0,9 m, nhưng không làm mất khoảng
        # hở hoặc đổi sang đoạn sát tường có cost cao hơn đáng kể.
        compact, i = [rows[0]], 0
        while i < len(rows)-1:
            following, accumulated = i+1, 0.
            for j in range(i+1, len(rows)):
                accumulated += weight(rows[j-1], rows[j])
                if math.dist(rows[i], rows[j]) > .9:
                    break
                length = math.dist(rows[i], rows[j])
                steps = max(1, math.ceil(length/live.grid.resolution))
                samples = [(rows[i][0]+(rows[j][0]-rows[i][0])*k/steps,
                            rows[i][1]+(rows[j][1]-rows[i][1])*k/steps)
                           for k in range(steps+1)]
                shortcut_cost = sum(weight(a, b) for a, b in zip(samples, samples[1:]))
                if shortcut_cost <= accumulated * 1.05 + 1e-9 and clear(rows[i], rows[j]):
                    following = j
            compact.append(rows[following])
            i = following
        validate_path(self.traffic, compact, live)
        return self.traffic.route_from_polyline(compact, start=start)

def pose_matches(pose, target, xy_tolerance=.05, yaw_tolerance=.05):
    """Đích cuối chỉ đạt khi pose mới thỏa cả vị trí lẫn hướng yêu cầu."""
    if not isinstance(pose, dict) or not isinstance(target, dict):
        return False
    if pose.get('state') != 'fresh':
        return False
    try:
        values = [pose[key] for key in ('x', 'y', 'yaw')]
        values += [target[key] for key in ('x', 'y', 'yaw')]
        if any(type(value) not in (int, float) or not math.isfinite(value)
               for value in values):
            return False
        error = target['yaw']-pose['yaw']
        # atan2 chuẩn hóa sai số vòng tròn: +179 độ gần -179 độ.
        error = abs(math.atan2(math.sin(error), math.cos(error)))
        return (math.hypot(target['x']-pose['x'], target['y']-pose['y']) <= xy_tolerance
                and error <= yaw_tolerance)
    except (KeyError, TypeError, ValueError):
        return False

def live_map_geometry(occupancy, radius=.16, body_radius=.14):
    """Dùng /map ở chế độ không điều phối; cache được tạo lại khi map cập nhật."""
    if occupancy is None or not occupancy.valid:
        return None
    from warehouse_udp_bridge.factory.traffic.validation import OccupancyGrid
    from warehouse_udp_bridge.factory.traffic.geometry import _nav2_circle_inscribed_radius
    grid = OccupancyGrid(occupancy.width, occupancy.height, occupancy.resolution,
                         (occupancy.x, occupancy.y, occupancy.yaw),
                         {(index % occupancy.width, index // occupancy.width)
                          for index, value in enumerate(occupancy.data) if value != 0},
                         radius=body_radius)
    inscribed = _nav2_circle_inscribed_radius(body_radius, radius-body_radius)
    return SimpleNamespace(
        occupancy=grid, navigation_radius=radius,
        navigation_segment_clear=lambda start, end: (
            grid.segment_clear(start, end, radius)
            and grid.inflation_clear(start, end, inscribed)))

def _clearance(grid, point):
    """Khoảng cách từ tâm đích tới cạnh ô vật cản gần nhất, tính bằng mét."""
    x, y = grid._local(point)
    size = grid.resolution
    value = min(x, y, grid.width*size-x, grid.height*size-y)
    if value <= 0:
        return 0.
    for gx, gy in grid.blocked:
        dx = max(gx*size-x, 0., x-(gx+1)*size)
        dy = max(gy*size-y, 0., y-(gy+1)*size)
        value = min(value, math.hypot(dx, dy))
        if value == 0:
            break
    return round(value, 6)

def validate_static_goal(traffic_map, pose):
    """Chỉ đánh giá khoảng hở tĩnh; không bảo đảm tuyến đi/robot khác đã trống."""
    required = float(getattr(traffic_map, 'navigation_radius', .16))
    result = dict(valid=False, reason='validation_unavailable', clearance_m=0.,
                  required_clearance_m=round(required, 6), suggested_pose=None)
    if traffic_map is None or getattr(traffic_map, 'occupancy', None) is None:
        return result
    point = (pose['x'], pose['y'])
    result['clearance_m'] = _clearance(traffic_map.occupancy, point)
    result['valid'] = bool(traffic_map.navigation_segment_clear(point, point))
    result['reason'] = 'valid' if result['valid'] else 'destination_blocked'
    if result['valid']:
        return result
    # Tối đa 441 ứng viên trong bán kính 0,5 m; tìm gần nhất, không tự đổi đích.
    step = .05
    offsets = sorted(((dx, dy) for dx in range(-10, 11) for dy in range(-10, 11)
                      if 0 < dx*dx+dy*dy <= 100),
                     key=lambda item: (item[0]*item[0]+item[1]*item[1], item))
    for dx, dy in offsets:
        candidate = (round(point[0]+step*dx, 6), round(point[1]+step*dy, 6))
        if traffic_map.navigation_segment_clear(candidate, candidate):
            result['suggested_pose'] = dict(x=candidate[0], y=candidate[1], yaw=pose['yaw'])
            break
    return result

class TrafficError(ValueError):
    """Reject an invalid route, configuration or unsafe operation."""

def _point(value):
    if (not isinstance(value, (list, tuple)) or len(value) != 2 or
            any(type(x) not in (int, float) or not math.isfinite(x)
                for x in value)):
        raise TrafficError('Expected a finite [x, y] point')
    return float(value[0]), float(value[1])

def _positive(value, name):
    if (type(value) not in (float, int) or
            not math.isfinite(value) or value <= 0):
        raise TrafficError(name + ' must be a positive finite number')
    return float(value)

def _distance(a, b):
    return math.hypot(a[0] - b[0], a[1] - b[1])

def _segment_rect(a, b, rect, margin=0.0):
    """Conservatively intersect a swept disk with an axis-aligned rectangle."""
    low_x, low_y, high_x, high_y = rect
    low_x, low_y = low_x - margin, low_y - margin
    high_x, high_y = high_x + margin, high_y + margin
    low_t, high_t = 0.0, 1.0
    axes = ((a[0], b[0] - a[0], low_x, high_x),
            (a[1], b[1] - a[1], low_y, high_y))
    for origin, delta, low, high in axes:
        if abs(delta) < 1e-12:
            if origin < low or origin > high:
                return False
        else:
            enter, leave = (low - origin) / delta, (high - origin) / delta
            if enter > leave:
                enter, leave = leave, enter
            low_t, high_t = max(low_t, enter), min(high_t, leave)
            if low_t > high_t:
                return False
    return True

def _point_segment_distance(point, start, end):
    dx, dy = end[0] - start[0], end[1] - start[1]
    square = dx * dx + dy * dy
    dot = (point[0] - start[0]) * dx + (point[1] - start[1]) * dy
    fraction = 0.0 if square < 1e-16 else max(0.0, min(1.0, dot / square))
    projected = (start[0] + fraction * dx, start[1] + fraction * dy)
    return _distance(point, projected)

@dataclass(frozen=True)
class Zone:
    """Describe one mutually exclusive fixed region in the map frame."""

    id: str
    rect: tuple

    # Xét cả kích thước robot, không chỉ xem tâm robot nằm ở đâu.
    def contains(self, point, margin=0.0):
        """Include the boundary and an optional swept-footprint margin."""
        return _segment_rect(point, point, self.rect, margin)

@dataclass(frozen=True)
class CriticalSection:
    """Protect one intersection or one passage where robots cannot pass."""

    id: str
    kind: str
    rect: tuple
    exit_distance: float

@dataclass(frozen=True)
class Route:
    """Keep the complete admitted polyline and all required resources."""

    points: tuple
    resources: frozenset
    length: float
    # Chỉ tuyến thoát biên ngắn đã kiểm riêng mới mang origin này.
    escape_start: object = None
    # Chỉ đường trả từ action Nav2 mới được bỏ kiểm tường PGM trùng lặp.
    nav2_owned: bool = False

    # Điểm cuối tuyến là vị trí đích; góc đích nằm trong bản ghi lệnh bên ngoài.
    @property
    def target(self):
        """Return the final task destination."""
        return self.points[-1]

class OccupancyGrid:
    """Read a trinary ROS map and check disk-footprint motion."""

    # resolution là mét/ô; origin là [x, y, yaw] của gốc ảnh trong map.
    # KHỞI TẠO: chuẩn bị dữ liệu, subscription/client/timer cần dùng; đọc phần này trước để biết đối tượng giữ những trạng thái nào.
    def __init__(self, width, height, resolution, origin, blocked,
                 radius=0.18):
        self.width, self.height = width, height
        self.resolution = _positive(resolution, 'resolution')
        self.origin = tuple(origin)
        self.blocked = frozenset(blocked)
        self.radius = radius
        self._inflation_cache = {}

    # Đọc YAML và ảnh PGM của ROS; ô chưa biết cũng được coi là không đi được.
    @classmethod
    def load(cls, path, radius=0.18):
        """Treat both occupied and unknown PGM pixels as unavailable."""
        path = Path(path)
        data = yaml.safe_load(path.read_text(encoding='utf-8'))
        if data.get('mode', 'trinary') != 'trinary':
            raise TrafficError('Traffic map requires ROS trinary mode')
        origin = data.get('origin')
        if (not isinstance(origin, list) or len(origin) != 3 or
                any(type(x) not in (int, float) or not math.isfinite(x)
                    for x in origin)):
            raise TrafficError('Invalid map origin')
        resolution = _positive(data.get('resolution'), 'map resolution')
        raw = (path.parent / data['image']).read_bytes()
        cursor = 0

        # PGM có phần tiêu đề và pixel; bỏ khoảng trắng/comment để đọc đúng cả P2 và P5.
        def token():
            nonlocal cursor
            while cursor < len(raw):
                if raw[cursor:cursor + 1] == b'#':
                    newline = raw.find(b'\n', cursor)
                    cursor = len(raw) if newline < 0 else newline + 1
                elif raw[cursor] in b' \r\n\t':
                    cursor += 1
                else:
                    break
            begin = cursor
            while cursor < len(raw) and raw[cursor] not in b' \r\n\t#':
                cursor += 1
            if cursor == begin:
                raise TrafficError('Truncated PGM header/data')
            return raw[begin:cursor]

        magic = token()
        if magic not in (b'P2', b'P5'):
            raise TrafficError('Traffic map image must be P2 or P5 PGM')
        width, height, maximum = int(token()), int(token()), int(token())
        if width < 1 or height < 1 or maximum < 1 or maximum > 65535:
            raise TrafficError('Invalid PGM dimensions or maximum')
        count = width * height
        if magic == b'P2':
            pixels = [int(token()) for _ in range(count)]
        else:
            if cursor >= len(raw) or raw[cursor] not in b' \r\n\t':
                raise TrafficError('PGM header has no binary-data separator')
            cursor += 2 if raw[cursor:cursor + 2] == b'\r\n' else 1
            size = 1 if maximum < 256 else 2
            payload = raw[cursor:cursor + count * size]
            if len(payload) != count * size:
                raise TrafficError('Truncated binary PGM')
            pixels = (list(payload) if size == 1 else
                      [int.from_bytes(payload[i:i + 2], 'big')
                       for i in range(0, len(payload), 2)])
        free = data.get('free_thresh', 0.25)
        occupied = data.get('occupied_thresh', 0.65)
        if (not 0 <= free < occupied <= 1 or
                data.get('negate', 0) not in (0, 1)):
            raise TrafficError('Invalid trinary map thresholds')
        blocked = set()
        for index, pixel in enumerate(pixels):
            if not 0 <= pixel <= maximum:
                raise TrafficError('PGM pixel exceeds maximum')
            value = pixel / maximum
            probability = value if data.get('negate', 0) else 1.0 - value
            # Chỉ ô thấp hơn free_thresh mới được coi là trống; vùng chưa biết cũng bị chặn.
            if probability >= free:
                blocked.add((index % width, height - 1 - index // width))
        return cls(width, height, resolution, origin, blocked, radius)

    # Trừ origin rồi quay ngược yaw để đưa tọa độ map về hệ của lưới ảnh.
    def _local(self, point):
        x, y = point[0] - self.origin[0], point[1] - self.origin[1]
        cosine, sine = math.cos(self.origin[2]), math.sin(self.origin[2])
        return cosine * x + sine * y, -sine * x + cosine * y

    # Thử hình tròn robot với các ô vật cản gần nó và biên bản đồ.
    def valid(self, point, radius=None):
        """Reject disks touching an occupied/unknown pixel or map boundary."""
        radius = self.radius if radius is None else radius
        x, y = self._local(_point(point))
        resolution = self.resolution
        if (x - radius < 0 or y - radius < 0 or
                x + radius >= self.width * resolution or
                y + radius >= self.height * resolution):
            return False
        for gx in range(math.floor((x - radius) / resolution),
                        math.floor((x + radius) / resolution) + 1):
            for gy in range(math.floor((y - radius) / resolution),
                            math.floor((y + radius) / resolution) + 1):
                if (gx, gy) in self.blocked:
                    dx = max(gx * resolution - x, 0, x - (gx + 1) * resolution)
                    dy = max(gy * resolution - y, 0, y - (gy + 1) * resolution)
                    if dx * dx + dy * dy <= radius * radius:
                        return False
        return True

    # Nav2 gán cost inscribed theo khoảng cách giữa TÂM các ô, khác với
    # khoảng cách từ thân robot tới hình vuông ô vật cản. Lưu mask này riêng
    # để cổng vận tốc không chặn nhầm đường Smac hợp lệ sát góc ô.
    def inflation_clear(self, start, end, inscribed_radius):
        """Reject segments entering the static Nav2 inscribed-cell mask."""
        if (type(inscribed_radius) not in (int, float) or
                not math.isfinite(inscribed_radius) or inscribed_radius < 0):
            raise TrafficError('inscribed_radius must be a finite nonnegative number')
        radius = float(inscribed_radius)
        mask = self._inflation_cache.get(radius)
        if mask is None:
            span = math.ceil(radius / self.resolution)
            offsets = tuple((dx, dy) for dx in range(-span, span + 1)
                            for dy in range(-span, span + 1)
                            if math.hypot(dx, dy) * self.resolution <= radius + 1e-12)
            forbidden = set()
            # blocked đã gồm ô vật cản và ô chưa biết. Mask chỉ sinh một lần
            # cho mỗi bán kính vì bản đồ PGM không đổi trong vòng đời node.
            for gx, gy in self.blocked:
                for dx, dy in offsets:
                    x, y = gx + dx, gy + dy
                    if 0 <= x < self.width and 0 <= y < self.height:
                        forbidden.add((x, y))
            mask = OccupancyGrid(self.width, self.height, self.resolution,
                                 self.origin, forbidden, radius=0.0)
            self._inflation_cache[radius] = mask
        # Mask đã thể hiện footprint Nav2: không cộng bán kính thân lần nữa.
        # Kiểm tra cả đoạn với từng ô mask để không bỏ lọt ô cắt giữa hai mẫu.
        # Bên gọi vẫn phải kiểm tra đĩa thân + biên tường trên lưới PGM gốc.
        return mask.segment_clear(start, end, radius=0.0)

    # Thử toàn bộ dải quét của hình tròn robot với từng ô vật cản gần đoạn.
    # Đo hình học chính xác để không cần cộng đệm lấy mẫu: một đường Nav2
    # hợp lệ cách tường 0.231 m vẫn đi được với bán kính kiểm tra 0.230 m.
    def segment_clear(self, start, end, radius=None):
        """Reject a swept disk touching occupied cells or leaving the map."""
        radius = self.radius if radius is None else radius
        a, b = self._local(_point(start)), self._local(_point(end))
        resolution = self.resolution
        low_x, high_x = min(a[0], b[0]), max(a[0], b[0])
        low_y, high_y = min(a[1], b[1]), max(a[1], b[1])
        # Map là hình chữ nhật lồi: hai đầu an toàn thì cả đoạn ở trong map.
        # Giữ quy ước biên của valid(): biên trên/phải không được chạm tới.
        if (low_x - radius < 0 or low_y - radius < 0 or
                high_x + radius >= self.width * resolution or
                high_y + radius >= self.height * resolution):
            return False
        # Epsilon chỉ bảo thủ tại biên tiếp xúc số thực, không giảm bán kính.
        limit = radius + 1e-12
        square_limit = limit * limit
        dx, dy = b[0] - a[0], b[1] - a[1]
        square_length = dx * dx + dy * dy
        # Chỉ duyệt hộp bao dải quét; membership của blocked là phép tra set.
        gx_low = max(0, math.floor((low_x - limit) / resolution))
        gx_high = min(self.width - 1, math.floor((high_x + limit) / resolution))
        gy_low = max(0, math.floor((low_y - limit) / resolution))
        gy_high = min(self.height - 1, math.floor((high_y + limit) / resolution))
        for gx in range(gx_low, gx_high + 1):
            # Chỉ xét lát dải quét ở cột gx, thay vì cả hình chữ nhật bao
            # đường chéo. Nới cột theo bán kính rồi chiếu khoảng t lên y:
            # mọi ô có thể chạm thân xe vẫn nằm trong khoảng bảo thủ này.
            # Phép kiểm hình học chính xác bên dưới không thay đổi.
            column_low, column_high = gy_low, gy_high
            if abs(dx) > 1e-12:
                enter = (gx * resolution - limit - a[0]) / dx
                leave = ((gx + 1) * resolution + limit - a[0]) / dx
                t_low = max(0., min(enter, leave))
                t_high = min(1., max(enter, leave))
                if t_low > t_high:
                    continue
                y0, y1 = a[1] + dy * t_low, a[1] + dy * t_high
                column_low = max(gy_low, math.floor((min(y0, y1) - limit) / resolution))
                column_high = min(gy_high, math.floor((max(y0, y1) + limit) / resolution))
            for gy in range(column_low, column_high + 1):
                if (gx, gy) not in self.blocked:
                    continue
                left, bottom = gx * resolution, gy * resolution
                right, top = left + resolution, bottom + resolution
                if _segment_rect(a, b, (left, bottom, right, top)):
                    return False
                # Nếu đoạn không cắt ô, khoảng cách nhỏ nhất nằm ở một
                # đầu đoạn hoặc một góc ô chiếu lên đoạn; xét cả hai loại.
                for point in (a, b):
                    px = max(left - point[0], 0, point[0] - right)
                    py = max(bottom - point[1], 0, point[1] - top)
                    if px * px + py * py <= square_limit:
                        return False
                for x, y in ((left, bottom), (left, top),
                             (right, bottom), (right, top)):
                    fraction = (0.0 if square_length == 0 else max(0.0, min(
                        1.0, ((x - a[0]) * dx + (y - a[1]) * dy) / square_length)))
                    px, py = x - a[0] - fraction * dx, y - a[1] - fraction * dy
                    if px * px + py * py <= square_limit:
                        return False
        return True
