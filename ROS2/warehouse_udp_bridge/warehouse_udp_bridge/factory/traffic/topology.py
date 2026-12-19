"""Đọc mô tả giao thông và kết hợp bản đồ với quy tắc hình học."""

# CÁCH ĐỌC CHO NGƯỜI MỚI
# 1. Đọc lớp/hàm chính để biết đầu vào và trạng thái được lưu.
# 2. Đọc các callback/tick để theo dõi dữ liệu và quyết định.
# 3. Đọc nhánh chờ/lỗi cuối cùng; tọa độ dùng mét, góc ROS dùng radian.

# 1. Phụ thuộc và kiểu dữ liệu.
from collections import OrderedDict
from pathlib import Path
import heapq
import math
import yaml
from warehouse_udp_bridge.factory.traffic.coordination.routes import SpatialTrafficMixin

# 2. Luồng xử lý và các khối chức năng.
class TrafficMap(SpatialTrafficMixin):
    """Build collision-checked routes and identify swept conflict regions."""

    # Đọc traffic.yaml và map ROS thật; không dùng hình nền SCADA để kiểm tra vật cản.
    @classmethod
    def load(cls, config_path, map_path=None):
        """Load topology and its ROS occupancy map without importing ROS."""
        config_path = Path(config_path)
        data = yaml.safe_load(config_path.read_text(encoding='utf-8'))
        map_path = map_path or config_path.parent / data['map']
        radius = _positive(data.get(
            'navigation_robot_radius', data.get('robot_radius', 0.18)),
            'navigation_robot_radius')
        occupancy = OccupancyGrid.load(map_path, radius)
        area = None
        if data.get('operating_area_map'):
            area = OccupancyGrid.load(config_path.parent / data['operating_area_map'], radius)
            if ((area.width, area.height, area.resolution, area.origin) !=
                    (occupancy.width, occupancy.height, occupancy.resolution, occupancy.origin)):
                raise TrafficError('Operating area geometry differs from physical map')
            # Các vùng xám là cấm phần mềm. Mọi phép chọn đích, nhường và lùi
            # dùng chung giao của map vật lý với vùng hoạt động này.
            occupancy = OccupancyGrid(occupancy.width, occupancy.height,
                                      occupancy.resolution, occupancy.origin,
                                      occupancy.blocked | area.blocked, radius)
        result = cls.from_dict(data, occupancy)
        result.operating_area = area
        result.operating_area_path = (
            str((config_path.parent / data['operating_area_map']).resolve())
            if area is not None else None)
        from warehouse_udp_bridge.factory.production.stations import DockRoutes
        if data.get('path_processing', {}).get('enabled'):
            raise TrafficError('Legacy path_processing replaced by dock_navigation')
        result.dock_routes = DockRoutes(data.get('dock_navigation', {}), config_path, result)
        # Tính mask tĩnh khi nạp cấu hình, trước khi nhận lệnh/heartbeat.
        # Map nhà máy lớn làm lần tính đầu mất gần 1 s: để trong submit()
        # sẽ chặn callback clock/layout và khiến goal kế tiếp bị từ chối.
        # Đây vẫn chính mask/bán kính cũ; không nới điều kiện kiểm tra.
        if result.policy == 'spatial_horizon' and result.spatial.get('native_navigation'):
            anchor = next(iter(result.waypoints.values()))
            result.occupancy.inflation_clear(anchor, anchor, result.nav2_inscribed_radius)
        return result

    # Kiểm tra mọi vùng, waypoint và cạnh graph trước khi cho phép điều phối.
    @classmethod
    def from_dict(cls, data, occupancy):
        """Validate topology and permit injected occupancy for tests."""
        result = cls()
        if not isinstance(data, dict) or data.get('schema_version') != 1:
            raise TrafficError('Unsupported traffic schema_version')
        result.robot_radius = _positive(
            data.get('robot_radius', 0.18), 'robot_radius')
        # Thân đi sát tường và phong bì tránh robot khác là hai kích thước riêng.
        # YAML cũ chưa có trường mới giữ nguyên bán kính điều hướng trước đây.
        result.navigation_robot_radius = _positive(
            data.get('navigation_robot_radius', result.robot_radius),
            'navigation_robot_radius')
        if result.navigation_robot_radius > result.robot_radius:
            raise TrafficError('navigation_robot_radius exceeds robot_radius')
        result.freshness_timeout = _positive(
            data.get('freshness_timeout', 1.5), 'freshness_timeout')
        result.blocked_timeout = _positive(
            data.get('blocked_timeout', 15), 'blocked_timeout')
        result.max_leg_length = _positive(
            data.get('max_leg_length', 0.30), 'max_leg_length')
        result.reservation_margin = _positive(
            data.get('reservation_margin', 0.15), 'reservation_margin')
        result.policy = data.get('policy', 'whole_route_atomic')
        if result.policy not in ('whole_route_atomic', 'rolling_horizon', 'spatial_horizon'):
            raise TrafficError('Unsupported traffic reservation policy')
        rolling = data.get('rolling_horizon', {})
        if not isinstance(rolling, dict):
            raise TrafficError('rolling_horizon must be a mapping')
        result.lookahead_distance = _positive(
            rolling.get('lookahead_distance', 0.90), 'lookahead_distance')
        result.goal_tolerance = _positive(
            rolling.get('goal_tolerance', 0.25), 'goal_tolerance')
        result.configure_spatial(data.get('spatial_horizon', {}))
        result.critical_sections = []
        seen_sections = set()
        for row in rolling.get('critical_sections', []):
            identity = row.get('id') if isinstance(row, dict) else None
            kind = row.get('kind') if isinstance(row, dict) else None
            rect = row.get('rect') if isinstance(row, dict) else None
            if (not isinstance(identity, str) or not identity or
                    not identity.isascii() or len(identity) > 32 or
                    identity in seen_sections or
                    kind not in ('intersection', 'corridor')):
                raise TrafficError('Invalid critical section id/kind')
            if not isinstance(rect, list) or len(rect) != 4:
                raise TrafficError('Critical section rect needs four numbers')
            low, high = _point(rect[:2]), _point(rect[2:])
            if low[0] >= high[0] or low[1] >= high[1]:
                raise TrafficError('Critical section rectangle has no area')
            exit_distance = _positive(
                row.get('exit_distance', 0.12), 'exit_distance')
            result.critical_sections.append(CriticalSection(
                identity, kind, tuple(rect), exit_distance))
            seen_sections.add(identity)
        if len(result.critical_sections) > 64:
            raise TrafficError('At most 64 critical sections are supported')
        result.critical_sections = tuple(result.critical_sections)
        result.occupancy = occupancy
        result.operating_area = None
        result.operating_area_path = None
        result.zones = {}
        for row in data.get('zones', []):
            identity, rect = row.get('id'), row.get('rect')
            if (not isinstance(identity, str) or not identity or
                    len(identity) > 32 or
                    not identity.isascii() or identity in result.zones):
                raise TrafficError('Zone IDs require unique ASCII, 1..32')
            if not isinstance(rect, list) or len(rect) != 4:
                raise TrafficError('Zone rect needs [xmin, ymin, xmax, ymax]')
            low, high = _point(rect[:2]), _point(rect[2:])
            if low[0] >= high[0] or low[1] >= high[1]:
                raise TrafficError('Zone rectangle has no area')
            result.zones[identity] = Zone(identity, tuple(rect))
        if not 1 <= len(result.zones) <= 128:
            raise TrafficError('Traffic topology requires 1..128 zones')
        result.zone_rows = tuple(result.zones.values())
        result.waypoints = {
            key: _point(value)
            for key, value in data.get('waypoints', {}).items()}
        if not result.waypoints:
            raise TrafficError('Traffic topology requires waypoints')
        for name, point in result.waypoints.items():
            if not occupancy.valid(point, result.navigation_robot_radius):
                raise TrafficError('Waypoint touches blocked pixel: ' + name)
        result.edges = set()
        for pair in data.get('edges', []):
            if (not isinstance(pair, list) or len(pair) != 2 or
                    any(key not in result.waypoints for key in pair) or
                    pair[0] == pair[1]):
                raise TrafficError('Invalid traffic graph edge')
            a, b = (result.waypoints[key] for key in pair)
            if not occupancy.segment_clear(a, b, result.navigation_robot_radius):
                raise TrafficError('Traffic edge crosses unavailable cells: ' +
                                   str(pair))
            result.edges.add(tuple(pair))
        return result

    # Tính các vùng mà thân robot quét qua trên một đường nhiều đoạn.
    def resources_for_polyline(self, points):
        """Include all regions touched by every connector and route segment."""
        return self._resources(points, self.robot_radius)

    # Gộp vùng của mọi đoạn thành tập hợp để mỗi vùng chỉ xuất hiện một lần.
    def _resources(self, points, margin):
        points = tuple(_point(point) for point in points)
        if not points:
            return frozenset()
        pairs = tuple(zip(points, points[1:])) or ((points[0], points[0]),)
        # Zones chỉ dùng hiển thị ở spatial: lọc hộp bao trước để không quét
        # mọi đoạn Nav2 qua cả 120 ô ở mỗi tick. Phép giao đoạn giữ nguyên.
        bounds = _bounds(points, margin + 1e-12)
        return frozenset(zone.id for zone in self.zone_rows
                         if _bounds_overlap(bounds, zone.rect) and
                         any(_segment_rect(a, b, zone.rect, margin) for a, b in pairs))

    # Trả các vùng thân robot đang chiếm, kể cả khi robot không có nhiệm vụ.
    def resources_at(self, point, radius=None):
        """Report physically occupied regions, including the disk footprint."""
        radius = self.robot_radius if radius is None else radius
        return frozenset(zone.id for zone in self.zone_rows
                         if zone.contains(point, radius))

    # Nối vị trí đầu/đích vào graph, tìm tuyến ngắn rồi chia thành các chặng nhỏ.
    def route_signature(self):
        """Khóa phiên bản cho cache chỉ đọc; không giữ kết quả khi map đổi."""
        return (self.occupancy, self.occupancy.blocked,
                self.navigation_robot_radius, tuple(self.waypoints.items()),
                frozenset(self.edges))

    def _static_graph(self):
        signature = self.route_signature()
        if getattr(self, '_graph_signature', None) != signature:
            graph = {name: [] for name in self.waypoints}
            for a, b in self.edges:
                if self.occupancy.segment_clear(self.waypoints[a], self.waypoints[b],
                                                self.navigation_robot_radius):
                    weight = _distance(self.waypoints[a], self.waypoints[b])
                    graph[a].append((b, weight))
                    graph[b].append((a, weight))
            self._graph_signature = signature
            self._graph = graph
            self._connector_cache = OrderedDict()
        return self._graph

    def _connectors(self, point):
        # Các cổng IN/OUT và điểm sạc không đổi. Một lần kiểm đoạn nối có
        # thể dùng cho nhiều robot; robot động chỉ tạo entry hữu hạn trong LRU.
        self._static_graph()
        if point not in self._connector_cache:
            self._connector_cache[point] = tuple(
                (name, _distance(point, target))
                for name, target in self.waypoints.items()
                if self.occupancy.segment_clear(point, target,
                                                self.navigation_robot_radius))
            if len(self._connector_cache) > 256:
                self._connector_cache.popitem(last=False)
        self._connector_cache.move_to_end(point)
        return self._connector_cache[point]

    def prepare_route_points(self, points):
        """Làm nóng các đoạn tĩnh trước khi mở socket, không phát goal/quyền."""
        self._static_graph()
        for point in points:
            self._connectors(_point(point[:2]))

    def _shortest_route(self, start, target, occupied=()):
        """Cùng Dijkstra cho tuyến thật và dự trù pin, chưa chia chặng/vẽ ô."""
        start, target = _point(start), _point(target)
        peers = []
        for row in occupied:
            point = _point(row[:2])
            radius = (self.robot_radius if len(row) == 2 else
                      _positive(row[2], 'peer radius'))
            peers.append((point, radius))
        if not self.occupancy.valid(start, self.navigation_robot_radius):
            raise TrafficError('Robot start is outside known free space')
        if not self.occupancy.valid(target, self.navigation_robot_radius):
            raise TrafficError('Destination is outside known free space')

        def peers_clear(a, b):
            return all(_point_segment_distance(point, a, b) >
                        self.robot_radius + radius
                        for point, radius in peers)

        points = dict(self.waypoints)
        points['@start'], points['@target'] = start, target
        edges = {key: [] for key in points}

        def connect(a, b, weight):
            if peers_clear(points[a], points[b]):
                edges[a].append((b, weight))
                edges[b].append((a, weight))

        # Chỉ kiểm peer động ở các cạnh đã được kiểm vật cản tĩnh.
        # Không cache kết quả tránh robot khác: vị trí peer thay đổi liên tục.
        for a, neighbors in self._static_graph().items():
            edges[a].extend((b, weight) for b, weight in neighbors
                            if peers_clear(points[a], points[b]))
        for name, weight in self._connectors(start):
            connect('@start', name, weight)
        for name, weight in self._connectors(target):
            connect('@target', name, weight)
        if self.occupancy.segment_clear(start, target, self.navigation_robot_radius):
            connect('@start', '@target', _distance(start, target))
        # Dijkstra: lấy nút có tổng đường ngắn nhất, cập nhật hàng xóm và nhớ nút trước.
        distances, previous = {'@start': 0.0}, {}
        pending = [(0.0, '@start')]
        while pending:
            distance, node = heapq.heappop(pending)
            if distance > distances[node]:
                continue
            if node == '@target':
                break
            for peer, weight in sorted(edges[node]):
                candidate = distance + weight
                if candidate < distances.get(peer, math.inf):
                    distances[peer], previous[peer] = candidate, node
                    heapq.heappush(pending, (candidate, peer))
        if '@target' not in distances:
            raise TrafficError('No collision-free traffic graph route')
        reverse, cursor = [], '@target'
        while cursor != '@start':
            reverse.append(points[cursor])
            cursor = previous[cursor]
        reverse.append(start)
        return tuple(reversed(reverse)), distances['@target']

    def route_distance(self, start, target):
        """Quãng đường tĩnh cho pin; không tạo hàng trăm chặng hoặc ô quyền."""
        return self._shortest_route(start, target)[1]

    def route(self, start, target, occupied=()):
        """Tuyến qua graph và dải quét đã kiểm vật cản/peer như trước."""
        raw, length = self._shortest_route(start, target, occupied)
        # Chia tuyến dài thành chặng ngắn để Nav2 bám tuyến đã kiểm tra và giữ chỗ.
        dense = [raw[0]]
        for a, b in zip(raw, raw[1:]):
            leg_distance = _distance(a, b)
            steps = max(1, math.ceil(leg_distance / self.max_leg_length))
            dense.extend((a[0] + (b[0] - a[0]) * i / steps,
                          a[1] + (b[1] - a[1]) * i / steps)
                         for i in range(1, steps + 1))
        if len(dense) > 256:
            raise TrafficError('Route exceeds 256 constrained legs')
        # Giữ thêm biên dự phòng quanh thân robot; đây không phải inflation của Nav2 costmap.
        resources = self._resources(
            dense, self.robot_radius + self.reservation_margin)
        if not resources:
            raise TrafficError('Route is outside configured traffic regions')
        return Route(tuple(dense), resources, length)

# 3. Liên kết nội bộ sau định nghĩa để tránh vòng import.
from warehouse_udp_bridge.factory.traffic.geometry import _bounds
from warehouse_udp_bridge.factory.traffic.geometry import _bounds_overlap
from warehouse_udp_bridge.factory.traffic.validation import _point
from warehouse_udp_bridge.factory.traffic.validation import Zone
from warehouse_udp_bridge.factory.traffic.validation import _positive
from warehouse_udp_bridge.factory.traffic.validation import CriticalSection
from warehouse_udp_bridge.factory.traffic.validation import OccupancyGrid
from warehouse_udp_bridge.factory.traffic.validation import _segment_rect
from warehouse_udp_bridge.factory.traffic.validation import Route
from warehouse_udp_bridge.factory.traffic.validation import _point_segment_distance
from warehouse_udp_bridge.factory.traffic.validation import TrafficError
from warehouse_udp_bridge.factory.traffic.validation import _distance
