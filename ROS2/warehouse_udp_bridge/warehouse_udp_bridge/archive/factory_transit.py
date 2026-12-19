"""Chọn tim góc nối đường từ catalog; Nav2 vẫn tự tìm đường giữa các đích."""
import math
from .floor_escape import navigation_grid


class FactoryTransit:
    def __init__(self, geometry, topology):
        self.topology = topology
        layout = geometry.get('circulation')
        self.axes = None if layout is None else (
            float(layout['lower_axis_y']), float(layout['upper_axis_y']))
        self.connectors = () if layout is None else tuple(
            sorted((*layout['connectors_x'], *layout['side_axis_x'])))

    def corners(self, start, end):
        if self.axes is None or math.dist(start, end) < .25:
            return ()
        grid = navigation_grid(self.topology)
        if (self.topology.navigation_segment_clear(start, end) and grid is not None
                and grid.segment_clear(start, end, self.topology.navigation_radius+.05)):
            return ()
        bottom, top = self.axes
        first = min(self.axes, key=lambda y: abs(start[1]-y))
        last = min(self.axes, key=lambda y: abs(end[1]-y))
        candidates = []
        for x in self.connectors if first != last else (None,):
            raw = [tuple(start), (start[0], first)]
            if x is not None:raw.extend(((x, first), (x, last)))
            raw.extend(((end[0], last), tuple(end)))
            path = []
            for point in raw:
                if not path or math.dist(path[-1], point) > .01:path.append(point)
            if not all(self.topology.navigation_segment_clear(a, b)
                       for a, b in zip(path, path[1:])):continue
            # Chỉ đặt góc ở vùng rộng đủ thân + phần co raster + sai số bám.
            # Không đưa robot tới mép chữ L rồi mới yêu cầu đổi hướng.
            simplified = [path[0]]
            for i in range(1, len(path)-1):
                a, b, c = simplified[-1], path[i], path[i+1]
                cross = (b[0]-a[0])*(c[1]-b[1])-(b[1]-a[1])*(c[0]-b[0])
                if abs(cross) > 1e-6:simplified.append(b)
            simplified.append(path[-1])
            grid = navigation_grid(self.topology)
            if grid is not None and any(not grid.valid(p, self.topology.navigation_radius+.05)
                                        for p in simplified[1:-1]):continue
            length = sum(math.dist(a, b) for a, b in zip(simplified, simplified[1:]))
            candidates.append((length, tuple(simplified)))
        if not candidates:return ()
        path = min(candidates)[1]
        return tuple((*path[i], math.atan2(path[i+1][1]-path[i][1],
                                           path[i+1][0]-path[i][0]))
                     for i in range(1, len(path)-1))
