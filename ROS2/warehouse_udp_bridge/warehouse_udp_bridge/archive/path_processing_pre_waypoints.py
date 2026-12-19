"""Dẫn vào dock và bo góc trước khi đăng ký quyền; không đổi đích nhiệm vụ."""
from dataclasses import dataclass
from functools import lru_cache
import math
from pathlib import Path

import yaml

from .continuous_path import rounded_path


@dataclass(frozen=True)
class PathSeed:
    """Đích hỏi planner và phần còn lại; khác với đích cuối gửi từ SCADA."""

    seed: tuple
    remaining: tuple = ()
    phase: int = -1


class NativePathProcessor:
    """Cấu hình mặc định tắt; factory dùng cùng catalog điểm approach đã duyệt."""

    def __init__(self, values, config_path, topology):
        from .traffic import TrafficError
        self.topology, self.docks = topology, []
        if not isinstance(values, dict) or type(values.get('enabled', False)) is not bool:
            raise TrafficError('Invalid path_processing configuration')
        self.enabled = values.get('enabled', False)
        if not self.enabled:
            return
        if not topology.spatial.get('native_navigation'):
            raise TrafficError('path_processing requires native_navigation')
        # Map tĩnh không đổi trong vòng đời topology: nhớ các cạnh đã kiểm
        # để ba robot không lặp phép đo hình học mỗi giây. Costmap động
        # không dùng cache này; IsPathValid vẫn phải chạy ở mỗi request.
        self._clear_segment = lru_cache(maxsize=8192)(topology.occupancy.segment_clear)
        defaults = dict(corner_trim=.57, simplify_tolerance=.025, spacing=.025,
                        turn_back=.6, lateral_offset=1.3, waypoint_tolerance=.25,
                        corridor_half_width=.18)
        for key, default in defaults.items():
            value = values.get(key, default)
            limit = 2. if key in ('turn_back', 'lateral_offset') else .8
            if (type(value) not in (int, float) or not math.isfinite(value)
                    or not .001 <= value <= limit):
                raise TrafficError('Invalid path_processing.'+key)
            setattr(self, key, float(value))
        if self.spacing > .025 or self.simplify_tolerance > .05:
            raise TrafficError('Path processing sampling is too coarse')
        filename = values.get('geometry')
        if not isinstance(filename, str) or not filename:
            raise TrafficError('path_processing.geometry is required')
        geometry = yaml.safe_load((Path(config_path).parent/filename).read_text())
        identities = set()
        for cell in geometry['cells']:
            for port in cell['ports'].values():
                identity = port['id']
                pose, approach = port['pose'], port['approach']
                if (identity in identities or len(pose) != 3 or len(approach) != 2
                        or any(type(v) not in (int, float) or not math.isfinite(v)
                               for v in (*pose, *approach))):
                    raise TrafficError('Invalid or duplicate dock approach')
                identities.add(identity)
                yaw = math.radians(pose[2])
                direction = (math.cos(yaw), math.sin(yaw))
                length = math.dist(pose[:2], approach)
                expected = tuple(pose[i]-length*direction[i] for i in (0, 1))
                if (length < .4 or math.dist(expected, approach) > .01
                        or not self.clear(approach, pose[:2])):
                    raise TrafficError('Dock approach is blocked or disagrees with heading')
                self.docks.append(dict(id=identity, goal=tuple(pose[:2]), yaw=yaw, length=length))

    def clear(self, start, end):
        """Đĩa thân xe phải nằm trong cả vùng sàn và map vật lý."""
        return self._clear_segment(
            tuple(start), tuple(end), self.topology.navigation_radius)

    def select(self, mission, goal, yaw, pose):
        """Tiến qua các điểm dẫn trong cùng một chuyến, không quay lại điểm đã qua."""
        from .traffic import TrafficError
        goal = tuple(goal)
        match = next((d for d in self.docks if math.dist(d['goal'], goal) < 1e-5
                      and abs(math.atan2(math.sin(yaw-d['yaw']), math.cos(yaw-d['yaw']))) < .05),
                     None)
        if match is None:
            return PathSeed(goal)
        key = (*goal, yaw)
        state = getattr(mission, 'dock_guide', None)
        if state is None or state['key'] != key:
            axis = (math.cos(yaw), math.sin(yaw))
            lateral = (axis[1], -axis[0])
            approach = tuple(goal[i]-match['length']*axis[i] for i in (0, 1))
            behind = tuple(approach[i]-self.turn_back*axis[i] for i in (0, 1))
            choices = [tuple(behind[i]+side*self.lateral_offset*lateral[i] for i in (0, 1))
                       for side in (-1., 1.)]
            choices = [p for p in choices if self.clear(p, behind)]
            if not choices or not self.clear(behind, goal):
                raise TrafficError('dock_approach_blocked')
            entry = min(choices, key=lambda p: math.dist(p, pose))
            state = mission.dock_guide = dict(
                key=key, phase=0, waypoints=(entry, behind), axis=axis,
                length=match['length'], dock_id=match['id'])
        delta = (goal[0]-pose[0], goal[1]-pose[1])
        along = sum(delta[i]*state['axis'][i] for i in (0, 1))
        cross = abs(delta[0]*state['axis'][1]-delta[1]*state['axis'][0])
        # Đã ở đoạn thẳng vào dock hoặc gần đích: không kéo xe ra đường chính.
        if math.dist(goal, pose) <= .4 or (
                -.08 <= along <= state['length']+.15 and cross <= self.corridor_half_width):
            state['phase'] = 2
        while state['phase'] < 2:
            current = state['waypoints'][state['phase']]
            after = state['waypoints'][1] if state['phase'] == 0 else goal
            length = math.dist(current, after)
            vector = tuple((after[i]-current[i])/length for i in (0, 1))
            delta_corner = tuple(pose[i]-current[i] for i in (0, 1))
            passed = (sum(delta_corner[i]*vector[i] for i in (0, 1)) >= .55*self.corner_trim
                      and abs(delta_corner[0]*vector[1]-delta_corner[1]*vector[0])
                      <= .3*self.corner_trim)
            if math.dist(pose, current) > self.waypoint_tolerance and not passed:
                break
            state['phase'] += 1
        # Chỉ rời corridor thật sự mới cần tiếp cận lại; nhiễu vài cm không đổi pha.
        if state['phase'] == 2 and cross > .5 and math.dist(goal, pose) > .6:
            state['phase'] = 0
        phase = state['phase']
        remaining = (*state['waypoints'][phase:], goal)
        return PathSeed(remaining[0], tuple(remaining[1:]), phase)

    def _resample(self, points):
        from .traffic import TrafficError
        result = [tuple(points[0])]
        for start, end in zip(points, points[1:]):
            count = math.ceil(math.dist(start, end)/self.spacing)
            for i in range(1, count+1):
                result.append(tuple(start[k]+(end[k]-start[k])*i/count for k in (0, 1)))
            if len(result) > 4096:
                raise TrafficError('processed_path_too_long')
        return tuple(result)

    def candidates(self, points, seed):
        """Đường mượt được thử trước; fallback cũng phải qua Nav2 kiểm toàn tuyến."""
        from .native_path import reservation_polyline
        from .traffic import TrafficError
        rows = tuple(tuple(p) for p in points)
        if not rows or math.dist(rows[-1], seed.seed) > .10:
            raise TrafficError('native_path_endpoint_too_far')
        rows = (*rows, seed.seed, *seed.remaining)
        compact = [rows[0]]
        for point in rows[1:]:
            if math.dist(point, compact[-1]) > 1e-8:
                compact.append(point)
        if not all(self.clear(a, b) for a, b in zip(compact, compact[1:])):
            raise TrafficError('processed_path_static_blocked')
        simplified = reservation_polyline(compact, tolerance=self.simplify_tolerance)
        rounded = rounded_path(simplified, self.clear, trim=self.corner_trim, spacing=self.spacing)
        choices = []
        if all(self.clear(a, b) for a, b in zip(rounded, rounded[1:])):
            choices.append(self._resample(rounded))
        raw = self._resample(compact)
        if not choices or choices[0] != raw:
            choices.append(raw)
        return choices
