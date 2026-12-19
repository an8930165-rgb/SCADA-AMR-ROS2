"""Quản lý quyền vào IN/OUT/Q, các bước tiếp cận trạm và điều kiện nhả trạm sau khi robot rời đi."""

# CÁCH ĐỌC CHO NGƯỜI MỚI
# 1. Đọc lớp/hàm chính để biết đầu vào và trạng thái được lưu.
# 2. Đọc các callback/tick để theo dõi dữ liệu và quyết định.
# 3. Đọc nhánh chờ/lỗi cuối cùng; tọa độ dùng mét, góc ROS dùng radian.

# 1. Phụ thuộc và kiểu dữ liệu.
import xml.etree.ElementTree as ElementTree
from pathlib import Path
from dataclasses import dataclass
from functools import lru_cache
import math
import threading
import time
import yaml

# 2. Luồng xử lý và các khối chức năng.
@dataclass(frozen=True)
class DockStage:
    """Một goal nội bộ; chỉ chặng final mới hoàn thành đích SCADA."""

    kind: str
    port: str
    pose: tuple
    final: bool = False

class DockRoutes:
    """Chỉ factory bật chức năng này; tọa độ lấy từ catalog dùng chung."""

    # KHỞI TẠO: chuẩn bị dữ liệu, subscription/client/timer cần dùng; đọc phần này trước để biết đối tượng giữ những trạng thái nào.
    def __init__(self, values, config_path, topology):
        from warehouse_udp_bridge.factory.traffic.validation import TrafficError
        if not isinstance(values, dict) or type(values.get('enabled', False)) is not bool:
            raise TrafficError('Invalid dock_navigation configuration')
        self.enabled, self.ports = values.get('enabled', False), []
        self.wait_points = []
        self.port_wait_points = {}
        self.direct_waiting_enabled = bool(getattr(topology, 'spatial', {}).get('factory_coordination'))
        self.operating_area = getattr(topology, 'operating_area', None)
        if not self.enabled:
            return
        if not (topology.spatial.get('native_navigation')
                and topology.spatial.get('continuous_tracking')):
            raise TrafficError('dock_navigation requires continuous native navigation')
        for key, default, limit in [('waypoint_xy_tolerance', .15, .25),
                                    ('waypoint_yaw_tolerance_deg', 15., 30.)]:
            value = values.get(key, default)
            if (type(value) not in (int, float) or not math.isfinite(value)
                    or not .01 <= value <= limit):
                raise TrafficError('Invalid dock_navigation.'+key)
            setattr(self, key, float(value))
        self.waypoint_yaw_tolerance = math.radians(self.waypoint_yaw_tolerance_deg)
        tree_path = Path(config_path).parent/values.get(
            'waypoint_behavior_tree', 'navigate_to_pose_waypoint.xml')
        follow = ElementTree.parse(tree_path).getroot().find('.//FollowPath')
        if (follow is None or follow.get('controller_id') != 'FollowWaypoint'
                or follow.get('goal_checker_id') != 'waypoint_goal_checker'):
            raise TrafficError('Invalid waypoint behavior tree')
        self.waypoint_behavior_tree = str(tree_path.resolve())
        filename = values.get('geometry')
        if not isinstance(filename, str) or not filename:
            raise TrafficError('dock_navigation.geometry is required')
        self.radius = topology.navigation_radius
        # Map tĩnh bất biến; costmap động được kiểm lại ở registered-path action.
        self._segment_clear = lru_cache(maxsize=8192)(topology.occupancy.segment_clear)
        geometry = yaml.safe_load((Path(config_path).parent/filename).read_text())
        names = set()
        for cell in geometry['cells']:
            waiting = cell.get('waiting', {}).get('pose')
            if waiting is not None:
                invalid = any(type(v) not in (int, float) or not math.isfinite(v)
                              for v in waiting)
                if (len(waiting) != 3 or invalid
                        or not self.clear(waiting[:2], waiting[:2])):
                    raise TrafficError('Invalid dock waiting point')
                self.wait_points.append((*waiting[:2], math.radians(waiting[2])))
            for port in cell['ports'].values():
                pose, approach, identity = port['pose'], port['approach'], port['id']
                if (identity in names or len(pose) != 3 or len(approach) != 2
                        or any(type(v) not in (int, float) or not math.isfinite(v)
                               for v in (*pose, *approach))):
                    raise TrafficError('Invalid dock catalog')
                names.add(identity)
                yaw = math.radians(pose[2])
                axis = (math.cos(yaw), math.sin(yaw))
                length = math.dist(pose[:2], approach)
                expected = tuple(pose[k]-length*axis[k] for k in (0, 1))
                if (length < .4 or math.dist(expected, approach) > .01
                        or not self.clear(approach, pose[:2])):
                    raise TrafficError('Blocked or misaligned dock approach')
                self.ports.append(dict(id=identity, pose=(*pose[:2], yaw),
                                       approach=tuple(approach), axis=axis, length=length))
                if waiting is not None:
                    self.port_wait_points[identity] = tuple(waiting[:2])

    def clear(self, start, end):
        """Kiểm toàn bộ thân xe trên đoạn, không chỉ tâm của hai đầu."""
        return self._segment_clear(tuple(start), tuple(end), self.radius)

    def direct_from_wait(self, port, pose):
        """Q cùng công đoạn được tới thẳng IN/OUT, vẫn để Nav2 kiểm vật cản.

        Chỉ bỏ goal approach bắt buộc khi xe thực sự ở gần Q tương ứng.
        Q của công đoạn khác hoặc đoạn nối cắt vùng cấm vẫn dùng chặng cũ.
        """
        waiting = self.port_wait_points.get(port['id'])
        return (self.direct_waiting_enabled and waiting is not None
                and math.dist(pose[:2], waiting) <= max(.25, self.waypoint_xy_tolerance)
                and self.clear(pose[:2], port['pose'][:2])
                and (self.operating_area is None or self.operating_area.segment_clear(
                    pose[:2], port['pose'][:2], self.radius)))

    def _inside(self, port, pose):
        delta = tuple(pose[k]-port['approach'][k] for k in (0, 1))
        along = sum(delta[k]*port['axis'][k] for k in (0, 1))
        across = abs(delta[0]*port['axis'][1]-delta[1]*port['axis'][0])
        return .35 <= along <= port['length']+.2 and across <= .30

    def build(self, pose, target):
        """Ra khỏi dock cũ, tới approach mới, rồi mới vào điểm phục vụ."""
        if not self.enabled:
            return ()
        goal = tuple(target[k] for k in ('x', 'y', 'yaw'))
        destination = next((p for p in self.ports
                            if math.dist(p['pose'][:2], goal[:2]) < 1e-4), None)
        if destination is None:
            # Đích tự do: để Nav2 tự lập đường tới đúng pose người vận hành chọn.
            return ()
        if self.direct_from_wait(destination, pose):
            return (DockStage('final', destination['id'], goal, True),)
        stages = []
        if not self._inside(destination, pose):
            sources = [p for p in self.ports if self._inside(p, pose)]
            if sources:
                source = min(sources, key=lambda p: math.dist(p['pose'][:2], pose[:2]))
                angle = math.atan2(-source['axis'][1], -source['axis'][0])
                stages.append(DockStage('exit', source['id'], (*source['approach'], angle)))
            # Giữa các trạm, Nav2 tự chọn đường; không chèn goal tại tim góc.
            arrival = (*destination['approach'], destination['pose'][2])
            delta = math.atan2(math.sin(pose[2]-arrival[2]), math.cos(pose[2]-arrival[2]))
            if (math.dist(pose[:2], arrival[:2]) > self.waypoint_xy_tolerance
                    or abs(delta) > self.waypoint_yaw_tolerance or stages):
                stages.append(DockStage('approach', destination['id'], arrival))
        stages.append(DockStage('final', destination['id'], goal, True))
        return tuple(stages)

class DockNavigationMixin:
    """Giữ target/id của journal; chỉ đổi đích điều hướng nội bộ theo chặng."""

    # KHỞI TẠO: chuẩn bị dữ liệu, subscription/client/timer cần dùng; đọc phần này trước để biết đối tượng giữ những trạng thái nào.
    def __init__(self, *args, **kwargs):
        super().__init__(*args, **kwargs)
        # Khóa mặt dock dùng chung cho lệnh thủ công và tự động. Khác với
        # đặt chỗ hàng hóa của scheduler và quyền đường của coordinator.
        self.dock_access = StationManager(release_distance=.65, conflict_distance=.70)
        # Callback của nhiều robot có thể đến đồng thời. Khóa này làm việc
        # xét/cấp dock và chọn Q thành một thao tác, tránh cấp trùng chỗ.
        self.dock_lock = threading.RLock()

    def _plan(self, key, purpose):
        mission = self.missions[key]
        catalog = getattr(self.map, 'dock_routes', None)
        if (catalog is not None and catalog.enabled
                and not hasattr(mission, 'dock_stages')):
            pose = self.contexts[key]._state.pose.snapshot(
                ('x', 'y', 'yaw'), time.monotonic(), .6)
            if pose['state'] == 'fresh':
                mission.dock_stages = catalog.build(
                    tuple(pose[k] for k in ('x', 'y', 'yaw')), mission.record['target'])
                mission.dock_stage_index = 0
                self._select_dock_stage(mission)
        if getattr(mission, 'dock_transition', None) is not None:
            return  # Chưa có odom dừng mới thì tuyệt đối chưa gửi chặng khác.
        if not self._prepare_dock_access(key, mission):
            return
        super()._plan(key, purpose)

    def _select_dock_stage(self, mission):
        if not mission.dock_stages:
            return
        stage = mission.dock_stages[mission.dock_stage_index]
        mission.navigation_target = dict(zip(('x', 'y', 'yaw'), stage.pose))
        mission.navigation_stage_final = stage.final
        # Các cơ chế resume/recovery quay lại CHẶNG đang chạy, không bỏ qua
        # điểm thoát/approach để nhảy thẳng tới đích cuối của nghiệp vụ.
        mission.original_target = stage.pose[:2]
        if stage.final:
            mission.navigation_tolerances = (
                self.map.spatial['arrival_xy_tolerance'],
                self.map.spatial['arrival_yaw_tolerance'])
        else:
            mission.navigation_tolerances = (
                self.map.dock_routes.waypoint_xy_tolerance,
                self.map.dock_routes.waypoint_yaw_tolerance)

    def _plan_failed(self, key, mission, serial, reason):
        if (reason == 'planner_failed' and self.missions.get(key) is mission
                and mission.plan_serial == serial and getattr(mission,'dock_stages',())):
            target=mission.original_target
            observations=self._dock_observations()
            if any(peer!=key and row['fresh'] and
                   math.dist(row['pose'][:2],target)<2*self.map.navigation_radius+.05
                   for peer,row in observations.items()):
                # Chỉ phân loại tạm thời khi có xe thật, dữ liệu mới ở đúng
                # đích chặng. Không đánh đồng mọi lỗi planner với tắc giao thông.
                reason='peer_goal_blocked'
        return super()._plan_failed(key,mission,serial,reason)

    def _dock_observations(self):
        now, rows = time.monotonic(), {}
        for key, context in self.contexts.items():
            pose = context._state.pose.snapshot(('x', 'y', 'yaw'), now, .6)
            rows[key] = dict(fresh=pose['state'] == 'fresh',
                             pose=tuple(pose[k] for k in ('x', 'y', 'yaw')))
        return rows

    def _acquire_dock(self, key, stage, observations):
        port = next(p for p in self.map.dock_routes.ports if p['id'] == stage.port)
        with self.dock_lock:
            return self.dock_access.acquire(stage.port, key, port['pose'], observations)

    def _prepare_dock_access(self, key, mission):
        with self.dock_lock:
            if (mission.cancel_requested or mission.fault
                    or mission.record['state'] in TERMINAL):
                return False
            return self._prepare_dock_access_locked(key, mission)

    def _prepare_dock_access_locked(self, key, mission):
        if not getattr(mission, 'dock_stages', ()) or mission.yielding:
            return True
        stage = mission.dock_stages[mission.dock_stage_index]
        if not stage.final or not stage.port:
            return True
        observations = self._dock_observations()
        if self._acquire_dock(key, stage, observations):
            return True
        # Không đỗ lâu tại approach trên tim đường. Chọn một Q có sẵn
        # trong vùng phục vụ, tránh thân xe và điểm chờ đã được xe khác nhận.
        reserved = [m.dock_wait_point for k, m in self.missions.items()
                    if k != key and m.record['state'] not in TERMINAL
                    and getattr(m, 'dock_wait_point', None) is not None]
        free = [p for p in self.map.dock_routes.wait_points
                if all(o['fresh'] and math.dist(p[:2], o['pose'][:2]) >= .70
                       for k, o in observations.items() if k != key)
                and all(math.dist(p[:2], q[:2]) >= .70 for q in reserved)]
        if not free:
            # Không có chỗ chờ an toàn: đứng yên, đợi dữ liệu/quyền mới;
            # không dùng timer planner để kết luận nhầm đã kẹt điều hướng.
            now = time.monotonic()
            mission.plan_at = mission.backup_replan_at = now
            self.coordinator._continuous_waiting.add(key)
            mission.record['reason'] = 'waiting_dock_space:'+stage.port
            return False
        waiting = min(free, key=lambda p: math.dist(p[:2], observations[key]['pose'][:2]))
        port = next(p for p in self.map.dock_routes.ports if p['id'] == stage.port)
        insert = (DockStage('wait', stage.port, waiting),
                  DockStage('approach', stage.port, (*port['approach'], port['pose'][2])))
        i = mission.dock_stage_index
        mission.dock_stages = (*mission.dock_stages[:i], *insert, *mission.dock_stages[i:])
        mission.dock_wait_point = waiting
        self._select_dock_stage(mission)
        return True

    def _refresh_maneuver_reason(self, key, mission):
        super()._refresh_maneuver_reason(key, mission)
        if (getattr(mission, 'dock_stages', ()) and not mission.yielding
                and not mission.fault and not mission.cancel_requested
                and mission.record['state'] not in TERMINAL
                and mission.record.get('reason') is None):
            stage = mission.dock_stages[mission.dock_stage_index]
            mission.record['reason'] = 'dock_'+stage.kind+':'+stage.port

    def _wait_at_departure(self, key, mission, now):
        if getattr(mission, 'dock_transition', None) is not None:
            return True
        return super()._wait_at_departure(key, mission, now)

    def _finish(self, key, state, reason=None):
        mission = self.missions[key]
        if not getattr(mission, 'dock_stages', ()):
            return super()._finish(key, state, reason)
        if (state == 'succeeded' and not getattr(mission, 'navigation_stage_final', True)
                and not mission.yielding and not mission.cancel_requested and not mission.fault):
            # Hàm cha đã xác nhận terminal và pose của đúng UUID chặng.
            # Đóng quyền, nhả phần đường tương lai, giữ thân xe là vật cản;
            # chờ một mẫu dừng mới trước khi lập tuyến cho chặng tiếp theo.
            mission.dock_transition = self.coordinator.robots[key].version
            self.coordinator._continuous_waiting.add(key)
            mission.serial += 1  # Loại mọi callback lập đường trễ của chặng vừa kết thúc.
            mission.plan_serial += 1
            mission.finishing = mission.switching = True
            mission.path_valid = False
            mission.native_last_plan = None
            mission.native_final_since = None
            context = self.contexts[key]
            context._path.clear()
            context._feedback = None
            mission.record.update(state='executing', reason='dock_changing_stage')
            self.coordinator.complete(key, time.monotonic())
            return
        mission.dock_transition = None
        if state in TERMINAL:
            with self.dock_lock:
                self.dock_access.depart(key)
                self.dock_access.waiters = [w for w in self.dock_access.waiters if w[1] != key]
            mission.dock_wait_point = None
        super()._finish(key, state, reason)

    # VÒNG TRẠNG THÁI: mỗi lượt xét dữ liệu hiện có rồi tiến một bước; robot vẫn được Nav2 điều khiển qua action/topic.
    def tick(self):
        before = self._last_tick
        super().tick()
        catalog = getattr(self.map, 'dock_routes', None)
        if before == self._last_tick or catalog is None or not catalog.enabled:
            return
        observations = self._dock_observations()
        with self.dock_lock:
            self.dock_access.release_departed(observations)
        if self.frozen or self.readiness() is not None:
            return
        for key, mission in tuple(self.missions.items()):
            version = getattr(mission, 'dock_transition', None)
            if (version is None or mission.record['state'] in TERMINAL
                    or mission.cancel_requested or mission.fault):
                continue
            robot = self.coordinator.robots[key]
            if not (robot.state == 'idle' and robot.stopped and robot.version > version):
                continue
            stage = mission.dock_stages[mission.dock_stage_index]
            if stage.kind == 'wait':
                if not self._acquire_dock(key, stage, observations):
                    mission.record['reason'] = 'waiting_dock:'+stage.port
                    continue
                mission.dock_wait_point = None
            mission.dock_stage_index += 1
            # Xe đợi tại Q cùng công đoạn: khi dock được nhả, đi thẳng vào
            # IN/OUT, không quay ra approach rồi quay trở lại. Q khác công
            # đoạn vẫn giữ approach để không cắt ngang mặt bằng.
            if stage.kind == 'wait' and mission.dock_stage_index < len(mission.dock_stages)-1:
                next_stage = mission.dock_stages[mission.dock_stage_index]
                port = next((p for p in catalog.ports if p['id'] == stage.port), None)
                if (next_stage.kind == 'approach' and port is not None
                        and catalog.direct_from_wait(port, observations[key]['pose'])):
                    mission.dock_stage_index += 1
            self._select_dock_stage(mission)
            mission.dock_transition = None
            mission.route = None
            mission.finishing = mission.switching = False
            mission.pending_result = None
            mission.initial_attempts = mission.replans = mission.resume_plans = 0
            mission.backup_replan_at = time.monotonic()
            self._plan(key, 'initial')

class StationManager:
    # KHỞI TẠO: chuẩn bị dữ liệu, subscription/client/timer cần dùng; đọc phần này trước để biết đối tượng giữ những trạng thái nào.
    def __init__(self, release_distance=.45, conflict_distance=.50):
        self.release_distance = release_distance
        self.conflict_distance = conflict_distance
        self.owners = {}
        self.waiters = []

    def blocker(self, station, robot, pose, observations):
        for other, key, point in self.waiters:
            if other == station or math.dist(point, pose[:2]) < self.conflict_distance:
                if key != robot:
                    return key
                break
        for name, held in self.owners.items():
            nearby = name == station or math.dist(held['point'], pose[:2]) < self.conflict_distance
            if held['robot'] != robot and nearby:
                return held['robot']
        for key, value in observations.items():
            if key != robot and (not value.get('fresh') or
                                 math.dist(value['pose'][:2], pose[:2]) < self.conflict_distance):
                return key
        return None

    def acquire(self, station, robot, pose, observations, **fields):
        """Tên khác nhau vẫn xung đột nếu hai điểm phục vụ quá gần nhau."""
        owner = self.owners.get(station)
        if owner is not None and owner['robot'] == robot:
            # Đã phục vụ xong thì không giành lượt kế tiếp trước xe đang chờ.
            # Scheduler sẽ đưa xe còn chắn trạm ra điểm chờ để FIFO tiến lên.
            if owner.get('departing') and self.blocker(station, robot, pose, observations):
                row = (station, robot, tuple(pose[:2]))
                if row not in self.waiters:
                    self.waiters.append(row)
                return False
            owner['departing'] = False
            self.waiters = [w for w in self.waiters if w[1] != robot]
            return True
        row = (station, robot, tuple(pose[:2]))
        if row not in self.waiters:
            self.waiters.append(row)
        if self.blocker(station, robot, pose, observations):
            return False
        self.owners[station] = dict(robot=robot, point=list(pose[:2]), departing=False,
                                    station=fields.get('logical_station', station))
        self.waiters = [w for w in self.waiters if w[1] != robot]
        return True

    def depart(self, robot):
        """Đánh dấu đã phục vụ xong; robot còn ở đó thì vẫn giữ quyền."""
        for owner in self.owners.values():
            if owner['robot'] == robot:
                owner['departing'] = True

    def departing_for(self, robot):
        return any(o['robot'] == robot and o.get('departing') for o in self.owners.values())

    def blocks_waiter(self, robot, observations):
        observation = observations[robot]
        if not observation.get('fresh'):
            return False
        for station, key, point in self.waiters:
            if key == robot:
                continue
            owner = self.owners.get(station)
            if owner and owner['robot'] == robot:
                return True
            if math.dist(observation['pose'][:2], point) < self.conflict_distance:
                return True
        return False

    def release(self, station, robot, observation):
        owner = self.owners.get(station)
        if owner is None:
            return True
        if owner['robot'] != robot or not observation.get('fresh'):
            return False
        if math.dist(owner['point'], observation['pose'][:2]) <= self.release_distance:
            return False
        del self.owners[station]
        return True

    def release_departed(self, observations):
        """Được gọi từng tick, kể cả khi goal kế tiếp chưa kết thúc; bỏ qua góc/vận tốc."""
        released = []
        for station, owner in list(self.owners.items()):
            if owner.get('departing') and self.release(
                    station, owner['robot'], observations[owner['robot']]):
                released.append(station)
        return released

    def restore(self, station, robot, pose, **fields):
        self.owners[station] = dict(robot=robot, point=list(pose[:2]), departing=False,
                                    station=fields.get('logical_station', station))

# 3. Liên kết nội bộ sau định nghĩa để tránh vòng import.
from warehouse_udp_bridge.factory.robot.state import TERMINAL
