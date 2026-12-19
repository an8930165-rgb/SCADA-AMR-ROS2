"""Nhánh tương thích được tách khỏi luồng factory; giữ để phục hồi và đối chiếu hành vi cũ."""
# CÁCH ĐỌC: xem vai trò file ở trên, sau đó lần lượt đọc các khối bên dưới.
# Các hàm/lớp giữ nguyên thuật toán; chỉ đổi vị trí, gom chức năng và diễn giải.
# Đơn vị: tọa độ mét, góc ROS radian; UTC là giờ thực, /clock là giờ mô phỏng.

# 1. Thư viện nền dùng trong file này.
from pathlib import Path
import math
import re
import time
import yaml


# ────────────────────────────────────────────────────────────────────────
# 2. Khối warehouse_runtime: Nối nghiệp vụ thuần Python với context ROS và các truy vấn UDP có giới hạn.
# ────────────────────────────────────────────────────────────────────────
# LỚP WarehouseRuntime: đọc __init__ để thấy dữ liệu giữ lại,
# rồi đọc các callback/tick để thấy dữ liệu được cập nhật và điều kiện cho phép hành động.
class WarehouseRuntime:
    """Một nguồn dữ liệu chính ở ROS; SCADA chỉ lấy snapshot và gửi yêu cầu."""

    def __init__(self, gateway, config_path, store):
        self.gateway, self.folder = gateway, Path(store).expanduser()
        self._requested_emergency_stop = None
        self.config = yaml.safe_load(Path(config_path).read_text())
        if self.config.get('layout') != 'regular' or self.config.get('schema_version') != 1:
            raise ValueError('invalid_warehouse_config')
        # Thiếu khóa ở cấu hình cũ vẫn dùng chính sách mới; chặn tên chính sách sai.
        if self.config.get('shelf_selection', 'nearest_route') != 'nearest_route':
            raise ValueError('invalid_warehouse_shelf_selection')
        if set(self.config['shelves']) != set(SHELVES):
            raise ValueError('invalid_warehouse_shelves')
        for field in ('service_seconds', 'packing_seconds', 'arrival_xy_tolerance',
                      'arrival_yaw_tolerance', 'station_release_distance',
                      'station_conflict_distance', 'arrival_settle_seconds'):
            n = self.config[field]
            if type(n) not in (int, float) or not math.isfinite(n) or not .01 <= n <= 60.:
                raise ValueError('invalid_warehouse_parameter:'+field)
        for field in ('raw_capacity', 'packed_capacity'):
            if type(self.config[field]) is not int or not 1 <= self.config[field] <= 64:
                raise ValueError('invalid_warehouse_capacity')
        if (type(self.config.get('arrival_retry_limit')) is not int or
                not 0 <= self.config['arrival_retry_limit'] <= 3):
            raise ValueError('invalid_arrival_retry_limit')
        if type(self.config.get('separate_shelf_faces')) is not bool:
            raise ValueError('invalid_separate_shelf_faces')
        defaults = self.config.get('default_roles', DEFAULT_ROLES)
        if (not isinstance(defaults, dict) or set(defaults) != set(ROBOTS) or
                any(role not in ROLES for role in defaults.values())):
            raise ValueError('invalid_warehouse_default_roles')
        self.config['default_roles'] = dict(defaults)
        for row in self.config['shelves'].values():
            if set(row) == {'robot_1', 'robot_2'}:
                row['inbound'], row['supply'] = row.pop('robot_1'), row.pop('robot_2')
            if set(row) != {'inbound', 'supply'}:
                raise ValueError('invalid_warehouse_shelf_faces')
        # YAML dùng độ để dễ đọc, bên trong và UDP/Nav2 chỉ dùng radian.
        sections = list(self.config['stations'].values())
        sections += [v for s in self.config['shelves'].values() for v in s.values()]
        for row in sections:
            for key in ('pose',):
                self._pose(row[key])
                if not gateway.traffic.map.navigation_segment_clear(row[key][:2], row[key][:2]):
                    raise ValueError('warehouse_point_blocked:'+str(row[key]))
        for pose in self.config['waiting'].values():
            self._pose(pose)
            if not gateway.traffic.map.navigation_segment_clear(pose[:2], pose[:2]):
                raise ValueError('warehouse_wait_blocked')
        self.scheduler = None
        self.error = ''
        self.last_sim = None

    @staticmethod
    def _pose(pose):
        if not isinstance(pose, list) or len(pose) != 3 or any(
                type(n) not in (int, float) or not math.isfinite(n) for n in pose):
            raise ValueError('invalid_warehouse_pose')
        if abs(pose[2]) > 180:
            raise ValueError('invalid_warehouse_yaw')
        pose[2] = math.radians(pose[2])

    def session(self):
        agreement = self.gateway.layout_agreement
        if agreement is None or agreement.readiness() != 'ready':
            return None
        value = agreement.sources.get('sim', (0, {}))[1].get('sim_session_id', '')
        return value if re.fullmatch('[0-9a-f]{32}', value) else None

    def tick(self):
        session = self.session()
        if session is None:
            return
        try:
            if self.scheduler is None or self.scheduler.data['session'] != session:
                self.scheduler = MissionScheduler(
                    WarehouseInventory(session, self.folder, self.config['default_roles']), self.config,
                    RosWarehouseDriver(self.gateway, session),
                    recovered_sim=self.gateway.contexts['robot_1']._sim_time() or 0.)
                self.error, self.last_sim = '', None
                if self._requested_emergency_stop is not None:
                    self.scheduler.set_emergency_stop(self._requested_emergency_stop)
            sim = self.gateway.contexts['robot_1']._sim_time()
            if sim is None or self.error:
                return
            if self.last_sim is not None and sim < self.last_sim-.5:
                raise ValueError('simulation_clock_reset')
            self.last_sim = sim
            observations = self.scheduler.driver.observe()
            healthy = all(row['fresh'] for row in observations.values())
            healthy &= all(ctx._state._clock_advanced_at is not None and
                           time.monotonic()-ctx._state._clock_advanced_at < .6
                           for ctx in self.gateway.contexts.values())
            self.scheduler.tick(sim, healthy)
        except (OSError, ValueError, KeyError, TypeError) as error:
            self.error = str(error)[:100]
            self.gateway.get_logger().error('Warehouse paused: '+self.error)

    @property
    def emergency_stop(self):
        return (self._requested_emergency_stop if getattr(self, '_requested_emergency_stop', None) is not None
                else bool(self.scheduler and self.scheduler.data['emergency_stop']))

    def set_emergency_stop(self, active):
        if type(active) is not bool:
            raise ValueError('invalid_emergency_stop')
        self._requested_emergency_stop = active
        if self.scheduler is not None:
            self.scheduler.set_emergency_stop(active, self.last_sim or 0.)

    def operator_mode(self, robot):
        return self.scheduler.operator_mode(robot) if self.scheduler is not None else 'auto'

    def manual_block(self, robot_id=None):
        if self.error:
            return 'warehouse_fault'
        if self.emergency_stop:
            return 'emergency_stop'
        if robot_id is not None:
            mode = self.operator_mode(robot_id)
            return (None if mode == 'manual' else 'manual_takeover_pending'
                    if mode == 'taking_over' else 'automatic_mode')
        if self.scheduler is not None and self.scheduler.data['mode'] != 'manual':
            return 'automatic_mode'
        return None

    def control(self, packet):
        if self.scheduler is None or self.session() != packet['session_id']:
            raise ValueError('warehouse_session_changed')
        if self.error:
            raise ValueError('warehouse_fault:'+self.error)
        if self.gateway.layout_agreement.readiness() != 'ready':
            raise ValueError('layout_source_unavailable')
        self.scheduler.control(packet['action'], packet['robot_id'],
                               self.gateway.contexts[packet['robot_id']]._sim_time() or 0.,
                               role=packet.get('role'),
                               assignment_revision=packet.get('assignment_revision'))

    def query(self, packet):
        scheduler = self.scheduler
        if scheduler is None:
            raise ValueError('warehouse_not_ready')
        d, kind = scheduler.data, packet['type']
        # Session được kiểm ở trang robot/nhật ký để không ghép hai phiên sim khác nhau.
        if packet.get('session_id') is not None and packet['session_id'] != d['session']:
            raise ValueError('warehouse_session_changed')
        base = dict(session_id=d['session'], revision=d['revision'])
        if kind == 'get_warehouse_state':
            return dict(base, type='warehouse_state', mode=d['mode'], running=d['running'],
                        emergency_stop=d['emergency_stop'],
                        status=self.error or scheduler.reason or scheduler.assignment_warning(),
                        masks=[d['masks'][s] for s in SHELVES],
                        reserved_in=[sum(j.get('shelf') == s and j.get('reservation') == 'in'
                                         for j in d['jobs'].values()) for s in SHELVES],
                        reserved_out=[sum(j.get('shelf') == s and j.get('reservation') == 'out'
                                          for j in d['jobs'].values()) for s in SHELVES],
                        buffers=[d['raw'], int(d['processing'] is not None), d['packed']],
                        totals=[d['received'], d['exported'], d['packaged']],
                        cargo=[d['cargo'][r] for r in ROBOTS],
                        cargo_kinds=[d['cargo_kinds'][r] for r in ROBOTS],
                        last_event=d['sequence'], first_event=d['events'][0]['seq'],
                        layout_revision=self.gateway.layout_agreement.expected['layout_revision'])
        if kind == 'get_warehouse_robot':
            robot = ROBOTS[packet['offset']]
            j = d['jobs'].get(robot)
            return dict(base, type='warehouse_robot', task_robot=robot,
                        control_mode=operator_mode(d, robot),
                        task_id=j['id'] if j else None,
                        phase=j['stage'] if j else 'idle',
                        station=scheduler.station_for(j) if j else None,
                        shelf=j['shelf'] if j else None, step=j['step'] if j else 0,
                        leg_id=j['leg'] if j else None, reason=j['reason'] if j else '',
                        load=d['cargo'][robot], role=d['roles'][robot],
                        pending_role=d['pending_roles'][robot],
                        assignment_revision=d['role_revisions'][robot],
                        task_role=job_role(j) if j else None,
                        cargo_kind=d['cargo_kinds'][robot])
        cursor = packet['cursor']
        rows = [e for e in d['events'] if e['seq'] > cursor][:2]
        return dict(base, type='warehouse_events', first_event=d['events'][0]['seq'],
                    last_event=d['sequence'], events=rows,
                    next_cursor=rows[-1]['seq'] if rows else max(cursor, d['sequence']))


# PHỤ THUỘC NỘI BỘ: nạp sau các định nghĩa để tránh vòng import giữa
# hình học, trạng thái và điều phối; import chỉ nạp một lần, không tạo thêm node.
from warehouse_udp_bridge.legacy.warehouse_inventory import DEFAULT_ROLES
from warehouse_udp_bridge.legacy.mission_scheduler import MissionScheduler
from warehouse_udp_bridge.legacy.warehouse_inventory import ROBOTS
from warehouse_udp_bridge.legacy.warehouse_inventory import ROLES
from warehouse_udp_bridge.factory.production.runtime import RosWarehouseDriver
from warehouse_udp_bridge.legacy.warehouse_inventory import SHELVES
from warehouse_udp_bridge.legacy.warehouse_inventory import WarehouseInventory
from warehouse_udp_bridge.legacy.warehouse_inventory import job_role
from warehouse_udp_bridge.factory.production.scheduler import operator_mode
