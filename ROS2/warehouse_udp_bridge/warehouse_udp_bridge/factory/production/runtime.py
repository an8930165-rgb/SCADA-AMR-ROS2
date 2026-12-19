"""Nối sổ hàng và bộ lập lịch với ngữ cảnh ROS; truy vấn UDP đọc snapshot nhất quán và các sự kiện giờ thực."""

# CÁCH ĐỌC CHO NGƯỜI MỚI
# 1. Đọc lớp/hàm chính để biết đầu vào và trạng thái được lưu.
# 2. Đọc các callback/tick để theo dõi dữ liệu và quyết định.
# 3. Đọc nhánh chờ/lỗi cuối cùng; tọa độ dùng mét, góc ROS dùng radian.

# 1. Phụ thuộc và kiểu dữ liệu.
from collections import OrderedDict
from pathlib import Path
import copy
import hashlib
import math
import re
import time
import traceback
import uuid
import yaml

# 2. Luồng xử lý và các khối chức năng.
class FactoryRuntime:
    # KHỞI TẠO: chuẩn bị dữ liệu, subscription/client/timer cần dùng; đọc phần này trước để biết đối tượng giữ những trạng thái nào.
    def __init__(self, gateway, config_path, store):
        self.gateway, self.folder = gateway, Path(store)
        self._requested_emergency_stop = None
        self.robot_ids = tuple(gateway.contexts)
        path = Path(config_path)
        self.config = yaml.safe_load(path.read_text())
        if self.config.get('schema_version') != 1 or self.config.get('layout') != 'factory':
            raise ValueError('invalid_factory_config')
        if gateway.layout_agreement.expected['layout_id'] != 'factory':
            raise ValueError('factory_layout_mismatch')
        geometry_path = (path.parent/self.config['geometry']).resolve()
        if geometry_path.parent != path.parent.resolve():
            raise ValueError('factory_geometry_path_invalid')
        self.geometry = yaml.safe_load(geometry_path.read_text())
        # Đổi tên file hình học không được làm journal hàng cũ mất tương thích.
        # Chỉ chuẩn hóa đúng dòng đường dẫn; mọi thay đổi giá trị/comment khác
        # vẫn đổi checksum như trước.
        signature_input = path.read_bytes().replace(b'geometry: layout.yaml',
                                                   b'geometry: factory_stations.yaml')
        self.signature = hashlib.sha256(signature_input+geometry_path.read_bytes()).hexdigest()
        for name in ('service_seconds', 'arrival_xy_tolerance', 'arrival_yaw_tolerance',
                     'arrival_settle_seconds', 'station_release_distance', 'station_conflict_distance', 'aging_seconds',
                     'source_interval', 'shipping_interval', 'navigation_retry_seconds'):
            n = self.config[name]
            if type(n) not in (int, float) or not math.isfinite(n) or not .01 <= n <= 600:
                raise ValueError('invalid_factory_parameter:'+name)
        if type(self.config['navigation_retry_limit']) is not int or not 0 <= self.config['navigation_retry_limit'] <= 3:
            raise ValueError('invalid_factory_navigation_retry_limit')
        if type(self.config['continuous_feed']) is not bool:
            raise ValueError('invalid_factory_feed')
        durations = self.config['process_seconds']
        if len(durations) != 8 or any(type(n) not in (int, float) or not math.isfinite(n) or not 0 <= n <= 600 for n in durations):
            raise ValueError('invalid_factory_process_times')
        if (not 3 <= len(self.robot_ids) <= 5 or
                not set(self.robot_ids) <= set(self.config['default_roles']) or
                any(r not in factory_inventory_ROLES for r in self.config['default_roles'].values())):
            raise ValueError('invalid_factory_roles')
        pads = [p['robot'] for p in self.geometry['chargers']]
        if (len(self.geometry['cells']) != 8 or len(pads) != len(set(pads)) or
                not set(self.robot_ids) <= set(pads)):
            raise ValueError('invalid_factory_geometry')
        points = [p['pose'] for c in self.geometry['cells'] for p in c['ports'].values()]
        points += [c['waiting']['pose'] for c in self.geometry['cells']]
        points += [p['pose'] for p in self.geometry['chargers']]
        for pose in points:
            if len(pose) != 3 or any(type(n) not in (int, float) or not math.isfinite(n) for n in pose) or abs(pose[2]) > 180:
                raise ValueError('invalid_factory_pose')
            if not gateway.traffic.map.navigation_segment_clear(pose[:2], pose[:2]):
                raise ValueError('factory_point_blocked')
            pose[2] = math.radians(pose[2])
        self.scheduler, self.error, self.last_sim = None, '', None
        self.last_tick, self.snapshots = 0., OrderedDict()

    def session(self):
        a = self.gateway.layout_agreement
        if a.readiness() != 'ready':
            return None
        session = a.sources.get('sim', (0, {}))[1].get('sim_session_id', '')
        return session if re.fullmatch('[0-9a-f]{32}', session) else None

    # VÒNG TRẠNG THÁI: mỗi lượt xét dữ liệu hiện có rồi tiến một bước; robot vẫn được Nav2 điều khiển qua action/topic.
    def tick(self):
        # Lỗi nghiệp vụ chỉ khóa tự động, không được làm mất socket UDP của cả đội.
        try:
            self._tick()
        except Exception as error:
            if not self.error:
                self.error = (type(error).__name__+': '+str(error))[:96]
                self.gateway.get_logger().error('Factory fault: '+traceback.format_exc())
        if self.error:
            self._stop_faulted_navigation()

    def _stop_faulted_navigation(self):
        if self.scheduler is None:
            return
        driver = self.scheduler.driver
        # Chỉ hủy các lệnh thuộc bộ tự động; không hủy goal thủ công của người vận hành.
        for robot in self.robot_ids:
            try:
                driver.cancel_wait(robot)
                job = self.scheduler.data['jobs'].get(robot)
                if job is not None and job.get('leg'):
                    driver.cancel(robot, job['leg'])
                power = getattr(driver, 'power', None)
                charging = power.states.get(robot) if power else None
                if charging and charging.get('leg'):
                    driver.cancel(robot, charging['leg'])
            except Exception:
                # Giữ fault và thử lại có kiểm soát ở nhịp sau; không giả đã hủy thành công.
                pass

    # VÒNG NỘI BỘ: xử lý một nhịp đã được lớp bên ngoài giới hạn tần số và kiểm soát lỗi.
    def _tick(self):
        now = time.monotonic()
        if now-self.last_tick < .20:
            return
        self.last_tick = now
        session = self.session()
        if session is None:
            return
        try:
            if self.scheduler is None or self.scheduler.data['session'] != session:
                self.scheduler = FactoryScheduler(FactoryInventory(session, self.folder,
                                                                   self.config, self.signature, robot_ids=self.robot_ids), self.config, self.geometry,
                                                  getattr(self, 'driver_type', RosWarehouseDriver)(self.gateway, session))
                power = getattr(self.gateway, 'battery', None)
                if power is not None: self.scheduler.driver.power = power
                self.error, self.last_sim = '', None
                self.snapshots.clear()
                if self._requested_emergency_stop is not None:
                    self.scheduler.set_emergency_stop(self._requested_emergency_stop)
            sim = self.gateway.contexts['robot_1']._sim_time()
            if sim is None or self.error:
                return
            if self.last_sim is not None and sim < self.last_sim-.5:
                raise ValueError('simulation_clock_reset')
            self.last_sim = sim
            observations = self.scheduler.driver.observe()
            healthy = all(o['fresh'] for o in observations.values())
            healthy &= all(c._state._clock_advanced_at is not None and
                           now-c._state._clock_advanced_at < .6 for c in self.gateway.contexts.values())
            if self.scheduler.data['mode'] == 'takeover' or (self.scheduler.data['mode'] == 'manual_pending' and not self.scheduler.data['jobs']):
                for robot in self.robot_ids:
                    self.scheduler.driver.cancel_wait(robot)
            power = getattr(self.scheduler.driver, 'power', None)
            if power:
                power.tick(sim, self.scheduler.data, observations, self.scheduler.driver, session, healthy)
            self.scheduler.tick(sim, healthy)
            if power: power.after_tick(self.scheduler.data)
        except (OSError, ValueError, KeyError, TypeError) as error:
            self.error = str(error)[:96]
            self.gateway.get_logger().error('Factory paused: '+self.error)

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
            return 'factory_fault'
        if self.emergency_stop:
            return 'emergency_stop'
        if robot_id is not None:
            mode = self.operator_mode(robot_id)
            if mode != 'manual':
                return 'manual_takeover_pending' if mode == 'taking_over' else 'automatic_mode'
        power = getattr(self.gateway, 'battery', None)
        if power and self.scheduler is not None and (
                self.operator_mode(robot_id) == 'manual' if robot_id is not None else
                self.scheduler.data['mode'] == 'manual') and (
                    power.manual_busy(robot_id) if robot_id is not None else power.manual_busy()):
            return 'battery_transition'
        return ('automatic_mode' if robot_id is None and self.scheduler is not None
                and self.scheduler.data['mode'] != 'manual' else None)

    # LỆNH NGHIỆP VỤ: kiểm tra yêu cầu rồi cập nhật trạng thái điều khiển; kết quả cuối phải chờ các bước xác nhận.
    def control(self, packet):
        if packet['type'] != 'factory_control':
            raise ValueError('factory_control_required')
        if self.scheduler is None or self.session() != packet['session_id']:
            raise ValueError('factory_session_changed')
        if self.error:
            if packet['action'] in ('manual_takeover', 'auto_cancel'):
                self._stop_faulted_navigation()
                return
            raise ValueError('factory_fault:'+self.error)
        self.scheduler.control(packet['action'], packet['robot_id'], self.last_sim or 0.,
                               packet.get('role'), packet.get('assignment_revision'))

    # TRUY VẤN: tạo phản hồi cho SCADA từ trạng thái hiện có; đây không phải yêu cầu cho robot di chuyển.
    def query(self, packet):
        if self.scheduler is None:
            raise ValueError('factory_not_ready')
        d, kind = self.scheduler.data, packet['type']
        if packet.get('session_id', d['session']) != d['session']:
            raise ValueError('factory_session_changed')
        base = dict(session_id=d['session'], revision=d['revision'])
        if kind == 'get_factory_state':
            # Những trang robot phía sau đọc cùng snapshot này, không ghép nhiều revision.
            snapshot = copy.deepcopy(d)
            # Trạng thái điều hướng có thể đổi cả khi thiếu nguồn khiến tick
            # nghiệp vụ tạm dừng. Lấy cùng lúc với snapshot, không sửa phase
            # giao dịch hay cộng/trừ hàng chỉ để cập nhật trạng thái màn hình.
            navigation = getattr(self.scheduler.driver, 'navigation_snapshot', None)
            snapshot['_navigation'] = {
                robot: navigation(robot, d['jobs'].get(robot, {}).get('leg')) if navigation else
                dict(navigation_state='idle', navigation_reason='')
                for robot in self.scheduler.robots}
            self.snapshots[d['revision']] = (time.monotonic(), snapshot)
            self.snapshots.move_to_end(d['revision'])
            while len(self.snapshots) > 4:
                self.snapshots.popitem(last=False)
            stations = []
            for i, b in enumerate(d['buffers']):
                state = 2 if b['process'] is not None and b['process'] <= (
                    self.last_sim or 0.) and b['output'] == 2 else int(b['process'] is not None)
                incoming = sum(j['edge']+1 == i for j in d['jobs'].values())
                outgoing = sum(j['edge'] == i and j['step'] == 0 for j in d['jobs'].values())
                stations.append([b['input'], b['output'], state,
                                 round(max(0., (b['process'] or 0.)-(self.last_sim or 0.)), 1),
                                 b['completed'], incoming, outgoing])
            cargo = [d['cargo'][r]['stage'] if d['cargo'][r] else 0 for r in self.scheduler.robots]
            return dict(base, type='factory_state', mode=d['mode'], running=d['running'] and not self.error,
                        emergency_stop=d['emergency_stop'],
                        status=self.error, stations=stations, cargo=cargo,
                        robot_ids=list(self.scheduler.robots),
                        totals=[d['supplied'], d['shipped'], d['supplied']-d['shipped']],
                        last_event=d['sequence'], first_event=d['events'][0]['seq'],
                        layout_revision=self.gateway.layout_agreement.expected['layout_revision'])
        if kind == 'get_factory_robot':
            item = self.snapshots.get(packet['snapshot_revision'])
            if item is None or time.monotonic()-item[0] > 3.:
                raise ValueError('factory_snapshot_expired')
            d = item[1]
            base['revision'] = d['revision']
            if not 0 <= packet['offset'] < len(self.scheduler.robots):
                raise ValueError('invalid_offset')
            robot = self.scheduler.robots[packet['offset']]
            j = d['jobs'].get(robot)
            return dict(base, type='factory_robot', task_robot=robot, task_id=j['id'] if j else None,
                        control_mode=operator_mode(d, robot),
                        phase=j['phase'] if j else 'idle', source='OUT_%02d' % (j['edge']+1) if j else None,
                        destination='IN_%02d' % (j['edge']+2) if j else None,
                        station=self.scheduler.port(j) if j else None, step=j['step'] if j else 0,
                        leg_id=j['leg'] if j else None, reason=j['reason'] if j else '',
                        role=d['roles'][robot], pending_role=d['pending_roles'][robot],
                        assignment_revision=d['role_revisions'][robot], suspended=d['suspended'][robot],
                        cargo_stage=d['cargo'][robot]['stage'] if d['cargo'][robot] else 0,
                        assigned_utc_ms=j.get('assigned_utc_ms') if j else None,
                        **d.get('_navigation', {}).get(robot, dict(
                            navigation_state='idle', navigation_reason='')))
        if kind == 'get_factory_events':
            rows = [e for e in d['events'] if e['seq'] > packet['cursor']][:2]
            def reply():
                return dict(base, type='factory_events', first_event=d['events'][0]['seq'],
                            last_event=d['sequence'], events=rows,
                            next_cursor=rows[-1]['seq'] if rows else max(packet['cursor'], d['sequence']))
            # UTC và thời lượng tăng số byte của một event. Tự giảm còn một
            # event/trang khi cần; không tăng giới hạn UDP 1.024 byte.
            from warehouse_udp_bridge.factory.communication.protocol import encode_control
            while rows:
                payload = reply()
                ctx = self.gateway.contexts[packet['robot_id']]
                envelope = dict(version=2, request_id=packet['request_id'],
                                robot_id=packet['robot_id'], bridge_id=ctx._state.bridge_id, **payload)
                try:
                    encode_control(envelope)
                    return payload
                except ValueError:
                    if len(rows) == 1:
                        raise ValueError('factory_event_reply_too_large')
                    rows.pop()
            return reply()
        raise ValueError('unsupported_factory_query')

class RosWarehouseDriver:
    # KHỞI TẠO: chuẩn bị dữ liệu, subscription/client/timer cần dùng; đọc phần này trước để biết đối tượng giữ những trạng thái nào.
    def __init__(self, gateway, session):
        self.gateway, self.session = gateway, session
        self.cancel_sent = set()
        self.waiting_sent = {}
        self.waiting_legs = {}
        self.waiting_retries = {}
        self.waiting_at = {}
        self.route_lengths = OrderedDict()
        self._route_signature = None

    def route_length(self, start, target):
        """Dự trù pin theo tuyến tĩnh; không tạo chặng, vùng quyền hoặc goal."""
        topology = self.gateway.traffic.map
        signature = topology.route_signature()
        if self._route_signature != signature:
            self.route_lengths.clear()
            self._route_signature = signature
        start, target = tuple(start[:2]), tuple(target[:2])
        # Gom các tọa độ dao động nhỏ vào ô 5 cm. Ô CHỈ là khóa cache pin,
        # không đổi pose hay dải quyền. Chỉ tái dùng khi hai đoạn nối từ
        # tọa độ thật tới mẫu cache đều lọt thân xe, rồi CỘNG chiều dài nối.
        # Vì vậy kết quả là chiều dài một tuyến khả thi, không cắt góc tường.
        key = tuple(math.floor(value / .05) for point in (start, target) for value in point)
        old = self.route_lengths.get(key)
        if old is not None:
            origin, destination, length = old
            if (length is not None and
                    all(a == b or topology.occupancy.segment_clear(
                        a, b, topology.navigation_robot_radius)
                        for a, b in ((start, origin), (destination, target)))):
                self.route_lengths.move_to_end(key)
                return length + math.dist(start, origin) + math.dist(destination, target)
            if start == origin and target == destination:
                self.route_lengths.move_to_end(key)
                return length
        try:
            # Peer động do traffic xử lý; phép tính pin chỉ dùng bản đồ tĩnh.
            length = topology.route_distance(start, target)
        except TrafficError:
            length = None
        self.route_lengths[key] = (start, target, length)
        self.route_lengths.move_to_end(key)
        if len(self.route_lengths) > 256:
            self.route_lengths.popitem(last=False)
        return length

    # QUAN SÁT: đọc dữ liệu robot để phục vụ quyết định; quan sát không đồng nghĩa gửi thêm goal.
    def observe(self):
        now, rows = time.monotonic(), {}
        for key, ctx in self.gateway.contexts.items():
            p = ctx._state.pose.snapshot(('x', 'y', 'yaw'), now, .6)
            v = ctx._state.velocity.snapshot(('linear', 'angular'), now, .6)
            fresh = p['state'] == 'fresh' and v['state'] == 'fresh'
            rows[key] = dict(pose=(p['x'], p['y'], p['yaw']), fresh=fresh,
                             sample_id=ctx._state.velocity.stamp,
                             stopped=fresh and abs(v['linear']) <= .015 and
                             abs(v['angular']) <= .03 and ctx._stopped_since is not None and
                             now-ctx._stopped_since >= .4)
        return rows

    def idle(self, robot):
        return self.gateway.contexts[robot]._readiness() is None

    def _packet(self, robot, kind, ident, **fields):
        ctx = self.gateway.contexts[robot]
        owner = uuid.uuid5(uuid.NAMESPACE_URL, 'warehouse-auto:'+self.session+robot).hex
        lease = ctx._ledger.lease(owner)
        packet = dict(version=2, type=kind, request_id=uuid.uuid4().hex,
                      robot_id=robot, client_id=owner, command_id=ident,
                      command_seq=lease['floor']+1, bridge_id=ctx._state.bridge_id,
                      lease_id=lease['lease'], **fields)
        record, error, new = ctx._ledger.admit(packet, ctx._sim_time())
        if error or not new:
            raise ValueError(error or 'auto_command_duplicate')
        return record

    def navigate(self, robot, ident, pose, task, station):
        self.waiting_sent.pop(robot, None)
        self.waiting_legs.pop(robot, None)
        if task != 'WAIT':
            self.waiting_retries.pop(robot, None)
            self.waiting_at.pop(robot, None)
        record = self._packet(robot, 'navigate', ident,
                              pose=dict(x=pose[0], y=pose[1], yaw=pose[2]),
                              label='AUTO '+station+' '+task[:8])
        # Cùng bộ điều phối/ActionClient của thủ công; không xuất cmd_vel riêng.
        self.gateway.contexts[robot]._send_navigation(record)

    def result(self, robot, ident):
        record = self.gateway.contexts[robot]._ledger.records.get(ident)
        return record['state'] if record else 'unknown'

    def failure_reason(self, robot, ident):
        record = self.gateway.contexts[robot]._ledger.records.get(ident)
        return record.get('reason', '') if record else ''

    def navigation_snapshot(self, robot, ident=None):
        """Chiếu trạng thái Nav2/điều phối sang nghiệp vụ, không sửa sổ hàng.

        `phase=travel` là bước của giao dịch lấy/giao hàng, không chứng minh
        xe đang tiến. Chỉ đọc mission đúng leg để không gán lỗi của goal mới
        hoặc chuyến thủ công vào một hồ sơ tự động cũ.
        """
        ident = ident or self.waiting_legs.get(robot)
        if not ident:
            return dict(navigation_state='idle', navigation_reason='')
        context = self.gateway.contexts[robot]
        record = context._ledger.records.get(ident)
        if record is None:
            return dict(navigation_state='unknown', navigation_reason='navigation_record_missing')
        reason = record.get('reason') or ''
        state = record['state']
        if state in TERMINAL:
            status = ('arrived' if state == 'succeeded' else
                      'canceling' if state == 'canceled' else 'fault')
            return dict(navigation_state=status, navigation_reason=str(reason or state)[:64])
        traffic = getattr(self.gateway, 'traffic', None)
        mission = getattr(traffic, 'missions', {}).get(robot)
        if mission is None or mission.record.get('id') != ident:
            return dict(navigation_state='unknown',
                        navigation_reason='navigation_mission_unconfirmed')
        source = getattr(mission, 'native_source_recovery', None)
        source_phase = source.get('phase') if source else None
        if mission.cancel_requested or state == 'canceling':
            status = 'canceling'
        elif source_phase in ('waiting_data', 'stopping', 'stable', 'replanning'):
            status = 'waiting_data' if source_phase == 'waiting_data' else 'recovering'
        elif mission.fault:
            status = 'fault'
            reason = mission.fault
        elif getattr(mission, 'native_waiting_for_data', False) or reason == 'waiting_for_data':
            status = 'waiting_data'
        elif getattr(mission, 'native_replan_hold', None):
            status = 'recovering'
        elif state == 'unknown':
            status = 'unknown'
        else:
            coordinator = getattr(traffic, 'coordinator', None)
            robot_state = getattr(coordinator, 'robots', {}).get(robot)
            paused = robot in getattr(coordinator, '_spatial_paused', ())
            if (paused or getattr(robot_state, 'blockers', ())
                    or getattr(mission, 'yielding', False) or getattr(mission, 'switching', False)):
                status = 'waiting_traffic'
            elif getattr(mission, 'planning', False) or reason in ('planning_route', 'source_recovering'):
                status = 'recovering'
            else:
                status = 'travel'
        # Giới hạn mã lý do để trang UDP vẫn nhỏ; không đưa traceback hay
        # nội dung exception dài vào giao diện người vận hành.
        return dict(navigation_state=status, navigation_reason=str(reason)[:64])

    def cancel(self, robot, ident):
        if (robot, ident) in self.cancel_sent or self.result(robot, ident) in TERMINAL:
            return
        self.cancel_sent.add((robot, ident))
        record = self._packet(robot, 'cancel', uuid.uuid4().hex, target_command_id=ident)
        self.gateway.contexts[robot]._cancel_navigation(record, ident)

    def wait(self, robot, pose):
        retry = False
        if self.waiting_sent.get(robot) == tuple(pose):
            ident = self.waiting_legs.get(robot)
            # Chỉ thử lại lỗi có peer thật chiếm đích chặng, tối đa hai lần.
            # Không coi cache "đã gửi" là bằng chứng đã tới Q sau ABORTED.
            if (not ident or self.result(robot, ident) != 'aborted'
                    or self.failure_reason(robot, ident) != 'peer_goal_blocked'
                    or self.waiting_retries.get(robot, 0) >= 2
                    or time.monotonic()-self.waiting_at.get(robot, 0.) < 5.):
                return
            retry = True
        else:
            self.waiting_retries[robot] = 0
        observation = self.observe()[robot]
        if not observation['fresh'] or math.dist(observation['pose'][:2], pose[:2]) < .10:
            return
        if retry:
            self.waiting_retries[robot] = self.waiting_retries.get(robot, 0)+1
        ident = uuid.uuid4().hex
        self.navigate(robot, ident, pose, 'WAIT', 'WAIT')
        self.waiting_sent[robot] = tuple(pose)
        self.waiting_legs[robot] = ident
        self.waiting_at[robot] = time.monotonic()

    def cancel_wait(self, robot):
        # Tiếp quản thủ công phải hủy cả chặng đỗ chờ do bộ tự động tạo.
        ident = self.waiting_legs.get(robot)
        if ident:
            self.cancel(robot, ident)
            if self.result(robot, ident) in TERMINAL:
                # Goal đỗ đã hủy không còn chứng minh robot đã tới Q. Nếu
                # giữ cache này, auto_start sẽ bỏ qua mãi cùng điểm chờ.
                self.waiting_legs.pop(robot, None)
                self.waiting_sent.pop(robot, None)
                self.waiting_retries.pop(robot, None)
                self.waiting_at.pop(robot, None)

# 3. Liên kết nội bộ sau định nghĩa để tránh vòng import.
from warehouse_udp_bridge.factory.production.inventory import FactoryInventory
from warehouse_udp_bridge.factory.production.scheduler import FactoryScheduler
from warehouse_udp_bridge.factory.robot.state import TERMINAL
from warehouse_udp_bridge.factory.traffic.validation import TrafficError
from warehouse_udp_bridge.factory.production.inventory import ROLES as factory_inventory_ROLES
from warehouse_udp_bridge.factory.production.scheduler import operator_mode
