"""Quyết định nhận việc/về sạc theo pin; phần này quản lý nhiệm vụ, khác node mô phỏng mức pin ở warehouse_sim."""

# CÁCH ĐỌC CHO NGƯỜI MỚI
# 1. Đọc lớp/hàm chính để biết đầu vào và trạng thái được lưu.
# 2. Đọc các callback/tick để theo dõi dữ liệu và quyết định.
# 3. Đọc nhánh chờ/lỗi cuối cùng; tọa độ dùng mét, góc ROS dùng radian.

# 1. Phụ thuộc và kiểu dữ liệu.
from pathlib import Path
import json
import math
import time
import uuid
import yaml

# 2. Luồng xử lý và các khối chức năng.
TERMINAL = {'succeeded', 'aborted', 'canceled', 'rejected'}

class BatteryPolicy:
    # KHỞI TẠO: chuẩn bị dữ liệu, subscription/client/timer cần dùng; đọc phần này trước để biết đối tượng giữ những trạng thái nào.
    def __init__(self, config, pads):
        self.config, self.pads = config, pads
        self.samples, self.received, self.states = {}, {}, {}
        self.session = None
        self.driver = None
        self.sim = 0.
        self.automatic = False

    # QUAN SÁT: đọc dữ liệu robot để phục vụ quyết định; quan sát không đồng nghĩa gửi thêm goal.
    def observe(self, key, value, now=None):
        # Trường pin đi riêng với nav.state; không sửa enum action Nav2.
        try:
            for name in ('percent', 'charge_seconds', 'distance_m', 'sim_time'):
                if type(value[name]) not in (int, float) or not math.isfinite(value[name]): return
            if (not 0 <= value['percent'] <= 100 or value['charge_seconds'] < 0
                    or value['distance_m'] < 0 or not isinstance(value['session'], str)
                    or any(type(value[k]) is not bool for k in ('enabled', 'docked', 'valid'))): return
            old = self.samples.get(key)
            if old and old['session'] == value['session'] and value['sim_time'] < old['sim_time']: return
            if not old or old['session'] != value['session'] or value['sim_time'] > old['sim_time']:
                self.received[key] = time.monotonic() if now is None else now
            self.samples[key] = dict(value)
        except (KeyError, TypeError, ValueError): return

    def fresh(self, key):
        value = self.samples.get(key)
        return bool(value and value['session'] == self.session and value['valid']
                    and time.monotonic()-self.received.get(key, -1e9) <= self.config['source_timeout_seconds']
                    and abs(self.sim-value['sim_time']) <= self.config['source_timeout_seconds'])

    def state(self, key):
        return self.states.setdefault(key, dict(phase='working', need=False, leg=None, reason='',
                                               departure_released=False))

    def snapshot(self, key):
        row, state = self.samples.get(key), self.state(key)
        fresh = self.fresh(key)
        percent = round(row['percent'], 2) if row else None
        phase = state['phase']
        if phase == 'working' and percent is not None and percent < self.config['low_percent']: phase = 'low'
        elapsed = row['charge_seconds'] if row else None
        return dict(state='fresh' if fresh else 'stale' if row else 'missing', percent=percent,
                    phase=phase, charger=self.pads[key]['id'],
                    charge_seconds=round(elapsed, 1) if elapsed is not None else None,
                    ready_seconds=round(max(0., self.config['minimum_charge_seconds']-elapsed), 1)
                        if elapsed is not None and phase in ('charging', 'starting_charge') else None,
                    range_m=round(percent*self.config['range_m']/100., 1) if percent is not None else None,
                    reason=state['reason'])

    def distance(self, a, b):
        method = getattr(self.driver, 'route_length', None)
        if method is not None:
            result = method(a, b)
            if result is not None: return result
        # Ước lượng dự phòng cho adapter chưa có graph, không gửi thêm goal.
        return 1.5*(abs(a[0]-b[0])+abs(a[1]-b[1]))+2.

    def enough(self, key, points):
        if not self.fresh(key): return False
        distance = sum(self.distance(a, b) for a, b in zip(points, points[1:]))
        needed = 100.*distance/self.config['range_m']+self.config['reserve_percent']
        return self.samples[key]['percent'] >= needed

    def candidate(self, key):
        if not self.fresh(key): return False
        state, sample = self.state(key), self.samples[key]
        if state['phase'] == 'charging':
            return sample['charge_seconds'] >= self.config['minimum_charge_seconds']
        return state['phase'] in ('working', 'ready') and not state['need']

    def can_assign(self, key, position, source, destination):
        if not self.candidate(key): return False
        allowed = self.enough(key, (position, source, destination, self.pads[key]['pose']))
        if not allowed and self.state(key)['phase'] in ('working', 'ready'):
            self.state(key)['reason'] = 'battery_trip_reserve'
        return allowed

    def can_finish(self, key, position, destination):
        return self.enough(key, (position, destination, self.pads[key]['pose']))

    def prepare_departure(self, key):
        state = self.state(key)
        if state['phase'] == 'charging':
            state.update(phase='releasing', reason='releasing_charger')
            return False
        if state['phase'] in ('working', 'ready'):
            state.update(phase='working', need=False, reason='')
            return True
        return False

    def handles(self, key):
        return self.state(key)['phase'] not in ('working', 'ready')

    def allow_wait(self, key):
        state = self.state(key)
        return self.fresh(key) and state['phase'] in ('working', 'ready') and not state['need']

    def manual_busy(self, robot_id=None):
        return any(s['leg'] and self.driver.result(k, s['leg']) not in TERMINAL
                   or self.samples.get(k, {}).get('enabled', False)
                   for k, s in self.states.items() if robot_id is None or k == robot_id) if self.driver else False

    def _arrived(self, key, observation):
        pose = self.pads[key]['pose']; angle = observation['pose'][2]-pose[2]
        return (observation['fresh'] and observation['stopped']
                and math.dist(observation['pose'][:2], pose[:2]) <= .05
                and abs(math.atan2(math.sin(angle), math.cos(angle))) <= .05)

    # VÒNG TRẠNG THÁI: mỗi lượt xét dữ liệu hiện có rồi tiến một bước; robot vẫn được Nav2 điều khiển qua action/topic.
    def tick(self, sim, data, observations, driver, session, healthy=True):
        self.driver, self.sim = driver, sim
        if self.session != session:
            self.session, self.states = session, {}
        self.automatic = data['mode'] in ('auto', 'pausing', 'paused')
        self.operator_modes = data.get('control_modes', {})
        self.operator_stop = data.get('emergency_stop', False) or data.get('operator_resume_required', False)
        for key in observations:
            state, observation = self.state(key), observations[key]
            # Một xe thủ công không được nhận đích sạc tự động chen vào.
            # Dừng khẩn thu cả chặng sạc, không chỉ các chuyến có hàng.
            if self.operator_stop or self.operator_modes.get(key, 'auto') != 'auto':
                if state['leg'] and driver.result(key, state['leg']) not in TERMINAL:
                    driver.cancel(key, state['leg'])
                self.set_enabled(key, False)
                sample = self.samples.get(key)
                if sample and self.fresh(key) and not sample['enabled'] and (
                        not state['leg'] or driver.result(key, state['leg']) in TERMINAL):
                    state.update(phase='working', leg=None,
                                 need=sample['percent'] < self.config['low_percent'])
                continue
            if not self.fresh(key): continue
            sample = self.samples[key]
            if not self.automatic:
                if state['leg'] and driver.result(key, state['leg']) not in TERMINAL:
                    driver.cancel(key, state['leg'])
                self.set_enabled(key, False)
                if (not sample['enabled'] and (not state['leg'] or
                        driver.result(key, state['leg']) in TERMINAL)):
                    state.update(phase='working', leg=None, need=sample['percent'] < self.config['low_percent'])
                continue
            if not healthy: continue
            if (sample['docked'] and sample['charge_seconds'] > 0 and sample['percent'] < 100.
                    and state['phase'] in ('working', 'ready')
                    and not state['departure_released'] and key not in data['jobs']):
                # Khôi phục lượt sạc dở sau khi mở lại monitor/tiếp quản.
                # Sau ACK ngắt sạc, charge_seconds vẫn còn cho tới khi xe rời pad.
                # Không lấy bộ đếm cũ đó làm lý do sạc lại và hủy chuyến vừa nhận.
                # Job đã lưu cũng bảo vệ lần mở lại monitor bị mất cờ trong RAM.
                state.update(phase='charging' if sample['enabled'] else 'starting_charge', need=True)
            if sample['enabled'] and sample['docked'] and state['phase'] in ('working', 'ready', 'starting_charge'):
                # Nguồn xác nhận đang sạc thật: mở một chu kỳ sạc mới.
                state.update(phase='charging', need=True, reason='', departure_released=False)
            if sample['percent'] < self.config['low_percent']: state['need'] = True
            job = data['jobs'].get(key)
            if job is not None:
                if job['phase'] == 'fault' and state['need']:
                    state.update(phase='fault', reason=job['reason'])
                elif state['need']:
                    state.update(phase='finishing_delivery' if job['step'] else 'stopping', reason='battery_low')
                continue
            if state['phase'] == 'returning':
                result = driver.result(key, state['leg'])
                if result in TERMINAL:
                    if result == 'succeeded' and self._arrived(key, observation) and driver.idle(key):
                        state.update(phase='starting_charge', leg=None, reason='')
                    elif result != 'succeeded': state.update(phase='fault', reason='charger_navigation_failed')
                continue
            if state['phase'] == 'starting_charge':
                self.set_enabled(key, True)
                continue
            if state['phase'] == 'charging':
                if not sample['enabled']:
                    state.update(phase='starting_charge', reason='charger_not_enabled')
                elif sample['percent'] >= 100. and sample['charge_seconds'] >= self.config['minimum_charge_seconds']:
                    state.update(phase='releasing', reason='battery_full')
                continue
            if state['phase'] == 'releasing':
                self.set_enabled(key, False)
                if not sample['enabled']:
                    # Nhớ đã nhận mẫu nguồn xác nhận tắt sạc. Xe có thể vẫn ở pad
                    # trong lúc chờ Nav2, nhưng được giữ nguyên nhiệm vụ mới.
                    state.update(phase='ready', need=False, reason='', departure_released=True)
                continue
            if state['phase'] == 'fault': continue
            if state['need']:
                driver.cancel_wait(key)
                if driver.idle(key) and observation['stopped']:
                    if self._arrived(key, observation):
                        state.update(phase='starting_charge', reason='')
                    else:
                        ident = uuid.uuid4().hex
                        driver.navigate(key, ident, self.pads[key]['pose'], 'CHARGE', self.pads[key]['id'])
                        state.update(phase='returning', leg=ident, reason='')

    def after_tick(self, data):
        # Đã nhả sạc để xét chuyến nhưng một xe khác nhận chuyến trước: sạc tiếp.
        for key, state in self.states.items():
            if (getattr(self, 'operator_stop', False) or
                    getattr(self, 'operator_modes', {}).get(key, 'auto') != 'auto'):
                continue
            sample = self.samples.get(key)
            if key not in data['jobs'] and state['reason'] == 'battery_trip_reserve':
                state['need'] = True
            if (self.automatic and key not in data['jobs'] and state['phase'] == 'ready'
                    and sample and sample['docked'] and sample['percent'] < 100.):
                state.update(phase='starting_charge', need=True)
                self.set_enabled(key, True)

    def set_enabled(self, key, enabled):
        raise NotImplementedError

class BatteryManager(BatteryPolicy):
    # KHỞI TẠO: chuẩn bị dữ liệu, subscription/client/timer cần dùng; đọc phần này trước để biết đối tượng giữ những trạng thái nào.
    def __init__(self, gateway, path, geometry):
        from std_msgs.msg import String
        from std_srvs.srv import SetBool
        config = yaml.safe_load(Path(path).read_text())
        super().__init__(config, {p['robot']: p for p in geometry['chargers']})
        self.gateway, self.pending, self.clients, self.subscriptions = gateway, {}, {}, []
        # Tính các đoạn nối cố định trước khi gateway bind socket. Khi tự
        # động bắt đầu, OUT/IN/S đã có trong cache và không giữ vòng UDP.
        anchors = [p['pose'] for p in geometry['chargers']]
        anchors += [port['pose'] for cell in geometry['cells']
                    for port in cell['ports'].values()]
        gateway.traffic.map.prepare_route_points(anchors)
        self.service_type = SetBool
        for key, context in gateway.contexts.items():
            ns = context._robot_namespace
            self.clients[key] = gateway.create_client(SetBool, ns+'/battery/set_charging')
            self.subscriptions.append(gateway.create_subscription(String, ns+'/battery_sim_status',
                lambda msg, k=key: self.observe_message(k, msg), 5))
            context._battery_snapshot = lambda k=key: self.snapshot(k)

    def observe_message(self, key, msg):
        try:
            agreement = self.gateway.layout_agreement
            session = agreement.sources.get('sim', (0, {}))[1].get('sim_session_id')
            sim = self.gateway.contexts[key]._sim_time()
            if session and sim is not None:
                if session != self.session:
                    for desired, future, started in self.pending.values():
                        if not future.done(): future.cancel()
                    self.pending.clear()
                    self.session, self.states = session, {}
                self.sim = sim
            self.observe(key, json.loads(msg.data))
        except (ValueError, TypeError): pass

    def set_enabled(self, key, enabled):
        source = self.samples.get(key)
        now = time.monotonic()
        old = self.pending.get(key)
        if old and old[1].done() and source and source['enabled'] == old[0]:
            self.pending.pop(key, None); old = None
        if source is not None and source['enabled'] == enabled and old is None: return
        if old:
            desired, future, started = old
            if not future.done() and now-started < 5.: return
            if not future.done(): future.cancel()
            if future.done() and not future.cancelled():
                try:
                    result = future.result()
                    if result and not result.success: self.state(key)['reason'] = result.message[:64]
                except Exception: self.state(key)['reason'] = 'charger_service_failed'
            self.pending.pop(key, None)
            if now-started < 1. and desired == enabled: return
        client = self.clients[key]
        if client.service_is_ready():
            future = client.call_async(self.service_type.Request(data=enabled))
            self.pending[key] = (enabled, future, now)
        else: self.state(key)['reason'] = 'charger_service_unavailable'

    def manual_busy(self, robot_id=None):
        pending = bool(self.pending) if robot_id is None else robot_id in self.pending
        return pending or super().manual_busy(robot_id)
