"""Chọn công việc theo phạm vi được giao, giữ hàng/đích rồi theo dõi lấy và giao; không tự tính vận tốc robot."""

# CÁCH ĐỌC CHO NGƯỜI MỚI
# 1. Đọc lớp/hàm chính để biết đầu vào và trạng thái được lưu.
# 2. Đọc các callback/tick để theo dõi dữ liệu và quyết định.
# 3. Đọc nhánh chờ/lỗi cuối cùng; tọa độ dùng mét, góc ROS dùng radian.

# 1. Phụ thuộc và kiểu dữ liệu.
import copy
import math
import uuid

# 2. Luồng xử lý và các khối chức năng.
factory_scheduler_TERMINAL = {'succeeded', 'canceled', 'aborted', 'rejected'}

class OperatorSchedulingMixin:
    """Không phát vận tốc; chỉ bàn giao sau terminal và mẫu dừng mới."""

    def _init_operator_scheduling(self):
        self._operator_baselines = {}
        self._operator_stop_queue = set()
        for robot, mode in self.data['control_modes'].items():
            if mode == 'taking_over':
                self._operator_baselines[robot] = self._operator_observation(robot)

    def _operator_observation(self, robot):
        row = self.driver.observe()[robot]
        return dict(sample_id=row.get('sample_id'), requested_sim=getattr(self, 'last_sim', None))

    def operator_mode(self, robot):
        return operator_mode(self.data, robot)

    def _operator_auto(self, robot):
        return (not self.data['emergency_stop']
                and self.data['control_modes'][robot] == 'auto')

    def _operator_hold_job(self, robot, reason):
        job = self.data['jobs'].get(robot)
        if job is not None:
            stage = self._operator_stage_field
            if job[stage] != 'operator_hold':
                job['operator_previous_stage'] = job[stage]
            job.update({stage: 'operator_hold'}, reason=reason, deadline=None,
                       arrival_deadline=None)
        # Chỉ nhả chỗ đã rời; robot còn chiếm dock vẫn là vật cản/owner thật.
        self.stations.depart(robot)
        self.stations.waiters = [w for w in self.stations.waiters if w[1] != robot]

    def _operator_resume_job(self, robot):
        job = self.data['jobs'].get(robot)
        if job is not None and job[self._operator_stage_field] == 'operator_hold':
            job.update({self._operator_stage_field: 'request'}, leg=None, reason='',
                       deadline=None, arrival_deadline=None, arrival_attempts=0, docking_attempts=0,
                       navigation_attempts=0, retry_at=0.)
            job.pop('operator_previous_stage', None)
            if 'held' in job:
                job['held'] = None

    def _operator_request_takeover(self, robot, sim):
        d = self.data
        if d['control_modes'][robot] in ('taking_over', 'manual'):
            return
        self._operator_baselines[robot] = self._operator_observation(robot)
        self._operator_baselines[robot]['requested_sim'] = sim
        d['control_modes'][robot] = 'taking_over'
        if 'suspended' in d:
            d['suspended'][robot] = True
        self._operator_hold_job(robot, 'manual_takeover')
        self._operator_stop_queue.add(robot)
        self.inventory.event('manual_takeover', robot, '', 'ROBOT', 0, 0, sim)

    def _operator_request_release(self, robot, sim):
        d, row = self.data, self.driver.observe()[robot]
        if d['emergency_stop']:
            raise ValueError('emergency_stop')
        if d['control_modes'][robot] == 'taking_over':
            raise ValueError('manual_takeover_pending')
        if self.operator_mode(robot) != 'manual':
            raise ValueError('robot_not_manual')
        if not row.get('fresh') or not row.get('stopped') or not self.driver.idle(robot):
            raise ValueError('manual_robot_not_stopped')
        d['control_modes'][robot] = 'auto'
        self._operator_baselines.pop(robot, None)
        if 'suspended' in d:
            d['suspended'][robot] = False
        # Nhả khóa EStop không tự chạy. Chỉ global Auto đang chạy mới tiếp tục
        # bước cũ; nếu đang paused thì chờ nút Chạy của người vận hành.
        if d['running'] and d['mode'] == 'auto':
            self._operator_resume_job(robot)
        self.inventory.event('manual_release', robot, '', 'ROBOT', 0, 0, sim)

    def _operator_dispatch_stops(self):
        pending, self._operator_stop_queue = self._operator_stop_queue, set()
        for robot in pending:
            job = self.data['jobs'].get(robot)
            if job and job.get('leg') and self.driver.result(robot, job['leg']) not in operator_scheduling_TERMINAL:
                self.driver.cancel(robot, job['leg'])
            getattr(self.driver, 'cancel_wait', lambda _: None)(robot)

    def _operator_tick(self, sim, observations, healthy=True):
        d = self.data
        ready = []
        for robot in self.robots:
            if d['emergency_stop'] or d['control_modes'][robot] == 'taking_over':
                self._operator_stop_queue.add(robot)
            if d['control_modes'][robot] != 'taking_over' or not healthy:
                continue
            row, baseline = observations[robot], self._operator_baselines.get(robot)
            if baseline is None:
                baseline = self._operator_baselines[robot] = dict(
                    sample_id=row.get('sample_id'), requested_sim=sim)
                continue
            # Driver ROS cung cấp stamp nguồn vận tốc. Đọc lại cùng mẫu dừng
            # không đủ để bàn giao. Driver giả trong unit test dùng tick sim mới.
            sample = row.get('sample_id')
            newer = (type(sample) is int and sample > baseline['sample_id']
                     if baseline['sample_id'] is not None else sim > (baseline['requested_sim'] or 0.))
            job = d['jobs'].get(robot)
            terminal = not job or not job.get('leg') or self.driver.result(robot, job['leg']) in operator_scheduling_TERMINAL
            if (newer and row.get('fresh') and row.get('stopped')
                    and terminal and self.driver.idle(robot)):
                ready.append(robot)
        if not ready:
            return

        def change():
            for robot in ready:
                d['control_modes'][robot] = 'manual'
                job = d['jobs'].get(robot)
                if job:
                    job['leg'] = None
                self._operator_baselines.pop(robot, None)
                self.inventory.event('manual_ready', robot, '', 'ROBOT', 0, 0, sim)
        self._change(change)

    def set_emergency_stop(self, active, sim=0.):
        if type(active) is not bool:
            raise ValueError('invalid_emergency_stop')
        d = self.data
        if d['emergency_stop'] == active:
            if active:
                self._operator_stop_queue.update(self.robots)
                self._operator_dispatch_stops()
            return

        def change():
            d['emergency_stop'] = active
            if active:
                d.update(mode='paused', running=False, operator_resume_required=True)
                for robot in self.robots:
                    self._operator_hold_job(robot, 'emergency_stop')
                    self._operator_stop_queue.add(robot)
            self.inventory.event('emergency_stop' if active else 'emergency_reset',
                                 '', '', 'FLEET', 0, 0, sim)
        self._change(change)
        self._operator_dispatch_stops()

class FactoryScheduler(OperatorSchedulingMixin):
    _operator_stage_field = 'phase'
    # KHỞI TẠO: chuẩn bị dữ liệu, subscription/client/timer cần dùng; đọc phần này trước để biết đối tượng giữ những trạng thái nào.
    def __init__(self, inventory, config, geometry, driver):
        self.inventory, self.config, self.geometry, self.driver = inventory, config, geometry, driver
        self.robots = inventory.robots
        self.stations = StationManager(
            config['station_release_distance'], config['station_conflict_distance'])
        self.stations.owners = copy.deepcopy(self.data['holds'])
        self.ports = {p['id']: p['pose'] for cell in geometry['cells']
                      for p in cell['ports'].values()}
        self.waits = {c['id']: c['waiting']['pose'] for c in geometry['cells']}
        self.parking = {p['robot']: p['pose'] for p in geometry['chargers']}
        self.actions, self.last_sim = [], None
        # Chỉ đếm lúc xe rảnh, đủ điều kiện nhận việc trong Auto. Không đưa
        # thời gian chờ này vào journal hàng; mở lại monitor thì bắt đầu đếm mới.
        self._idle_since, self._idle_clock = {}, None
        self._init_operator_scheduling()
        # Nếu đã bàn giao thủ công xong và mọi leg tự động đều đã kết thúc,
        # nạp lại monitor chỉ khôi phục hồ sơ hàng, không đổi về paused lần nữa.
        manual_settled = self.data['mode'] == 'manual' and all(
            job['phase'] == 'fault' and job['leg'] is None
            for job in self.data['jobs'].values())
        if not manual_settled:
            def recover():
                self.data.update(mode='paused', running=False)
                for key, job in self.data['jobs'].items():
                    hold = (self.data['control_modes'][key] != 'auto'
                            or self.data['emergency_stop'] or job['phase'] == 'operator_hold')
                    job.update(phase='operator_hold' if hold else 'fault',
                               reason='manual_takeover' if hold else 'monitor_restarted', leg=None,
                               deadline=None, arrival_deadline=None, arrival_attempts=0)
                for held in self.stations.owners.values():
                    held['departing'] = True
            self._change(recover)

    @property
    def data(self):
        return self.inventory.data

    def _change(self, change):
        before = copy.deepcopy((self.stations.owners, self.stations.waiters))
        before_idle = (dict(self._idle_since), self._idle_clock)
        before_operator = copy.deepcopy((getattr(self, '_operator_baselines', {}),
                                         getattr(self, '_operator_stop_queue', set())))
        try:
            # GIAO DỊCH: chỉ công bố trạng thái mới khi thay đổi được lưu thành công; lỗi thì trả lại trạng thái trước.
            def transaction():
                change()
                self.data['holds'] = copy.deepcopy(self.stations.owners)
            self.inventory.transaction(transaction)
        except Exception:
            self.stations.owners, self.stations.waiters = before
            self._idle_since, self._idle_clock = before_idle
            self._operator_baselines, self._operator_stop_queue = before_operator
            raise

    @staticmethod
    def port(job):
        return ('OUT_%02d' % (job['edge']+1)) if job['step'] == 0 else ('IN_%02d' % (job['edge']+2))

    def _event(self, kind, robot='', task='', location='FACTORY', delta=0, quantity=0, sim=0.):
        self.inventory.event(kind, robot, task, location, delta, quantity, sim)

    def _apply_role(self, robot, sim):
        pending = self.data['pending_roles'][robot]
        if pending is not None and robot not in self.data['jobs']:
            self.data['roles'][robot] = pending
            self.data['pending_roles'][robot] = None
            self._event('role_applied', robot, location=pending, sim=sim)

    # LỆNH NGHIỆP VỤ: kiểm tra yêu cầu rồi cập nhật trạng thái điều khiển; kết quả cuối phải chờ các bước xác nhận.
    def control(self, action, robot, sim, role=None, assignment_revision=None):
        def change():
            d = self.data
            if action == 'assign_role':
                if role not in ROLES or assignment_revision != d['role_revisions'][robot]:
                    raise ValueError('assignment_revision_changed')
                d['role_revisions'][robot] += 1
                d['pending_roles'][robot] = role if role != d['roles'][robot] else None
                if self.driver.idle(robot):
                    self._apply_role(robot, sim)
                self._event('role_requested', robot, location=role, sim=sim)
            elif action == 'auto_start':
                if d['emergency_stop']:
                    raise ValueError('emergency_stop')
                power = getattr(self.driver, 'power', None)
                if any(not self.driver.idle(r) and not (power and power.fresh(r) and
                       power.state(r)['phase'] in ('returning', 'starting_charge', 'charging', 'releasing'))
                       for r in self.robots if self._operator_auto(r) and
                       (r not in d['jobs'] or d['jobs'][r]['phase'] == 'fault')):
                    raise ValueError('robots_not_ready')
                d.update(mode='auto', running=True, operator_resume_required=False)
                for r in self.robots:
                    if self._operator_auto(r):
                        d['suspended'][r] = False
                        self._operator_resume_job(r)
                for r, j in d['jobs'].items():
                    if not self._operator_auto(r):
                        continue
                    if j['phase'] == 'fault':
                        j.update(phase='request', reason='', leg=None, deadline=None,
                                 arrival_deadline=None, arrival_attempts=0, docking_attempts=0,
                           navigation_attempts=0, retry_at=0.)
                self._event('auto_start', robot, sim=sim)
            elif action in ('auto_pause', 'manual'):
                d.update(running=False, mode='manual_pending' if action == 'manual' else 'pausing')
                self._event(action, robot, sim=sim)
            elif action == 'manual_takeover':
                self._operator_request_takeover(robot, sim)
            elif action == 'manual_release':
                self._operator_request_release(robot, sim)
            elif action == 'auto_cancel':
                if not self._operator_auto(robot):
                    raise ValueError('robot_in_manual_control')
                keys = (robot,)
                for key in keys:
                    d['suspended'][key] = True
                    if key in d['jobs']:
                        d['jobs'][key].update(phase='canceling', reason='operator_canceled')
                self._event(action, robot, sim=sim)
            else:
                raise ValueError('invalid_action')
        self._change(change)
        self._operator_dispatch_stops()

    def _arrived(self, observation, pose):
        delta = observation['pose'][2]-pose[2]
        return (observation['fresh'] and observation['stopped'] and
                math.dist(observation['pose'][:2], pose[:2]) <= self.config['arrival_xy_tolerance'] and
                abs(math.atan2(math.sin(delta), math.cos(delta))) <= self.config['arrival_yaw_tolerance'])

    def _retry_docking(self, robot, job, sim, reason):
        """Thử lại đúng thao tác lấy/giao; không đổi hàng, task ID hay chỗ IN đã giữ."""
        # Không suy ra action đã kết thúc chỉ vì xe đang đứng. UNKNOWN phải
        # chờ tầng điều phối xác nhận terminal, tránh phát chồng goal mới.
        if job.get('leg') and self.driver.result(robot, job['leg']) not in factory_scheduler_TERMINAL:
            return
        attempts = job.get('docking_attempts', 0)
        if attempts >= self.config.get('navigation_retry_limit', 2):
            job.update(phase='fault', reason=reason, deadline=None, arrival_deadline=None)
            return
        # Chỉ gọi khi leg cũ đã terminal hoặc đã bước sang service. Bước request
        # còn kiểm driver.idle trước khi gửi UUID mới, không chạy hai goal cùng lúc.
        job.update(phase='request', reason='retrying_docking:'+reason, leg=None,
                   deadline=None, arrival_deadline=None, docking_attempts=attempts+1,
                   retry_at=sim+self.config.get('navigation_retry_seconds', 5.))
        self._event('navigation_retry', robot, job['id'], self.port(job), sim=sim)

    def _service_ready(self, robot, job, sim, observation, pose):
        """Chỉ giao hàng sau một khoảng dừng hợp lệ liên tục; mẫu cũ không xác nhận hàng."""
        arrived = self._arrived(observation, pose)
        if arrived and job['deadline'] is not None and sim >= job['deadline']:
            return True
        # Lần mất xác nhận đầu mở một cửa sổ hữu hạn. Không kéo dài cửa sổ
        # mỗi lần dữ liệu chập chờn; hết hạn thì thử chỉnh lại dock, tối đa 2 lần.
        if job.get('arrival_deadline') is not None and sim >= job['arrival_deadline']:
            self._retry_docking(robot, job, sim, 'service_pose_lost')
            return False
        if not arrived:
            job['deadline'] = None
            job['reason'] = 'service_pose_settling'
            if job.get('arrival_deadline') is None:
                job['arrival_deadline'] = (sim+self.config.get('arrival_settle_seconds', 2.)
                                           +self.config['service_seconds'])
            return False
        if job['deadline'] is None:
            # Dữ liệu đã mới và xe dừng đúng pose: đếm lại đủ thời gian phục vụ,
            # không cộng khoảng mất dữ liệu vào thời gian giao hàng.
            job.update(deadline=sim+self.config['service_seconds'], reason='')
        return False

    def _machines(self, sim):
        d = self.data
        # Nhập/xuất ở ngoài nhà máy được mô phỏng bằng bộ cấp/nhận, không tạo chuyến AMR bên ngoài.
        if d['running'] and self.config['continuous_feed'] and sim >= d['next_source'] and d['buffers'][0]['output'] < 2:
            d['buffers'][0]['output'] += 1
            d['supplied'] += 1
            d['next_source'] = sim+self.config['source_interval']
            self._event('raw_feed', location='OUT_01', delta=1,
                        quantity=d['buffers'][0]['output'], sim=sim)
        if d['running'] and sim >= d['next_shipping'] and d['buffers'][7]['output']:
            d['buffers'][7]['output'] -= 1
            d['shipped'] += 1
            d['next_shipping'] = sim+self.config['shipping_interval']
            self._event('shipping', location='OUT_08', delta=-1,
                        quantity=d['buffers'][7]['output'], sim=sim)
        for i, b in enumerate(d['buffers'][1:], 1):
            if b['process'] is not None and sim >= b['process'] and b['output'] < 2:
                b['output'] += 1
                b['process'] = None
                b['completed'] += 1
                self._event('processed', location='ST%02d' %
                            (i+1), delta=1, quantity=b['output'], sim=sim)
            if d['running'] and b['process'] is None and b['input'] and b['output'] < 2:
                b['input'] -= 1
                b['process'] = sim+self.config['process_seconds'][i]
                self._event('processing', location='ST%02d' %
                            (i+1), delta=-1, quantity=b['input'], sim=sim)

    def _assign(self, sim, observations):
        d = self.data
        power = getattr(self.driver, 'power', None)
        # Xét TẤT CẢ cặp robot/chuyến tại bộ trung tâm. Gán và giữ hàng/chỗ trong cùng giao dịch.
        idle = [r for r in self.robots if self._operator_auto(r) and
                r not in d['jobs'] and not d['suspended'][r] and
                d['roles'][r] != 'disabled' and self.driver.idle(r)
                and (power is None or power.candidate(r))]
        # Đồng hồ mô phỏng lùi không được tạo tuổi chờ âm hoặc ưu tiên giả.
        if self._idle_clock is not None and sim < self._idle_clock:
            self._idle_since.clear()
        self._idle_clock = sim
        self._idle_since = {r: self._idle_since.get(r, sim) for r in idle}
        while idle:
            active = {j['edge'] for j in d['jobs'].values()}
            options = []
            for edge in range(7):
                ready = edge not in active and d['buffers'][edge]['output'] > 0 and d['buffers'][edge+1]['input'] < 2
                if not ready:
                    d['ready_since'][edge] = None
                    continue
                if d['ready_since'][edge] is None:
                    d['ready_since'][edge] = sim
                age = max(0., sim-d['ready_since'][edge])
                source = self.ports['OUT_%02d' % (edge+1)]
                for robot in idle:
                    role = d['roles'][robot]
                    # Lọc quyền TRƯỚC khi chấm điểm. Dù chuyến chờ lâu hoặc robot ở
                    # gần hơn, robot chuyên trách không nhận việc ngoài nhóm được giao.
                    if edge not in ROLE_EDGES[role]:
                        continue
                    if power and not power.can_assign(robot, observations[robot]['pose'], source,
                                                      self.ports['IN_%02d' % (edge+2)]):
                        continue
                    distance = math.dist(observations[robot]['pose'][:2], source[:2])
                    # OUT01→IN02 là việc bổ sung nguyên liệu, luôn xếp CUỐI
                    # các chuyến khả thi khác. Upstream lấy OUT02 trước;
                    # any chỉ lấy OUT01 khi không còn chặng khác có thể nhận.
                    # Chọn cặp ưu tiên: đúng nhóm > hàng chờ đã đợi lâu > gần điểm lấy.
                    # Khi cả ba bằng nhau mới phá hòa bằng thời gian robot rảnh, ID robot và số hiệu chặng.
                    idle_age = max(0., sim-self._idle_since[robot])
                    score = (1 if edge == 0 else 0,
                             1 if role == 'any' else 0,
                             -age, distance, -idle_age, robot, edge)
                    options.append((score, robot, edge))
            if not options:
                break
            _, robot, edge = min(options)
            if power and not power.prepare_departure(robot):
                idle.remove(robot)
                continue  # Đợi ACK ngắt sạc trước khi giữ hàng/chỗ và gửi Nav2.
            job = dict(id=uuid.uuid4().hex, robot=robot, edge=edge, step=0, phase='request',
                       leg=None, reason='', deadline=None, assigned=sim, arrival_deadline=None, arrival_attempts=0)
            d['jobs'][robot] = job
            self._idle_since.pop(robot, None)
            d['ready_since'][edge] = None
            self._event('assigned', robot, job['id'], 'OUT_%02d' % (edge+1), sim=sim)
            idle.remove(robot)

    def _idle_wait(self, robot, observations):
        """Chờ ở Q gần nhất còn trống; không chạy về sạc qua cả nhà máy sau mỗi chuyến."""
        targets = dict(getattr(self.driver, 'waiting_sent', {}))
        targets.update({a[1]: a[2] for a in self.actions if a[0] == 'wait'})
        candidates = []
        for pose in self.waits.values():
            if any(other != robot and math.dist(o['pose'][:2], pose[:2]) <
                   self.config['station_conflict_distance'] for other, o in observations.items()):
                continue
            if any(other != robot and math.dist(target[:2], pose[:2]) <
                   self.config['station_conflict_distance'] for other, target in targets.items()):
                continue
            candidates.append(pose)
        if candidates:
            pose = min(candidates, key=lambda p: math.dist(observations[robot]['pose'][:2], p[:2]))
            self.actions.append(('wait', robot, pose))

    def _job_tick(self, robot, job, sim, observations):
        d, phase = self.data, job['phase']
        port, pose = self.port(job), self.ports[self.port(job)]
        power = getattr(self.driver, 'power', None)
        if power and power.state(robot)['need'] and phase not in ('canceling', 'fault'):
            if job['step'] == 0:
                job.update(phase='canceling', reason='battery_low'); phase = 'canceling'
            elif not power.can_finish(robot, observations[robot]['pose'], pose):
                # Giữ nguyên hàng trên xe khi không còn đủ năng lượng giao an toàn.
                if job['leg']: self.actions.append(('cancel', robot, job['leg']))
                job.update(phase='fault', reason='battery_insufficient_delivery')
                power.state(robot).update(phase='fault', reason='battery_insufficient_delivery')
                return
        if phase == 'fault':
            # Tương thích chuyến đang lỗi từ bản cũ: Auto tự nối lại lỗi dock
            # đã kết thúc an toàn. Hủy tay, EStop, restart và lỗi khác vẫn giữ.
            if (d['running'] and job.get('reason') in
                    ('goal_pose_unconfirmed', 'final_pose_not_reached', 'service_pose_lost')
                    and self.driver.idle(robot)):
                self._retry_docking(robot, job, sim, job['reason'])
            return
        if phase == 'canceling':
            if job['leg'] and self.driver.result(robot, job['leg']) not in factory_scheduler_TERMINAL:
                self.actions.append(('cancel', robot, job['leg']))
            elif observations[robot]['stopped']:
                self.stations.depart(robot)
                if job['step'] == 0:
                    del d['jobs'][robot]  # Hàng chưa lấy vẫn ở OUT, nhả đặt chỗ input.
                else:
                    job.update(phase='fault', reason='operator_canceled', leg=None)
            return
        if phase == 'request':
            if sim < job.get('retry_at', 0.):
                return
            if not self.driver.idle(robot):
                job['reason'] = 'waiting_navigation_ready'
                return
            if not self.stations.acquire(port, robot, pose, observations):
                # Không chạy vòng tới Q mỗi lần: nếu đã đỗ ngoài mặt dock thì chờ tại chỗ.
                job['reason'] = 'waiting_dock:'+port
                if self.stations.blocks_waiter(robot, observations):
                    waiting = self.waits['ST%02d' %
                                         (job['edge']+1 if job['step'] == 0 else job['edge']+2)]
                    self.actions.append(('wait', robot, waiting))
                return
            job.update(phase='travel', leg=uuid.uuid4().hex, reason='', deadline=None)
            self.actions.append(('navigate', robot, job['leg'], pose, job['id'], port))
        elif phase == 'travel':
            result = self.driver.result(robot, job['leg'])
            if result in factory_scheduler_TERMINAL:
                if result != 'succeeded':
                    detail = getattr(self.driver, 'failure_reason', lambda *args: '')(robot, job['leg'])
                    if result == 'aborted' and detail == 'goal_pose_unconfirmed':
                        self._retry_docking(robot, job, sim, detail)
                        return
                    transient = detail in ('planner_timeout', 'native_planner_timeout', 'peer_pose_stale',
                                           'peer_goal_blocked')
                    # Chỉ thử lại lỗi dữ liệu/planner tạm thời; lỗi an toàn vẫn cần người xử lý.
                    if result == 'aborted' and transient and job.get('navigation_attempts', 0) < self.config.get('navigation_retry_limit', 2):
                        job.update(phase='request', leg=None,
                                   navigation_attempts=job.get('navigation_attempts', 0)+1,
                                   retry_at=sim+self.config.get('navigation_retry_seconds', 5.),
                                   reason='retrying_navigation:'+detail)
                        self._event('navigation_retry', robot, job['id'], port, sim=sim)
                    else:
                        job.update(phase='fault', reason=detail or result)
                elif self._arrived(observations[robot], pose):
                    job.update(phase='service', deadline=sim +
                               self.config['service_seconds'], reason='', arrival_deadline=None)
                elif job.get('arrival_deadline') is None:
                    # Nav2 terminal có thể đến trước mẫu odom dừng đủ 0,4 s.
                    # Chưa cộng/trừ hàng cho đến khi pose + hướng + dừng đều xác nhận.
                    job.update(arrival_deadline=sim+self.config.get('arrival_settle_seconds', 2.),
                               reason='final_pose_settling')
                elif sim >= job['arrival_deadline']:
                    if self.driver.idle(robot):
                        job['arrival_attempts'] = job.get('arrival_attempts', 0)+1
                        self._retry_docking(robot, job, sim, 'final_pose_not_reached')
        elif phase == 'service':
            if not self._service_ready(robot, job, sim, observations[robot], pose):
                return
            edge, task = job['edge'], job['id']
            self.stations.depart(robot)
            if job['step'] == 0:
                d['buffers'][edge]['output'] -= 1
                d['cargo'][robot] = dict(task=task, stage=edge+1)
                job.update(step=1, phase='request', leg=None, deadline=None,
                           arrival_deadline=None, arrival_attempts=0, docking_attempts=0,
                           navigation_attempts=0, retry_at=0.)
                self._event('pickup', robot, task, port, -1, d['buffers'][edge]['output'], sim)
            else:
                d['buffers'][edge+1]['input'] += 1
                d['cargo'][robot] = None
                self._event('delivery', robot, task, port, 1, d['buffers'][edge+1]['input'], sim)
                del d['jobs'][robot]
                self._event('task_done', robot, task, port, sim=sim)
                self._apply_role(robot, sim)

    # VÒNG TRẠNG THÁI: mỗi lượt xét dữ liệu hiện có rồi tiến một bước; robot vẫn được Nav2 điều khiển qua action/topic.
    def tick(self, sim, healthy=True):
        self.last_sim = sim
        observations = self.driver.observe()
        self._operator_tick(sim, observations, healthy)
        self._operator_dispatch_stops()
        if not healthy:
            # Không xác nhận thao tác hàng qua một khoảng mất định vị.
            if any(j['phase'] == 'service' and j['deadline'] is not None for j in self.data['jobs'].values()):
                self._change(lambda: [j.update(deadline=None)
                             for j in self.data['jobs'].values() if j['phase'] == 'service'])
            return
        self.actions = []

        def change():
            d = self.data
            self.stations.release_departed(observations)
            self._machines(sim)
            if d['emergency_stop']:
                return
            for robot, job in list(d['jobs'].items()):
                if self._operator_auto(robot) and job['phase'] != 'operator_hold':
                    self._job_tick(robot, job, sim, observations)
            for robot in self.robots:
                if robot not in d['jobs'] and self.driver.idle(robot):
                    self._apply_role(robot, sim)
            if not d['running']:
                self._idle_since.clear()
                self._idle_clock = sim
            if d['running']:
                self._assign(sim, observations)
            elif d['mode'] in ('pausing', 'manual_pending') and not any(
                    self._operator_auto(r) for r in d['jobs']):
                if d['mode'] == 'pausing':
                    d['mode'] = 'paused'
                elif all(self.driver.idle(r) for r in self.robots if self._operator_auto(r)):
                    d['mode'] = 'manual'
            elif d['mode'] == 'takeover' and all(j['phase'] == 'fault' for j in d['jobs'].values()) and all(
                    o['stopped'] for o in observations.values()) and all(self.driver.idle(r) for r in self.robots):
                d['mode'] = 'manual'
            for robot in self.robots:
                # Xe rảnh rời dock về Q gần đó, không tạo chuyến dài cắt ngang xe đang làm việc.
                power = getattr(self.driver, 'power', None)
                if (self._operator_auto(robot) and robot not in d['jobs']
                        and not d.get('operator_resume_required', False)
                        and d['mode'] in ('auto', 'pausing', 'paused')
                        and self.driver.idle(robot) and (power is None or power.allow_wait(robot))):
                    self._idle_wait(robot, observations)
        self._change(change)
        # Ghi journal thành công rồi mới gọi ROS. Lỗi driver không làm mất hàng đã lưu.
        for action in self.actions:
            try:
                getattr(self.driver, action[0])(*action[1:])
            except Exception as error:
                robot = action[1]
                if robot in self.data['jobs']:
                    self._change(lambda: self.data['jobs'][robot].update(
                        phase='fault', reason='driver_error:'+str(error)[:48]))

CONTROL_MODES = ('auto', 'taking_over', 'manual')

operator_scheduling_TERMINAL = {'succeeded', 'canceled', 'aborted', 'rejected'}

def operator_fields(robots):
    return dict(control_modes={r: 'auto' for r in robots}, emergency_stop=False,
                operator_resume_required=False)

def validate_operator_fields(data, robots):
    # Journal cũ được đọc trước khi nâng cấu trúc trong một transaction.
    if 'control_modes' not in data and 'emergency_stop' not in data:
        return
    if (not isinstance(data.get('control_modes'), dict)
            or set(data['control_modes']) != set(robots)
            or any(mode not in CONTROL_MODES for mode in data['control_modes'].values())
            or type(data.get('emergency_stop')) is not bool
            or type(data.get('operator_resume_required', False)) is not bool):
        raise ValueError('operator_control_state_invalid')

def operator_mode(data, robot):
    mode = data['control_modes'][robot]
    if mode != 'auto':
        return mode
    if data['mode'] == 'manual':
        return 'manual'
    if data['mode'] in ('manual_pending', 'takeover'):
        return 'taking_over'
    return 'auto'

# 3. Liên kết nội bộ sau định nghĩa để tránh vòng import.
from warehouse_udp_bridge.factory.production.inventory import ROLES
from warehouse_udp_bridge.factory.production.inventory import ROLE_EDGES
from warehouse_udp_bridge.factory.production.stations import StationManager
