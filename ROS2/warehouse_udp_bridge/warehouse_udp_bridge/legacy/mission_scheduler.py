"""Nhánh tương thích được tách khỏi luồng factory; giữ để phục hồi và đối chiếu hành vi cũ."""
# CÁCH ĐỌC: xem vai trò file ở trên, sau đó lần lượt đọc các khối bên dưới.
# Các hàm/lớp giữ nguyên thuật toán; chỉ đổi vị trí, gom chức năng và diễn giải.
# Đơn vị: tọa độ mét, góc ROS radian; UTC là giờ thực, /clock là giờ mô phỏng.

# 1. Thư viện nền dùng trong file này.
import copy
import math
import uuid

from warehouse_udp_bridge.factory.production.scheduler import OperatorSchedulingMixin


# ────────────────────────────────────────────────────────────────────────
# 2. Khối mission_scheduler: Lập nhiệm vụ kho; nhả trạm theo pose trong lúc robot đi chặng kế tiếp.
# ────────────────────────────────────────────────────────────────────────
# LỚP MissionScheduler: đọc __init__ để thấy dữ liệu giữ lại,
# rồi đọc các callback/tick để thấy dữ liệu được cập nhật và điều kiện cho phép hành động.
class MissionScheduler(OperatorSchedulingMixin):
    _operator_stage_field = 'stage'
    def __init__(self, inventory, config, driver, recovered_sim=0.):
        self.inventory, self.config, self.driver = inventory, config, driver
        self.robots, self.last_sim = ROBOTS, recovered_sim
        self.stations = StationManager(config['station_release_distance'],
                                       config['station_conflict_distance'])
        self.stations.owners = copy.deepcopy(inventory.data.get('station_holds', {}))
        self.reason = ''
        self._init_operator_scheduling()
        canonical = {}
        for key, held in self.stations.owners.items():
            station = held.get('station', key.split(':')[0])
            if station in SHELVES:
                # Chọn mặt từ điểm vật lý đã lưu, không dùng vai trò mới đang chờ.
                role = min(('inbound', 'supply'), key=lambda r: math.dist(
                    held['point'], self.station_dock(station, held['robot'], r)['pose'][:2]))
                key = self.resource(station, held['robot'], role)
            if key in canonical and canonical[key]['robot'] != held['robot']:
                raise ValueError('warehouse_station_hold_conflict')
            canonical[key] = held
        self.stations.owners = canonical
        d = self.data
        if (d['jobs'] or d['mode'] != 'manual' or d['running'] or
                d.get('station_holds') != self.stations.owners):
            # Khôi phục số hàng, không replay thao tác đã commit ở phiên monitor trước.
            def recover():
                if d['jobs'] or d['mode'] != 'manual' or d['running']:
                    d.update(mode='paused', running=False)
                for robot, job in list(d['jobs'].items()):
                    job.setdefault('role', job_role(job))
                    previous = job.get('resume_stage', job['stage'])
                    held = job.get('held')
                    if held:
                        station = held.split(':')[0]
                        resource = self.resource(station, robot, job_role(job))
                        if resource not in self.stations.owners:
                            self.stations.restore(resource, robot,
                                                  self.station_dock(station, robot, job_role(job))['pose'],
                                                  logical_station=station)
                        job['held'] = resource
                    # Bản cũ còn bước exit: hàng đã ghi xong, chỉ giữ chiếm chỗ vật lý.
                    if previous == 'egress' or job['stage'] == 'egress' or job['step'] >= 2:
                        self.stations.depart(robot)
                        job['held'] = None
                    if job['step'] >= 2:
                        self.inventory.event('task_done', robot, job['id'],
                                             self.station_for(job), 0, 0, recovered_sim)
                        del d['jobs'][robot]
                    else:
                        hold = (d['control_modes'][robot] != 'auto' or d['emergency_stop']
                                or job['stage'] == 'operator_hold')
                        job.update(stage='operator_hold' if hold else 'fault',
                                   resume_stage='request', leg=None,
                                   reason='manual_takeover' if hold else 'monitor_restarted', arrival_deadline=None,
                                   arrival_attempts=0)
            self._change(recover)

    @property
    def data(self):
        return self.inventory.data

    def _change(self, change):
        """Tồn kho và quyền trạm được ghi trong cùng một giao dịch nguyên tử."""
        before = copy.deepcopy((self.stations.owners, self.stations.waiters,
                                self._operator_baselines, self._operator_stop_queue))
        def save():
            change()
            self.data['station_holds'] = copy.deepcopy(self.stations.owners)
        try:
            self.inventory.transaction(save)
        except Exception:
            (self.stations.owners, self.stations.waiters,
             self._operator_baselines, self._operator_stop_queue) = before
            raise

    def role_for(self, robot):
        return self.data['roles'][robot]

    def resource(self, station, robot, role=None):
        # Khóa theo mặt nhập/lấy: hai robot cùng vai trò dùng CHUNG một điểm phục vụ.
        if station in SHELVES and self.config.get('separate_shelf_faces', True):
            return station + ':' + (role or self.role_for(robot))
        return station

    def station_dock(self, station, robot, role=None):
        if station not in SHELVES:
            return self.config['stations'][station]
        face = role or self.role_for(robot)
        row = self.config['shelves'][station]
        # Chấp nhận YAML cũ khi mở journal cũ; YAML mới đặt tên theo chức năng.
        return row[face] if face in row else row[{'inbound': 'robot_1', 'supply': 'robot_2'}[face]]

    def dock(self, job):
        return self.station_dock(self.station_for(job), job['robot'], job_role(job))

    @staticmethod
    def station_for(job):
        role = job_role(job)
        if role == 'inbound':
            return 'RECEIVE' if job['step'] == 0 else job['shelf']
        if role == 'supply':
            return job['shelf'] if job['step'] == 0 else 'PACK'
        return 'PACK' if job['step'] == 0 else 'SHIP'

    def assignment_warning(self):
        missing = [r for r in ROLES[:3] if r not in self.data['roles'].values()]
        return 'missing_roles:' + ','.join(missing) if missing else ''

    def _apply_pending(self, robot, sim):
        role = self.data['pending_roles'][robot]
        if role is not None:
            if self.data['cargo'][robot] or robot in self.data['jobs']:
                raise ValueError('warehouse_assignment_not_drained')
            self.data['roles'][robot] = role
            self.data['pending_roles'][robot] = None
            self.inventory.event('role_applied', robot, '', role, 0, 0, sim)

    def _assign_role(self, robot, role, revision, sim):
        d = self.data
        if robot not in ROBOTS or role not in ROLES:
            raise ValueError('invalid_role')
        if type(revision) is not int or revision != d['role_revisions'][robot]:
            raise ValueError('assignment_revision_changed')
        if revision >= 9007199254740991:
            raise ValueError('assignment_revision_exhausted')
        if robot not in d['jobs'] and d['cargo'][robot]:
            raise ValueError('cargo_without_task')

        def assign():
            d['role_revisions'][robot] += 1
            # Đổi ý về vai trò hiện tại sẽ xóa yêu cầu chờ, không thay đổi chuyến.
            d['pending_roles'][robot] = None if role == d['roles'][robot] else role
            self.inventory.event('role_requested', robot, '', role, 0, 0, sim)
            if robot not in d['jobs'] and self.driver.idle(robot):
                self._apply_pending(robot, sim)
        self._change(assign)

    def _nearest_shelf(self, robot):
        """Chọn ô hợp lệ có tuyến tĩnh ngắn nhất đến đúng mặt phục vụ."""
        role = self.role_for(robot)
        incoming = role == 'inbound'
        if incoming:
            # Vai trò nhập kệ luôn lấy hàng ở RECEIVE trước khi đến kệ: so từ nơi này.
            start = self.config['stations']['RECEIVE']['pose'][:2]
        else:
            observation = self.driver.observe()[robot]
            if not observation['fresh']:
                return None
            start = observation['pose'][:2]

        candidates = []
        observations = self.driver.observe()
        for shelf in SHELVES:
            # Chỉ xét ô thực sự còn trống/có hàng và chưa bị nhiệm vụ khác giữ.
            slot = self.inventory.available_slot(shelf, incoming)
            if slot is not None:
                pose = self.station_dock(shelf, robot)['pose']
                # Ưu tiên kệ khác nếu cùng mặt đã có chuyến giữ trước hoặc xe đang phục vụ.
                claimed = any(j.get('shelf') == shelf and job_role(j) == role
                              and j.get('reservation') in ('in', 'out')
                              for j in self.data['jobs'].values())
                blocked = self.stations.blocker(self.resource(shelf, robot), robot, pose,
                                                observations) is not None
                candidates.append((claimed or blocked, math.dist(start, pose[:2]), shelf, slot))

        best = None
        for busy, lower_bound, shelf, slot in sorted(candidates):
            # Đường đi không ngắn hơn đường thẳng: bỏ phần còn lại nếu chắc chắn xa hơn.
            if best is not None and (busy > best[3] or lower_bound > best[0] + 1e-6):
                break
            pose = self.station_dock(shelf, robot)['pose']
            distance = self.driver.route_length(start, pose[:2])
            if distance is None or not math.isfinite(distance) or distance < 0:
                continue
            if (best is None or distance < best[0] - 1e-6 or
                    (abs(distance-best[0]) <= 1e-6 and shelf < best[1])):
                best = (distance, shelf, slot, busy)
        return None if best is None else best[1:3]

    def _new_job(self, robot):
        d = self.data
        # Chuyến đã cấp giữ nguyên kệ/ô, kể cả khi xuất hiện đích khác gần hơn.
        if robot in d['jobs'] or not self._operator_auto(robot):
            return False
        shelf, slot, reservation = None, None, None
        role = self.role_for(robot)
        if role == 'disabled':
            return False
        if role in ('inbound', 'supply'):
            # Chỗ cho kiện đang đến PACK được giữ ngay khi giao chuyến, kể cả chưa lấy ở kệ.
            reserved_raw = sum(job_role(j) == 'supply' for j in d['jobs'].values())
            if role == 'supply' and d['raw'] + reserved_raw >= self.config['raw_capacity']:
                return False
            selected = self._nearest_shelf(robot)
            if selected is None:
                return False
            shelf, slot = selected
            reservation = 'in' if role == 'inbound' else 'out'
        elif d['packed'] <= sum(job_role(j) == 'outbound' and j['step'] == 0
                                for j in d['jobs'].values()):
            return False
        job = dict(id=uuid.uuid4().hex, robot=robot, role=role, shelf=shelf, slot=slot,
                   reservation=reservation, step=0, stage='request', held=None, leg=None,
                   reason='', deadline=None, arrival_deadline=None, arrival_attempts=0)
        # Giữ ô và tạo chuyến trong cùng giao dịch; số lượng hàng chỉ đổi khi phục vụ xong.
        self._change(lambda: d['jobs'].update({robot: job}))
        return True

    def control(self, action, robot, sim, role=None, assignment_revision=None):
        d = self.data
        if action == 'assign_role':
            self._assign_role(robot, role, assignment_revision, sim)
        elif action == 'auto_start':
            if d['emergency_stop']:
                raise ValueError('emergency_stop')
            if not all(self.driver.idle(r) for r in ROBOTS if self._operator_auto(r) and
                       (r not in d['jobs'] or d['jobs'][r]['stage'] == 'fault')):
                raise ValueError('robots_not_ready')

            def start():
                d.update(mode='auto', running=True, operator_resume_required=False)
                for key in ROBOTS:
                    if self._operator_auto(key):
                        self._operator_resume_job(key)
                for key, job in d['jobs'].items():
                    if not self._operator_auto(key):
                        continue
                    if job['stage'] == 'fault':
                        job.update(stage='request', leg=None, reason='',
                                   arrival_deadline=None, arrival_attempts=0)
                self.inventory.event('auto_start', robot, '', 'WAREHOUSE', 0, 0, sim)
            self._change(start)
        elif action in ('auto_pause', 'manual'):
            def pause():
                d.update(running=False, mode='manual_pending' if action == 'manual' else 'pausing')
                self.inventory.event(action, robot, '', 'WAREHOUSE', 0, 0, sim)
            self._change(pause)
        elif action == 'manual_takeover':
            self._change(lambda: self._operator_request_takeover(robot, sim))
        elif action == 'manual_release':
            self._change(lambda: self._operator_request_release(robot, sim))
        elif action == 'auto_cancel':
            if not self._operator_auto(robot):
                raise ValueError('robot_in_manual_control')
            targets = [robot]

            def cancel():
                for key in targets:
                    # Không giữ đặt chỗ trống sau khi hủy; vẫn giữ nơi xe đang đứng.
                    self.stations.depart(key)
                    if key in d['jobs']:
                        d['jobs'][key].update(stage='canceling', reason='operator_canceled')
                self.inventory.event(action, robot, '', 'WAREHOUSE', 0, 0, sim)
            self._change(cancel)
            self.stations.waiters = [w for w in self.stations.waiters if w[1] not in targets]
        else:
            raise ValueError('invalid_action')
        self._operator_dispatch_stops()

    def _arrived(self, robot, pose):
        obs = self.driver.observe()[robot]
        if not obs['fresh'] or not obs['stopped']:
            return False
        error = math.atan2(math.sin(obs['pose'][2]-pose[2]), math.cos(obs['pose'][2]-pose[2]))
        return (math.dist(obs['pose'][:2], pose[:2]) <= self.config['arrival_xy_tolerance'] and
                abs(error) <= self.config['arrival_yaw_tolerance'])

    def _fault(self, job, reason):
        self._change(lambda: job.update(stage='fault', resume_stage='request', reason=reason))

    def _correct_pose(self, job, reason):
        # Chỉ sửa tư thế trước thao tác hàng, tối đa số lần cấu hình; không chờ vô hạn.
        if job.get('arrival_attempts', 0) >= self.config.get('arrival_retry_limit', 1):
            self._fault(job, reason)
        elif self.driver.idle(job['robot']):
            self._change(lambda: job.update(
                stage='travel', leg=None, arrival_deadline=None,
                arrival_attempts=job.get('arrival_attempts', 0)+1, reason='final_pose_retry'))
        else:
            self._fault(job, 'final_pose_robot_not_ready')

    def _commit_service(self, job, sim):
        d, robot, step = self.data, job['robot'], job['step']
        shelf, slot = job['shelf'], job['slot']
        role = job_role(job)
        if role == 'inbound' and step == 0:
            d['received'] += 1
            d['cargo'][robot] = 1
            d['cargo_kinds'][robot] = 'raw'
            kind, location, delta, quantity = 'receive', 'RECEIVE', 1, d['received']
        elif role == 'inbound':
            if d['masks'][shelf] & (1 << slot) or d['cargo'][robot] != 1:
                raise ValueError('inventory_conflict')
            d['masks'][shelf] |= 1 << slot
            d['cargo'][robot] = 0
            d['cargo_kinds'][robot] = 'none'
            job['reservation'] = None
            kind, location, delta, quantity = 'shelf_in', shelf, 1, d['masks'][shelf].bit_count()
        elif role == 'supply' and step == 0:
            if not d['masks'][shelf] & (1 << slot) or d['cargo'][robot]:
                raise ValueError('inventory_conflict')
            d['masks'][shelf] &= ~(1 << slot)
            d['cargo'][robot] = 1
            d['cargo_kinds'][robot] = 'raw'
            job['reservation'] = None
            kind, location, delta, quantity = 'shelf_out', shelf, -1, d['masks'][shelf].bit_count()
        elif role == 'supply':
            if d['raw'] >= self.config['raw_capacity'] or not d['cargo'][robot]:
                raise ValueError('inventory_conflict')
            d['raw'] += 1
            d['cargo'][robot] = 0
            d['cargo_kinds'][robot] = 'none'
            kind, location, delta, quantity = 'pack_drop', 'PACK', 1, d['raw']
        elif step == 0:
            if not d['packed'] or d['cargo'][robot]:
                raise ValueError('inventory_conflict')
            d['packed'] -= 1
            d['cargo'][robot] = 1
            d['cargo_kinds'][robot] = 'packed'
            kind, location, delta, quantity = 'pack_pick', 'PACK', -1, d['packed']
        else:
            if not d['cargo'][robot]:
                raise ValueError('inventory_conflict')
            d['cargo'][robot] = 0
            d['cargo_kinds'][robot] = 'none'
            d['exported'] += 1
            kind, location, delta, quantity = 'export', 'SHIP', -1, d['exported']
        self.inventory.event(kind, robot, job['id'], location, delta, quantity, sim)
        # Giao hàng xong chưa nhả trạm. Theo dõi chiếm chỗ độc lập với task mới.
        self.stations.depart(robot)
        job.update(step=step+1, stage='request', held=None, leg=None, deadline=None,
                   arrival_deadline=None, arrival_attempts=0, reason='')
        if job['step'] >= 2:
            self.inventory.event('task_done', robot, job['id'], location, 0, 0, sim)
            del d['jobs'][robot]
            self._apply_pending(robot, sim)

    def tick(self, sim, healthy):
        self.last_sim = sim
        observations = self.driver.observe()
        self._operator_tick(sim, observations, healthy)
        self._operator_dispatch_stops()
        # Chỉ đọc vị trí mới để nhả quyền; không bắt dừng, đúng góc hoặc kết thúc goal.
        released = self.stations.release_departed(observations)
        if released:
            self._change(lambda: None)
        if not healthy:
            self.reason = 'sources_not_ready'
            return
        self.reason = ''
        d = self.data
        if d['processing'] is not None and sim >= d['processing']:
            def packed():
                d['processing'] = None
                d['packed'] += 1
                d['packaged'] += 1
                self.inventory.event('packed', '', '', 'PACK', 1, d['packed'], sim)
            self._change(packed)
        if not d['emergency_stop'] and (d['running'] or d['mode'] in ('pausing', 'manual_pending')) and d['raw'] and (
                d['processing'] is None and d['packed'] < self.config['packed_capacity']):
            def process():
                d['raw'] -= 1
                d['processing'] = sim+self.config['packing_seconds']
                self.inventory.event('packing', '', '', 'PACK', 0, d['raw'], sim)
            self._change(process)
        if d['mode'] == 'takeover':
            for robot in ROBOTS:
                self.driver.cancel_wait(robot)
        for robot in ROBOTS:
            if not self._operator_auto(robot):
                continue
            job = d['jobs'].get(robot)
            if job is None:
                if (d['pending_roles'][robot] is not None and not d['cargo'][robot]
                        and self.driver.idle(robot)):
                    self._change(lambda r=robot: self._apply_pending(r, sim))
                if d['running'] and d['mode'] == 'auto' and self.driver.idle(robot):
                    if self._new_job(robot):
                        job = d['jobs'][robot]
                if job is None:
                    # Không đi đỗ sau mỗi chuyến. Chỉ dọn chỗ khi có xe khác cần vào.
                    if (d['running'] and self.driver.idle(robot) and
                            self.stations.blocks_waiter(robot, observations)):
                        self.driver.wait(robot, self.config['waiting'][robot])
                    continue
            stage = job['stage']
            if stage in ('fault', 'operator_hold'):
                continue
            if stage == 'canceling':
                if job.get('leg'):
                    self.driver.cancel(robot, job['leg'])
                self.driver.cancel_wait(robot)
                if self.driver.idle(robot):
                    self._change(lambda j=job: j.update(stage='fault', leg=None))
                continue
            if stage == 'request':
                station, pose = self.station_for(job), self.dock(job)['pose']
                resource = self.resource(station, robot, job_role(job))
                if not self.stations.acquire(
                        resource, robot, pose, observations, logical_station=station):
                    blocker = self.stations.blocker(resource, robot, pose, observations)
                    job['reason'] = 'waiting_station:'+station+(':'+blocker if blocker else '')
                    # Tránh giữ trạm A rồi chờ mãi trạm B: dọn A khi B đang bận.
                    if self.driver.idle(robot) and (
                            self.stations.departing_for(robot) or
                            self.stations.blocks_waiter(robot, observations)):
                        self.driver.wait(robot, self.config['waiting'][robot])
                    continue

                def acquired(j=job, key=resource):
                    j.update(held=key, stage='travel', leg=None, reason='')
                self._change(acquired)
                self.driver.cancel_wait(robot)
                stage = 'travel'
            if stage == 'travel':
                pose = self.dock(job)['pose']
                if job['leg'] is None:
                    if not self.driver.idle(robot):
                        job['reason'] = 'waiting_navigation_ready'
                        continue
                    self._change(lambda j=job: j.update(
                        leg=uuid.uuid4().hex,
                        reason='final_pose_retry' if j.get('arrival_attempts', 0) else ''))
                    self.driver.navigate(robot, job['leg'], pose, job['id'], self.station_for(job))
                result = self.driver.result(robot, job['leg'])
                if result in ('aborted', 'rejected', 'canceled', 'unknown'):
                    self._fault(job, 'navigation_'+result)
                elif result == 'succeeded':
                    if self._arrived(robot, pose):
                        self._change(lambda j=job: j.update(
                            stage='service', deadline=sim+self.config['service_seconds'],
                            arrival_deadline=None, reason=''))
                    elif job.get('arrival_deadline') is None:
                        self._change(lambda j=job: j.update(
                            arrival_deadline=sim+self.config.get('arrival_settle_seconds', 1.5),
                            reason='final_pose_settling'))
                    elif sim >= job['arrival_deadline']:
                        self._correct_pose(job, 'final_pose_not_reached')
            elif stage == 'service':
                if not self._arrived(robot, self.dock(job)['pose']):
                    if job.get('arrival_deadline') is None:
                        # Đứng yên đủ thời gian liên tục; mất pose thì bắt đầu lại dwell.
                        self._change(lambda j=job: j.update(
                            arrival_deadline=sim+self.config.get('arrival_settle_seconds', 1.5),
                            reason='final_pose_settling'))
                    elif sim >= job['arrival_deadline']:
                        self._correct_pose(job, 'service_pose_lost')
                elif job.get('arrival_deadline') is not None:
                    self._change(lambda j=job: j.update(
                        arrival_deadline=None, deadline=sim+self.config['service_seconds'],
                        reason=''))
                elif sim >= job['deadline']:
                    self._change(lambda j=job: self._commit_service(j, sim))
        if (not any(self._operator_auto(r) for r in d['jobs'])
                and d['mode'] in ('pausing', 'manual_pending')
                and all(self.driver.idle(r) for r in ROBOTS if self._operator_auto(r))):
            mode = 'manual' if d['mode'] == 'manual_pending' else 'paused'
            self._change(lambda: d.update(mode=mode))
        elif d['mode'] == 'takeover' and all(self.driver.idle(r) for r in ROBOTS):
            self._change(lambda: d.update(mode='manual'))


# PHỤ THUỘC NỘI BỘ: nạp sau các định nghĩa để tránh vòng import giữa
# hình học, trạng thái và điều phối; import chỉ nạp một lần, không tạo thêm node.
from warehouse_udp_bridge.legacy.warehouse_inventory import ROBOTS
from warehouse_udp_bridge.legacy.warehouse_inventory import ROLES
from warehouse_udp_bridge.legacy.warehouse_inventory import SHELVES
from warehouse_udp_bridge.factory.production.stations import StationManager
from warehouse_udp_bridge.legacy.warehouse_inventory import job_role
