"""Sổ hàng bền vững: bảo toàn hàng, giữ chỗ, ghi sự kiện và mốc UTC; lưu thành công mới công bố thay đổi."""

# CÁCH ĐỌC CHO NGƯỜI MỚI
# 1. Đọc lớp/hàm chính để biết đầu vào và trạng thái được lưu.
# 2. Đọc các callback/tick để theo dõi dữ liệu và quyết định.
# 3. Đọc nhánh chờ/lỗi cuối cùng; tọa độ dùng mét, góc ROS dùng radian.

# 1. Phụ thuộc và kiểu dữ liệu.
from pathlib import Path
import copy
import json
import math
import os
import re
import time
import uuid

# 2. Luồng xử lý và các khối chức năng.
ROBOTS = ('robot_1', 'robot_2', 'robot_3')

ROLES = ('upstream', 'middle', 'downstream', 'any', 'disabled')

ROLE_EDGES = {'upstream': (0, 1), 'middle': (2, 3), 'downstream': (4, 5, 6),
              'any': tuple(range(7)), 'disabled': ()}

class FactoryInventory:
    # KHỞI TẠO: chuẩn bị dữ liệu, subscription/client/timer cần dùng; đọc phần này trước để biết đối tượng giữ những trạng thái nào.
    def __init__(self, session, folder, config, signature, robot_ids=None):
        # Danh sách robot thuộc phiên, không suy ra từ số vị trí sạc trên mặt bằng.
        self.robots = tuple(ROBOTS if robot_ids is None else robot_ids)
        if (not 3 <= len(self.robots) <= 5 or len(set(self.robots)) != len(self.robots)
                or any(not isinstance(r, str) or re.fullmatch(r'[A-Za-z_][A-Za-z0-9_]{0,15}', r) is None
                       for r in self.robots)):
            raise ValueError('invalid_factory_robot_catalog')
        defaults = config['default_roles']
        if any(defaults.get(r) not in ROLES for r in self.robots):
            raise ValueError('invalid_factory_roles')
        self.path = Path(folder)/('factory_'+session+'.json')
        self.path.parent.mkdir(parents=True, exist_ok=True)
        # Monotonic dùng được qua lần mở lại monitor trong cùng một lần boot.
        # UTC được lưu riêng để SCADA hiển thị ngày/giờ địa phương.
        try:
            self.clock_epoch = Path('/proc/sys/kernel/random/boot_id').read_text().strip()
        except OSError:
            self.clock_epoch = uuid.uuid4().hex
        self.capacity = 2
        if self.path.exists():
            if self.path.stat().st_size > 4*1024*1024:
                raise ValueError('factory_store_too_large')
            self.data = json.loads(self.path.read_text())
            if self.data.get('session') != session or self.data.get('signature') != signature:
                raise ValueError('factory_store_config_changed')
            if tuple(self.data.get('robot_ids', ROBOTS)) != self.robots:
                raise ValueError('factory_fleet_changed')
            self.validate()
            if 'control_modes' not in self.data:
                self.transaction(lambda: self.data.update(operator_fields(self.robots)))
        else:
            self.data = dict(schema=1, session=session, signature=signature, revision=0,
                             robot_ids=list(self.robots),
                             mode='manual', running=False, buffers=[dict(input=0, output=2 if i == 0 else 0,
                                                                         process=None, completed=0) for i in range(8)], supplied=2, shipped=0,
                             jobs={}, holds={}, cargo={r: None for r in self.robots}, roles={r: defaults[r] for r in self.robots},
                             pending_roles={r: None for r in self.robots}, role_revisions={r: 0 for r in self.robots},
                             suspended={r: False for r in self.robots}, ready_since=[None]*7,
                             next_source=config['source_interval'], next_shipping=0., sequence=0, events=[])
            self.data.update(operator_fields(self.robots))
            self.event('initial', '', '', 'OUT_01', 2, 2, 0.)
            self.save()

    def event(self, kind, robot, task, location, delta, quantity, sim):
        d = self.data
        utc_ms = time.time_ns()//1_000_000
        steady_ns = time.monotonic_ns()
        d['sequence'] += 1
        row = dict(seq=d['sequence'], time=round(sim, 3), kind=kind,
                   robot=robot, task=task, location=location, delta=delta,
                   quantity=quantity, utc_ms=utc_ms)
        job = d['jobs'].get(robot)
        if job is not None and job['id'] == task:
            if kind == 'assigned':
                job.update(assigned_utc_ms=utc_ms, assigned_steady_ns=steady_ns,
                           assigned_clock_epoch=self.clock_epoch)
            elif kind == 'delivery' and job.get('assigned_utc_ms') is not None:
                row['start_utc_ms'] = job['assigned_utc_ms']
                if (job.get('assigned_clock_epoch') == self.clock_epoch
                        and steady_ns >= job.get('assigned_steady_ns', steady_ns+1)):
                    row['elapsed_ms'] = (steady_ns-job['assigned_steady_ns'])//1_000_000
                elif utc_ms >= job['assigned_utc_ms']:
                    # Qua lần reboot: chỉ dùng chênh UTC hợp lệ, không giả thời
                    # gian monotonic từ lần boot cũ hoặc thời gian đã chạy sim.
                    row['elapsed_ms'] = utc_ms-job['assigned_utc_ms']
        d['events'].append(row)
        d['events'] = d['events'][-1000:]

    def validate(self):
        d = self.data
        validate_operator_fields(d, self.robots)
        if d.get('schema') != 1 or len(d['buffers']) != 8:
            raise ValueError('factory_store_invalid')
        if any(set(d[field]) != set(self.robots) for field in (
                'roles', 'pending_roles', 'role_revisions', 'cargo', 'suspended')):
            raise ValueError('factory_robot_data_invalid')
        for robot in self.robots:
            if d['roles'][robot] not in ROLES or d['pending_roles'][robot] not in (None,)+ROLES:
                raise ValueError('factory_role_invalid')
            if type(d['role_revisions'][robot]) is not int or not 0 <= d['role_revisions'][robot] <= 9007199254740991:
                raise ValueError('factory_assignment_invalid')
            if type(d['suspended'][robot]) is not bool:
                raise ValueError('factory_suspend_invalid')
        for b in d['buffers']:
            if any(type(b[k]) is not int or not 0 <= b[k] <= 2 for k in ('input', 'output')):
                raise ValueError('factory_buffer_overflow')
            if b['process'] is not None and (type(b['process']) not in (int, float) or
                                             not math.isfinite(b['process']) or b['process'] < 0):
                raise ValueError('factory_process_invalid')
        total = sum(b['input']+b['output']+int(b['process'] is not None) for b in d['buffers'])
        total += sum(v is not None for v in d['cargo'].values())
        if total != d['supplied']-d['shipped']:
            raise ValueError('factory_material_balance_invalid')
        edges = []
        for robot, job in d['jobs'].items():
            if robot not in self.robots or job['robot'] != robot or not 0 <= job['edge'] < 7:
                raise ValueError('factory_job_invalid')
            edges.append(job['edge'])
            for field in ('assigned_utc_ms', 'assigned_steady_ns'):
                if field in job and (type(job[field]) is not int or job[field] < 0):
                    raise ValueError('factory_job_realtime_invalid')
            if (job['step'] == 1) != (d['cargo'][robot] is not None):
                raise ValueError('factory_job_cargo_invalid')
        if len(edges) != len(set(edges)):
            raise ValueError('factory_duplicate_edge')
        if any(d['cargo'][r] is not None and r not in d['jobs'] for r in self.robots):
            raise ValueError('factory_unowned_cargo')
        for i, b in enumerate(d['buffers']):
            incoming = sum(j['edge']+1 == i for j in d['jobs'].values())
            outgoing = sum(j['edge'] == i and j['step'] == 0 for j in d['jobs'].values())
            if b['input']+incoming > 2 or outgoing > b['output']:
                raise ValueError('factory_reservation_invalid')
        for port, held in d['holds'].items():
            if held['robot'] not in self.robots or len(held['point']) != 2:
                raise ValueError('factory_hold_invalid')

    # LƯU BỀN VỮNG: kiểm tra dữ liệu trước khi ghi, giữ cơ chế ghi nguyên tử để tránh file lưu dở.
    def save(self):
        self.validate()
        raw = json.dumps(self.data, ensure_ascii=False, separators=(',', ':'), allow_nan=False)
        temp = self.path.with_suffix('.tmp-'+uuid.uuid4().hex)
        try:
            with temp.open('w') as stream:
                stream.write(raw)
                stream.flush()
                os.fsync(stream.fileno())
            os.replace(temp, self.path)
        finally:
            if temp.exists():
                temp.unlink()

    # GIAO DỊCH: chỉ công bố trạng thái mới khi thay đổi được lưu thành công; lỗi thì trả lại trạng thái trước.
    def transaction(self, change):
        # Chỉ công bố thay đổi sau khi ghi thành công. Không ghi 5 Hz nếu trạng thái chưa đổi.
        before = copy.deepcopy(self.data)
        try:
            change()
            if self.data != before:
                self.data['revision'] += 1
                self.save()
        except Exception:
            self.data = before
            raise

# 3. Liên kết nội bộ sau định nghĩa để tránh vòng import.
from warehouse_udp_bridge.factory.production.scheduler import operator_fields
from warehouse_udp_bridge.factory.production.scheduler import validate_operator_fields
