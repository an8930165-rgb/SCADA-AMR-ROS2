"""Nhánh tương thích được tách khỏi luồng factory; giữ để phục hồi và đối chiếu hành vi cũ."""
# CÁCH ĐỌC: xem vai trò file ở trên, sau đó lần lượt đọc các khối bên dưới.
# Các hàm/lớp giữ nguyên thuật toán; chỉ đổi vị trí, gom chức năng và diễn giải.
# Đơn vị: tọa độ mét, góc ROS radian; UTC là giờ thực, /clock là giờ mô phỏng.

# 1. Thư viện nền dùng trong file này.
from pathlib import Path
import copy
import json
import math
import os
import uuid


# ────────────────────────────────────────────────────────────────────────
# 2. Khối warehouse_inventory: Tồn kho có giao dịch nguyên tử; không phụ thuộc ROS hoặc giao diện.
# ────────────────────────────────────────────────────────────────────────
SHELVES = tuple(c + row for row in ('1', '2') for c in 'ABCD')

ROBOTS = ('robot_1', 'robot_2', 'robot_3')

# Danh tính robot và công việc độc lập; một loại việc có thể giao cho nhiều robot.
ROLES = ('inbound', 'supply', 'outbound', 'disabled')

DEFAULT_ROLES = dict(zip(ROBOTS, ROLES[:3]))

def job_role(job):
    # Journal trước khi có gán vai trò dùng robot_id cố định; giữ đúng ý nghĩa chuyến cũ.
    return job.get('role', DEFAULT_ROLES[job['robot']])

# LỚP WarehouseInventory: đọc __init__ để thấy dữ liệu giữ lại,
# rồi đọc các callback/tick để thấy dữ liệu được cập nhật và điều kiện cho phép hành động.
class WarehouseInventory:
    """Một file cho một phiên sim; mở lại monitor không tạo lại 16 đơn vị."""

    def __init__(self, session, folder, default_roles=None):
        defaults = dict(DEFAULT_ROLES if default_roles is None else default_roles)
        if set(defaults) != set(ROBOTS) or any(role not in ROLES for role in defaults.values()):
            raise ValueError('warehouse_default_roles_invalid')
        self.path = Path(folder) / (session + '.json')
        self.path.parent.mkdir(parents=True, exist_ok=True)
        if self.path.exists():
            if self.path.stat().st_size > 4 * 1024 * 1024:
                raise ValueError('warehouse_store_too_large')
            self.data = json.loads(self.path.read_text())
            if self.data.get('session') != session or self.data.get('schema') != 1:
                raise ValueError('warehouse_store_invalid')
            self.validate()
            if 'roles' not in self.data:
                # Nâng dữ liệu cũ trong một giao dịch, không tạo lại hàng hay sự kiện nhập.
                def migrate():
                    self.data.update(roles=dict(DEFAULT_ROLES),
                                     pending_roles={r: None for r in ROBOTS},
                                     role_revisions={r: 0 for r in ROBOTS},
                                     cargo_kinds={r: ('packed' if self.data['cargo'][r] and
                                         job_role(self.data['jobs'].get(r, {'robot': r})) == 'outbound'
                                         else 'raw' if self.data['cargo'][r] else 'none') for r in ROBOTS})
                    for job in self.data['jobs'].values():
                        job.setdefault('role', job_role(job))
                self.transaction(migrate)
            if 'control_modes' not in self.data:
                self.transaction(lambda: self.data.update(operator_fields(ROBOTS)))
        else:
            self.data = dict(schema=1, session=session, revision=0, mode='manual', running=False,
                             masks={s: 3 for s in SHELVES}, cargo={r: 0 for r in ROBOTS},
                             raw=0, packed=0, processing=None, received=0, exported=0,
                             packaged=0, jobs={}, cursors={'robot_1': 0, 'robot_2': 7},
                             sequence=0, events=[], commands=[], roles=defaults,
                             pending_roles={r: None for r in ROBOTS},
                             role_revisions={r: 0 for r in ROBOTS},
                             cargo_kinds={r: 'none' for r in ROBOTS})
            self.data.update(operator_fields(ROBOTS))
            self.event('initial', '', '', 'WAREHOUSE', 16, 16, 0.)
            self.save()

    def validate(self):
        d = self.data
        validate_operator_fields(d, ROBOTS)
        if set(d['masks']) != set(SHELVES) or set(d['cargo']) != set(ROBOTS):
            raise ValueError('warehouse_store_invalid')
        for mask in d['masks'].values():
            if type(mask) is not int or not 0 <= mask <= 15:
                raise ValueError('warehouse_stock_invalid')
        if any(type(n) is not int or not 0 <= n <= 1 for n in d['cargo'].values()):
            raise ValueError('warehouse_cargo_invalid')
        quantities = [d['raw'], d['packed'], d['received'], d['exported'], d['packaged']]
        if any(type(n) is not int or n < 0 for n in quantities):
            raise ValueError('warehouse_quantity_invalid')
        actual = sum(m.bit_count() for m in d['masks'].values()) + sum(d['cargo'].values())
        actual += d['raw'] + d['packed'] + int(d['processing'] is not None)
        if actual != 16 + d['received'] - d['exported']:
            raise ValueError('warehouse_balance_invalid')
        fields = ('roles', 'pending_roles', 'role_revisions', 'cargo_kinds')
        if any(k in d for k in fields):
            if any(not isinstance(d.get(k), dict) or set(d[k]) != set(ROBOTS) for k in fields):
                raise ValueError('warehouse_roles_invalid')
            for robot in ROBOTS:
                if (d['roles'][robot] not in ROLES or
                        d['pending_roles'][robot] not in (None,) + ROLES or
                        type(d['role_revisions'][robot]) is not int or
                        not 0 <= d['role_revisions'][robot] <= 9007199254740991):
                    raise ValueError('warehouse_roles_invalid')
                kind = d['cargo_kinds'][robot]
                if (kind not in ('none', 'raw', 'packed') or
                        (kind == 'none') != (d['cargo'][robot] == 0)):
                    raise ValueError('warehouse_cargo_kind_invalid')
        for robot, job in d['jobs'].items():
            if robot not in ROBOTS or job.get('robot') != robot or job_role(job) not in ROLES[:3]:
                raise ValueError('warehouse_job_role_invalid')
        # Quyền trạm đi cùng journal hàng hóa, nhưng tồn tại độc lập với task mới.
        holds = d.get('station_holds', {})
        if not isinstance(holds, dict) or len(holds) > 24:
            raise ValueError('warehouse_station_holds_invalid')
        for key, held in holds.items():
            if not isinstance(held, dict):
                raise ValueError('warehouse_station_hold_invalid')
            point = held.get('point')
            if (not isinstance(key, str) or len(key) > 64 or
                    held.get('robot') not in ROBOTS or type(held.get('departing')) is not bool or
                    not isinstance(point, (tuple, list)) or len(point) != 2 or
                    any(type(n) not in (int, float) or not math.isfinite(n) for n in point)):
                raise ValueError('warehouse_station_hold_invalid')
        reservations = [(j['shelf'], j['slot']) for j in d['jobs'].values()
                        if j.get('reservation') in ('in', 'out')]
        if len(reservations) != len(set(reservations)):
            raise ValueError('warehouse_reservation_conflict')

    def save(self):
        self.validate()
        raw = json.dumps(self.data, ensure_ascii=False, separators=(',', ':'), allow_nan=False)
        temp = self.path.with_suffix('.tmp-' + uuid.uuid4().hex)
        try:
            with temp.open('w') as output:
                output.write(raw)
                output.flush()
                os.fsync(output.fileno())
            os.replace(temp, self.path)
        finally:
            if temp.exists():
                temp.unlink()

    def transaction(self, change):
        """Chỉ công bố trạng thái khi ghi đĩa thành công; lỗi thì hoàn tác bộ nhớ."""
        before = copy.deepcopy(self.data)
        try:
            change()
            self.data['revision'] += 1
            self.save()
        except Exception:
            self.data = before
            raise

    def event(self, kind, robot, task, location, delta, quantity, sim):
        d = self.data
        d['sequence'] += 1
        d['events'].append(dict(seq=d['sequence'], time=round(sim, 3), kind=kind,
                                robot=robot, task=task, location=location,
                                delta=delta, quantity=quantity))
        d['events'] = d['events'][-2000:]

    def available_slot(self, shelf, incoming):
        reserved = {j['slot'] for j in self.data['jobs'].values()
                    if j.get('shelf') == shelf and j.get('reservation') in ('in', 'out')}
        for slot in range(4):
            if slot not in reserved and bool(self.data['masks'][shelf] & (1 << slot)) != incoming:
                return slot
        return None


# PHỤ THUỘC NỘI BỘ: nạp sau các định nghĩa để tránh vòng import giữa
# hình học, trạng thái và điều phối; import chỉ nạp một lần, không tạo thêm node.
from warehouse_udp_bridge.factory.production.scheduler import operator_fields
from warehouse_udp_bridge.factory.production.scheduler import validate_operator_fields
