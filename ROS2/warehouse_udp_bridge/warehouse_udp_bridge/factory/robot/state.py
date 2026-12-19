"""Lưu trạng thái robot, độ mới dữ liệu, quyền gửi lệnh, chống lệnh trùng và cache đường đi; không tự cho xe chạy."""

# CÁCH ĐỌC CHO NGƯỜI MỚI
# 1. Đọc lớp/hàm chính để biết đầu vào và trạng thái được lưu.
# 2. Đọc các callback/tick để theo dõi dữ liệu và quyết định.
# 3. Đọc nhánh chờ/lỗi cuối cùng; tọa độ dùng mét, góc ROS dùng radian.

# 1. Phụ thuộc và kiểu dữ liệu.
from collections import OrderedDict
from dataclasses import dataclass
import json
import math
import re
import time
import uuid

# 2. Luồng xử lý và các khối chức năng.
TERMINAL = {'succeeded', 'canceled', 'aborted', 'rejected'}

ACTIVE = {'received', 'accepted', 'executing', 'canceling', 'unknown'}

class ControlLedger:
    """Deduplicate before side effects; sequence floors outlive evicted records."""
    # Lease chỉ kiểm tra lúc nhận lệnh mới; hết lease không tự dừng nhiệm vụ Nav2 đang chạy.
    LEASE_LIFETIME = 3.0
    LEASE_RENEW_AT = 2.0

    # Tách thời gian lease monotonic khỏi sim_time của robot; giới hạn số client và bản ghi.
    # KHỞI TẠO: chuẩn bị dữ liệu, subscription/client/timer cần dùng; đọc phần này trước để biết đối tượng giữ những trạng thái nào.
    def __init__(self, bridge_id, now=time.monotonic, max_clients=32, max_records=512):
        self.bridge_id = bridge_id
        self.now = now
        self.max_clients, self.max_records = max_clients, max_records
        self.clients = {}
        self.records = OrderedDict()

    # Mỗi client giữ số thứ tự thấp nhất đã vượt qua, lệnh cuối và các lease còn hiệu lực.
    def client(self, client_id):
        if client_id not in self.clients:
            if len(self.clients) >= self.max_clients:
                return None
            self.clients[client_id] = dict(floor=0, lease=None, expires=0, last=None,
                                          leases={})
        return self.clients[client_id]

    # Loại token hết hạn theo hạn gốc; token cũ không được kéo dài khi cấp token mới.
    @staticmethod
    def _prune_leases(client, now):
        client['leases'] = {token: expires for token, expires in client['leases'].items()
                            if expires > now}

    # Lease là cửa sổ ngắn cho phép tiếp nhận lệnh, không phải khóa độc quyền robot.
    # Đổi token sớm khi còn ≤2 giây; token trước vẫn dùng được tới hạn cố định 3 giây.
    def lease(self, client_id):
        """Renew early; previous tokens retain their original, fixed deadlines.

        Tokens are issued at least one monotonic second apart and live for three
        seconds, so pruning bounds the journal to at most three live tokens per
        client even if control-state requests arrive much faster than polling.
        """
        client = self.client(client_id)
        if client is None:
            return None
        now = self.now()
        self._prune_leases(client, now)
        if client['expires'] - now <= self.LEASE_RENEW_AT:
            client['lease'], client['expires'] = uuid.uuid4().hex, now + self.LEASE_LIFETIME
            client['leases'][client['lease']] = client['expires']
        return client

    # Thu hồi toàn bộ lease khi bridge_id đổi, giữ journal và seq floor để đối soát lệnh đã nhận.
    def reset_epoch(self, bridge_id):
        """Revoke every admission token while preserving command reconciliation."""
        self.bridge_id = bridge_id
        for client in self.clients.values():
            client['lease'], client['expires'] = None, 0
            client['leases'].clear()

    # Trả (bản ghi, mã lỗi, có mới hay không); chỉ sau khi đủ điều kiện mới ghi nhận lệnh mới.
    # Lệnh trùng hợp lệ trả bản ghi cũ trước bước kiểm tra lease nên không tạo tác động lần hai.
    def admit(self, packet, sim_time):
        """Return (record, error, new); rejected admission has no side effects."""
        # Kiểm tra epoch trước cả dedup để gói thuộc lần bridge cũ không được tiếp nhận sang epoch mới.
        if packet['bridge_id'] != self.bridge_id:
            return None, 'bridge_changed', False
        identifier = packet['command_id']
        existing = self.records.get(identifier)
        canonical = canonical_command(packet)
        # Gửi lại đúng command_id/nội dung trả trạng thái cũ; request_id có thể thay vì mất phản hồi UDP.
        if existing is not None:
            if existing['canonical'] != canonical:
                return None, 'command_conflict', False
            return existing, None, False
        client = self.client(packet['client_id'])
        if client is None:
            return None, 'client_limit', False
        # Floor sống lâu hơn record đã xóa, ngăn lệnh cũ được thực thi lại sau khi journal đầy.
        if packet['command_seq'] <= client['floor']:
            return None, 'old_sequence', False
        now = self.now()
        self._prune_leases(client, now)
        if packet['lease_id'] not in client['leases']:
            return None, 'lease_expired', False
        # Chỉ xóa record terminal đầu tiên; nếu toàn bộ còn hoạt động thì từ chối admission mới.
        if len(self.records) >= self.max_records:
            removable = next((key for key, value in self.records.items()
                              if value['state'] in TERMINAL), None)
            if removable is None:
                return None, 'command_limit', False
            del self.records[removable]
        target = None
        if 'pose' in packet:
            target = dict(packet['pose'], label=packet.get('label', ''))
        record = dict(id=identifier, kind=packet['type'], state='received', reason=None,
                      goal_id=None, target=target, created_sim_time=sim_time,
                      client=packet['client_id'], canonical=canonical,
                      target_command_id=packet.get('target_command_id'))
        # Đánh dấu đã nhận trước khi adapter tạo tác động ROS; mọi lần retry sẽ gặp đúng record này.
        self.records[identifier] = record
        client['floor'], client['last'] = packet['command_seq'], identifier
        return record, None, True

    # Chỉ client sở hữu mới đọc được bản ghi lệnh qua get_command.
    def get(self, command_id, client_id):
        record = self.records.get(command_id)
        return record if record is not None and record['client'] == client_id else None

    # Chọn các trường trạng thái gửi ra SCADA, giữ nội dung canonical và thông tin client ở nội bộ.
    @staticmethod
    def public(record):
        return {key: record[key] for key in ('id', 'kind', 'state', 'reason', 'goal_id',
                                            'target', 'created_sim_time')}

class OccupancyMap:
    """Static-map cell check is preliminary; Nav2 validates the actual route."""
    # Mặc định chưa có bản đồ hợp lệ nên không thể nhận đích điều hướng.
    # KHỞI TẠO: chuẩn bị dữ liệu, subscription/client/timer cần dùng; đọc phần này trước để biết đối tượng giữ những trạng thái nào.
    def __init__(self):
        self.valid = False

    # Chỉ chấp nhận lưới map có kích thước, độ phân giải, origin và dữ liệu nhất quán.
    def update(self, width, height, resolution, x, y, yaw, data, frame):
        self.valid = False
        if (frame != 'map' or width <= 0 or height <= 0 or width * height > 4000000
                or len(data) != width * height or not math.isfinite(resolution)
                or resolution <= 0 or not all(math.isfinite(v) for v in (x, y, yaw))):
            return
        self.width, self.height, self.resolution = width, height, resolution
        self.x, self.y, self.yaw, self.data = x, y, yaw, list(data)
        self.valid = True

    # Đưa tọa độ map về hệ gốc lưới, tính chỉ số ô rồi phân biệt ngoài bản đồ, chưa biết và bị chiếm.
    def check(self, x, y):
        if not self.valid:
            return 'map_missing'
        # Áp phép quay ngược yaw của origin, sau đó chia độ phân giải để lấy tọa độ ô lưới.
        dx, dy = x - self.x, y - self.y
        c, s = math.cos(self.yaw), math.sin(self.yaw)
        ix = math.floor((c * dx + s * dy) / self.resolution)
        iy = math.floor((-s * dx + c * dy) / self.resolution)
        if not 0 <= ix < self.width or not 0 <= iy < self.height:
            return 'outside_map'
        value = self.data[iy * self.width + ix]
        if value < 0:
            return 'unknown_cell'
        return None if value == 0 else 'occupied_cell'

class PathCache:
    # Dùng monotonic để đường đi vẫn chuyển stale khi thời gian mô phỏng ngừng.
    # KHỞI TẠO: chuẩn bị dữ liệu, subscription/client/timer cần dùng; đọc phần này trước để biết đối tượng giữ những trạng thái nào.
    def __init__(self, now=time.monotonic):
        self.now = now
        self.clear()

    # Bỏ đường và các định danh khi không có goal hoặc goal đã đổi/kết thúc.
    def clear(self):
        self.path_id, self.goal_id, self.received = None, None, None
        self.points = []

    # Giảm đường dài xuống tối đa 240 điểm, giữ hai đầu và làm tròn tọa độ để gói nhỏ.
    def update(self, points, goal_id):
        if not points or goal_id is None:
            self.clear()
            return
        # Lấy mẫu phân bố đều, gồm cả điểm đầu/cuối, thay vì cắt bỏ đoạn cuối đường.
        if len(points) > 240:
            points = [points[round(i * (len(points) - 1) / 239)] for i in range(240)]
        points = [[round(x, 4), round(y, 4)] for x, y in points]
        # Nội dung hoặc goal đổi tạo path_id mới; đường không đổi vẫn cập nhật tuổi khi nguồn phát lại.
        if points != self.points or goal_id != self.goal_id:
            self.path_id = uuid.uuid4().hex
        self.points, self.goal_id, self.received = points, goal_id, self.now()

    # path_id thay đổi thì bắt đầu lại từ trang đầu; mỗi trang tối đa 12 điểm và kèm tuổi đường.
    # Ngưỡng hiển thị là 5 giây, đồng bộ với WinForms; không đổi hạn lease/nguồn điều khiển.
    def page(self, path_id, offset):
        if path_id != self.path_id or self.path_id is None:
            offset = 0
        offset = min(offset, len(self.points))
        age = None if self.received is None else min(2147483647,
                                                   int((self.now() - self.received) * 1000))
        return dict(path_id=self.path_id, goal_id=self.goal_id, frame_id='map',
                    state='missing' if age is None else ('fresh' if age < 5000 else 'stale'),
                    age_ms=age, total=len(self.points), offset=offset,
                    points=self.points[offset:offset + 12])

AGE_LIMIT_MS = 2147483647

SEQUENCE_LIMIT = 9223372036854775807

GOAL_STATES = {
    0: 'unknown', 1: 'accepted', 2: 'executing', 3: 'canceling',
    4: 'succeeded', 5: 'canceled', 6: 'aborted',
}

LIFECYCLE_NODES = ('amcl', 'controller_server', 'planner_server', 'bt_navigator')

LIFECYCLE_FRESH_SECONDS = 2.5

def finite_number(value):
    """JSON/ROS numeric values must exclude bool and non-finite numbers."""
    return type(value) in (int, float) and math.isfinite(value)

def stamp_ns(seconds, nanoseconds):
    """Convert a valid nonnegative ROS stamp without float precision loss."""
    if (type(seconds) is not int or type(nanoseconds) is not int or
            seconds < 0 or not 0 <= nanoseconds < 1000000000):
        raise ValueError('invalid ROS timestamp')
    return seconds * 1000000000 + nanoseconds

def yaw_from_quaternion(x, y, z, w):
    """Normalize a finite quaternion and extract planar yaw in radians."""
    if not all(finite_number(value) for value in (x, y, z, w)):
        raise ValueError('non-finite quaternion')
    norm = math.hypot(x, y, z, w)
    if not math.isfinite(norm) or norm < 1e-9:
        raise ValueError('invalid quaternion norm')
    x, y, z, w = (value / norm for value in (x, y, z, w))
    return math.atan2(2.0 * (w * z + x * y), 1.0 - 2.0 * (y * y + z * z))

@dataclass
class SourceSample:
    """A repeated TF lookup/odom stamp never refreshes source age."""

    stamp: int = None
    advanced_at: float = None
    values: tuple = None
    valid: bool = False

    # Chỉ stamp nguồn mới hơn mới cập nhật giá trị/tuổi dữ liệu; đọc lại TF trong cache
    # hoặc nhận odom lặp không chứng minh rằng robot đang có dữ liệu mới.
    # QUAN SÁT: đọc dữ liệu robot để phục vụ quyết định; quan sát không đồng nghĩa gửi thêm goal.
    def observe(self, source_stamp, values, now):
        if (type(source_stamp) is not int or source_stamp < 0 or
                not all(finite_number(value) for value in values)):
            self.valid = False
            return False
        # Không dùng thời điểm nhận gói làm bằng chứng độ mới nếu stamp bằng/cũ hơn mẫu đã giữ.
        if self.stamp is not None and source_stamp <= self.stamp:
            return False
        self.stamp = source_stamp
        self.advanced_at = now
        self.values = tuple(round(float(value), 6) for value in values)
        self.valid = True
        return True

    # Chưa có mẫu trả null; mẫu cũ vẫn giữ giá trị cuối để hiển thị nhưng có nhãn stale.
    def snapshot(self, keys, now, stale_after):
        if self.values is None:
            return dict(state='missing', **dict.fromkeys(keys), age_ms=None)
        # Tuổi mẫu dùng monotonic của máy bridge, không trừ trực tiếp timestamp Gazebo.
        age = max(0.0, now - self.advanced_at)
        state = 'fresh' if self.valid and age <= stale_after else 'stale'
        return dict(state=state, **dict(zip(keys, self.values)),
                    age_ms=min(AGE_LIMIT_MS, int(age * 1000.0)))

class MonitorState:
    """Assemble one robot snapshot without depending on ROS or a running clock."""

    # Tiêm hàm đồng hồ monotonic để kiểm thử điều khiển thời gian; giai đoạn này hỗ trợ robot_1/map.
    # robot_1 là giá trị mặc định; fleet tạo một MonitorState cho mỗi robot_id cấu hình.
    # KHỞI TẠO: chuẩn bị dữ liệu, subscription/client/timer cần dùng; đọc phần này trước để biết đối tượng giữ những trạng thái nào.
    def __init__(self, *, robot_id='robot_1', frame_id='map',
                 stale_after=2.0, monotonic=time.monotonic, localization_source='amcl'):
        if (not isinstance(robot_id, str) or not 1 <= len(robot_id) <= 64
                or not robot_id.isascii()
                or any(not (c.isalnum() or c in '_-') for c in robot_id)
                or frame_id != 'map'):
            raise ValueError('robot_id must be 1..64 ASCII name characters; frame must be map')
        if not finite_number(stale_after) or stale_after <= 0:
            raise ValueError('stale_after must be a positive number')
        if localization_source not in ('amcl', 'ground_truth'):
            raise ValueError('invalid localization source')
        localizer = 'amcl' if localization_source == 'amcl' else 'ground_truth_localizer'
        self.lifecycle_nodes = (localizer,) + LIFECYCLE_NODES[1:]
        self.robot_id = robot_id
        self.frame_id = frame_id
        self.stale_after = stale_after
        self._now = monotonic
        self._clock_stamp = None
        self._source_clock_epoch = None
        self._clock_advanced_at = None
        self._new_epoch()

    # Tạo bridge_id mới và xóa nguồn/goal/lifecycle để SCADA nhận biết ranh giới lần mô phỏng.
    def _new_epoch(self):
        self.bridge_id = uuid.uuid4().hex
        self.sequence = 0
        self.pose = SourceSample()
        self.velocity = SourceSample()
        self._lifecycle = {}
        self._nav_state = 'unknown'
        self._goal_id = None

    # /clock lùi nghĩa là bắt đầu epoch mới; giá trị lặp không gia hạn trạng thái clock running.
    def observe_clock(self, source_stamp, epoch=None):
        """Return True on rewind so the ROS adapter also clears its TF cache."""
        if type(source_stamp) is not int or source_stamp < 0:
            return False
        reset = (self._clock_stamp is not None and source_stamp < self._clock_stamp)
        if epoch is not None:
            reset |= self._source_clock_epoch is not None and epoch != self._source_clock_epoch
            self._source_clock_epoch = epoch
        # Epoch mới phải bỏ pose/vận tốc/goal/lifecycle, vì stamp cũ không còn so sánh được với lần mô phỏng mới.
        if reset:
            self._new_epoch()
        if self._clock_stamp is None or source_stamp != self._clock_stamp:
            self._clock_advanced_at = self._now()
        self._clock_stamp = source_stamp
        return reset

    # Ghi vị trí trong map với tuổi dữ liệu tính từ lần stamp nguồn tăng.
    def observe_pose(self, source_stamp, x, y, yaw):
        return self.pose.observe(source_stamp, (x, y, yaw), self._now())

    # Giữ tọa độ cuối nhưng đánh dấu không còn hợp lệ khi tra TF thất bại.
    def pose_unavailable(self):
        self.pose.valid = False

    # Ghi vận tốc tiến/quay, độc lập độ mới của nguồn vị trí.
    def observe_velocity(self, source_stamp, linear, angular):
        return self.velocity.observe(source_stamp, (linear, angular), self._now())

    # Đánh dấu vận tốc cũ khi odom sai frame hoặc không đọc được.
    def velocity_unavailable(self):
        self.velocity.valid = False

    # GetState trả INACTIVE khác với không nhận được phản hồi. Một lần timeout
    # không chứng minh Nav2 đã tắt, không gia hạn mẫu active và không xóa goal.
    def observe_lifecycle(self, name, active):
        if name not in self.lifecycle_nodes or (active is not None and type(active) is not bool):
            raise ValueError('invalid lifecycle observation')
        if active is None:
            return  # Giữ mốc xác nhận cuối; navigation_ready tự xét tuổi mẫu.
        self._lifecycle[name] = (active, self._now())
        if not active:
            # INACTIVE thật phải bỏ goal cũ kể cả khi mẫu active đã hết hạn
            # trước đó, tránh hồi sinh goal của server cũ sau lần khởi động lại.
            self._nav_state = 'unknown'
            self._goal_id = None

    # True: đủ node active mới; False: có xác nhận INACTIVE; None: chưa xác
    # minh do thiếu/cũ dữ liệu. Cả False và None đều chặn nhận goal mới.
    def navigation_ready(self):
        now = self._now()
        if any(not active for active, _ in self._lifecycle.values()):
            return False
        if (len(self._lifecycle) < len(self.lifecycle_nodes)
                or any(now - at > LIFECYCLE_FRESH_SECONDS
                       for _, at in self._lifecycle.values())):
            return None
        return True

    # Ưu tiên goal còn hoạt động, rồi chọn dấu thời gian chấp nhận mới nhất trong nhóm phù hợp.
    def observe_goals(self, goals):
        """Observe (status code, accepted stamp ns, UUID hex) from one status array."""
        if not goals:
            self._nav_state, self._goal_id = 'idle', None
            return
        valid = [goal for goal in goals
                 if len(goal) == 3 and type(goal[0]) is int and goal[0] in GOAL_STATES
                 and type(goal[1]) is int and goal[1] >= 0
                 and isinstance(goal[2], str)
                 and re.fullmatch(r'[0-9a-f]{32}', goal[2])]
        if not valid:
            self._nav_state, self._goal_id = 'unknown', None
            return
        # Không làm mất goal đang chạy chỉ vì status array còn lưu một goal kết thúc chấp nhận muộn hơn.
        active = [goal for goal in valid if goal[0] in (1, 2, 3)]
        selected = max(active or valid, key=lambda goal: goal[1])
        self._nav_state, self._goal_id = GOAL_STATES[selected[0]], selected[2]

    # Tạo một phản hồi nhất quán với request_id của SCADA và tăng số thứ tự truyền seq.
    def snapshot(self, request_id):
        now = self._now()
        # Khi seq đạt trần, đổi định danh epoch truyền rồi đếm lại; không xóa giá trị robot đang giữ.
        if self.sequence >= SEQUENCE_LIMIT:
            # Sequence rollover changes only the transmission epoch, not robot state.
            self.bridge_id = uuid.uuid4().hex
            self.sequence = 0
        self.sequence += 1
        if self._clock_stamp is None:
            clock_state = 'missing'
            sim_time = None
        else:
            # Clock không tiến hơn 1 giây là not_advancing, dù node vẫn nhận và trả lời UDP bình thường.
            clock_state = ('running' if now - self._clock_advanced_at <= 1.0
                           else 'not_advancing')
            sim_time = round(self._clock_stamp / 1e9, 6)
        ready = self.navigation_ready()
        return {
            'version': 1, 'type': 'telemetry', 'request_id': request_id,
            'robot_id': self.robot_id, 'bridge_id': self.bridge_id,
            'seq': self.sequence, 'frame_id': self.frame_id,
            'sim_time': sim_time, 'clock_state': clock_state,
            'pose': self.pose.snapshot(('x', 'y', 'yaw'), now, self.stale_after),
            'velocity': self.velocity.snapshot(('linear', 'angular'), now, self.stale_after),
            'nav': {'ready': ready,
                    'state': self._nav_state if ready is not False else 'unknown',
                    'goal_id': self._goal_id if ready is not False else None},
        }

def encode_telemetry(fields):
    """Encode assembled state, enforcing finite values and the wire size limit."""
    try:
        data = json.dumps(fields, ensure_ascii=False, allow_nan=False,
                          separators=(',', ':')).encode('utf-8')
    except (ValueError, TypeError, UnicodeError, OverflowError) as error:
        raise ProtocolError('invalid telemetry fields') from error
    if len(data) > MAX_PACKET_BYTES:
        raise ProtocolError('telemetry exceeds 1024 bytes')
    return data

# 3. Liên kết nội bộ sau định nghĩa để tránh vòng import.
from warehouse_udp_bridge.factory.communication.protocol import MAX_PACKET_BYTES
from warehouse_udp_bridge.factory.communication.protocol import ProtocolError
from warehouse_udp_bridge.factory.communication.protocol import canonical_command
