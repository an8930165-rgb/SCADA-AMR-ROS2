"""Hợp đồng UDP: byte UTF-8 → JSON hợp lệ → yêu cầu có kiểu; chiều trả về được kiểm tra giới hạn gói."""

# CÁCH ĐỌC CHO NGƯỜI MỚI
# 1. Đọc lớp/hàm chính để biết đầu vào và trạng thái được lưu.
# 2. Đọc các callback/tick để theo dõi dữ liệu và quyết định.
# 3. Đọc nhánh chờ/lỗi cuối cùng; tọa độ dùng mét, góc ROS dùng radian.

# 1. Phụ thuộc và kiểu dữ liệu.
from typing import Optional
from dataclasses import dataclass
import json
import math
import re
import time

# 2. Luồng xử lý và các khối chức năng.
UUID = re.compile(r'[0-9a-fA-F]{32}\Z')

QUERIES = {'get_layout', 'get_robots', 'get_control_state', 'get_command', 'get_path', 'get_traffic',
           'get_traffic_geometry', 'get_traffic_state', 'get_traffic_corridor', 'validate_goal',
           'get_warehouse_state', 'get_warehouse_robot', 'get_warehouse_events',
           'get_factory_state', 'get_factory_robot', 'get_factory_events', 'get_analytics', 'get_wait_history',
           'get_operator_state', 'manual_drive', 'manual_stop', 'fleet_stop'}

MUTATIONS = {'navigate', 'cancel', 'initial_pose', 'warehouse_control', 'factory_control', 'fleet_reset'}

def identifier(value):
    if not isinstance(value, str) or UUID.fullmatch(value) is None:
        raise ProtocolError('invalid_id')
    return value.lower()

def number(value, bound):
    if type(value) not in (int, float) or abs(value) > bound or not math.isfinite(value):
        raise ProtocolError('invalid_number')
    return round(float(value), 6)

def decode_control(data, robot_id='robot_1'):
    packet = _decode_fields(data)
    if not isinstance(packet, dict):
        raise ProtocolError('invalid_object')
    if type(packet.get('version')) is not int or packet['version'] != 2:
        raise ProtocolError('invalid_version')
    for key in ('request_id', 'client_id'):
        packet[key] = identifier(packet.get(key))
    if packet.get('robot_id') != robot_id:
        raise ProtocolError('unknown_robot')
    kind = packet.get('type')
    if not isinstance(kind, str) or kind not in QUERIES | MUTATIONS:
        raise ProtocolError('unsupported_type')
    allowed = {'version', 'type', 'request_id', 'client_id', 'robot_id'}
    # Báo cáo chỉ đọc: một ảnh chụp cố định cho các trang, không dùng lease vận hành.
    if kind in ('get_analytics','get_wait_history'):
        if packet.get('scope') not in ('session', 'period'):
            raise ProtocolError('invalid_analytics_scope')
        for key in ('from_ms', 'to_ms'):
            if type(packet.get(key)) is not int or not 0 <= packet[key] <= 9007199254740991:
                raise ProtocolError('invalid_analytics_time')
        if packet['to_ms'] <= packet['from_ms'] or packet['to_ms']-packet['from_ms'] > 31*86400000:
            raise ProtocolError('invalid_analytics_range')
        if type(packet.get('offset')) is not int or not 0 <= packet['offset'] < (10000 if kind=='get_wait_history' else 32):
            raise ProtocolError('invalid_offset')
        if packet.get('role', 'all') not in ('all','upstream','middle','downstream','any','disabled'):
            raise ProtocolError('invalid_role')
        if packet.get('snapshot_id') is not None:
            packet['snapshot_id'] = identifier(packet['snapshot_id'])
        if kind=='get_analytics' and packet['offset'] and not packet.get('snapshot_id'):
            raise ProtocolError('invalid_id')
        allowed |= {'scope','from_ms','to_ms','offset','snapshot_id','role'}
        if kind=='get_wait_history':
            if packet.get('status','all') not in ('all','active','completed','interrupted'):raise ProtocolError('invalid_wait_status')
            robot=packet.get('filter_robot','all')
            if not isinstance(robot,str) or re.fullmatch('[A-Za-z_][A-Za-z0-9_]{0,63}',robot) is None:raise ProtocolError('invalid_wait_robot')
            allowed|={'filter_robot','status'}
    if kind in ('fleet_stop', 'fleet_reset'):
        packet['stop_id'] = identifier(packet.get('stop_id'))
        allowed.add('stop_id')
    if kind in ('manual_drive', 'manual_stop'):
        for key in ('bridge_id', 'lease_id', 'drive_id'):
            packet[key] = identifier(packet.get(key))
        sequence = packet.get('drive_seq')
        if type(sequence) is not int or not 1 <= sequence <= 9007199254740991:
            raise ProtocolError('invalid_drive_sequence')
        allowed |= {'bridge_id', 'lease_id', 'drive_id', 'drive_seq'}
        if kind == 'manual_drive':
            packet['linear'] = number(packet.get('linear'), .08)
            packet['angular'] = number(packet.get('angular'), .4)
            if abs(packet['linear']) > 1e-9 and abs(packet['angular']) > 1e-9:
                raise ProtocolError('manual_one_axis_only')
            allowed |= {'linear', 'angular'}
    # Ba ID này ràng buộc lệnh với lần chạy bridge, cửa sổ tiếp nhận và bản ghi chống lặp.
    if kind in MUTATIONS:
        for key in ('bridge_id', 'lease_id', 'command_id'):
            packet[key] = identifier(packet.get(key))
        allowed |= {'bridge_id', 'lease_id', 'command_id', 'command_seq'}
        if 'layout_id' in packet or 'layout_revision' in packet:
            if (packet.get('layout_id') not in ('current', 'regular', 'factory') or
                    not isinstance(packet.get('layout_revision'), str) or
                    re.fullmatch('[0-9a-f]{64}', packet['layout_revision']) is None):
                raise ProtocolError('invalid_layout')
            allowed |= {'layout_id', 'layout_revision'}
        seq = packet.get('command_seq')
        # Giới hạn seq ở 2^53−1 để số nguyên vẫn chính xác trên các phía dùng JSON double.
        if type(seq) is not int or not 1 <= seq <= 9007199254740991:
            raise ProtocolError('invalid_sequence')
    # Pose 2D gồm mét x/y và radian yaw; không cho trường thiếu hoặc thừa.
    if kind in ('navigate', 'initial_pose', 'validate_goal'):
        pose = packet.get('pose')
        if not isinstance(pose, dict) or set(pose) != {'x', 'y', 'yaw'}:
            raise ProtocolError('invalid_pose')
        packet['pose'] = {key: number(pose[key], 10000 if key != 'yaw' else math.pi)
                          for key in ('x', 'y', 'yaw')}
        # Làm tròn pi thành 3,141593 sẽ vượt miền yaw hợp lệ. Chỉ chặn lại
        # sai số làm tròn ở biên; giá trị ngoài miền đã bị number từ chối.
        packet['pose']['yaw'] = max(-math.pi, min(math.pi, packet['pose']['yaw']))
        allowed.add('pose')
        if kind == 'navigate':
            label = packet.get('label', '')
            if not isinstance(label, str):
                raise ProtocolError('invalid_label')
            try:
                if len(label.encode('utf-8')) > 64 or any(ord(c) < 32 for c in label):
                    raise ProtocolError('invalid_label')
            except UnicodeError as error:
                raise ProtocolError('invalid_label') from error
            packet['label'] = label
            allowed.add('label')
    if kind == 'cancel':
        packet['target_command_id'] = identifier(packet.get('target_command_id'))
        allowed.add('target_command_id')
    if kind == 'get_command':
        packet['command_id'] = identifier(packet.get('command_id'))
        allowed.add('command_id')
    # path_id nhận diện phiên bản đường; offset cho phép client tải từng trang nhỏ qua UDP.
    if kind == 'get_path':
        if packet.get('path_id') is not None:
            packet['path_id'] = identifier(packet['path_id'])
        offset = packet.get('offset')
        if type(offset) is not int or not 0 <= offset <= 240:
            raise ProtocolError('invalid_offset')
        allowed |= {'path_id', 'offset'}
    # offset là vị trí bắt đầu trang vùng giao thông, không phải tọa độ robot.
    if kind == 'get_traffic_corridor':
        offset = packet.get('offset', 0)
        if type(offset) is not int or not 0 <= offset <= 4096:
            raise ProtocolError('invalid_offset')
        packet['offset'] = offset
        allowed.add('offset')
        if offset:
            packet['snapshot_id'] = identifier(packet.get('snapshot_id'))
            allowed.add('snapshot_id')
    if kind in ('get_traffic', 'get_traffic_geometry', 'get_traffic_state'):
        offset = packet.get('offset', 0)
        if type(offset) is not int or not 0 <= offset <= 128:
            raise ProtocolError('invalid_offset')
        packet['offset'] = offset
        allowed.add('offset')
    if kind in ('warehouse_control', 'get_warehouse_robot', 'get_warehouse_events',
                'factory_control', 'get_factory_robot', 'get_factory_events'):
        packet['session_id'] = identifier(packet.get('session_id'))
        allowed.add('session_id')
    if kind in ('warehouse_control', 'factory_control'):
        if packet.get('action') not in ('auto_start', 'auto_pause', 'auto_cancel',
                                        'manual', 'manual_takeover', 'manual_release', 'assign_role'):
            raise ProtocolError('invalid_action')
        allowed.add('action')
        if packet['action'] == 'assign_role':
            roles = ('upstream', 'middle', 'downstream', 'any', 'disabled') if kind == 'factory_control' else ('inbound', 'supply', 'outbound', 'disabled')
            if packet.get('role') not in roles:
                raise ProtocolError('invalid_role')
            revision = packet.get('assignment_revision')
            if type(revision) is not int or not 0 <= revision <= 9007199254740991:
                raise ProtocolError('invalid_assignment_revision')
            allowed |= {'role', 'assignment_revision'}
    if kind in ('get_warehouse_robot', 'get_factory_robot'):
        maximum = 4 if kind == 'get_factory_robot' else 2
        if type(packet.get('offset')) is not int or not 0 <= packet['offset'] <= maximum:
            raise ProtocolError('invalid_offset')
        allowed.add('offset')
    if kind == 'get_factory_robot':
        value = packet.get('snapshot_revision')
        if type(value) is not int or not 0 <= value <= 9007199254740991:
            raise ProtocolError('invalid_snapshot_revision')
        allowed.add('snapshot_revision')
    if kind in ('get_warehouse_events', 'get_factory_events'):
        if type(packet.get('cursor')) is not int or not 0 <= packet['cursor'] <= 9007199254740991:
            raise ProtocolError('invalid_cursor')
        allowed.add('cursor')
    # V2 từ chối trường thừa để nội dung lệnh có hợp đồng rõ ràng ở cả bridge và SCADA.
    if set(packet) - allowed:
        raise ProtocolError('unexpected_field')
    return packet

def encode_control(packet):
    try:
        data = json.dumps(packet, ensure_ascii=False, allow_nan=False,
                          separators=(',', ':')).encode('utf-8')
    except (ValueError, TypeError, UnicodeError) as error:
        raise ProtocolError('invalid_reply') from error
    if len(data) > MAX_PACKET_BYTES:
        raise ProtocolError('reply_too_large')
    return data

def canonical_command(packet):
    """Ignore transport correlation; all command-bearing fields remain bound."""
    return json.dumps({key: value for key, value in packet.items() if key != 'request_id'},
                      sort_keys=True, ensure_ascii=False, separators=(',', ':'))

MAX_PACKET_BYTES = 1024

PROTOCOL_VERSION = 1

_REQUEST_ID = re.compile(r'[A-Za-z0-9_-]{1,64}\Z')

class ProtocolError(ValueError):
    """A datagram does not follow the probe protocol."""

@dataclass(frozen=True)
class Packet:
    """Required fields shared by PING and PONG."""

    version: int
    type: str
    request_id: str
    robot_id: str

def _unique_object(pairs):
    result = {}
    for key, value in pairs:
        if key in result:
            raise ProtocolError('duplicate JSON field: ' + key)
        result[key] = value
    return result

def _reject_constant(value):
    raise ProtocolError('invalid JSON constant: ' + value)

def _validate(fields, expected_type=None, expected_robot_id=None,
              allowed_types=('ping', 'pong')):
    if not isinstance(fields, dict):
        raise ProtocolError('JSON root must be an object')
    for key in ('version', 'type', 'request_id', 'robot_id'):
        if key not in fields:
            raise ProtocolError('missing field: ' + key)
    # Dùng type(...) is int để không chấp nhận bool, dù bool kế thừa int trong Python.
    if type(fields['version']) is not int or fields['version'] != PROTOCOL_VERSION:
        raise ProtocolError('version must be integer 1')
    packet_type = fields['type']
    if not isinstance(packet_type, str) or packet_type not in allowed_types:
        raise ProtocolError('unsupported packet type')
    if expected_type is not None and packet_type != expected_type:
        raise ProtocolError('unexpected packet type')
    request_id = fields['request_id']
    if not isinstance(request_id, str) or _REQUEST_ID.fullmatch(request_id) is None:
        raise ProtocolError('request_id must contain 1..64 ASCII letters, digits, - or _')
    robot_id = fields['robot_id']
    if not isinstance(robot_id, str) or not 1 <= len(robot_id) <= 64:
        raise ProtocolError('robot_id must be a string of 1..64 characters')
    # Surrogate đơn lẻ có thể lọt qua escape JSON nhưng không phải Unicode UTF-8 hợp lệ.
    # Reject lone surrogates even when represented as JSON escape sequences.
    try:
        robot_id.encode('utf-8', errors='strict')
    except UnicodeEncodeError as error:
        raise ProtocolError('robot_id must contain valid Unicode') from error
    if expected_robot_id is not None and robot_id != expected_robot_id:
        raise ProtocolError('robot_id does not match this node')
    return Packet(PROTOCOL_VERSION, packet_type, request_id, robot_id)

def _finite_float(value):
    number = float(value)
    if not math.isfinite(number):
        raise ProtocolError('JSON numbers must be finite')
    return number

def _decode_fields(data):
    if not isinstance(data, bytes):
        raise ProtocolError('datagram must be bytes')
    if not 1 <= len(data) <= MAX_PACKET_BYTES:
        raise ProtocolError('datagram must contain 1..1024 bytes')
    try:
        return json.loads(
            data.decode('utf-8', errors='strict'),
            object_pairs_hook=_unique_object,
            parse_constant=_reject_constant,
            parse_float=_finite_float,
        )
    except (UnicodeDecodeError, json.JSONDecodeError, RecursionError) as error:
        raise ProtocolError('invalid UTF-8 JSON') from error

def decode_request(data, expected_robot_id='robot_1'):
    """Decode monitor requests, preserving the original PING format."""
    fields = _decode_fields(data)
    packet = _validate(
        fields, expected_robot_id=expected_robot_id,
        allowed_types=('ping', 'get_telemetry'),
    )
    # Telemetry dùng UUID dạng N; PING tiếp tục cho phép mã ngắn để tương thích probe cũ.
    if packet.type == 'get_telemetry' and re.fullmatch(
            r'[a-fA-F0-9]{32}', packet.request_id) is None:
        raise ProtocolError('telemetry request_id must be a UUID in N format')
    return packet

def decode_packet(
    data: bytes,
    expected_type: Optional[str] = None,
    expected_robot_id: Optional[str] = None,
) -> Packet:
    """Decode one bounded UTF-8 JSON datagram; reject ambiguous or invalid fields."""
    return _validate(_decode_fields(data), expected_type, expected_robot_id)

def encode_packet(packet: Packet) -> bytes:
    """Validate and encode required fields only, with the same datagram limit."""
    fields = {
        'version': packet.version,
        'type': packet.type,
        'request_id': packet.request_id,
        'robot_id': packet.robot_id,
    }
    _validate(fields)
    data = json.dumps(fields, ensure_ascii=False, separators=(',', ':')).encode('utf-8')
    if len(data) > MAX_PACKET_BYTES:
        raise ProtocolError('encoded datagram exceeds 1024 bytes')
    return data

def parse_identity(raw):
    value = json.loads(raw)
    if value.get('layout_id') not in ('current', 'regular', 'factory'):
        raise ValueError('Invalid layout_id')
    for field in ('map_identity', 'world_hash', 'layout_revision'):
        if not isinstance(value.get(field), str) or not re.fullmatch('[0-9a-f]{64}', value[field]):
            raise ValueError('Invalid '+field)
    if 'active_robot_ids' in value:
        ids = value['active_robot_ids']
        if (not isinstance(ids, list) or not 1 <= len(ids) <= 32 or
                any(not isinstance(r, str) or re.fullmatch(r'[A-Za-z_][A-Za-z0-9_]{0,63}', r) is None for r in ids)
                or len(set(ids)) != len(ids)):
            raise ValueError('Invalid active_robot_ids')
    return value

class LayoutAgreement:
    """Thông báo có hạn 3 giây, nên node cũ đã tắt không chứng minh bố cục đang chạy."""

    # KHỞI TẠO: chuẩn bị dữ liệu, subscription/client/timer cần dùng; đọc phần này trước để biết đối tượng giữ những trạng thái nào.
    def __init__(self, raw):
        self.expected = parse_identity(raw)
        self.sources = {}

    # QUAN SÁT: đọc dữ liệu robot để phục vụ quyết định; quan sát không đồng nghĩa gửi thêm goal.
    def observe(self, source, raw, now=None):
        try:
            value = parse_identity(raw)
            self.sources[source] = (time.monotonic() if now is None else now, value)
        except (ValueError, TypeError, AttributeError):
            self.sources.pop(source, None)

    def readiness(self, now=None):
        now = time.monotonic() if now is None else now
        for source in ('sim', 'nav'):
            at, value = self.sources.get(source, (0., {}))
            if now-at > 3. or not value:
                return 'layout_source_unavailable'
            if any(value.get(k) != self.expected[k] for k in (
                    'layout_id', 'map_identity', 'world_hash', 'layout_revision')):
                return 'layout_mismatch'
            # Chặn phiên sim/nav/monitor khác số xe, dù world và map giống nhau.
            if ('active_robot_ids' in self.expected and
                    value.get('active_robot_ids') != self.expected['active_robot_ids']):
                return 'fleet_mismatch'
        return 'ready'
