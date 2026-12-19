"""DDS nội bộ và cache snapshot; không tính đường trong vòng UDP."""

# CÁCH ĐỌC CHO NGƯỜI MỚI
# 1. Đọc lớp/hàm chính để biết đầu vào và trạng thái được lưu.
# 2. Đọc các callback/tick để theo dõi dữ liệu và quyết định.
# 3. Đọc nhánh chờ/lỗi cuối cùng; tọa độ dùng mét, góc ROS dùng radian.

# 1. Phụ thuộc và kiểu dữ liệu.
from collections import OrderedDict
import copy
import json
import os
import socket
import time
import uuid

# 2. Luồng xử lý và các khối chức năng.
PREFIX = '/warehouse/fleet_link/'

MAX_INTERNAL_BYTES = 2_000_000

def encode(value):
    return json.dumps(value, ensure_ascii=False, separators=(',', ':'), allow_nan=False)

def decode(message):
    if len(message.data) > MAX_INTERNAL_BYTES:
        raise ValueError('internal_message_too_large')
    value = json.loads(message.data)
    if not isinstance(value, dict):
        raise ValueError('invalid_internal_message')
    return value

def qos(depth=32):
    from rclpy.qos import QoSProfile, ReliabilityPolicy
    return QoSProfile(depth=depth, reliability=ReliabilityPolicy.RELIABLE)

def publish(publisher, value):
    from std_msgs.msg import String
    publisher.publish(String(data=encode(value)))

def age_response(value, elapsed_seconds):
    """Cộng cả thời gian nằm trong hàng đợi DDS; không làm mới lease/nguồn."""
    result = copy.deepcopy(value)
    elapsed = max(0, int(elapsed_seconds*1000))
    for field in ('age_ms', 'confirmation_age_ms'):
        if type(result.get(field)) in (int, float):
            result[field] += elapsed
    if type(result.get('lease_ms')) is int:
        result['lease_ms'] = max(0, result['lease_ms']-elapsed)
    for field in ('pose', 'velocity', 'clock'):
        sample = result.get(field)
        if isinstance(sample, dict) and type(sample.get('age_ms')) in (int, float):
            sample['age_ms'] += elapsed
            if field != 'clock' and sample['age_ms'] > 2000 and sample.get('state') == 'fresh':
                sample['state'] = 'stale'
    return result

class SnapshotCache:
    """Bản trả lời có thời điểm gốc; đọc cache không gia hạn dữ liệu/lease.

    Chỉ cache telemetry và trạng thái điều khiển trong 250 ms. Các trang
    factory/path/traffic tiếp tục do backend tạo và giữ revision như trước.
    """
    def __init__(self, limit=128, now=time.monotonic):
        self.rows, self.limit, self.now = OrderedDict(), limit, now

    @staticmethod
    def key(request):
        return tuple(request.get(k) for k in ('version', 'robot_id', 'type', 'client_id'))

    def put(self, request, reply, epoch):
        if request['type'] not in ('get_telemetry', 'get_control_state'):
            return
        key = self.key(request)
        self.rows[key] = (self.now(), copy.deepcopy(reply), epoch)
        self.rows.move_to_end(key)
        while len(self.rows) > self.limit:
            self.rows.popitem(last=False)

    def get(self, request, epoch, backend_fresh):
        row = self.rows.get(self.key(request))
        if row is None or row[2] != epoch:
            return None
        age = max(0., self.now()-row[0])
        # Trạng thái v2 cũ không được tạo cảm giác backend đang sẵn sàng.
        if age > (.25 if backend_fresh else 5.):
            return None
        value = copy.deepcopy(row[1])
        value['request_id'] = request['request_id']
        elapsed = int(age*1000)
        if value.get('type') == 'control_state':
            value['lease_ms'] = max(0, value['lease_ms']-elapsed)
            if not backend_fresh:
                value.update(can_navigate=False, can_initialize=False,
                             can_cancel=False, reason='backend_unavailable')
        elif value.get('type') == 'telemetry':
            for name in ('pose', 'velocity'):
                sample = value.get(name, {})
                if type(sample.get('age_ms')) in (int, float):
                    sample['age_ms'] += elapsed
                    if sample['age_ms'] > 2000:
                        sample['state'] = 'stale'
            clock = value.get('clock', {})
            if type(clock.get('age_ms')) in (int, float):
                clock['age_ms'] += elapsed
            if not backend_fresh:
                for name in ('pose', 'velocity'):
                    if value.get(name, {}).get('state') == 'fresh':
                        value[name]['state'] = 'stale'
                if isinstance(value.get('nav'), dict):
                    value['nav']['ready'] = False
                if isinstance(value.get('battery'), dict):
                    value['battery']['state'] = 'stale'
        return value

    def invalidate(self, robot=None):
        for key in list(self.rows):
            if robot is None or key[1] == robot:
                self.rows.pop(key)

def gateway_main(args=None):
    import rclpy
    from rclpy.executors import ExternalShutdownException
    from rclpy.node import Node
    from rclpy.clock import Clock, ClockType
    from std_msgs.msg import String
    from warehouse_udp_bridge.factory.communication.protocol import _decode_fields, decode_control, decode_request, MAX_PACKET_BYTES, ProtocolError

    class GatewayNode(Node):
        """Mở socket duy nhất; mọi yêu cầu backend đều bất đồng bộ, có giới hạn."""
        def __init__(self):
            super().__init__('warehouse_udp_fleet')
            self.declare_parameter('bind_host', '0.0.0.0')
            self.declare_parameter('bind_port', 15000)
            self.declare_parameter('robots_json', '[]')
            self.robots = {r['id'] for r in json.loads(self.get_parameter('robots_json').value)}
            self.epoch, self.backend_epoch, self.backend_at = uuid.uuid4().hex, None, 0.
            self.robot_bridges = {}
            self.pending, self.cache = OrderedDict(), SnapshotCache()
            self.inflight, self.completed = {}, OrderedDict()
            self.metrics = dict(received=0, replied=0, timeout=0, overflow=0, cache_hit=0)
            self.last_metrics = time.monotonic()
            self.sender = self.create_publisher(String, PREFIX+'request', qos(128))
            self.analytics_sender = self.create_publisher(String, PREFIX+'analytics_request', qos(16))
            self.subscriptions_link = [
                self.create_subscription(String, PREFIX+'reply', self.reply, qos(128)),
                self.create_subscription(String, PREFIX+'analytics_reply', self.reply, qos(16)),
                self.create_subscription(String, PREFIX+'observation', self.observation, qos(1))]
            self.socket = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
            self.socket.setblocking(False)
            self.socket.bind((self.get_parameter('bind_host').value, self.get_parameter('bind_port').value))
            self.steady = Clock(clock_type=ClockType.STEADY_TIME)
            self.timer = self.create_timer(.005, self.poll, clock=self.steady)
            self.get_logger().info('Split UDP gateway ready; pid='+str(os.getpid()))

        def observation(self, msg):
            try:
                row = decode(msg)
                if set(row.get('robots', {})) != self.robots:
                    return
                if row['at'] < self.backend_at:
                    return  # Heartbeat trễ của backend cũ không được đảo epoch.
                epoch = row['epoch']
                self.robot_bridges = {k:r.get('bridge', epoch) for k,r in row['robots'].items()}
                if self.backend_epoch != epoch:
                    self.cache.invalidate()
                    self.completed.clear()
                    self.inflight.clear()
                    # Yêu cầu từ phiên cũ không được chạy lại trong backend mới.
                    for token, item in list(self.pending.items()):
                        self.error(item, 'backend_changed')
                        self.pending.pop(token)
                self.backend_epoch, self.backend_at = epoch, row['at']
                # Ảnh telemetry được backend chủ động công bố; truy vấn 1 Hz
                # không cần thêm một vòng RPC cho cùng dữ liệu giám sát.
                for key, robot in row['robots'].items():
                    if 'telemetry' in robot:
                        request = dict(version=1, robot_id=key, type='get_telemetry')
                        self.cache.put(request, age_response(robot['telemetry'],
                            time.monotonic()-row['at']), epoch)
            except (ValueError, KeyError, TypeError):
                return

        def send(self, value, address):
            data = encode(value).encode('utf-8')
            if len(data) <= MAX_PACKET_BYTES:
                try:
                    self.socket.sendto(data, address)
                    self.metrics['replied'] += 1
                except (BlockingIOError, OSError):
                    pass

        def error(self, item, reason):
            if item['sent']:
                return
            request = item['request']
            if request.get('version') == 2:
                self.send(dict(version=2, type='error', request_id=request['request_id'],
                               robot_id=request['robot_id'], bridge_id=self.robot_bridges.get(request['robot_id'],
                                   next(iter(self.robot_bridges.values()), self.epoch)),
                               reason=reason), item['address'])

        def reply(self, msg):
            try:
                row = decode(msg)
                if row.get('gateway') != self.epoch or row.get('epoch') != self.backend_epoch:
                    return
                item = self.pending.pop(row['token'], None)
                if item is None:
                    return
                response = age_response(row['response'], time.monotonic()-row.get('at', time.monotonic()))
                self.cache.put(item['request'], response, row['epoch'])
                if not item['sent']:
                    self.send(response, item['address'])
                    self.completed[item['fingerprint']] = (time.monotonic(), response)
                    self.completed.move_to_end(item['fingerprint'])
                    while len(self.completed) > 512:
                        self.completed.popitem(last=False)
                self.inflight.pop(item['fingerprint'], None)
                if item['request']['type'] not in ('get_telemetry', 'get_control_state'):
                    if item['request']['type'] in ('navigate', 'cancel', 'factory_control',
                                                  'manual_drive', 'manual_stop', 'fleet_reset', 'fleet_stop'):
                        self.cache.invalidate(item['request']['robot_id'])
            except (ValueError, KeyError, TypeError):
                return

        def poll(self):
            now, deadline = time.monotonic(), time.monotonic()+.002
            for token, item in list(self.pending.items()):
                if now-item['at'] > 1.5:
                    self.metrics['timeout'] += 1
                    self.error(item, 'backend_timeout')
                    self.pending.pop(token)
                    self.inflight.pop(item['fingerprint'], None)
            for _ in range(64):
                if time.monotonic() >= deadline:
                    break
                try:
                    data, address = self.socket.recvfrom(MAX_PACKET_BYTES+1)
                except BlockingIOError:
                    break
                self.metrics['received'] += 1
                try:
                    request = _decode_fields(data)
                    key = request.get('robot_id')
                    if key not in self.robots and request.get('type') != 'fleet_stop':
                        raise ProtocolError('unknown_robot')
                    if request.get('version') == 2:
                        decode_control(data, key)
                    else:
                        decode_request(data, expected_robot_id=key)
                    fingerprint = (address, encode(request))
                    # Gửi lại cùng datagram không tạo thêm yêu cầu DDS. Chỉ
                    # replay nếu toàn bộ nội dung trùng, không chỉ request_id.
                    if fingerprint in self.inflight:
                        continue
                    old = self.completed.get(fingerprint)
                    if old is not None and now-old[0] < .5:
                        self.send(age_response(old[1], now-old[0]), address)
                        continue
                    fresh = self.backend_epoch is not None and now-self.backend_at < .8
                    cached = self.cache.get(request, self.backend_epoch, fresh)
                    item = dict(at=now, address=address, request=request, fingerprint=fingerprint, sent=cached is not None)
                    if cached is not None:
                        self.send(cached, address)
                        self.metrics['cache_hit'] += 1
                        if request['type'] == 'get_telemetry':
                            continue  # Nguồn đang được cập nhật qua observation.
                    if not fresh:
                        self.error(item, 'backend_unavailable')
                        continue
                    if len(self.pending) >= 128:
                        self.metrics['overflow'] += 1
                        self.error(item, 'gateway_busy')
                        continue
                    token = uuid.uuid4().hex
                    self.pending[token] = item
                    self.inflight[fingerprint] = token
                    publish(self.analytics_sender if request['type'] in ('get_analytics','get_wait_history') else self.sender, dict(token=token, gateway=self.epoch,
                        epoch=self.backend_epoch, deadline=now+1.5, request=request))
                except (ValueError, KeyError, TypeError):
                    pass  # Gói sai schema không được chuyển sang bộ thực thi.
            if now-self.last_metrics >= 10.:
                self.last_metrics = now
                self.get_logger().info('gateway_metrics '+encode(dict(self.metrics,
                    pending=len(self.pending), backend_age_ms=int((now-self.backend_at)*1000))))

        def destroy_node(self):
            self.timer.cancel()
            self.socket.close()
            return super().destroy_node()

    rclpy.init(args=args)
    node = None
    try:
        node = GatewayNode()
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        if node is not None:
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
