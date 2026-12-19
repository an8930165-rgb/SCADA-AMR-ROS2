"""Tiến trình nghiệp vụ riêng: lập lịch sản xuất, pin/sạc và đồng bộ trạng thái."""

# CÁCH ĐỌC CHO NGƯỜI MỚI
# 1. Đọc lớp/hàm chính để biết đầu vào và trạng thái được lưu.
# 2. Đọc các callback/tick để theo dõi dữ liệu và quyết định.
# 3. Đọc nhánh chờ/lỗi cuối cùng; tọa độ dùng mét, góc ROS dùng radian.

# 1. Phụ thuộc và kiểu dữ liệu.
from collections import OrderedDict
from types import SimpleNamespace
import copy
import json
import os
import time
import uuid
from pathlib import Path
from warehouse_udp_bridge.factory.production.runtime import FactoryRuntime, RosWarehouseDriver
from warehouse_udp_bridge.factory.production.scheduler import FactoryScheduler, operator_mode
from warehouse_udp_bridge.factory.production.analytics import AnalyticsService, build_frame
from warehouse_udp_bridge.factory.communication.runtime_link import PREFIX, decode, encode, publish, qos

# 2. Luồng xử lý và các khối chức năng.
class SnapshotCadence:
    """Gửi lại ảnh đầy đủ định kỳ: subscriber lỡ frame đầu vẫn tự đồng bộ."""
    def __init__(self, now=time.monotonic):
        self.now, self.key, self.last_full = now, None, -1e9

    def take(self, key, force=False):
        now = self.now()
        full = force or key != self.key or now-self.last_full >= 1.
        if full:
            self.key, self.last_full = key, now
        return full

def reconcile_stop(seen_stopped, stopped, current):
    """Không xóa latch lưu trên đĩa chỉ vì frame False đầu khi khởi động.

    Sau khi đã thấy STOP của cùng traffic epoch, observation là nguồn đối
    soát reset, kể cả request reset trước đó bị mất/quá hạn.
    """
    return (True, stopped) if stopped or seen_stopped else (False, current)

class ObservationDriver(RosWarehouseDriver):
    """Giữ API driver cũ; thay gọi context trực tiếp bằng ảnh chụp + intent."""
    def __init__(self, gateway, session):
        super().__init__(gateway, session)
        self.intents = OrderedDict()

    def _rows(self):
        return self.gateway.image.get('robots', {})

    def observe(self):
        fresh = self.gateway.image_fresh()
        return {key: dict(row['observation'], fresh=fresh and row['observation']['fresh'])
                for key, row in self._rows().items()}

    def idle(self, robot):
        return self.gateway.image_fresh() and self._rows().get(robot, {}).get('idle', False)

    def navigate(self, robot, ident, pose, task, station):
        self.waiting_sent.pop(robot, None)
        self.waiting_legs.pop(robot, None)
        if task != 'WAIT':
            self.waiting_retries.pop(robot, None)
            self.waiting_at.pop(robot, None)
        self.intents[ident] = dict(kind='navigate', robot=robot, id=ident,
                                  pose=list(pose), task=task, station=station)
        self.flush(force=True)

    def _record(self, robot, ident):
        return self._rows().get(robot, {}).get('records', {}).get(ident)

    def result(self, robot, ident):
        record = self._record(robot, ident)
        return record['state'] if record else 'unknown'

    def failure_reason(self, robot, ident):
        return (self._record(robot, ident) or {}).get('reason', '') or ''

    def navigation_snapshot(self, robot, ident=None):
        ident = ident or self.waiting_legs.get(robot)
        return self._rows().get(robot, {}).get('navigation', {}).get(ident,
            dict(navigation_state='unknown' if ident else 'idle', navigation_reason=''))

    def cancel(self, robot, ident):
        if self.result(robot, ident) in ('succeeded', 'aborted', 'canceled', 'rejected'):
            return
        token = 'cancel:'+ident
        if token not in self.intents:
            self.intents[token] = dict(kind='cancel', robot=robot, id=uuid.uuid4().hex,
                                      target=ident)
        self.flush(force=True)

    def flush(self, force=False):
        if not self.gateway.image_fresh():
            return
        now = time.monotonic()
        for token, row in list(self.intents.items()):
            source = row['id'] if row['kind'] == 'navigate' else row['target']
            record = self._record(row['robot'], source)
            if record is not None and (row['kind'] == 'navigate' or record['state'] in
                    ('canceling', 'canceled', 'succeeded', 'aborted', 'rejected')):
                self.intents.pop(token)
                continue
            if len(self.intents) > 128:
                raise ValueError('runtime_intent_limit')
            if now-row.get('sent', -1e9) < .5:
                continue
            row['sent'] = now
            publish(self.gateway.intent_pub, dict(row, epoch=self.gateway.image['epoch'],
                runtime=self.gateway.epoch, session=self.session,
                deadline=now+1., at=now))

class RemoteFactoryView(FactoryRuntime):
    """Bản chỉ đọc ở traffic service; không chạy scheduler hoặc ghi sổ hàng.

    Snapshot nhận lại không được làm mới thời gian sản xuất ở nguồn. Control
    bất đồng bộ chỉ báo succeeded sau khi runtime trả ACK của giao dịch.
    """
    def __init__(self, gateway):
        self.gateway, self.scheduler = gateway, None
        self.error, self.last_sim, self.snapshots = '', None, OrderedDict()
        self.received, self.runtime_epoch = 0., None
        self._requested_emergency_stop = None
        self.pending = OrderedDict()
        self.robot_ids = tuple(gateway.contexts)
        self.power_busy = {}
        self.navigation_driver = None
        self.data_seen = False
        self.control_publisher = None
        self.last_retry = {}

    def fresh(self):
        return self.data_seen and time.monotonic()-self.received <= .8

    def observe(self, row):
        if set(row.get('robots', [])) != set(self.robot_ids):
            return
        new_epoch = row['runtime']
        if row['at'] < self.received:
            return  # ACK retry cũ không được kéo snapshot/revision quay ngược.
        if self.runtime_epoch is not None and new_epoch != self.runtime_epoch:
            # Không chạy lại control đang chờ qua lần restart nghiệp vụ.
            for packet, record, operator, sent in self.pending.values():
                record.update(state='unknown', reason='runtime_changed')
            self.pending.clear()
            self.last_retry.clear()
        self.runtime_epoch, self.received = new_epoch, row['at']
        if 'data' in row:
            d = row['data']
            if d is not None:
                if self.navigation_driver is None or self.navigation_driver.session != d['session']:
                    self.navigation_driver = RosWarehouseDriver(self.gateway, d['session'])
                self.scheduler = SimpleNamespace(data=d, robots=self.robot_ids,
                    driver=self.navigation_driver, port=FactoryScheduler.port,
                    operator_mode=lambda robot: operator_mode(self.scheduler.data, robot))
                self.data_seen = True
        self.error, self.last_sim = row.get('error', ''), row.get('sim')
        self.power_busy = row.get('power_busy', {})
        if 'battery' in row:
            self.battery = row['battery']
        if self.scheduler is not None and self._requested_emergency_stop == self.scheduler.data['emergency_stop']:
            self._requested_emergency_stop = None

    def tick(self):
        now = time.monotonic()
        for key, (packet, record, operator, sent) in list(self.pending.items()):
            if now-sent > 3.:
                record.update(state='unknown', reason='runtime_response_timeout')
            if now-sent > 30.:
                self.pending.pop(key)
                self.last_retry.pop(key, None)
            elif now-self.last_retry.get(key, sent) > .5 and self.fresh():
                self.last_retry[key] = now
                publish(self.control_publisher, dict(type='control', token=key, packet=packet,
                    epoch=self.gateway.router.gateway_id, runtime=self.runtime_epoch,
                    deadline=now+2.))

    def manual_block(self, robot_id=None):
        if not self.fresh():
            return 'runtime_unavailable'
        return super().manual_block(robot_id)

    def query(self, packet):
        if not self.fresh():
            raise ValueError('runtime_unavailable')
        return super().query(packet)

    def control_async(self, packet, record, operator):
        if not self.fresh() or self.control_publisher is None:
            raise ValueError('runtime_unavailable')
        if any(p['robot_id'] == packet['robot_id'] for p, _, _, _ in self.pending.values()):
            raise ValueError('runtime_command_busy')
        # Record thuộc journal của traffic service, không phải bản copy.
        token = record['id']
        record.update(state='accepted')
        self.pending[token] = (dict(packet), record, operator, time.monotonic())
        publish(self.control_publisher, dict(type='control', token=token, packet=packet,
            epoch=self.gateway.router.gateway_id, runtime=self.runtime_epoch,
            deadline=time.monotonic()+2.))

    def ack(self, row):
        if row.get('runtime') != self.runtime_epoch:
            return
        item = self.pending.pop(row['token'], None)
        self.last_retry.pop(row['token'], None)
        if item is None:
            return
        packet, record, operator, sent = item
        if 'snapshot' in row:
            self.observe(row['snapshot'])
        if row.get('ok'):
            record.update(state='succeeded')
            if operator is not None:
                action, robot = packet['action'], packet['robot_id']
                # ACK xác nhận giao dịch quá khứ; side effect ownership phải
                # còn phù hợp snapshot hiện tại (có thể đã STOP/pause sau đó).
                current = self.operator_mode(robot)
                compatible = (action != 'manual_takeover' or current in ('manual', 'taking_over'))
                compatible &= action != 'manual_release' or current == 'auto'
                compatible &= action != 'auto_start' or bool(self.scheduler and self.scheduler.data['running'])
                if compatible:
                    operator.after_action(robot, packet)
        else:
            record.update(state='rejected', reason=row.get('reason', 'runtime_error')[:96])

    def set_emergency_stop(self, active):
        # Gate nhận STOP ngay từ OperatorControl tại traffic service; nghiệp vụ
        # nhận cùng latch ở lượt tiếp theo để không cấp thêm chuyến/sạc.
        changed = self._requested_emergency_stop != active and self.emergency_stop != active
        self._requested_emergency_stop = active
        if changed and self.control_publisher is not None and self.runtime_epoch:
            publish(self.control_publisher, dict(type='stop', active=active,
                epoch=self.gateway.router.gateway_id, runtime=self.runtime_epoch,
                token=uuid.uuid4().hex, deadline=time.monotonic()+2.))

    def battery_snapshot(self, key):
        result = copy.deepcopy(getattr(self, 'battery', {}).get(key, {}))
        if not result:
            return dict(state='missing', percent=None, phase='working', charger='',
                        charge_seconds=None, ready_seconds=None, range_m=None, reason='')
        if not self.fresh():
            result['state'] = 'stale'
        return result

class ReplicaContext:
    """Chỉ chứa giá trị quan sát; tuyệt đối không tạo ActionClient Nav2."""
    def __init__(self, key, namespace, owner):
        self._robot_namespace = '/'+namespace.strip('/')
        self.owner, self.key = owner, key
        self._state = SimpleNamespace(bridge_id='0'*32, _clock_advanced_at=None)

    def _sim_time(self):
        return self.owner.image.get('sim')

def main(args=None):
    import rclpy
    from rclpy.node import Node
    from rclpy.clock import Clock, ClockType
    from rclpy.executors import ExternalShutdownException
    from std_msgs.msg import String
    from warehouse_udp_bridge.factory.communication.protocol import LayoutAgreement
    from warehouse_udp_bridge.factory.traffic.topology import TrafficMap
    from warehouse_udp_bridge.factory.robot.charging import BatteryManager
    import yaml

    class RuntimeNode(Node):
        def __init__(self):
            super().__init__('warehouse_fleet_runtime')
            for key, value in [('robots_json', '[]'), ('layout_json', ''), ('traffic_config', ''),
                               ('map_path', ''), ('operations_config', ''), ('battery_config', ''),
                               ('battery_stations', ''), ('operations_store', '')]:
                self.declare_parameter(key, value)
            value = lambda k: self.get_parameter(k).value
            self.epoch, self.image, self.journal = uuid.uuid4().hex, {}, OrderedDict()
            self.control_floors = {}
            self.layout_agreement = LayoutAgreement(value('layout_json'))
            from rclpy.qos import DurabilityPolicy, ReliabilityPolicy, QoSProfile
            durable = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                                 durability=DurabilityPolicy.TRANSIENT_LOCAL)
            self.layout_subs = [self.create_subscription(String, '/warehouse/'+key+'_layout',
                lambda msg, k=key: self.layout_agreement.observe(k, msg.data), durable)
                for key in ('sim', 'nav')]
            self.contexts = {r['id']: ReplicaContext(r['id'], r['namespace'], self)
                             for r in json.loads(value('robots_json'))}
            self.traffic = SimpleNamespace(map=TrafficMap.load(value('traffic_config'), value('map_path')))
            self.battery = None
            self.intent_pub = self.create_publisher(String, PREFIX+'navigation', qos(64))
            self.state_pub = self.create_publisher(String, PREFIX+'production_state', qos(2))
            self.reply_pub = self.create_publisher(String, PREFIX+'production_reply', qos(64))
            self.link_subs = [
                self.create_subscription(String, PREFIX+'observation', self.observe, qos(1)),
                self.create_subscription(String, PREFIX+'production_request', self.control, qos(64))]
            if value('battery_config'):
                geometry = yaml.safe_load(Path(value('battery_stations')).read_text())
                for pad in geometry['chargers']:
                    pad['pose'][2] *= 3.141592653589793/180.
                self.battery = BatteryManager(self, value('battery_config'), geometry)
            self.warehouse = FactoryRuntime(self, value('operations_config'), value('operations_store'))
            self.warehouse.driver_type = ObservationDriver
            # SQLite và truy vấn báo cáo chạy ở worker riêng; timer nghiệp vụ chỉ chụp dữ liệu.
            folder = value('operations_store') or str(Path.home()/'.local/state/warehouse_sim/operations')
            self.analytics = AnalyticsService(folder)
            self.analytics_at = 0.
            self.analytics_cursor = 0
            self.analytics_session = None
            self.analytics_pub = self.create_publisher(String, PREFIX+'analytics_reply', qos(16))
            self.analytics_sub = self.create_subscription(String, PREFIX+'analytics_request', self.analytics_request, qos(16))
            self.cadence, self.last_publish = SnapshotCadence(), 0.
            self.stop_seen = False
            self.steady = Clock(clock_type=ClockType.STEADY_TIME)
            self.timer = self.create_timer(.05, self.tick, clock=self.steady)
            self.get_logger().info('Fleet runtime ready; pid='+str(os.getpid()))

        def analytics_request(self, msg):
            try:
                row = decode(msg)
                if (row.get('epoch') != self.image.get('epoch') or
                        time.monotonic()>row['deadline'] or not self.image_fresh()):
                    return
                # Giữ envelope của robot yêu cầu, không lấy bridge_id của runtime làm ID robot.
                key = row['request']['robot_id']
                row['bridge'] = self.image.get('robots', {}).get(key, {}).get('bridge')
                if row['bridge'] is None:
                    return
                if not self.analytics.submit('query', row, self.analytics_reply):
                    self.analytics_reply(row, dict(type='error',reason='analytics_busy'))
            except (ValueError, KeyError, TypeError):
                return

        def analytics_reply(self, row, payload):
            response = dict(version=2, request_id=row['request']['request_id'],
                            robot_id=row['request']['robot_id'],bridge_id=row['bridge'],**payload)
            from warehouse_udp_bridge.factory.communication.protocol import encode_control
            try:
                encode_control(response)  # Vẫn giữ giới hạn UDP 1024 byte như giao thức cũ.
            except ValueError:
                response=dict(version=2,type='error',request_id=row['request']['request_id'],
                    robot_id=row['request']['robot_id'],bridge_id=row['bridge'],reason='analytics_reply_too_large')
            publish(self.analytics_pub,dict(token=row['token'],gateway=row['gateway'],
                epoch=row['epoch'],at=time.monotonic(),response=response))

        def image_fresh(self):
            return bool(self.image and time.monotonic()-self.image['at'] < .5)

        def observe(self, msg):
            try:
                row = decode(msg)
                if set(row['robots']) != set(self.contexts):
                    return
                if row['at'] < self.image.get('at', -1.):
                    return
                if row.get('epoch') != self.image.get('epoch'):
                    self.stop_seen = False
                self.image = row
                for key, ctx in self.contexts.items():
                    ctx._state.bridge_id = row['robots'][key]['bridge']
                    ctx._state._clock_advanced_at = row['robots'][key]['clock_at']
                self.stop_seen, desired_stop = reconcile_stop(
                    self.stop_seen, bool(row.get('stopped')), self.warehouse.emergency_stop)
                if desired_stop != self.warehouse.emergency_stop:
                    self.warehouse.set_emergency_stop(desired_stop)
            except (ValueError, KeyError, TypeError):
                return

        def snapshot(self, force=False):
            scheduler = self.warehouse.scheduler
            data = scheduler.data if scheduler else None
            key = (data['session'], data['revision']) if data else None
            row = dict(runtime=self.epoch, epoch=self.image.get('epoch'), at=time.monotonic(),
                robots=list(self.contexts), sim=self.warehouse.last_sim, error=self.warehouse.error,
                battery={k:self.battery.snapshot(k) for k in self.contexts} if self.battery else {},
                power_busy={k:self.battery.manual_busy(k) for k in self.contexts} if self.battery else {})
            if self.cadence.take(key, force):
                row['data'] = copy.deepcopy(data)
            return row

        def control(self, msg):
            try:
                row = decode(msg)
                if (row.get('runtime') != self.epoch or row.get('epoch') != self.image.get('epoch')
                        or time.monotonic() > row['deadline'] or not self.image_fresh()):
                    return
                token = row['token']
                if token in self.journal:
                    publish(self.reply_pub, self.journal[token])
                    return
                response = dict(token=token, runtime=self.epoch)
                try:
                    if row['type'] == 'stop':
                        self.warehouse.set_emergency_stop(row['active'])
                    else:
                        packet = row['packet']
                        identity = (packet['client_id'], packet['robot_id'])
                        # Retry cũ không được thực thi SAU một pause/takeover
                        # mới hơn của cùng robot, kể cả ACK cũ bị mất.
                        if packet['command_seq'] <= self.control_floors.get(identity, 0):
                            raise ValueError('runtime_stale_sequence')
                        self.control_floors[identity] = packet['command_seq']
                        self.warehouse.control(packet)
                    response.update(ok=True, snapshot=self.snapshot(force=True))
                except (ValueError, OSError) as error:
                    response.update(ok=False, reason=str(error)[:96])
                self.journal[token] = response
                while len(self.journal) > 512:
                    self.journal.popitem(last=False)
                publish(self.reply_pub, response)
                publish(self.state_pub, self.snapshot(force=True))
            except (ValueError, KeyError, TypeError):
                return

        def tick(self):
            now = time.monotonic()
            if now-self.analytics_at >= .5:
                self.analytics_at = now
                current = self.warehouse.scheduler.data['session'] if self.warehouse.scheduler else None
                if current != self.analytics_session:
                    self.analytics_session,self.analytics_cursor = current,0
                frame = build_frame(self, now)
                if frame is not None and self.analytics.submit('sample',frame):
                    self.analytics_cursor=max((e['seq'] for e in frame['events']),default=self.analytics_cursor)
            if not self.image_fresh():
                return
            self.warehouse.tick()
            if self.warehouse.scheduler is not None:
                self.warehouse.scheduler.driver.flush()
            now = time.monotonic()
            if now-self.last_publish >= .1:
                self.last_publish = now
                publish(self.state_pub, self.snapshot())

    import fcntl
    lock = open('/tmp/warehouse_runtime_'+str(os.getuid())+'_'+os.environ.get('ROS_DOMAIN_ID','0')+'.lock', 'w')
    fcntl.flock(lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
    rclpy.init(args=args)
    node = None
    try:
        node = RuntimeNode()
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        if node is not None:
            node.analytics.close()
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
        lock.close()
