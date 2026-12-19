"""Tiến trình điều phối và thực thi Nav2; không mở cổng UDP SCADA.

Giữ nguyên coordinator, journal và ActionClient của bản cũ trong cùng một
chủ trạng thái. Nghiệp vụ/pin chạy ở core/runtime.py; communication/runtime_link
chỉ nhận/gửi. Không copy goal handle/future sang tiến trình khác."""

# CÁCH ĐỌC CHO NGƯỜI MỚI
# 1. Đọc lớp/hàm chính để biết đầu vào và trạng thái được lưu.
# 2. Đọc các callback/tick để theo dõi dữ liệu và quyết định.
# 3. Đọc nhánh chờ/lỗi cuối cùng; tọa độ dùng mét, góc ROS dùng radian.

# 1. Phụ thuộc và kiểu dữ liệu.
from collections import OrderedDict
import fcntl
import os
import time
from warehouse_udp_bridge.factory.communication.runtime_link import PREFIX, decode, encode, publish, qos

# 2. Luồng xử lý và các khối chức năng.
class LinkInbox:
    """Nhận DDS riêng, xử lý dữ liệu ở luồng CHÍNH.

    Executor Nav2 có thể chứa nhiều action/future đang sẵn sàng. Luồng
    nhận này chỉ xếp bản tin vào queue, không đổi journal/quyền/goal.
    Snapshot sản xuất chỉ cần bản mới nhất; lệnh dùng queue có giới hạn.
    """
    def __init__(self, owner, callbacks):
        from collections import deque
        from queue import Queue
        import threading
        from rclpy.node import Node
        from rclpy.executors import SingleThreadedExecutor, ExternalShutdownException
        from std_msgs.msg import String
        self.callbacks, self.latest, self.messages = callbacks, deque(maxlen=1), Queue(256)
        self.full_snapshot = deque(maxlen=1)
        self.node = Node('warehouse_traffic_link', context=owner.context, use_global_arguments=False)
        self.executor = SingleThreadedExecutor(context=owner.context)
        self.executor.add_node(self.node)
        self.subscriptions = [self.node.create_subscription(String, PREFIX+name,
            lambda msg, name=name: self.receive(name, msg), qos(128)) for name in callbacks]
        def spin():
            try:
                self.executor.spin()
            except ExternalShutdownException:
                pass
        self.thread = threading.Thread(target=spin, daemon=True)
        self.thread.start()

    def receive(self, name, message):
        from queue import Full
        if name == 'production_state':
            # Heartbeat có thể không chứa data. Giữ riêng bản đầy đủ mới
            # nhất để heartbeat kế tiếp không vô tình làm mất cập nhật kho.
            try:
                import json
                row = json.loads(message.data)
                if isinstance(row, dict) and 'data' in row:
                    self.full_snapshot.append(message)
            except (ValueError, TypeError):
                return
            self.latest.append(message)
        else:
            try:
                self.messages.put_nowait((name, message))
            except Full:
                pass  # Chưa ACK/nhận lệnh; phía gửi timeout và truy vấn/gửi lại cùng ID.

    def drain(self):
        from queue import Empty
        # Ưu tiên ảnh nguồn mới trước khi kiểm tra freshness trong service_tick.
        full = None
        try:
            full = self.full_snapshot.popleft()
            self.callbacks['production_state'](full)
        except IndexError:
            pass
        try:
            latest = self.latest.popleft()
            if latest is not full:
                self.callbacks['production_state'](latest)
        except IndexError:
            pass
        deadline = time.monotonic()+.002
        for _ in range(32):
            if time.monotonic() >= deadline:
                break
            try:
                name, message = self.messages.get_nowait()
            except Empty:
                break
            self.callbacks[name](message)

    def close(self):
        self.executor.shutdown(timeout_sec=3.)
        self.thread.join(timeout=3.)
        self.node.destroy_node()

class RuntimeHealth:
    """Mất snapshot khác đổi phiên: cùng epoch được tự hồi sau cửa sổ ổn định."""
    def __init__(self):
        self.epoch, self.stable_at, self.hold = None, None, True

    def update(self, epoch, fresh, now):
        changed = self.epoch is not None and epoch is not None and epoch != self.epoch
        if epoch is not None and epoch != self.epoch:
            self.epoch, self.stable_at = epoch, None
        if not fresh:
            self.stable_at, self.hold = None, True
        else:
            if self.stable_at is None:
                self.stable_at = now
            self.hold = now-self.stable_at < .4
        return self.hold, changed

def attach(node):
    """Nối ảnh chụp và lệnh giữa runtime nghiệp vụ, gateway và bộ Nav2."""
    from std_msgs.msg import String
    from warehouse_udp_bridge.factory.production.runtime import RosWarehouseDriver
    node.link_reply = node.create_publisher(String, PREFIX+'reply', qos(128))
    node.link_observation = node.create_publisher(String, PREFIX+'observation', qos(1))
    node.warehouse.control_publisher = node.create_publisher(String, PREFIX+'production_request', qos(64))
    node.last_observation, node.runtime_lost = 0., False
    node.runtime_health = RuntimeHealth()
    node.intent_driver, node.command_queue = None, OrderedDict()

    def production(msg):
        try:
            row = decode(msg)
            if row.get('epoch') != node.router.gateway_id:
                return
            node.warehouse.observe(row)
        except (KeyError, ValueError, TypeError):
            return

    def ack(msg):
        try:
            node.warehouse.ack(decode(msg))
        except (KeyError, ValueError, TypeError):
            return

    def request(msg):
        try:
            row = decode(msg)
            if (row['epoch'] != node.router.gateway_id or time.monotonic() > row['deadline']
                    or len(node.command_queue) >= 128):
                return
            token = row['token']
            # Các lệnh dừng/hủy được chọn trước truy vấn hiển thị ở cùng lượt.
            node.command_queue[token] = row
            if row['request']['type'] in ('fleet_stop', 'manual_stop', 'cancel'):
                node.command_queue.move_to_end(token, last=False)
        except (KeyError, ValueError, TypeError):
            return

    def intent(msg):
        try:
            row = decode(msg)
            now = time.monotonic()
            session = node.layout_agreement.sources.get('sim', (0, {}))[1].get('sim_session_id')
            if (row['epoch'] != node.router.gateway_id or row['runtime'] != node.warehouse.runtime_epoch
                    or row['session'] != session or now > row['deadline'] or not node.warehouse.fresh()):
                return
            robot = row['robot']
            if robot not in node.contexts:
                return
            if node.intent_driver is None or node.intent_driver.session != session:
                node.intent_driver = RosWarehouseDriver(node, session)
            ctx, driver = node.contexts[robot], node.intent_driver
            if row['kind'] == 'navigate':
                if row['id'] in ctx._ledger.records:
                    return  # Gửi lại cùng intent chỉ quan sát record cũ.
                pending_takeover = any(p['robot_id'] == robot and p['action'] == 'manual_takeover'
                                       for p, _, _, _ in node.warehouse.pending.values())
                if node.operator.stopped or node.warehouse.operator_mode(robot) != 'auto' or pending_takeover:
                    record = driver._packet(robot, 'navigate', row['id'],
                        pose=dict(zip(('x','y','yaw'), row['pose'])), label='AUTO interrupted')
                    record.update(state='rejected', reason='automatic_interrupted')
                    return
                driver.navigate(robot, row['id'], row['pose'], row['task'], row['station'])
                if row['task'] == 'WAIT':
                    driver.waiting_legs[robot] = row['id']
            elif row['kind'] == 'cancel':
                driver.cancel(robot, row['target'])
        except (KeyError, ValueError, TypeError) as error:
            node.get_logger().warning('Ignored runtime intent: '+str(error)[:96])

    callbacks = dict(request=request, production_state=production, production_reply=ack, navigation=intent)
    if node.traffic is not None and node.traffic.map.spatial.get('simple_traffic'):
        node.link_inbox = LinkInbox(node, callbacks)
        node.link_subscriptions = []
    else:
        depths = dict(request=128, production_state=2, production_reply=64, navigation=64)
        node.link_subscriptions = [node.create_subscription(String, PREFIX+name, callback, qos(depths[name]))
                                   for name, callback in callbacks.items()]
    # Chỉ trạng thái pin/sạc phản chiếu; subscription và service sạc nằm tại runtime.
    from types import SimpleNamespace
    node.battery = SimpleNamespace(manual_busy=lambda key=None: (
        node.warehouse.power_busy.get(key, False) if key is not None else any(node.warehouse.power_busy.values())))
    for key, ctx in node.contexts.items():
        ctx._battery_snapshot = lambda k=key: node.warehouse.battery_snapshot(k)

def service_tick(node):
    """Mỗi lượt có ngân sách cho yêu cầu; thuật toán traffic vẫn giữ tick cũ."""
    if getattr(node, 'link_inbox', None) is not None:
        node.link_inbox.drain()
    now = time.monotonic()
    deadline = now+.002
    for _ in range(32):
        if not node.command_queue or time.monotonic() >= deadline:
            break
        token, row = node.command_queue.popitem(last=False)
        if time.monotonic() > row['deadline']:
            continue
        try:
            request = encode(row['request']).encode('utf-8')
            result = node.router.dispatch(request)
            import json
            publish(node.link_reply, dict(token=token, gateway=row['gateway'],
                epoch=node.router.gateway_id, at=time.monotonic(), response=json.loads(result)))
        except (ValueError, KeyError, TypeError) as error:
            node.get_logger().warning('Ignored link request: '+str(error)[:80])
    # Không đưa gián đoạn ngắn vào resume_holds lâu dài. Cùng Runtime
    # epoch vẫn có journal cũ: tự nhả hold sau 400 ms dữ liệu ổn định.
    # Đổi epoch mới là trường hợp cần người vận hành đối soát/Auto lại.
    hold, changed = node.runtime_health.update(node.warehouse.runtime_epoch,
                                               node.warehouse.fresh(), now)
    node.operator.runtime_hold = hold
    if changed:
        node.operator.resume_holds.update(node.contexts)
        node.get_logger().warning('Production runtime epoch changed; explicit resume required')
    if node.warehouse.data_seen and hold != node.runtime_lost:
        node.runtime_lost = hold
        node.get_logger().info('Production snapshot '+('temporarily stale: hold' if hold else 'stable: auto hold released'))
    if now-node.last_observation < .1:
        return
    node.last_observation = now
    from warehouse_udp_bridge.factory.production.runtime import RosWarehouseDriver
    agreement = node.layout_agreement
    session = agreement.sources.get('sim', (0, {}))[1].get('sim_session_id') if agreement else None
    driver = node.intent_driver or RosWarehouseDriver(node, session or '')
    observations = driver.observe()
    rows = {}
    from warehouse_udp_bridge.factory.traffic.waits import WaitRecorder, stop_evidence
    if node.traffic and not hasattr(node.traffic,'wait_recorder'):
        node.traffic.wait_recorder=WaitRecorder()
    for key, ctx in node.contexts.items():
        # Giới hạn số record phản chiếu; full journal vẫn ở context sở hữu.
        records = list(ctx._ledger.records.items())[-32:]
        telemetry = ctx._state.snapshot('0'*32)
        telemetry['battery'] = node.warehouse.battery_snapshot(key)
        # Chỉ đọc cờ đã có, không gọi planner/snapshot vùng để phục vụ thống kê.
        mission = node.traffic.missions.get(key) if node.traffic else None
        pair = getattr(node.traffic, 'pair_recovery', None) if node.traffic else None
        mode = getattr(node.traffic, 'motion', {}).get(key) if node.traffic else None
        active=mission is not None and mission.record['state'] not in ('succeeded','aborted','canceled','rejected')
        valid=(observations[key]['fresh'] and ctx._state._clock_advanced_at is not None
               and now-ctx._state._clock_advanced_at<=.6 and not getattr(node.traffic,'frozen',False)
               and not getattr(node.operator,'runtime_hold',False))
        evidence=stop_evidence(node.traffic,key,mission,observations[key],telemetry.get('velocity',{}),now)
        valid=valid and evidence['fresh']
        interrupted=bool(mission and (mission.cancel_requested or mission.fault) or node.operator.stopped or evidence['excluded'])
        effective=getattr(mission,'simple_effective_mode',getattr(mode,'mode','RUN'))
        reason=('operator_stopped' if node.operator.stopped else 'canceled' if mission and mission.cancel_requested else
                'navigation_fault' if mission and mission.fault else evidence['excluded'] or
                (mission.record.get('reason','') if mission else 'finished'))
        view=node.traffic.wait_recorder.observe(key,effective,valid,active and not interrupted,
            mission.record.get('command_id') if mission else None,
            'manual' if node.operator.mode(key)!='auto' else 'auto',reason,
            interrupted=interrupted,now=now,traffic_blocked=evidence['blocked'],stopped=evidence['stopped'])
        flags=dict(waiting=view['id'] is not None,wait=view,
            recovering=bool(pair and key in pair.get('robots',()) or
                mission and getattr(mission,'native_backup',None)))
        rows[key] = dict(analytics=flags,bridge=ctx._state.bridge_id, telemetry=telemetry, observation=observations[key],
            clock_at=ctx._state._clock_advanced_at, idle=ctx._readiness() is None,
            records={ident:dict(state=r['state'], reason=r.get('reason')) for ident,r in records},
            navigation={ident:driver.navigation_snapshot(key, ident) for ident,r in records})
    publish(node.link_observation, dict(epoch=node.router.gateway_id, at=time.monotonic(),
        sim=next(iter(node.contexts.values()))._sim_time(), session=session,
        stopped=node.operator.stopped, robots=rows))

def main(args=None):
    """Một backend trên mỗi ROS domain; mở trùng không được thay epoch gate."""
    import rclpy
    from rclpy.executors import ExternalShutdownException
    from warehouse_udp_bridge.factory.application.backend import UdpFleetNode, FleetExecutor
    lock = open('/tmp/warehouse_traffic_'+str(os.getuid())+'_'+os.environ.get('ROS_DOMAIN_ID','0')+'.lock', 'w')
    fcntl.flock(lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
    rclpy.init(args=args)
    node = executor = None
    try:
        node = UdpFleetNode(separated=True)
        attach(node)
        original = node._poll
        def poll():
            service_tick(node)
            original()
        node._poll = poll
        executor = FleetExecutor(node)
        executor.add_node(node)
        for ctx in node.contexts.values():
            executor.add_node(ctx)
        node.get_logger().info('Traffic service ready; pid='+str(os.getpid()))
        executor.spin()
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        if executor is not None:
            executor.shutdown()
        if node is not None and getattr(node, 'link_inbox', None) is not None:
            node.link_inbox.close()
        if node is not None:
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
        lock.close()
