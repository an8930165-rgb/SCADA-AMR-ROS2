"""Tiếp quản từng robot, nút tiến/lùi/quay và dừng toàn đội; vẫn giữ kiểm thân xe, vật cản và hạn lệnh thủ công."""

# CÁCH ĐỌC CHO NGƯỜI MỚI
# 1. Đọc lớp/hàm chính để biết đầu vào và trạng thái được lưu.
# 2. Đọc các callback/tick để theo dõi dữ liệu và quyết định.
# 3. Đọc nhánh chờ/lỗi cuối cùng; tọa độ dùng mét, góc ROS dùng radian.

# 1. Phụ thuộc và kiểu dữ liệu.
from collections import OrderedDict
from pathlib import Path
import json
import math
import os
import time
import uuid

# 2. Luồng xử lý và các khối chức năng.
class OperatorControl:
    # KHỞI TẠO: chuẩn bị dữ liệu, subscription/client/timer cần dùng; đọc phần này trước để biết đối tượng giữ những trạng thái nào.
    def __init__(self, gateway, folder):
        from rclpy.qos import QoSProfile
        from rclpy.qos import ReliabilityPolicy
        from rclpy.qos import DurabilityPolicy
        from std_msgs.msg import String
        self.gateway, self.message_type = gateway, String
        self.epoch = gateway.router.gateway_id
        self.latch = StopLatch(Path(folder)/'operator_stop.json')
        self.owners, self.sessions = {}, {key: MotionSession() for key in gateway.contexts}
        self.resume_holds = set(gateway.contexts) if self.latch.active else set()
        self.stop_baselines, self.canceling, self.cancel_services = {}, {}, {}
        self.sequence, self.last_publish = 0, -1e9
        self.runtime_hold = False  # Backend snapshot tạm cũ; khác latch dừng khẩn.
        self.manual_stop_versions = {}
        qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                         durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.safety = gateway.create_publisher(String, '/warehouse/fleet_safety', qos)
        self.motion = {key: gateway.create_publisher(
            String, ctx._robot_namespace+'/manual_motion', qos)
            for key, ctx in gateway.contexts.items()}
        for ctx in gateway.contexts.values():
            ctx._operator = self
        self._publish_safety()

    @property
    def stopped(self):
        return self.latch.active

    def mode(self, key):
        runtime = self.gateway.warehouse
        return runtime.operator_mode(key) if runtime is not None else 'manual'

    def _owner_live(self, key):
        owner = self.owners.get(key)
        if owner is None:
            return None
        client = self.gateway.contexts[key]._ledger.clients.get(owner)
        return owner if client and client['expires'] > time.monotonic() else None

    def _fresh_stopped(self, key, after_stop=False):
        now, ctx = time.monotonic(), self.gateway.contexts[key]
        p = ctx._state.pose.snapshot(('x', 'y', 'yaw'), now, .6)
        v = ctx._state.velocity.snapshot(('linear', 'angular'), now, .6)
        clock = ctx._state._clock_advanced_at
        stamp = ctx._state.velocity.stamp
        baseline = self.stop_baselines.get(key)
        newer = type(stamp) is int and (baseline is None or stamp > baseline)
        return (p['state'] == v['state'] == 'fresh' and clock is not None and now-clock < .6
                and abs(v['linear']) <= .015 and abs(v['angular']) <= .03
                and ctx._stopped_since is not None and now-ctx._stopped_since >= .4
                and (not after_stop or newer))

    def _nav_idle(self, key):
        ctx, traffic = self.gateway.contexts[key], self.gateway.traffic
        discovered = ctx._status_discovered
        if discovered is None or time.monotonic()-discovered < 2.:
            return False
        if any(token[0] == key and state[1] is not None and not state[1].done()
               for token, state in self.cancel_services.items()):
            return False
        if ctx._own_active() or ctx._external_active() or ctx._initial_record is not None:
            return False
        if traffic is not None:
            mission = traffic.missions.get(key)
            if mission is not None and (mission.record['state'] not in TERMINAL
                    or mission.handle is not None or mission.sending or
                    getattr(mission, 'native_backup', None) is not None):
                return False
            if (getattr(traffic, 'pair_backup', None) is not None
                    and traffic.pair_backup['key'] == key):
                return False
            if key in traffic.coordinator.routes or key in traffic.coordinator._spatial_paused:
                return False
        return True

    def _lease(self, key, packet):
        ctx = self.gateway.contexts[key]
        if packet['bridge_id'] != ctx._state.bridge_id:
            raise ValueError('bridge_changed')
        client = ctx._ledger.clients.get(packet['client_id'])
        if not client or client['leases'].get(packet['lease_id'], 0.) <= time.monotonic():
            raise ValueError('lease_expired')

    def navigation_block(self, key, client):
        if self.stopped:
            return 'emergency_stop'
        owner = self.owners.get(key)
        if owner is not None and owner != client:
            return 'robot_owned_by_other_client'
        self.sessions[key].expire(time.monotonic())
        if self.sessions[key].active is not None:
            return 'manual_driving'
        if any(token[0] == key and state[1] is not None and not state[1].done()
               for token, state in self.cancel_services.items()):
            return 'operator_settling'
        traffic = self.gateway.traffic
        if key in getattr(self, 'manual_stop_versions', {}):
            return 'manual_stopping'
        return None

    def _jog_reason(self, key, client, ongoing=False):
        ctx, traffic = self.gateway.contexts[key], self.gateway.traffic
        if self.stopped:
            return 'emergency_stop'
        if self.mode(key) != 'manual':
            return 'automatic_mode' if self.mode(key) == 'auto' else 'taking_over'
        if self.owners.get(key) != client:
            return 'manual_not_owned'
        if traffic is None or traffic.map.policy != 'spatial_horizon':
            return 'manual_traffic_unavailable'
        if traffic.frozen or not self._nav_idle(key):
            return 'navigation_busy'
        power = self.gateway.battery
        if power and power.manual_busy(key):
            return 'battery_transition'
        now = time.monotonic()
        p = ctx._state.pose.snapshot(('x', 'y', 'yaw'), now, .6)
        v = ctx._state.velocity.snapshot(('linear', 'angular'), now, .6)
        if p['state'] != 'fresh' or v['state'] != 'fresh':
            return 'pose_stale'
        if ctx._state._clock_advanced_at is None or now-ctx._state._clock_advanced_at > .6:
            return 'clock_not_advancing'
        if ctx._state.navigation_ready() is not True:
            return 'nav2_inactive'
        if self.gateway.layout_agreement is not None and self.gateway.layout_agreement.readiness() != 'ready':
            return 'layout_mismatch'
        if not ongoing and not self._fresh_stopped(key):
            return 'robot_not_stopped'
        return None

    def snapshot(self, key, client):
        now, session = time.monotonic(), self.sessions[key]
        session.expire(now)
        owner = self._owner_live(key)
        active = session.active is not None
        reason = self._jog_reason(key, client, ongoing=active)
        count = sum(self._fresh_stopped(k, after_stop=self.stopped)
                    for k in self.gateway.contexts)
        can_release = (self.mode(key) == 'manual' and self.owners.get(key) == client
                       and not self.stopped and not active and self._nav_idle(key)
                       and self._fresh_stopped(key) and
                       not (self.gateway.battery and self.gateway.battery.manual_busy(key)))
        can_reset = (self.stopped and count == len(self.gateway.contexts) and
                     all(self._nav_idle(robot) for robot in self.gateway.contexts))
        gate_reason = None
        traffic = self.gateway.traffic
        if active and traffic is not None and getattr(traffic, 'gate_sources', {}).get(key) == 'jog':
            seen, blocked = traffic.gate_reasons.get(key, (0., ''))
            if now-seen < 1.5 and blocked not in ('permitted', ''):
                gate_reason = blocked
        return dict(control_mode=self.mode(key), control_epoch=self.epoch,
                    owner='self' if owner == client else 'external' if owner else 'none',
                    can_jog=reason is None, jog_active=active, can_release=can_release,
                    emergency_stop=self.stopped, stop_id=self.latch.stop_id,
                    stopped_count=count, total_robots=len(self.gateway.contexts),
                    all_stopped=count == len(self.gateway.contexts), can_reset=can_reset,
                    reason=reason or gate_reason or session.reason or 'ready', revision=self.latch.revision)

    def pre_action(self, key, packet):
        action, client = packet['action'], packet['client_id']
        if action == 'manual_takeover':
            if self.stopped:
                raise ValueError('emergency_stop')
            # Tiếp quản độc lập theo robot_id: một xe đang manual không
            # khóa các xe khác. Chỉ kiểm tra chủ điều khiển của CHÍNH xe này.
            owner = self._owner_live(key)
            if owner is not None and owner != client:
                raise ValueError('robot_owned_by_other_client')
        elif action == 'manual_release':
            if not self.snapshot(key, client)['can_release']:
                raise ValueError('manual_release_not_ready')
        elif action == 'auto_start' and self.stopped:
            raise ValueError('emergency_stop')

    def after_action(self, key, packet):
        action = packet['action']
        if action == 'manual_takeover':
            self.owners[key] = packet['client_id']
            self.sessions[key].stop()
            self.resume_holds.add(key)
            self._renew_cancel_requests(key)
            self._cancel_navigation(key)
        elif action == 'manual_release':
            self.sessions[key].stop()
            self.owners.pop(key, None)
            runtime = self.gateway.warehouse
            if runtime and runtime.scheduler and runtime.scheduler.data['running']:
                self.resume_holds.discard(key)
        elif action == 'auto_start':
            for robot in self.gateway.contexts:
                if self.mode(robot) == 'auto':
                    self.resume_holds.discard(robot)
        self.tick(force=True)

    def after_navigation(self, key):
        self.resume_holds.discard(key)
        self.sessions[key].stop()
        self.tick(force=True)

    def _cancel_navigation(self, key):
        """Dừng ưu tiên không chờ lease của người đang gửi lệnh."""
        ctx = self.gateway.contexts[key]
        own = ctx._own if ctx._own_active() else None
        traffic = self.gateway.traffic
        mission = traffic.missions.get(key) if traffic is not None else None
        target = mission.record if mission and mission.record['state'] not in TERMINAL else own
        if target is not None and target['id'] != self.canceling.get(key):
            owner = target['client']
            lease = ctx._ledger.lease(owner)
            if lease is not None:
                packet = dict(version=2, type='cancel', request_id=uuid.uuid4().hex,
                    client_id=owner, robot_id=key, bridge_id=ctx._state.bridge_id,
                    lease_id=lease['lease'], command_id=uuid.uuid4().hex,
                    command_seq=lease['floor']+1, target_command_id=target['id'])
                record, error, new = ctx._ledger.admit(packet, ctx._sim_time())
                if new and not error:
                    self.canceling[key] = target['id']
                    ctx._cancel_navigation(record, target['id'])
        # Gồm cả action bên ngoài và behavior đang chạy khi STOP được nhấn.
        # Với goal đang sở hữu, dùng cancel đúng handle ở trên trước.
        # Không phát cancel-all trễ có thể hủy nhầm goal thủ công mới.
        if target is not None and not ctx._external_active():
            return
        from action_msgs.srv import CancelGoal
        names = ('navigate_to_pose', 'navigate_through_poses', 'follow_waypoints',
                 'backup', 'spin', 'drive_on_heading')
        for name in names:
            token = (key, name)
            state = self.cancel_services.get(token)
            if state is None:
                client = self.gateway.create_client(
                    CancelGoal, ctx._robot_namespace+'/'+name+'/_action/cancel_goal')
                state = self.cancel_services[token] = [client, None, False]
            if not state[2] and state[0].service_is_ready():
                state[1] = state[0].call_async(CancelGoal.Request())
                state[2] = True

    def _renew_cancel_requests(self, key=None):
        # Tái dùng client DDS, không làm rơi hàng rào của request còn bay.
        for token, state in self.cancel_services.items():
            if (key is None or token[0] == key) and (state[1] is None or state[1].done()):
                state[1], state[2] = None, False

    def stop_fleet(self, ident):
        before = self.stopped
        try:
            changed = self.latch.stop(ident)
        finally:
            # Kể cả đĩa lỗi, lệnh dừng đã nhận vẫn phải tới gate ngay.
            self._publish_safety()
        if not changed:
            return
        if changed or not before and self.stopped:
            self.resume_holds.update(self.gateway.contexts)
            self.stop_baselines = {key: ctx._state.velocity.stamp
                                   for key, ctx in self.gateway.contexts.items()}
            self._renew_cancel_requests()
        for key, session in self.sessions.items():
            session.stop('emergency_stop' if self.stopped else 'manual_hold')
        self.tick(force=True)

    def reset_fleet(self, key, packet):
        if not self.stopped or packet['stop_id'] != self.latch.stop_id:
            raise ValueError('stop_changed')
        if not self.snapshot(key, packet['client_id'])['all_stopped']:
            raise ValueError('robots_not_stopped')
        if any(not self._nav_idle(robot) for robot in self.gateway.contexts):
            raise ValueError('navigation_still_stopping')
        runtime = self.gateway.warehouse
        if runtime is not None:
            runtime.set_emergency_stop(False)
        self.latch.reset(packet['stop_id'])
        self._publish_safety()
        self.tick(force=True)

    def drive(self, key, packet, stop=False):
        self._lease(key, packet)
        session, now = self.sessions[key], time.monotonic()
        if self.owners.get(key) != packet['client_id']:
            raise ValueError('manual_not_owned')
        if not stop:
            reason = self._jog_reason(key, packet['client_id'], ongoing=session.active is not None)
            if reason:
                raise ValueError(reason)
        changed = session.receive(packet['client_id'], packet['drive_id'], packet['drive_seq'],
            0. if stop else packet['linear'], 0. if stop else packet['angular'], now, stop=stop)
        if changed:
            if not stop:
                try:
                    self._check_motion(key, now)
                except ValueError as error:
                    session.stop(str(error))
                    raise
                self.resume_holds.discard(key)
            self.tick(force=True)

    def _check_motion(self, key, now):
        session, traffic = self.sessions[key], self.gateway.traffic
        state = session.active
        if state is None:
            return
        reason = self._jog_reason(key, state['client'], ongoing=True)
        if reason:
            raise ValueError(reason)
        p = self.gateway.contexts[key]._state.pose.snapshot(('x', 'y', 'yaw'), now, .6)
        state['peers'] = check_manual(traffic.coordinator, key,
            (p['x'], p['y'], p['yaw']), state['linear'], state['angular'], now)
        # Đây chỉ là mốc chứng minh dừng trước khi gửi lại goal, không phải
        # một dải quyền. Nhả nút vẫn phải chờ odom mới xác nhận xe đã dừng.
        self.manual_stop_versions[key] = traffic.coordinator.robots[key].version

    def _publish_safety(self):
        message = self.message_type()
        message.data = json.dumps(dict(epoch=self.epoch, revision=self.latch.revision,
                                      stopped=self.stopped), separators=(',', ':'))
        self.safety.publish(message)

    # VÒNG TRẠNG THÁI: mỗi lượt xét dữ liệu hiện có rồi tiến một bước; robot vẫn được Nav2 điều khiển qua action/topic.
    def tick(self, force=False):
        now = time.monotonic()
        runtime = self.gateway.warehouse
        if runtime is not None and getattr(runtime, 'emergency_stop', False) and not self.stopped:
            try:
                self.latch.stop(uuid.uuid4().hex)
            except OSError:
                pass  # Memory latch đã True; vẫn phát STOP khi đĩa đang lỗi.
        if self.stopped and runtime is not None:
            try:
                runtime.set_emergency_stop(True)
            except (OSError, ValueError):
                # Lỗi lưu sổ không được ngăn kênh dừng độc lập tới gate.
                # Latch vẫn giữ True; operator query/UDP vẫn được phục vụ.
                pass
        if self.stopped:
            self.resume_holds.update(self.gateway.contexts)
            if not self.stop_baselines:
                self.stop_baselines = {key: ctx._state.velocity.stamp
                                       for key, ctx in self.gateway.contexts.items()}
        for key, session in self.sessions.items():
            session.expire(now)
            baseline = self.manual_stop_versions.get(key)
            traffic = self.gateway.traffic
            if (baseline is not None and session.active is None and traffic is not None
                    and traffic.coordinator.robots[key].version > baseline
                    and self._fresh_stopped(key)):
                self.manual_stop_versions.pop(key, None)
            pending_takeover = (self.mode(key) == 'taking_over' or
                key in self.resume_holds and key in self.owners and not self._nav_idle(key))
            if self.stopped or pending_takeover:
                session.stop('emergency_stop' if self.stopped else 'taking_over')
                self._cancel_navigation(key)
        if not force and now-self.last_publish < .1:
            return
        self.last_publish = now
        self._publish_safety()
        for key, session in self.sessions.items():
            source, linear, angular = 'nav', 0., 0.
            if (self.stopped or self.mode(key) == 'taking_over' or key in self.resume_holds
                    or (getattr(self, 'runtime_hold', False) and self.mode(key) == 'auto')):
                source = 'hold'
            elif session.active is not None:
                try:
                    self._check_motion(key, now)
                    source = 'jog'
                    linear, angular = session.active['linear'], session.active['angular']
                except ValueError as error:
                    session.stop(str(error))
                    source = 'hold'
            elif self.mode(key) == 'manual' and not self.gateway.contexts[key]._own_active():
                source = 'hold'
            self.sequence += 1
            message = self.message_type()
            payload = dict(epoch=self.epoch, seq=self.sequence, source=source,
                           linear=linear, angular=angular)
            if source == 'jog':
                payload['peers'] = session.active['peers']
                # Heartbeat ROS không được kéo dài tuổi gói giữ nút UDP.
                payload['ttl_ms'] = max(0, min(350, int(1000*(session.active['at']+TIMEOUT-now))))
            message.data = json.dumps(payload, separators=(',', ':'))
            self.motion[key].publish(message)

def valid_peers(peers):
    return (isinstance(peers, list) and len(peers) <= 31 and all(
        isinstance(p, (list, tuple)) and len(p) == 5
        and all(type(v) in (int, float) and math.isfinite(v) for v in p)
        and abs(p[3]) <= 2. and abs(p[4]) <= 10. for p in peers))

def peer_bodies(coordinator, key, now):
    """Ảnh chụp odom/pose thật để gate kiểm lại độc lập trên robot."""
    rows = []
    for peer, robot in coordinator.robots.items():
        if peer == key:
            continue
        motion = getattr(coordinator, '_motion', {}).get(peer)
        if (not coordinator._fresh(robot, now) or motion is None
                or not 0 <= now-motion[3] <= .6):
            raise ValueError('manual_peer_stale')
        rows.append([*robot.pose, motion[2], motion[0], motion[1]])
    if not valid_peers(rows):
        raise ValueError('manual_peer_stale')
    return rows

def motion_reason(topology, pose, linear, angular, peers, age=0.):
    from warehouse_udp_bridge.factory.traffic.gate import jog_path_clear
    if not valid_peers(peers) or not math.isfinite(age) or not 0 <= age <= .35:
        return 'manual_peer_stale'
    if not jog_path_clear(topology, pose, linear, angular):
        return 'manual_static_blocked'
    own = preview(pose, linear, angular, .5)
    area = getattr(topology, 'operating_area', None)
    if area is not None and any(not area.segment_clear(a, b, topology.navigation_radius)
                                for a, b in zip(own, own[1:])):
        return 'outside_operating_area'
    # Hai thân thực + đệm tường; không cộng chiều rộng dải quyền Auto.
    separation = 2*(topology.robot_radius+topology.spatial['wall_margin'])
    for x, y, yaw, v, w in peers:
        if age:
            x, y = preview((x, y, yaw), v, w, age)[-1]
            yaw += w*age
        other = preview((x, y, yaw), v, w, .5)
        # Mỗi bước 1/30 s; cộng biên chuyển động giữa hai mẫu để không bỏ
        # sót va chạm nằm giữa các điểm kiểm khi hai xe cùng đang chạy.
        margin = (abs(linear)+abs(v))/60
        if any(math.dist(a, b) <= separation+margin for a, b in zip(own, other)):
            return 'manual_peer_blocked'
    return None

def check_manual(coordinator, key, pose, linear, angular, now):
    """Chỉ kiểm tra; không thêm spatial_paths, _manual_paths hoặc khóa vùng."""
    robot = coordinator.robots[key]
    if (key in coordinator.routes or robot.active is not None
            or key in coordinator._spatial_paused):
        raise ValueError('traffic_settling')
    peers = peer_bodies(coordinator, key, now)
    reason = motion_reason(coordinator.map, pose, linear, angular, peers)
    if reason:
        raise ValueError(reason)
    return peers

TIMEOUT = .35

class StopLatch:
    """Gửi lại STOP không đổi nghĩa; RESET cũ không thể mở một STOP mới."""

    # KHỞI TẠO: chuẩn bị dữ liệu, subscription/client/timer cần dùng; đọc phần này trước để biết đối tượng giữ những trạng thái nào.
    def __init__(self, path=None):
        self.path = Path(path) if path is not None else None
        self.active, self.stop_id, self.revision = False, None, 0
        self.seen = []
        if self.path and self.path.exists():
            try:
                data = json.loads(self.path.read_text())
                if (type(data['active']) is not bool or type(data['revision']) is not int
                        or data['revision'] < 0 or not isinstance(data['seen'], list)
                        or len(data['seen']) > 128):
                    raise ValueError('Invalid stop state')
                for ident in [*data['seen'], *([data['stop_id']] if data['active'] else [])]:
                    if uuid.UUID(hex=ident).hex != ident:
                        raise ValueError('Invalid stop id')
                self.active, self.stop_id, self.revision, self.seen = (
                    data['active'], data['stop_id'], data['revision'], data['seen'])
            except (OSError, ValueError, KeyError, TypeError, AttributeError):
                # Không đọc được hồ sơ không được tự coi là đã nhả STOP.
                self.active, self.stop_id = True, uuid.uuid4().hex

    def _save(self):
        if self.path is None:
            return
        self.path.parent.mkdir(parents=True, exist_ok=True)
        temporary = self.path.with_suffix('.tmp-'+uuid.uuid4().hex)
        try:
            with temporary.open('w') as stream:
                json.dump(dict(active=self.active, stop_id=self.stop_id,
                               revision=self.revision, seen=self.seen), stream)
                stream.flush()
                os.fsync(stream.fileno())
            temporary.replace(self.path)
        finally:
            temporary.unlink(missing_ok=True)

    def stop(self, ident):
        if ident in self.seen:
            return False
        self.seen = [*self.seen, ident][-128:]
        self.active, self.stop_id = True, ident
        self.revision += 1
        self._save()
        return True

    def reset(self, ident):
        if not self.active or ident != self.stop_id:
            raise ValueError('stop_changed')
        self.active = False
        self.revision += 1
        try:
            self._save()
        except OSError:
            self.active = True
            self.revision += 1
            raise

class MotionSession:
    """Một cử chỉ giữ nút; packet trùng/cũ không kéo dài quyền chạy."""

    # KHỞI TẠO: chuẩn bị dữ liệu, subscription/client/timer cần dùng; đọc phần này trước để biết đối tượng giữ những trạng thái nào.
    def __init__(self):
        self.highwater = {}
        self.ended = OrderedDict()
        self.active = None
        self.reason = ''

    def retire(self, ident):
        self.ended[ident] = None
        self.ended.move_to_end(ident)
        while len(self.ended) > 128:
            self.ended.popitem(last=False)

    def stop(self, reason='manual_hold'):
        if self.active is not None:
            self.retire(self.active['id'])
        self.active = None
        self.reason = reason

    def expire(self, now):
        if self.active is not None and now-self.active['at'] > TIMEOUT:
            self.stop('manual_command_stale')

    # NHẬN YÊU CẦU: giải mã/kiểm tra dữ liệu đầu vào trước khi cập nhật trạng thái được giữ trong đối tượng.
    def receive(self, client, ident, sequence, linear, angular, now, stop=False):
        self.expire(now)
        if sequence <= self.highwater.get(client, 0):
            return False
        self.highwater[client] = sequence
        if stop:
            self.retire(ident)
            if self.active is not None and self.active['id'] == ident:
                self.stop()
            return True
        if ident in self.ended:
            raise ValueError('drive_ended')
        if self.active is not None:
            if self.active['id'] != ident or self.active['client'] != client:
                raise ValueError('manual_drive_busy')
            if (linear, angular) != (self.active['linear'], self.active['angular']):
                raise ValueError('release_before_direction_change')
        self.active = dict(id=ident, client=client, linear=linear, angular=angular, at=now)
        self.reason = ''
        return True

def preview(pose, linear, angular, horizon=.75):
    """Dải dự đoán ngắn để xin quyền, không tạo goal Nav2 giả."""
    x, y, yaw = pose
    points = [(x, y)]
    for _ in range(15):
        dt = horizon/15
        if abs(angular) < 1e-9:
            x += linear*math.cos(yaw)*dt
            y += linear*math.sin(yaw)*dt
        else:
            following = yaw+angular*dt
            x += linear/angular*(math.sin(following)-math.sin(yaw))
            y -= linear/angular*(math.cos(following)-math.cos(yaw))
            yaw = following
        points.append((x, y))
    return tuple(points)

def reserve_manual(coordinator, key, points, now, expires):
    """Thay cửa sổ quyền nguyên tử; không bỏ qua dải của xe Auto."""
    robot, topology = coordinator.robots[key], coordinator.map
    if (key in coordinator.routes or robot.active is not None
            or key in coordinator._spatial_paused
            or not all(coordinator._fresh(peer, now) for peer in coordinator.robots.values())):
        raise ValueError('traffic_settling')
    if any(not topology.navigation_segment_clear(a, b)
           for a, b in zip(points, points[1:])):
        raise ValueError('manual_static_blocked')
    if coordinator._spatial_blockers(key, points, now):
        raise ValueError('manual_traffic_blocked')
    reservations = getattr(coordinator, '_manual_paths', None)
    if reservations is None:
        reservations = coordinator._manual_paths = {}
    previous = reservations.get(key)
    if previous and previous['points'] != points:
        if not hasattr(coordinator, '_native_previous_paths'):
            coordinator._native_previous_paths = {}
        old = coordinator._native_previous_paths.setdefault(key, [])
        old.append((now+TIMEOUT, previous['points']))
        # Tối đa khoảng 4 ảnh trong 0,35s ở nhịp 10Hz; chặn bộ nhớ khi quá tải.
        coordinator._native_previous_paths[key] = old[-16:]
    reservations[key] = dict(points=points, expires=expires, baseline=robot.version)
    coordinator.spatial_paths[key] = points
    coordinator._operator_active.add(key)
    for section in coordinator._sections_for(points):
        coordinator.section_holders[section] = key

# 3. Liên kết nội bộ sau định nghĩa để tránh vòng import.
from warehouse_udp_bridge.factory.robot.state import TERMINAL
