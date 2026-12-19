"""Mỗi robot có một ngữ cảnh riêng; ngữ cảnh lấy TF/clock/odom, còn bộ nhận TF được dùng chung để giảm tải."""

# CÁCH ĐỌC CHO NGƯỜI MỚI
# 1. Đọc lớp/hàm chính để biết đầu vào và trạng thái được lưu.
# 2. Đọc các callback/tick để theo dõi dữ liệu và quyết định.
# 3. Đọc nhánh chờ/lỗi cuối cùng; tọa độ dùng mét, góc ROS dùng radian.

# 1. Phụ thuộc và kiểu dữ liệu.
from tf2_ros import Buffer
from rclpy.clock import ClockType
from rclpy.qos import DurabilityPolicy
from rclpy.duration import Duration
from rclpy.executors import ExternalShutdownException
from lifecycle_msgs.srv import GetState
from action_msgs.msg import GoalStatusArray
from rclpy.node import Node
from nav_msgs.msg import Odometry
from rclpy.parameter import Parameter
from rcl_interfaces.msg import ParameterDescriptor
from rclpy.qos import QoSProfile
from rclpy.qos import ReliabilityPolicy
from rclpy.executors import SingleThreadedExecutor
from lifecycle_msgs.msg import State
from tf2_msgs.msg import TFMessage
from rclpy.time import Time
from tf2_ros import TransformException
from tf2_ros import TransformListener
from rclpy.clock import Clock as clock_Clock
from rosgraph_msgs.msg import Clock as msg_Clock
from rclpy.qos import qos_profile_sensor_data
import rclpy
import socket
import threading
import time
from warehouse_udp_bridge.factory.robot.navigation import ControlAdapter

# 2. Luồng xử lý và các khối chức năng.
class UdpMonitorNode(ControlAdapter, Node):
    """Respond to bounded UDP requests while observing TF, odom and Nav2 status."""

    # Đọc cấu hình chỉ đọc, đăng ký nguồn ROS, tạo socket UDP không chặn và timer đồng hồ steady.
    # KHỞI TẠO: chuẩn bị dữ liệu, subscription/client/timer cần dùng; đọc phần này trước để biết đối tượng giữ những trạng thái nào.
    def __init__(self, *, robot_id=None, robot_namespace='', transport=True,
                 localization_source='amcl', tf_buffer=None):
        overrides = [Parameter('use_sim_time', value=True)]
        if robot_id is not None:
            overrides += [Parameter('robot_id', value=robot_id),
                          Parameter('robot_namespace', value=robot_namespace),
                          Parameter('localization_source', value=localization_source)]
        super().__init__('warehouse_udp_monitor' if transport else 'udp_' + robot_id,
                         parameter_overrides=overrides, use_global_arguments=transport)
        self._fleet_catalog = None
        self._socket = None
        self._monitor_timers = []
        self._pending = {}
        self._lifecycle_clients = {}
        self._last_warning = 0.0
        self._dropped_since_warning = 0
        self._next_lifecycle_query = 0.0
        descriptor = ParameterDescriptor(read_only=True)
        try:
            # Đọc namespace trước để tạo default đồng bộ; override endpoint cũ vẫn được ưu tiên.
            self.declare_parameter('robot_namespace', '', descriptor)
            self.declare_parameter('localization_source', 'amcl', descriptor)
            self._localization_source = self.get_parameter('localization_source').value
            names = resolve_robot_interfaces(self.get_parameter('robot_namespace').value,
                                             self._localization_source)
            self._robot_namespace = names['robot_namespace']
            self._ros_interfaces = names
            for name, value in (
                    ('bind_host', '0.0.0.0'), ('bind_port', 15000),
                    ('robot_id', 'robot_1')):
                self.declare_parameter(name, value, descriptor)
            for name, value in names.items():
                if name not in ('robot_namespace', 'lifecycle_services'):
                    self.declare_parameter(name, value, descriptor)
                    names[name] = self.get_parameter(name).value
                    if not isinstance(names[name], str) or not names[name]:
                        raise ValueError(name + ' must be a nonempty string')
            host = self.get_parameter('bind_host').value
            port = self.get_parameter('bind_port').value
            robot_id = self.get_parameter('robot_id').value
            self._base_frame = names['base_frame']
            self._map_frame = names['map_frame']
            if not isinstance(host, str):
                raise ValueError('bind_host must be an IPv4 address')
            socket.inet_pton(socket.AF_INET, host)
            if type(port) is not int or not 1 <= port <= 65535:
                raise ValueError('bind_port must be an integer from 1 to 65535')
            # UDP v1/v2 hiện thống nhất tọa độ ở frame map; namespace không đổi schema này.
            self._state = MonitorState(robot_id=robot_id, frame_id=self._map_frame,
                                       localization_source=self._localization_source)
            # Timer dùng thời gian steady thay vì sim_time để mạng và phát hiện stale còn chạy khi Gazebo tạm dừng.
            self._steady_clock = clock_Clock(clock_type=ClockType.STEADY_TIME)
            # Fleet có một luồng /tf chung: các context dùng chung history,
            # tránh xử lý ba lần mỗi bản tin. Monitor đơn vẫn tự sở hữu listener.
            self._tf_buffer = (tf_buffer if tf_buffer is not None
                               else Buffer(cache_time=Duration(seconds=10.0)))
            self._tf_listener = (TransformListener(self._tf_buffer, self)
                                 if tf_buffer is None else None)
            self._odom_subscription = self.create_subscription(
                Odometry, names['odom_topic'], self._on_odometry,
                qos_profile_sensor_data,
            )
            # Fleet đọc cùng clock với buffer TF; monitor đơn vẫn tự nhận /clock.
            self._shared_clock = callable(getattr(self._tf_buffer, 'clock_snapshot', None))
            self._pose_error = 'waiting_for_tf'
            self._clock_subscription = (None if self._shared_clock else self.create_subscription(
                msg_Clock, names['clock_topic'], self._on_clock,
                QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT)))
            self._status_subscription = self.create_subscription(
                GoalStatusArray, names['action_status_topic'],
                self._on_status,
                QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                           durability=DurabilityPolicy.TRANSIENT_LOCAL),
            )
            self._lifecycle_clients = {
                name: self.create_client(GetState, names['lifecycle_services'][name])
                for name in self._state.lifecycle_nodes
            }
            self._init_control()
            if transport:
                self._socket = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
                # Only the standalone monitor owns a socket; fleet contexts do not bind.
                # Chạy đơn robot mới mở cổng ở đây; transport=False để gateway fleet giữ socket
                # chung.
                self._socket.bind((host, port))
                self._socket.setblocking(False)
            self._monitor_timers.append(self.create_timer(
                0.02, self._poll, clock=self._steady_clock,
            ))
            self._monitor_timers.append(self.create_timer(
                0.1, self._sample_pose, clock=self._steady_clock,
            ))
        except Exception:
            self.destroy_node()
            raise
        self.get_logger().info(
            (f'UDP monitor listening on {host}:{port}; ' if transport
             else 'Fleet robot context (no UDP socket); ') + f'robot_id={robot_id}; '
            f'namespace={self._robot_namespace or "/"}; '
            f'pose={self._map_frame}->{self._base_frame}; v1 telemetry + v2 operator control; '
            'UDP loss does not cancel Nav2; health timers use steady time'
        )

    # Gộp cảnh báo trong cửa sổ 2 giây để gói lỗi hoặc mất nguồn không làm tràn log.
    def _warn_drop(self, message):
        self._dropped_since_warning += 1
        now = time.monotonic()
        if now - self._last_warning >= 2.0:
            self.get_logger().warning(
                f'{message}; warnings={self._dropped_since_warning} since last report'
            )
            self._last_warning = now
            self._dropped_since_warning = 0

    # Kiểm tra timestamp /clock; khi lùi, xóa TF/trạng thái cũ và hủy các truy vấn lifecycle đang chờ.
    # NHẬN CLOCK: cập nhật thời gian Gazebo và xử lý đổi phiên/quay ngược đồng hồ mô phỏng.
    def _on_clock(self, message):
        try:
            value = stamp_ns(message.clock.sec, message.clock.nanosec)
        except ValueError:
            self._warn_drop('Ignored malformed /clock stamp')
            return
        self._apply_clock(value)

    def _apply_clock(self, value, epoch=None):
        if self._state.observe_clock(value, epoch=epoch):
            if not getattr(self, '_shared_clock', False):
                self._tf_buffer.clear()
            self._control_epoch()
            self._cancel_pending()
            self._next_lifecycle_query = 0.0
            self.get_logger().info('Simulation clock epoch changed; new bridge_id='+self._state.bridge_id)

    # Tra TF map → base ở thời điểm chung mới nhất với timeout bằng 0 để callback không chặn executor.
    # LẤY POSE: đọc TF mới vào trạng thái robot; chưa có TF hợp lệ thì giữ trạng thái chưa sẵn sàng.
    def _sample_pose(self):
        try:
            if getattr(self, '_shared_clock', False):
                shared = self._tf_buffer.clock_snapshot()
                if shared['stamp'] is not None:
                    self._apply_clock(shared['stamp'], shared['epoch'])
                    self._state._clock_advanced_at = shared['advanced_at']
                if not shared['advancing']:
                    self._pose_error = ('tf_receiver_unavailable' if not shared['receiver_alive']
                                        else 'clock_missing_or_stale')
                    self._state.pose_unavailable()
                    return
            # Latest common time across map -> odom -> base. Never wait in a callback.
            transform = self._tf_buffer.lookup_transform(
                self._map_frame, self._base_frame, Time(), timeout=Duration(),
            )
            stamp = stamp_ns(transform.header.stamp.sec, transform.header.stamp.nanosec)
            # History cũ không được trở thành pose mới chỉ vì vừa lookup.
            # Dùng cùng giới hạn lệch thời gian mô phỏng với traffic_gate.
            clock = self._state._clock_stamp
            if clock is not None and abs(clock-stamp) > 500_000_000:
                self._pose_error = 'tf_clock_skew'
                self._state.pose_unavailable()
                return
            position = transform.transform.translation
            orientation = transform.transform.rotation
            yaw = yaw_from_quaternion(
                orientation.x, orientation.y, orientation.z, orientation.w,
            )
            self._state.observe_pose(stamp, position.x, position.y, yaw)
            self._pose_error = None
        except (TransformException, ValueError, OverflowError) as error:
            self._pose_error = type(error).__name__+': '+str(error)
            self._state.pose_unavailable()

    # Chỉ đọc vận tốc khi child_frame_id đúng thân robot; dữ liệu sai frame được đánh dấu stale.
    # NHẬN ODOM: ROS gọi khi có mẫu chuyển động mới; lưu timestamp để đánh giá độ mới riêng với vị trí.
    def _on_odometry(self, message):
        if message.child_frame_id != self._base_frame:
            self._state.velocity_unavailable()
            self._warn_drop('Ignored /odom: child_frame_id differs from base_frame')
            return
        try:
            stamp = stamp_ns(message.header.stamp.sec, message.header.stamp.nanosec)
            self._state.observe_velocity(
                stamp, message.twist.twist.linear.x, message.twist.twist.angular.z,
            )
        except (ValueError, OverflowError):
            self._state.velocity_unavailable()

    # Chuyển status array sang bộ ba trạng thái/stamp/UUID để lớp thuần Python chọn goal.
    # NHẬN ACTION STATUS: cập nhật trạng thái goal từ ROS; không suy ra thành công chỉ vì robot đang đứng yên.
    def _on_status(self, message):
        goals = []
        for goal in message.status_list:
            try:
                accepted = goal.goal_info.stamp
                identifier = bytes(goal.goal_info.goal_id.uuid).hex()
                goals.append((int(goal.status), stamp_ns(accepted.sec, accepted.nanosec),
                              identifier))
            except (ValueError, OverflowError):
                continue
        self._state.observe_goals(goals)
        self._on_control_status(message)

    # Gỡ request khỏi client và cancel future để không giữ truy vấn lifecycle cũ sau reset/shutdown.
    def _cancel_pending(self):
        for name, (future, _) in list(self._pending.items()):
            self._lifecycle_clients[name].remove_pending_request(future)
            future.cancel()
        self._pending.clear()

    # Kiểm tra future không chặn, chờ tối đa 2 giây và truy vấn mỗi giây.
    # Timeout/discovery muộn chỉ là chưa biết: không giả thành INACTIVE.
    def _poll_lifecycle(self):
        now = time.monotonic()
        # Không spin_until_future_complete trong callback: chặn executor sẽ ngăn chính response ROS được xử lý.
        # Futures are inspected in the executor; no spin_until_future_complete or wait.
        for name, (future, deadline) in list(self._pending.items()):
            if future.done():
                try:
                    active = future.result().current_state.id == State.PRIMARY_STATE_ACTIVE
                except Exception as error:
                    active = None
                    self._warn_drop(f'Lifecycle query failed for {name}: {error}')
                self._state.observe_lifecycle(name, active)
                del self._pending[name]
            elif now >= deadline:
                self._lifecycle_clients[name].remove_pending_request(future)
                future.cancel()
                self._state.observe_lifecycle(name, None)
                del self._pending[name]
        if now < self._next_lifecycle_query:
            return
        self._next_lifecycle_query = now + 1.0
        for name, client in self._lifecycle_clients.items():
            if name in self._pending:
                continue
            if not client.service_is_ready():
                self._state.observe_lifecycle(name, None)
                continue
            try:
                self._pending[name] = (client.call_async(GetState.Request()), now + 2.0)
            except Exception as error:
                self._state.observe_lifecycle(name, None)
                self._warn_drop(f'Could not query lifecycle for {name}: {error}')

    # Mỗi nhịp cập nhật sức khỏe/control rồi nhận tối đa 32 datagram để nguồn ROS không bị đói callback.
    # NHỊP PHỤC VỤ: nhận/xử lý công việc đang chờ; các điều kiện return giúp mỗi lượt có giới hạn.
    def _poll(self):
        self._poll_lifecycle()
        self._tick_control()
        # A burst cannot indefinitely starve TF/odom callbacks or shutdown.
        for _ in range(32):
            if self._socket is None:
                return
            try:
                # Đọc thêm 1 byte để nhận biết datagram vượt 1024 ngay cả khi socket cắt phần còn lại.
                data, sender = self._socket.recvfrom(MAX_PACKET_BYTES + 1)
            except BlockingIOError:
                return
            except OSError as error:
                self._warn_drop(f'UDP receive error: {error}')
                return
            try:
                self._socket.sendto(self.handle_datagram(data), sender)
            # Gói lỗi hoặc sendto thất bại chỉ ghi cảnh báo; vòng timer sau vẫn phục vụ yêu cầu khác.
            except (ProtocolError, OSError) as error:
                self._warn_drop(f'Ignored UDP packet/reply from {sender[0]}:{sender[1]}: {error}')

    # Điểm vào chung: chọn decoder v1/v2, xử lý trong context này rồi mã hóa phản hồi.
    def handle_datagram(self, data):
        """Validate and dispatch one request in this robot's isolated context."""
        fields = _decode_fields(data)
        if isinstance(fields, dict) and fields.get('version') == 2:
            try:
                request = decode_control(data, self._state.robot_id)
                return encode_control(self._handle_control(request))
            except ProtocolError as error:
                request_id = identifier(fields.get('request_id'))
                return encode_control(dict(
                    version=2, type='error', request_id=request_id,
                    robot_id=self._state.robot_id, bridge_id=self._state.bridge_id,
                    reason=str(error)[:64]))
        packet = decode_request(data, expected_robot_id=self._state.robot_id)
        if packet.type == 'ping':
            return encode_packet(Packet(1, 'pong', packet.request_id, packet.robot_id))
        telemetry = self._state.snapshot(packet.request_id)
        battery = getattr(self, '_battery_snapshot', None)
        if battery is not None: telemetry['battery'] = battery()
        return encode_telemetry(telemetry)

    # Giải phóng đúng timer/future/socket/action client của bridge khi thoát hoặc khởi tạo thất bại.
    def destroy_node(self):
        """Release only this bridge's timers, pending requests and UDP socket."""
        for timer in self._monitor_timers:
            timer.cancel()
        self._monitor_timers.clear()
        self._cancel_pending()
        if self._socket is not None:
            self._socket.close()
            self._socket = None
        if hasattr(self, '_nav_client'):
            self._nav_client.destroy()
        return super().destroy_node()

def main(args=None):
    rclpy.init(args=args)
    node = None
    try:
        node = UdpMonitorNode()
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        if node is not None:
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()

class FleetTfReceiver:
    """Một buffer và một clock cho cả đội, đọc bằng snapshot trong khóa ngắn.

    Chỉ luồng này xóa TF khi /clock đổi epoch. Context từng robot không được
    xóa lại buffer chung khi callback clock riêng của nó đến chậm hơn.
    """
    # KHỞI TẠO: chuẩn bị dữ liệu, subscription/client/timer cần dùng; đọc phần này trước để biết đối tượng giữ những trạng thái nào.
    def __init__(self, context):
        self.node = Node('warehouse_fleet_tf_receiver', context=context,
                         use_global_arguments=False)
        self.buffer = Buffer(cache_time=Duration(seconds=10.))
        self._lock = threading.RLock()
        self._static = {}
        self._clock = self._clock_at = self._tf_at = None
        self._epoch = 0
        self._closed = False
        self._heartbeat = time.monotonic()
        self._last_error = None
        self._recoveries = self._future_drops = 0
        dynamic = QoSProfile(depth=100, reliability=ReliabilityPolicy.RELIABLE)
        static = QoSProfile(depth=100, reliability=ReliabilityPolicy.RELIABLE,
                            durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self._subscriptions = [
            self.node.create_subscription(TFMessage, '/tf', self._dynamic, dynamic),
            self.node.create_subscription(TFMessage, '/tf_static', self._fixed, static),
            self.node.create_subscription(msg_Clock, '/clock', self._on_clock,
                QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT))]
        self.executor = SingleThreadedExecutor(context=context)
        self.executor.add_node(self.node)
        self.thread = threading.Thread(target=self._spin, name='fleet-tf-receiver', daemon=True)
        self.thread.start()

    def _spin(self):
        # Chỉ phục hồi executor của node nhận, không restart gateway hay phát lại goal.
        # Hữu hạn ba lần; hết lượt thì dữ liệu không hợp lệ và gate tiếp tục khóa.
        try:
            while not self._closed and self.node.context.ok():
                self._heartbeat = time.monotonic()
                try:
                    self.executor.spin_once(timeout_sec=.05)
                except ExternalShutdownException:
                    return
                except Exception as error:
                    self._last_error = type(error).__name__+': '+str(error)
                    self.node.get_logger().error('TF receiver: '+self._last_error)
                    if self._closed or self._recoveries >= 3:
                        return
                    self._recoveries += 1
                    old = self.executor
                    old.remove_node(self.node)
                    old.shutdown(timeout_sec=.5)
                    self.executor = SingleThreadedExecutor(context=self.node.context)
                    self.executor.add_node(self.node)
        finally:
            self._heartbeat = time.monotonic()

    def _dynamic(self, message):
        with self._lock:
            for transform in message.transforms:
                stamp = transform.header.stamp.sec*10**9+transform.header.stamp.nanosec
                if self._clock is not None and stamp > self._clock+1_000_000_000:
                    self._future_drops += 1
                    continue
                self.buffer.set_transform(transform, 'fleet_tf_receiver')
                self._tf_at = time.monotonic()

    def _fixed(self, message):
        with self._lock:
            for transform in message.transforms:
                self._static[transform.child_frame_id] = transform
                self.buffer.set_transform_static(transform, 'fleet_tf_receiver')

    # NHẬN CLOCK: cập nhật thời gian Gazebo và xử lý đổi phiên/quay ngược đồng hồ mô phỏng.
    def _on_clock(self, message):
        stamp = message.clock.sec*10**9+message.clock.nanosec
        with self._lock:
            if self._clock is None or stamp < self._clock:
                if self._clock is not None:
                    self._epoch += 1
                self.clear()
            if self._clock != stamp:
                self._clock_at = time.monotonic()
            self._clock = stamp

    def clock_snapshot(self, now=None):
        """Tuổi clock là lúc stamp thực sự tiến, không phải lúc main đọc lại."""
        now = time.monotonic() if now is None else now
        with self._lock:
            alive = self.thread.is_alive() and now-self._heartbeat <= 1.
            return dict(stamp=self._clock, epoch=self._epoch, advanced_at=self._clock_at,
                        advancing=alive and self._clock_at is not None and
                        now-self._clock_at <= .6, receiver_alive=alive)

    def health_snapshot(self, now=None):
        now = time.monotonic() if now is None else now
        with self._lock:
            return dict(self.clock_snapshot(now),
                        tf_age=None if self._tf_at is None else now-self._tf_at,
                        spin_age=now-self._heartbeat, last_error=self._last_error,
                        recoveries=self._recoveries, future_drops=self._future_drops)

    def clock_advancing(self, now=None):
        return self.clock_snapshot(now)['advancing']

    def lookup_transform(self, *args, **kwargs):
        timeout = kwargs.get('timeout')
        if timeout is not None and timeout.nanoseconds:
            raise ValueError('Fleet TF lookup must use timeout=0')
        with self._lock:
            if not self.thread.is_alive() or time.monotonic()-self._heartbeat > 1.:
                raise TransformException('tf_receiver_unavailable: '+str(self._last_error))
            return self.buffer.lookup_transform(*args, **kwargs)

    def clear(self):
        with self._lock:
            self.buffer.clear()
            for transform in self._static.values():
                self.buffer.set_transform_static(transform, 'fleet_tf_receiver')

    def close(self):
        if self._closed:
            return
        self._closed = True
        self.executor.wake()
        self.thread.join(timeout=5.)
        if self.thread.is_alive():
            raise RuntimeError('TF receiver did not stop; node retained')
        self.executor.shutdown(timeout_sec=1.)
        self.executor.remove_node(self.node)
        self.node.destroy_node()

# 3. Liên kết nội bộ sau định nghĩa để tránh vòng import.
from warehouse_udp_bridge.factory.communication.protocol import MAX_PACKET_BYTES
from warehouse_udp_bridge.factory.robot.state import MonitorState
from warehouse_udp_bridge.factory.communication.protocol import Packet
from warehouse_udp_bridge.factory.communication.protocol import ProtocolError
from warehouse_udp_bridge.factory.communication.protocol import _decode_fields
from warehouse_udp_bridge.factory.communication.protocol import decode_control
from warehouse_udp_bridge.factory.communication.protocol import decode_request
from warehouse_udp_bridge.factory.communication.protocol import encode_control
from warehouse_udp_bridge.factory.communication.protocol import encode_packet
from warehouse_udp_bridge.factory.robot.state import encode_telemetry
from warehouse_udp_bridge.factory.communication.protocol import identifier
from warehouse_udp_bridge.factory.robot.navigation import resolve_robot_interfaces
from warehouse_udp_bridge.factory.robot.state import stamp_ns
from warehouse_udp_bridge.factory.robot.state import yaw_from_quaternion
