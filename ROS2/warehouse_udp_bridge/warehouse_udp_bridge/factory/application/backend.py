"""Khởi tạo ngữ cảnh robot và các backend; không chứa thuật toán hình học."""

# CÁCH ĐỌC CHO NGƯỜI MỚI
# 1. Đọc lớp/hàm chính để biết đầu vào và trạng thái được lưu.
# 2. Đọc các callback/tick để theo dõi dữ liệu và quyết định.
# 3. Đọc nhánh chờ/lỗi cuối cùng; tọa độ dùng mét, góc ROS dùng radian.

# 1. Phụ thuộc và kiểu dữ liệu.
from rclpy.clock import Clock
from rclpy.clock import ClockType
from rclpy.qos import DurabilityPolicy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rcl_interfaces.msg import ParameterDescriptor
from pathlib import Path
from rclpy.qos import QoSProfile
from rclpy.qos import ReliabilityPolicy
from rclpy.executors import SingleThreadedExecutor
from std_msgs.msg import String
import json
import rclpy
import re
import socket
import time
import traceback

# 2. Luồng xử lý và các khối chức năng.
class FleetExecutor(SingleThreadedExecutor):
    """Một luồng duy nhất: xen vòng dịch vụ giữa các callback ROS.

    Không chuyển journal/coordinator sang nhiều thread. Timer ROS có thể bị
    chậm dưới tải action; vòng dịch vụ này dùng monotonic và không phải chờ
    timer được executor chọn. Callback ROS vẫn được chạy giữa các lượt.
    """

    # KHỞI TẠO: chuẩn bị dữ liệu, subscription/client/timer cần dùng; đọc phần này trước để biết đối tượng giữ những trạng thái nào.
    def __init__(self, gateway):
        super().__init__(context=gateway.context)
        self.gateway = gateway
        self._next_health = self._next_poll = 0.
        # Chỉ thay cách lập lịch; không chạy hai bản của cùng một timer.
        gateway._timer.cancel()
        for context in gateway.contexts.values():
            for timer in context._monitor_timers:
                timer.cancel()

    def spin_once(self, timeout_sec=None):
        now = time.monotonic()
        if now >= self._next_health:
            self._next_health = now+.1
            for context in self.gateway.contexts.values():
                context._sample_pose()
                context._poll()
        if now >= self._next_poll:
            self._next_poll = now+.02
            self.gateway._poll()
        # Không ngủ vô hạn khi chưa có ROS callback: UDP/health vẫn cần chạy.
        timeout = .005 if timeout_sec is None or timeout_sec < 0 else min(timeout_sec, .005)
        super().spin_once(timeout_sec=timeout)

class UdpFleetNode(Node):
    """Keep one socket and one command/telemetry context per configured robot."""

    # Nhận danh sách robot từ launch và tạo context trước khi mở socket.
    # KHỞI TẠO: chuẩn bị dữ liệu, subscription/client/timer cần dùng; đọc phần này trước để biết đối tượng giữ những trạng thái nào.
    def __init__(self, *, separated=False):
        super().__init__('warehouse_traffic_service' if separated else 'warehouse_udp_fleet')
        self.contexts = {}
        self._socket = None
        self._timer = None
        self._last_warning = 0.
        self.traffic = None
        self.warehouse = None
        self.battery = None
        self.operator = None
        self.layout_agreement = None
        self._tf_receiver = None
        descriptor = ParameterDescriptor(read_only=True)
        try:
            self.declare_parameter('bind_host', '0.0.0.0', descriptor)
            self.declare_parameter('bind_port', 15000, descriptor)
            self.declare_parameter('robots_json', '[]', descriptor)
            self.declare_parameter('traffic_config', '', descriptor)
            self.declare_parameter('map_path', '', descriptor)
            self.declare_parameter('localization_source', 'amcl', descriptor)
            self.declare_parameter('layout_json', '', descriptor)
            self.declare_parameter('operations_config', '', descriptor)
            self.declare_parameter('battery_config', '', descriptor)
            self.declare_parameter('battery_stations', '', descriptor)
            self.declare_parameter('operations_store', str(
                Path.home()/'.local/state/warehouse_sim/operations'), descriptor)
            raw_layout = self.get_parameter('layout_json').value
            if raw_layout:
                self.layout_agreement = LayoutAgreement(raw_layout)
                qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                                 durability=DurabilityPolicy.TRANSIENT_LOCAL)
                self._layout_subscriptions = [self.create_subscription(
                    String, '/warehouse/'+source+'_layout',
                    lambda msg, key=source: self.layout_agreement.observe(key, msg.data), qos)
                    for source in ('sim', 'nav')]
            localization_source = self.get_parameter('localization_source').value
            if localization_source not in ('amcl', 'ground_truth'):
                raise ValueError('invalid localization_source')
            host = self.get_parameter('bind_host').value
            port = self.get_parameter('bind_port').value
            socket.inet_pton(socket.AF_INET, host)
            if type(port) is not int or not 1 <= port <= 65535:
                raise ValueError('bind_port must be an integer from 1 to 65535')
            # Launch đã đọc robots.yaml rồi chuyển id/namespace thành chuỗi robots_json cho node.
            robots = json.loads(self.get_parameter('robots_json').value)
            if not isinstance(robots, list) or not 1 <= len(robots) <= 32:
                raise ValueError('robots_json must contain 1..32 robot objects')
            catalog, namespaces = [], set()
            # Dữ liệu TF chung; chỉ lease, journal, action và pose snapshot
            # được giữ riêng trong mỗi context robot.
            self._tf_receiver = FleetTfReceiver(self.context)
            self._tf_buffer = self._tf_receiver
            for robot in robots:
                if not isinstance(robot, dict) or set(robot) != {'id', 'namespace'}:
                    raise ValueError('each robot requires exactly id and namespace')
                robot_id = robot['id']
                if (not isinstance(robot_id, str)
                        or re.fullmatch(r'[A-Za-z_][A-Za-z0-9_]{0,63}', robot_id) is None
                        or robot_id in self.contexts):
                    raise ValueError('invalid or duplicate robot ID')
                names = resolve_robot_interfaces(robot['namespace'])
                if not names['robot_namespace'] or names['robot_namespace'] in namespaces:
                    raise ValueError('fleet robots require unique non-root namespaces')
                namespaces.add(names['robot_namespace'])
                # Mỗi context giữ lease, journal và action riêng; chỉ lớp vận chuyển UDP dùng
                # chung.
                self.contexts[robot_id] = UdpMonitorNode(
                    robot_id=robot_id, robot_namespace=robot['namespace'], transport=False,
                    localization_source=localization_source, tf_buffer=self._tf_buffer)
                catalog.append(dict(id=robot_id, name='TurtleBot3 Burger',
                                    namespace=names['robot_namespace'],
                                    base_frame=names['base_frame'], enabled=True))
            self.router = FleetRouter(self.contexts, catalog)
            for context in self.contexts.values():
                context._fleet_catalog = catalog
                if self.layout_agreement is not None:
                    context._layout_info = self.layout_agreement.expected
                    context._layout_readiness = self.layout_agreement.readiness
            traffic_config = self.get_parameter('traffic_config').value
            if traffic_config:
                # traffic_config rỗng giữ chế độ cũ; có cấu hình thì bật giữ chỗ toàn tuyến.
                from warehouse_udp_bridge.factory.traffic.missions import FleetTraffic
                from warehouse_udp_bridge.factory.traffic.topology import TrafficMap
                topology = TrafficMap.load(traffic_config, self.get_parameter('map_path').value)
                implementation = FleetTraffic
                if topology.policy == 'spatial_horizon':
                    from warehouse_udp_bridge.factory.traffic.navigation.spatial import SpatialFleetTraffic
                    implementation = SpatialFleetTraffic
                    if topology.spatial.get('continuous_tracking'):
                        from warehouse_udp_bridge.factory.traffic.navigation.continuous import ContinuousSpatialFleetTraffic
                        implementation = ContinuousSpatialFleetTraffic
                        if topology.spatial.get('native_navigation'):
                            from warehouse_udp_bridge.factory.traffic.navigation.native import PermissionFleetTraffic
                            implementation = PermissionFleetTraffic
                            if topology.spatial.get('simple_traffic'):
                                from warehouse_udp_bridge.factory.traffic.planning import SimpleFactoryTraffic
                                implementation = SimpleFactoryTraffic
                self.traffic = implementation(self, traffic_config,
                                              self.get_parameter('map_path').value)
            operations = self.get_parameter('operations_config').value
            battery_path = self.get_parameter('battery_config').value
            if battery_path and not separated:
                if self.layout_agreement is None or self.layout_agreement.expected['layout_id'] != 'factory':
                    raise ValueError('Battery configuration requires factory layout')
                import yaml
                from warehouse_udp_bridge.factory.robot.charging import BatteryManager
                stations_path = self.get_parameter('battery_stations').value
                geometry = yaml.safe_load(Path(stations_path or
                    str(Path(battery_path).parent/'layout.yaml')).read_text())
                for pad in geometry['chargers']: pad['pose'][2] *= 3.141592653589793/180.
                self.battery = BatteryManager(self, battery_path, geometry)
            if operations and not separated:
                if self.traffic is None or self.layout_agreement is None:
                    raise ValueError('Warehouse automation requires layout and traffic')
                factory = self.layout_agreement.expected['layout_id'] == 'factory'
                if factory and not 3 <= len(self.contexts) <= 5:
                    raise ValueError('Factory automation requires 3..5 robots')
                if not factory and set(self.contexts) != {'robot_1', 'robot_2', 'robot_3'}:
                    raise ValueError('Regular warehouse automation requires three robots')
                if self.layout_agreement.expected['layout_id'] == 'factory':
                    from warehouse_udp_bridge.factory.production.runtime import FactoryRuntime
                    implementation = FactoryRuntime
                else:
                    from warehouse_udp_bridge.legacy.warehouse_runtime import WarehouseRuntime
                    implementation = WarehouseRuntime
                self.warehouse = implementation(
                    self, operations, self.get_parameter('operations_store').value)
                for context in self.contexts.values():
                    context._warehouse = self.warehouse
            if separated:
                from warehouse_udp_bridge.factory.application.runtime import RemoteFactoryView
                self.warehouse = RemoteFactoryView(self)
                for context in self.contexts.values():
                    context._warehouse = self.warehouse
            else:
                self._socket = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
                self._socket.bind((host, port))
                self._socket.setblocking(False)
            # Chỉ phát epoch quyền khi đã chiếm được cổng UDP. Một monitor
            # mở trùng rồi bind thất bại không được thay epoch của gate cũ.
            from warehouse_udp_bridge.factory.robot.manual import OperatorControl
            self.operator = OperatorControl(self, self.get_parameter('operations_store').value)
            self._steady_clock = Clock(clock_type=ClockType.STEADY_TIME)
            self._timer = self.create_timer(.02, self._poll, clock=self._steady_clock)
        except Exception:
            self.destroy_node()
            raise
        self.get_logger().info(f'UDP fleet listening on {host}:{port}; '
                               f'robots={list(self.contexts)}; UDP loss does not cancel Nav2')

    # Phục vụ UDP ở cả hai phía của lượt điều phối. Không thêm thread sửa
    # journal/quyền: lệnh vẫn được xử lý tuần tự trên chính executor này.
    # NHỊP PHỤC VỤ: nhận/xử lý công việc đang chờ; các điều kiện return giúp mỗi lượt có giới hạn.
    def _poll(self):
        self._service_udp(.0015)
        operator = getattr(self, 'operator', None)
        if operator is not None:
            operator.tick()
        if self.traffic is not None:
            try:
                self.traffic.tick()
            except Exception:
                # Lỗi điều phối không được giết socket của cả đội. Đóng băng
                # quyền mới; gate độc lập dừng khi permit cũ hết hạn 0,35 s.
                # Vẫn phục vụ ROS callback và UDP để giám sát/hủy lệnh.
                self.traffic.frozen = True
                if not getattr(self, '_traffic_fault', False):
                    self._traffic_fault = True
                    self.get_logger().error('Traffic fault: '+traceback.format_exc())
                if self.warehouse is not None:
                    self.warehouse.error = 'traffic_fault'
        if self.warehouse is not None:
            self.warehouse.tick()
        if operator is not None:
            operator.tick()
        self._service_udp(.0015)

    def _service_udp(self, budget):
        if self._socket is None:
            return  # Chế độ split: socket chỉ tồn tại trong tiến trình gateway.
        # Giới hạn cả thời gian xử lý, không chỉ số gói. Một burst trang
        # traffic không được giữ executor lâu làm đói odom/cancel/pose timer.
        deadline = time.monotonic()+budget
        for _ in range(32):
            try:
                data, sender = self._socket.recvfrom(MAX_PACKET_BYTES + 1)
            except BlockingIOError:
                return
            try:
                self._socket.sendto(self.router.dispatch(data), sender)
            except (ProtocolError, OSError) as error:
                now = time.monotonic()
                if now - self._last_warning >= 2:
                    self.get_logger().warning(f'Ignored UDP fleet datagram: {error}')
                    self._last_warning = now
            if time.monotonic() >= deadline:
                break

    # Dọn socket, timer và context do gateway sở hữu khi thoát.
    def destroy_node(self):
        """Release socket and all robot contexts without canceling robot goals."""
        if self._timer is not None:
            self._timer.cancel()
        if self._socket is not None:
            self._socket.close()
            self._socket = None
        if self.traffic is not None and hasattr(self.traffic, 'destroy'):
            self.traffic.destroy()
        for context in self.contexts.values():
            context.destroy_node()
        self.contexts.clear()
        if self._tf_receiver is not None:
            self._tf_receiver.close()
            self._tf_receiver = None
        return super().destroy_node()

def legacy_main(args=None):
    """Run every context in one executor; callbacks never wait on ROS futures."""
    rclpy.init(args=args)
    gateway = executor = None
    try:
        gateway = UdpFleetNode()
        if len(gateway.contexts) >= 5:
            pass
            executor = FleetExecutor(gateway)
        else:
            executor = SingleThreadedExecutor()
        executor.add_node(gateway)
        for context in gateway.contexts.values():
            executor.add_node(context)
        executor.spin()
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        if executor is not None:
            executor.shutdown()
        if gateway is not None:
            gateway.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()

def main(args=None):
    """Entry mặc định mới: gateway UDP nhẹ; monitor launch mở hai backend."""
    from warehouse_udp_bridge.factory.communication.runtime_link import gateway_main
    gateway_main(args)

# 3. Liên kết nội bộ sau định nghĩa để tránh vòng import.
from warehouse_udp_bridge.factory.robot.context import FleetTfReceiver
from warehouse_udp_bridge.factory.communication.protocol import LayoutAgreement
from warehouse_udp_bridge.factory.communication.protocol import MAX_PACKET_BYTES
from warehouse_udp_bridge.factory.communication.protocol import ProtocolError
from warehouse_udp_bridge.factory.robot.context import UdpMonitorNode
from warehouse_udp_bridge.factory.robot.navigation import resolve_robot_interfaces
from warehouse_udp_bridge.factory.communication.router import FleetRouter
