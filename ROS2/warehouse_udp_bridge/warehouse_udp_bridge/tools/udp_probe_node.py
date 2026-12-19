"""A bounded UDP echo probe that does not depend on simulation time."""
# Bài thử kết nối tối giản: SCADA gửi PING, node trả PONG cùng request_id.
# Node không đọc cảm biến, không gọi Nav2 và không điều khiển chuyển động robot.

import socket
import time

import rclpy
from rcl_interfaces.msg import ParameterDescriptor
from rclpy.clock import Clock, ClockType
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node

from warehouse_udp_bridge.factory.communication.protocol import MAX_PACKET_BYTES
from warehouse_udp_bridge.factory.communication.protocol import Packet
from warehouse_udp_bridge.factory.communication.protocol import ProtocolError
from warehouse_udp_bridge.factory.communication.protocol import decode_packet
from warehouse_udp_bridge.factory.communication.protocol import encode_packet


# Lớp kế thừa Node để dùng tham số, logger và timer của ROS 2.
class UdpProbeNode(Node):
    """Reply to valid PING packets using the sender's exact IPv4 endpoint."""

    # Tạo socket IPv4 UDP và timer kiểm tra gói mỗi 0,02 giây.
    def __init__(self):
        super().__init__('warehouse_udp_probe')
        self._socket = None
        self._poll_timer = None
        self._last_warning = 0.0
        self._dropped_since_warning = 0
        self._last_success_log = 0.0
        self._replied_count = 0
        descriptor = ParameterDescriptor(read_only=True)
        self.declare_parameter('bind_host', '0.0.0.0', descriptor)
        self.declare_parameter('bind_port', 15000, descriptor)
        self.declare_parameter('robot_id', 'robot_1', descriptor)
        bind_host = self.get_parameter('bind_host').value
        bind_port = self.get_parameter('bind_port').value
        self._robot_id = self.get_parameter('robot_id').value
        try:
            if not isinstance(bind_host, str):
                raise ValueError('bind_host must be an IPv4 address')
            try:
                socket.inet_pton(socket.AF_INET, bind_host)
            except OSError as error:
                raise ValueError('bind_host must be an IPv4 address') from error
            if type(bind_port) is not int or not 1 <= bind_port <= 65535:
                raise ValueError('bind_port must be an integer from 1 to 65535')
            # Reuse packet validation so configured IDs obey the wire contract.
            encode_packet(Packet(1, 'ping', 'configuration_check', self._robot_id))
            self._socket = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
            # No SO_REUSEADDR: a second probe must fail instead of sharing traffic.
            self._socket.bind((bind_host, bind_port))
            # Không có gói thì recvfrom báo BlockingIOError ngay, tránh treo luồng ROS.
            self._socket.setblocking(False)
            self._steady_clock = Clock(clock_type=ClockType.STEADY_TIME)
            self._poll_timer = self.create_timer(
                0.02, self._poll, clock=self._steady_clock,
            )
        except Exception:
            self.destroy_node()
            raise
        self.get_logger().info(
            f'UDP probe listening on {bind_host}:{bind_port}; '
            f'robot_id={self._robot_id}; protocol=1; max_datagram=1024 bytes; '
            'steady clock (Gazebo and /clock are not required)'
        )

    # Gộp cảnh báo để nhiều gói lỗi không làm ngập màn hình terminal.
    def _warn_drop(self, message):
        self._dropped_since_warning += 1
        now = time.monotonic()
        if now - self._last_warning >= 2.0:
            self.get_logger().warning(
                f'{message}; dropped={self._dropped_since_warning} since last warning'
            )
            self._last_warning = now
            self._dropped_since_warning = 0

    # Nhận gói không chặn; kiểm tra hợp lệ rồi trả về đúng IP/cổng người gửi.
    def _poll(self):
        # A burst cannot indefinitely starve other ROS executor work or shutdown.
        for _ in range(32):
            if self._socket is None:
                return
            try:
                data, sender = self._socket.recvfrom(MAX_PACKET_BYTES + 1)
            except BlockingIOError:
                return
            except OSError as error:
                self._warn_drop(f'UDP receive error: {error}')
                return
            try:
                packet = decode_packet(
                    data, expected_type='ping', expected_robot_id=self._robot_id,
                )
            except ProtocolError as error:
                self._warn_drop(f'Dropped datagram from {sender[0]}:{sender[1]}: {error}')
                continue
            # Object Python -> chuỗi JSON -> byte UTF-8; UDP chỉ truyền byte, không truyền object.
            response = encode_packet(Packet(1, 'pong', packet.request_id, packet.robot_id))
            try:
                self._socket.sendto(response, sender)
            except OSError as error:
                self._warn_drop(f'UDP reply failed to {sender[0]}:{sender[1]}: {error}')
                continue
            self._replied_count += 1
            now = time.monotonic()
            if now - self._last_success_log >= 1.0:
                self.get_logger().info(
                    f'PING from {sender[0]}:{sender[1]} -> PONG; '
                    f'request_id={packet.request_id}; replied_total={self._replied_count}'
                )
                self._last_success_log = now

    # Đóng socket và hủy timer để lần chạy sau dùng lại được cổng UDP.
    def destroy_node(self):
        """Release the timer and socket on normal shutdown or initialization failure."""
        if self._poll_timer is not None:
            self._poll_timer.cancel()
            self._poll_timer = None
        if self._socket is not None:
            self._socket.close()
            self._socket = None
        return super().destroy_node()


# Khởi tạo ROS, spin để xử lý callback, rồi dọn tài nguyên khi Ctrl+C.
def main(args=None):
    rclpy.init(args=args)
    node = None
    try:
        node = UdpProbeNode()
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        if node is not None:
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
