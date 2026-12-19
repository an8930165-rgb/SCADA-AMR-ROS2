"""Nhánh tương thích được tách khỏi luồng factory; giữ để phục hồi và đối chiếu hành vi cũ."""
# CÁCH ĐỌC: xem vai trò file ở trên, sau đó lần lượt đọc các khối bên dưới.
# Các hàm/lớp giữ nguyên thuật toán; chỉ đổi vị trí, gom chức năng và diễn giải.
# Đơn vị: tọa độ mét, góc ROS radian; UTC là giờ thực, /clock là giờ mô phỏng.

# 1. Thư viện nền dùng trong file này.
from rclpy.action import ActionClient
from rclpy.action import ActionServer
from rclpy.action import CancelResponse
from nav2_msgs.action import ComputePathToPose
from rclpy.task import Future
from rclpy.action import GoalResponse
import time


# ────────────────────────────────────────────────────────────────────────
# 2. Khối registered_path_proxy: Đầu action của BT luôn sẵn trong nav, không phụ thuộc thứ tự mở monitor.
# ────────────────────────────────────────────────────────────────────────
# LỚP RegisteredPathProxy: đọc __init__ để thấy dữ liệu giữ lại,
# rồi đọc các callback/tick để thấy dữ liệu được cập nhật và điều kiện cho phép hành động.
class RegisteredPathProxy:
    """Chuyển yêu cầu đến coordinator; không tự lập đường hoặc tự cấp quyền."""

    def __init__(self, node):
        self.node, self.busy = node, False
        self.client = ActionClient(node, ComputePathToPose, 'compute_registered_path_to_pose',
                                   callback_group=node.group)
        self.server = ActionServer(
            node, ComputePathToPose, 'compute_traffic_path_to_pose', self.execute,
            goal_callback=self.accept, cancel_callback=lambda _: CancelResponse.ACCEPT,
            callback_group=node.group)

    def accept(self, goal):
        if (self.busy or goal.goal.header.frame_id != self.node.map_frame
                or goal.planner_id not in ('', 'GridBased')):
            return GoalResponse.REJECT
        self.busy = True
        return GoalResponse.ACCEPT

    async def wait(self, future, handle, generation, deadline):
        completed = Future()

        def poll():
            if completed.done():
                return
            now = time.monotonic()
            if (handle.is_cancel_requested or generation != self.node.clock_generation
                    or self.node.clock_at is None or now-self.node.clock_at > .6):
                completed.set_exception(TrafficError('registered_path_canceled_or_clock_stale'))
            elif future.done():
                try:
                    completed.set_result(future.result())
                except Exception as error:
                    completed.set_exception(error)
            elif now >= deadline:
                completed.set_exception(TrafficError('registered_path_timeout'))
        timer = self.node.create_timer(.02, poll, clock=self.node.steady,
                                       callback_group=self.node.group)
        try:
            return await completed
        finally:
            timer.cancel()
            self.node.destroy_timer(timer)

    async def execute(self, handle):
        backend, pending = None, None
        result = ComputePathToPose.Result()
        try:
            if not self.client.server_is_ready():
                raise TrafficError('traffic_monitor_not_ready')
            # Planner native cần tối đa 3,5 s; proxy chừa thêm thời gian DDS.
            seconds = 5. if self.node.traffic.spatial.get('native_navigation') else 2.
            generation, deadline = self.node.clock_generation, time.monotonic()+seconds
            pending = self.client.send_goal_async(handle.request)
            backend = await self.wait(pending, handle, generation, deadline)
            if not backend.accepted:
                raise TrafficError('registered_path_rejected')
            answer = await self.wait(backend.get_result_async(), handle, generation, deadline)
            if answer.status != 4 or answer.result.path.header.frame_id != self.node.map_frame:
                raise TrafficError('registered_path_unavailable')
            result = answer.result
            handle.succeed()
        except Exception as error:
            # ACK có thể đến sau timeout. Hủy đúng handle được ACK muộn,
            # tránh để request cũ giữ tài nguyên dù BT đã chuyển sang phục hồi.
            def cancel_late(future):
                try:
                    late = future.result()
                    if late.accepted:
                        late.cancel_goal_async()
                except Exception:
                    pass
            if backend is not None and backend.accepted:
                backend.cancel_goal_async()
            elif pending is not None:
                pending.add_done_callback(cancel_late)
            self.node.get_logger().warning('Không nhận được tuyến coordinator: '+str(error))
            if handle.is_cancel_requested:
                handle.canceled()
            else:
                handle.abort()
        finally:
            self.busy = False
        return result

    def destroy(self):
        self.server.destroy()
        self.client.destroy()


# PHỤ THUỘC NỘI BỘ: nạp sau các định nghĩa để tránh vòng import giữa
# hình học, trạng thái và điều phối; import chỉ nạp một lần, không tạo thêm node.
from warehouse_udp_bridge.factory.traffic.validation import TrafficError
