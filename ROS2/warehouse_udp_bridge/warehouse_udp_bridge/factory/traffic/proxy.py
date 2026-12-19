"""Node action trung gian: BT yêu cầu đường → gateway tính/đăng ký → trả Path hoặc lỗi có hạn chờ."""

# CÁCH ĐỌC CHO NGƯỜI MỚI
# 1. Đọc lớp/hàm chính để biết đầu vào và trạng thái được lưu.
# 2. Đọc các callback/tick để theo dõi dữ liệu và quyết định.
# 3. Đọc nhánh chờ/lỗi cuối cùng; tọa độ dùng mét, góc ROS dùng radian.

# 1. Phụ thuộc và kiểu dữ liệu.
from rclpy.action import ActionClient
from rclpy.action import ActionServer
from rclpy.action import CancelResponse
from rclpy.clock import Clock
from rclpy.clock import ClockType
from nav2_msgs.action import ComputePathToPose
from rclpy.task import Future
from rclpy.action import GoalResponse
from rclpy.node import Node
from rclpy.callback_groups import ReentrantCallbackGroup
import rclpy
import time

# 2. Luồng xử lý và các khối chức năng.
class PermissionPathProxy(Node):
    """Proxy không xử lý hình học; gate/coordinator kiểm clock, TF và quyền."""

    # KHỞI TẠO: chuẩn bị dữ liệu, subscription/client/timer cần dùng; đọc phần này trước để biết đối tượng giữ những trạng thái nào.
    def __init__(self, namespace=None):
        super().__init__('traffic_path_proxy', namespace=namespace)
        self.map_frame = self.declare_parameter('map_frame', 'map').value
        self.group = ReentrantCallbackGroup()
        self.steady = Clock(clock_type=ClockType.STEADY_TIME)
        self.busy = False
        self.client = ActionClient(self, ComputePathToPose, 'compute_registered_path_to_pose',
                                   callback_group=self.group)
        self.server = ActionServer(
            self, ComputePathToPose, 'compute_traffic_path_to_pose', self.execute,
            goal_callback=self.accept, cancel_callback=lambda _: CancelResponse.ACCEPT,
            callback_group=self.group)

    def accept(self, goal):
        if (self.busy or goal.goal.header.frame_id != self.map_frame
                or goal.planner_id not in ('', 'GridBased')):
            return GoalResponse.REJECT
        self.busy = True
        return GoalResponse.ACCEPT

    async def wait(self, future, handle, deadline, heartbeat=None):
        done = Future()

        def poll():
            if done.done():
                return
            if handle.is_cancel_requested:
                done.set_exception(TrafficError('proxy_request_canceled'))
            elif future.done():
                try:
                    done.set_result(future.result())
                except Exception as error:
                    done.set_exception(error)
            elif ((deadline is not None and time.monotonic() >= deadline) or
                  (heartbeat is not None and time.monotonic()-heartbeat[0] >= 5.)):
                done.set_exception(TrafficError('coordinator_path_timeout'))
        timer = self.create_timer(.02, poll, clock=self.steady, callback_group=self.group)
        try:
            return await done
        finally:
            timer.cancel()
            self.destroy_timer(timer)

    async def execute(self, handle):
        result = ComputePathToPose.Result()
        backend = pending = None
        try:
            if not self.client.server_is_ready():
                raise TrafficError('traffic_monitor_not_ready')
            deadline = time.monotonic()+5.
            heartbeat = [time.monotonic()]
            def feedback(_message):
                heartbeat[0] = time.monotonic()
            pending = self.client.send_goal_async(handle.request, feedback_callback=feedback)
            backend = await self.wait(pending, handle, deadline)
            if not backend.accepted:
                raise TrafficError('coordinator_path_rejected')
            heartbeat[0] = time.monotonic()
            answer = await self.wait(backend.get_result_async(), handle, None, heartbeat)
            if (answer.status != 4 or answer.result.path.header.frame_id != self.map_frame
                    or not answer.result.path.poses):
                raise TrafficError('coordinator_path_unavailable')
            result = answer.result
            handle.succeed()
        except Exception as error:
            if backend is not None and backend.accepted:
                backend.cancel_goal_async()
            elif pending is not None:
                # Một ACK tới sau timeout vẫn phải hủy đúng UUID đó.
                def cancel_late(future):
                    try:
                        late = future.result()
                        if late.accepted:
                            late.cancel_goal_async()
                    except Exception:
                        pass
                pending.add_done_callback(cancel_late)
            if handle.is_cancel_requested:
                handle.canceled()
            else:
                self.get_logger().warning('Không nhận được path: '+str(error))
                handle.abort()
        finally:
            self.busy = False
        return result

    def destroy_node(self):
        self.server.destroy()
        self.client.destroy()
        return super().destroy_node()

def main(args=None):
    rclpy.init(args=args)
    node = PermissionPathProxy()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()

# 3. Liên kết nội bộ sau định nghĩa để tránh vòng import.
from warehouse_udp_bridge.factory.traffic.validation import TrafficError
