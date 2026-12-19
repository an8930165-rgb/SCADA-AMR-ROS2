"""Nhánh tương thích được tách khỏi luồng factory; giữ để phục hồi và đối chiếu hành vi cũ."""
# CÁCH ĐỌC: xem vai trò file ở trên, sau đó lần lượt đọc các khối bên dưới.
# Các hàm/lớp giữ nguyên thuật toán; chỉ đổi vị trí, gom chức năng và diễn giải.
# Đơn vị: tọa độ mét, góc ROS radian; UTC là giờ thực, /clock là giờ mô phỏng.

# 1. Thư viện nền dùng trong file này.
from rclpy.action import ActionClient
from rclpy.action import ActionServer
from tf2_ros import Buffer
from rclpy.action import CancelResponse
from rclpy.clock import ClockType
from nav2_msgs.action import ComputePathToPose
from rclpy.executors import ExternalShutdownException
from rclpy.task import Future
from nav2_msgs.srv import GetCostmap
from rclpy.action import GoalResponse
from rclpy.node import Node
from nav_msgs.msg import Path
from geometry_msgs.msg import PoseStamped
from rclpy.qos import QoSProfile
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.qos import ReliabilityPolicy
from std_msgs.msg import String
from concurrent.futures import ThreadPoolExecutor
from rclpy.time import Time
from tf2_ros import TransformListener
from rclpy.clock import Clock as clock_Clock
import json
import math
from rosgraph_msgs.msg import Clock as msg_Clock
import rclpy
import threading
import time


# ────────────────────────────────────────────────────────────────────────
# 2. Khối safe_path_server: Cổng lập đường Nav2: kiểm Smac, sửa snap và tìm đường dự phòng có giới hạn.
# ────────────────────────────────────────────────────────────────────────
# LỚP SafePathServer: đọc __init__ để thấy dữ liệu giữ lại,
# rồi đọc các callback/tick để thấy dữ liệu được cập nhật và điều kiện cho phép hành động.
class SafePathServer(Node):
    """Action an toàn riêng theo namespace; planner Nav2 gốc chạy phía sau."""
    def __init__(self):
        super().__init__('safe_path_server')
        for name, default in (('traffic_config', ''), ('map_path', ''),
                              ('base_frame', ''), ('map_frame', 'map')):
            self.declare_parameter(name, default)
        self.traffic = TrafficMap.load(
            self.get_parameter('traffic_config').value,
            self.get_parameter('map_path').value or None)
        self.search = SafeGridSearch(self.traffic)
        self.base_frame = self.get_parameter('base_frame').value
        self.map_frame = self.get_parameter('map_frame').value
        self.group = ReentrantCallbackGroup()
        self.backend = ActionClient(self, ComputePathToPose, 'compute_path_to_pose',
                                    callback_group=self.group)
        self.costmap = self.create_client(
            GetCostmap, 'global_costmap/get_costmap', callback_group=self.group)
        self.publisher = self.create_publisher(Path, 'plan', 1)
        self.diagnostics = self.create_publisher(String, 'safe_path_state', 10)
        self.buffer = Buffer()
        self.listener = TransformListener(self.buffer, self)
        self.clock_stamp = self.clock_at = None
        self.clock_generation = 0
        self.steady = clock_Clock(clock_type=ClockType.STEADY_TIME)
        self.clock_subscription = self.create_subscription(
            msg_Clock, '/clock', self._on_clock,
            QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT))
        self.busy = False
        self.request_deadline = math.inf
        self.worker = ThreadPoolExecutor(max_workers=1, thread_name_prefix="safe_grid")
        self.server = ActionServer(self, ComputePathToPose, 'compute_safe_path_to_pose',
                                   self.execute, goal_callback=self.accept,
                                   cancel_callback=lambda _: CancelResponse.ACCEPT,
                                   callback_group=self.group)

        # BT được kích hoạt trước monitor vẫn tìm thấy action này. Mode cũ
        # lấy tuyến đăng ký; native mode để coordinator gọi planner Nav2 và
        # cập nhật quyền trước khi trả đường mới. Proxy không tự cấp quyền.
        from warehouse_udp_bridge.legacy.registered_path_proxy import RegisteredPathProxy
        self.registered_proxy = (RegisteredPathProxy(self)
                                 if self.traffic.spatial.get('continuous_tracking') else None)

    def destroy_node(self):
        if getattr(self, 'registered_proxy', None) is not None:
            self.registered_proxy.destroy()
            self.registered_proxy = None
        return super().destroy_node()

    def _on_clock(self, message):
        stamp = message.clock.sec + message.clock.nanosec/1e9
        if self.clock_stamp is not None and stamp < self.clock_stamp:
            self.clock_generation += 1
            self.buffer.clear()
        if stamp != self.clock_stamp:
            self.clock_stamp, self.clock_at = stamp, time.monotonic()

    def accept(self, goal):
        # Không xếp hàng vô hạn nhiều yêu cầu cho cùng một robot. Nav2/bridge
        # sẽ nhận REJECTED và dùng cơ chế thử lại hữu hạn đang có.
        if self.busy or goal.goal.header.frame_id != self.map_frame:
            return GoalResponse.REJECT
        if goal.planner_id not in ('', 'GridBased'):
            return GoalResponse.REJECT
        self.busy = True
        return GoalResponse.ACCEPT

    async def wait(self, future, seconds, handle, generation):
        # Future + timer steady nhường executor cho TF/clock/cancel/service.
        # Không dùng sleep chặn vòng ROS hoặc để sim pause kéo dài timeout.
        completed = Future()
        deadline = min(time.monotonic() + seconds, self.request_deadline)

        def poll():
            if completed.done():
                return
            if handle.is_cancel_requested or generation != self.clock_generation:
                completed.set_exception(TrafficError('planning_canceled_or_clock_reset'))
            elif future.done():
                try:
                    completed.set_result(future.result())
                except Exception as error:
                    completed.set_exception(error)
            elif time.monotonic() >= deadline:
                completed.set_exception(TrafficError('planning_dependency_timeout'))
        timer = self.create_timer(.02, poll, clock=self.steady, callback_group=self.group)
        try:
            return await completed
        finally:
            timer.cancel()
            self.destroy_timer(timer)

    def start_pose(self, request):
        if request.use_start:
            if request.start.header.frame_id != self.map_frame:
                raise TrafficError('planner_wrong_start_frame')
            return request.start
        transform = self.buffer.lookup_transform(self.map_frame, self.base_frame, Time())
        stamp = transform.header.stamp.sec + transform.header.stamp.nanosec/1e9
        if self.clock_stamp is None or abs(self.clock_stamp-stamp) > .6:
            raise TrafficError('planner_start_tf_stale')
        pose = PoseStamped()
        pose.header = transform.header
        pose.pose.position.x = transform.transform.translation.x
        pose.pose.position.y = transform.transform.translation.y
        pose.pose.orientation = transform.transform.rotation
        return pose

    async def live_snapshot(self, handle, generation):
        snapshot = (await self.wait(self.costmap.call_async(GetCostmap.Request()),
                                    1., handle, generation)).map
        stamp = snapshot.header.stamp.sec + snapshot.header.stamp.nanosec/1e9
        if (snapshot.header.frame_id != self.map_frame or self.clock_stamp is None
                or abs(stamp-self.clock_stamp) > .6
                or time.monotonic()-self.clock_at > .6):
            raise TrafficError('live_costmap_or_clock_stale')
        info = snapshot.metadata
        q = info.origin.orientation
        yaw = math.atan2(2*(q.w*q.z+q.x*q.y), 1-2*(q.y*q.y+q.z*q.z))
        live = LiveCostmap(info.size_x, info.size_y, info.resolution,
                           (info.origin.position.x, info.origin.position.y, yaw),
                           list(snapshot.data))
        return live

    async def execute(self, handle):
        started, backend_handle = time.monotonic(), None
        self.request_deadline = started + 6.
        generation = self.clock_generation
        result = ComputePathToPose.Result()
        stop_search = threading.Event()
        try:
            if self.clock_at is None or time.monotonic()-self.clock_at > .6:
                raise TrafficError('simulation_clock_stale')
            request = handle.request
            pose = self.start_pose(request)
            start = (pose.pose.position.x, pose.pose.position.y)
            target = (request.goal.pose.position.x, request.goal.pose.position.y)
            points, backend_error = None, 'backend_unavailable'
            if self.backend.server_is_ready():
                pending = self.backend.send_goal_async(request)
                try:
                    backend_handle = await self.wait(pending, 2.5, handle, generation)
                    if backend_handle.accepted:
                        answer = await self.wait(backend_handle.get_result_async(), 2.5,
                                                 handle, generation)
                        if (answer.status == 4 and
                                answer.result.path.header.frame_id == self.map_frame):
                            points = [(p.pose.position.x, p.pose.position.y)
                                      for p in answer.result.path.poses]
                            backend_error = ''
                        else:
                            backend_error = 'backend_no_path_or_wrong_frame'
                    else:
                        backend_error = 'backend_rejected'
                except TrafficError:
                    # ACK đến muộn vẫn phải hủy đúng goal lập đường; không để
                    # một request cũ giữ planner bận sau khi proxy đã trả lỗi.
                    def cancel_late(future):
                        try:
                            late = future.result()
                            if late.accepted:
                                late.cancel_goal_async()
                        except Exception:
                            pass
                    if backend_handle is None:
                        pending.add_done_callback(cancel_late)
                    raise
            if not self.costmap.service_is_ready():
                raise TrafficError('live_costmap_not_ready')
            live = await self.live_snapshot(handle, generation)
            route = None
            if points is not None:
                try:
                    route = normalize_path(self.traffic, points, start, target)
                    validate_path(self.traffic, route.points, live)
                    if any(not preferred_clear(self.traffic, a, b, start, target)
                           for a, b in zip(route.points, route.points[1:])):
                        raise TrafficError('prefer_more_clearance_between_endpoints')
                except TrafficError as error:
                    backend_error = str(error)
                    route = None
            if route is None:
                self.get_logger().warning(
                    f'Đường Smac bị loại: start={start}, target={target}, '
                    f'reason={backend_error}; thử A* an toàn')
                # A* chạy trên worker để TF/clock/cancel vẫn được executor
                # nhận đều trong lúc tìm đường. Chỉ một worker cho mỗi robot.
                task = self.worker.submit(self.search.find_with_preference, live, start, target,
                                          canceled=stop_search.is_set)
                route = await self.wait(task, 3., handle, generation)
                # Robot khác có thể di chuyển trong lúc A* tìm đường. Kiểm
                # lại bằng snapshot mới, không dùng costmap cũ để trả đường.
                live = await self.live_snapshot(handle, generation)
                validate_path(self.traffic, route.points, live)
                self.get_logger().info(f'A* an toàn: target={target}, points={len(route.points)}')
            from warehouse_udp_bridge.factory.traffic.geometry import smooth_route
            route = smooth_route(self.traffic, route, live)
            if (handle.is_cancel_requested or generation != self.clock_generation
                    or self.clock_at is None or time.monotonic()-self.clock_at > .6):
                raise TrafficError('planning_canceled_or_clock_stale')
            path = Path()
            path.header.frame_id = self.map_frame
            path.header.stamp = self.get_clock().now().to_msg()
            for i, point in enumerate(route.points):
                p = PoseStamped()
                p.header = path.header
                p.pose.position.x, p.pose.position.y = point
                following = route.points[min(i+1, len(route.points)-1)]
                angle = math.atan2(following[1]-point[1], following[0]-point[0])
                p.pose.orientation.z, p.pose.orientation.w = math.sin(angle/2), math.cos(angle/2)
                if i == len(route.points)-1:
                    p.pose.orientation = request.goal.pose.orientation
                path.poses.append(p)
            # Chỉ phát /plan đã được kiểm. /plan_nav2 giữ đường gốc để chẩn đoán.
            result.path = path
            elapsed = time.monotonic()-started
            result.planning_time.sec = int(elapsed)
            result.planning_time.nanosec = int((elapsed-int(elapsed))*1e9)
            self.publisher.publish(path)
            handle.succeed()
        except Exception as error:
            if backend_handle is not None and backend_handle.accepted:
                backend_handle.cancel_goal_async()
            self.get_logger().warning(f'Không có đường an toàn: {error}')
            # Hai kênh DDS (action result/topic) không bảo đảm cùng thứ tự.
            # Bridge chỉ dùng mã khi đã nhận đúng UUID; thiếu mã vẫn giữ lỗi
            # planner_failed chung, tuyệt đối không lấy lỗi của request cũ.
            message = String()
            message.data = json.dumps(dict(goal_id=bytes(handle.goal_id.uuid).hex(),
                                           reason=planner_failure_reason(error)))
            self.diagnostics.publish(message)
            if handle.is_cancel_requested:
                handle.canceled()
            else:
                handle.abort()
        finally:
            stop_search.set()
            self.busy = False
        return result

def main(args=None):
    rclpy.init(args=args)
    node = None
    try:
        node = SafePathServer()
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        if node is not None:
            node.worker.shutdown(wait=True, cancel_futures=True)
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


# PHỤ THUỘC NỘI BỘ: nạp sau các định nghĩa để tránh vòng import giữa
# hình học, trạng thái và điều phối; import chỉ nạp một lần, không tạo thêm node.
from warehouse_udp_bridge.factory.traffic.validation import LiveCostmap
from warehouse_udp_bridge.factory.traffic.validation import SafeGridSearch
from warehouse_udp_bridge.factory.traffic.validation import TrafficError
from warehouse_udp_bridge.factory.traffic.topology import TrafficMap
from warehouse_udp_bridge.factory.traffic.validation import normalize_path
from warehouse_udp_bridge.factory.traffic.validation import planner_failure_reason
from warehouse_udp_bridge.factory.traffic.validation import preferred_clear
from warehouse_udp_bridge.factory.traffic.validation import validate_path
