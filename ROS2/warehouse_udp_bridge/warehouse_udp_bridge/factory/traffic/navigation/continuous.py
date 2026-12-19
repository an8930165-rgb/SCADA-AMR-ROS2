"""Các thao tác bám tuyến liên tục được luồng factory tái sử dụng."""

# CÁCH ĐỌC CHO NGƯỜI MỚI
# 1. Đọc lớp/hàm chính để biết đầu vào và trạng thái được lưu.
# 2. Đọc các callback/tick để theo dõi dữ liệu và quyết định.
# 3. Đọc nhánh chờ/lỗi cuối cùng; tọa độ dùng mét, góc ROS dùng radian.

# 1. Phụ thuộc và kiểu dữ liệu.
from rclpy.action import ActionServer
from rclpy.action import CancelResponse
from nav2_msgs.action import ComputePathToPose
from nav_msgs.msg import Path
from geometry_msgs.msg import PoseStamped
import math
import time
from warehouse_udp_bridge.factory.traffic.navigation.spatial import SpatialFleetTraffic

# 2. Luồng xử lý và các khối chức năng.
class ContinuousSpatialFleetTraffic(SpatialFleetTraffic):
    """Nav2 chỉ căn hướng ở đích thật; đỉnh polyline không còn là goal dừng."""

    continuous = True

    # KHỞI TẠO: chuẩn bị dữ liệu, subscription/client/timer cần dùng; đọc phần này trước để biết đối tượng giữ những trạng thái nào.
    def __init__(self, gateway, config, map_path):
        super().__init__(gateway, config, map_path)
        self.registered_servers, self.path_publishers = [], {}
        self.coordinator._continuous_waiting = set()
        for key, context in self.contexts.items():
            self.path_publishers[key] = context.create_publisher(
                Path, context._robot_namespace+'/plan', 1)
            self.registered_servers.append(ActionServer(
                context, ComputePathToPose,
                context._robot_namespace+'/compute_registered_path_to_pose',
                lambda handle, identity=key: self._registered_path(identity, handle),
                cancel_callback=lambda _: CancelResponse.ACCEPT))

    def destroy(self):
        for server in self.registered_servers:
            server.destroy()
        self.registered_servers.clear()

    def _install(self, robot_id, route, yielding=False):
        super()._install(robot_id, route, yielding)
        mission = self.missions[robot_id]
        mission.index = len(route.points)-1
        mission.arc_mark = 0.
        mission.boundary_wait_at = None
        if self.map.spatial.get('native_navigation'):
            # Chưa gửi NavigateToPose: không giữ một mẩu đường quá ngắn
            # rồi xuất phát vài cm, hủy goal và quay lại tìm hốc nhường.
            self.coordinator._continuous_waiting.add(robot_id)

    def _install_traffic_hold(self, key, now):
        # Hàm cha đã đợi terminal và mẫu odom dừng mới trước khi gọi tới đây.
        # Đánh dấu trước replace_routes/tick để không tái giữ một mẩu đường
        # quá ngắn rồi lại chặn robot được ưu tiên qua giao cắt.
        self.coordinator._continuous_waiting.add(key)
        super()._install_traffic_hold(key, now)

    def _send_leg(self, robot_id):
        mission = self.missions[robot_id]
        mission.index = len(mission.route.points)-1
        self.coordinator._continuous_waiting.discard(robot_id)
        # Không begin_leg khi continuous=True. Gate kiểm quyền rolling từng
        # nhịp; gửi goal cuối không có nghĩa là được cấp quyền toàn tuyến.
        super()._send_leg(robot_id)

    # YÊU CẦU ĐƯỜNG: nhận yêu cầu từ BT, kiểm tra và đăng ký quyền trước khi trả đường cho Nav2.
    def _registered_path(self, key, handle):
        result = ComputePathToPose.Result()
        context, mission = self.contexts[key], self.missions.get(key)
        try:
            if (mission is None or mission.route is None or mission.switching
                    or mission.cancel_requested or mission.fault or self.frozen
                    or mission.record['state'] in TERMINAL or handle.is_cancel_requested
                    or not (mission.sending or mission.handle is not None)):
                raise TrafficError('No owned continuous mission')
            request = handle.request.goal
            target = (request.pose.position.x, request.pose.position.y)
            if (request.header.frame_id != context._map_frame
                    or math.dist(target, mission.route.target) > 1e-6):
                raise TrafficError('Path request differs from the registered target')
            fresh, external = self._observe_fleet(time.monotonic())
            if not fresh or external:
                raise TrafficError('Fleet pose/clock is not fresh')
            self.coordinator.track_continuous_progress(key)
            robot = self.coordinator.robots[key]
            mark = self.coordinator.continuous_mark(key)
            projected = project_progress(mission.route.points, robot.pose,
                                         previous=max(0., mark['arc']-.03),
                                         maximum=mark['arc']+.05, step=.08)
            if projected is None or projected[0] > self.map.spatial['path_tolerance']:
                raise TrafficError('Robot left registered route')
            _, _, index, point = projected
            rows = []
            for row in (robot.pose, point, *mission.route.points[index+1:]):
                if not rows or math.dist(rows[-1], row) > 1e-8:
                    rows.append(row)
            if len(rows) == 1:
                rows.append(rows[0])
            # Tuyến đã kiểm lúc cài. Chỉ đoạn nối pose mới cần kiểm lại;
            # không lập một tuyến khác sau lưng coordinator.
            if getattr(mission, 'validated_route', None) is not mission.route:
                validate_path(self.map, mission.route.points)
                mission.validated_route = mission.route
            if not self.map.navigation_segment_clear(robot.pose, point):
                raise TrafficError('Unsafe connection to registered path')
            path = Path()
            path.header.frame_id = context._map_frame
            path.header.stamp = context.get_clock().now().to_msg()
            for i, row in enumerate(rows):
                pose = PoseStamped()
                pose.header = path.header
                pose.pose.position.x, pose.pose.position.y = row
                following = rows[min(i+1, len(rows)-1)]
                yaw = math.atan2(following[1]-row[1], following[0]-row[0])
                pose.pose.orientation.z = math.sin(yaw/2)
                pose.pose.orientation.w = math.cos(yaw/2)
                if i == len(rows)-1:
                    pose.pose.orientation = request.pose.orientation
                path.poses.append(pose)
            result.path = path
            context._sync_path_goal()
            if context._path_goal is not None:
                context._path.update(rows, context._path_goal)
            mission.path_valid = True
            self.path_publishers[key].publish(path)
            handle.succeed()
        except (TrafficError, ValueError, KeyError) as error:
            context.get_logger().warning('Không cấp path liên tục: '+str(error))
            if mission is not None:
                mission.path_valid = False
            if handle.is_cancel_requested:
                handle.canceled()
            else:
                handle.abort()
        return result

    def observe_path(self, context, points):
        # /plan không mang UUID/revision. Chỉ action server phía trên mới
        # xác nhận path_valid; topic cũ/ngoài bridge không được mở gate.
        return True

    def _observe_fleet(self, now):
        fresh, external = super()._observe_fleet(now)
        if fresh and not external:
            for key, mission in self.missions.items():
                if (mission.route is not None and not mission.switching
                        and mission.record['state'] not in TERMINAL):
                    self.coordinator.track_continuous_progress(key, now)
                    mission.completed_index = self.coordinator.robots[key].progress
        return fresh, external

    def _progress_stalled(self, key, mission, status, now):
        arc = self.coordinator.continuous_mark(key)['arc']
        if arc-getattr(mission, 'arc_mark', 0.) >= .02:
            # Đi quanh góc có thể tạm xa đích theo đường chim bay. Tiến dọc
            # tuyến là tiến triển; dao động tới/lùi không tăng arc tốt nhất.
            mission.arc_mark = arc
            mission.progress_watch = None
        return super()._progress_stalled(key, mission, status, now)

    def _can_run_prefix(self, key, mission):
        if self.map.spatial.get('same_direction', {}).get('enabled') and mission.handle is None:
            import time
            from warehouse_udp_bridge.factory.traffic.geometry import peers
            now = time.monotonic()
            if not hasattr(mission, 'flow_depart_until'):
                mission.flow_depart_until = now+.4
            following = any(row['role'] == 'follower' for row in peers(self.coordinator, key, now))
            if following and not hasattr(mission, 'flow_mask_until'):
                mission.flow_mask_until = now+1.5
            if now < max(mission.flow_depart_until, getattr(mission, 'flow_mask_until', 0.)):
                return False
        if (self.map.spatial.get('native_navigation') and mission.handle is None
                and not mission.sending):
            return self.coordinator.departure_ready(key)
        if not getattr(mission, 'traffic_held', False):
            return True
        robot = self.coordinator.robots[key]
        arc = self.coordinator.continuous_mark(key)['arc']
        limit = sum(math.dist(a, b) for a, b in zip(
            mission.route.points[:robot.authorized],
            mission.route.points[1:robot.authorized+1]))
        # Sau khi dừng ở biên, đợi quyền nới ra đủ 25 cm mới gửi lại goal.
        # Hysteresis so với mốc dừng 18 cm tránh vòng lặp gửi/hủy tại cùng chỗ.
        return not (robot.blockers and robot.authorized < len(mission.route.points)-1
                    and limit-arc < .25)

    def _first_path_pending(self, key, mission, now):
        return False

    # ĐIỀU PHỐI: chọn bước tiếp theo từ trạng thái hiện tại, các điều kiện dừng/chờ phải được xét trước khi cho đi.
    def _manage(self, now):
        if self.switch is None and getattr(self, 'yield_group', None) is None:
            for key, mission in self.missions.items():
                if (mission.route is None or mission.handle is None or mission.switching
                        or mission.fault or mission.cancel_requested
                        or self._first_path_pending(key, mission, now)):
                    continue
                robot = self.coordinator.robots[key]
                arc = self.coordinator.continuous_mark(key)['arc']
                limit = sum(math.dist(a, b) for a, b in zip(
                    mission.route.points[:robot.authorized],
                    mission.route.points[1:robot.authorized+1]))
                limited = (robot.authorized < len(mission.route.points)-1
                           and robot.blockers and limit-arc < .18)
                if limited:
                    began = getattr(mission, 'boundary_wait_at', None)
                    if began is None:
                        mission.boundary_wait_at = now
                    elif now-began >= self.map.spatial['traffic_hold_delay']:
                        # Hủy goal nội bộ có chứng minh dừng, giữ command SCADA.
                        # Có quyền lại thì tiếp tục cùng đích.
                        if self._begin_switch((key,), 'traffic_hold'):
                            return
                else:
                    mission.boundary_wait_at = None
        super()._manage(now)

# 3. Liên kết nội bộ sau định nghĩa để tránh vòng import.
from warehouse_udp_bridge.factory.robot.state import TERMINAL
from warehouse_udp_bridge.factory.traffic.validation import TrafficError
from warehouse_udp_bridge.factory.traffic.geometry import project_progress
from warehouse_udp_bridge.factory.traffic.validation import validate_path
