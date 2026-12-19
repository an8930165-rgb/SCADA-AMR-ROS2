"""Ghép vòng điều hướng với kế hoạch, phản hồi action và quan sát đội robot."""

# CÁCH ĐỌC CHO NGƯỜI MỚI
# 1. Đọc lớp/hàm chính để biết đầu vào và trạng thái được lưu.
# 2. Đọc các callback/tick để theo dõi dữ liệu và quyết định.
# 3. Đọc nhánh chờ/lỗi cuối cùng; tọa độ dùng mét, góc ROS dùng radian.

# 1. Phụ thuộc và kiểu dữ liệu.
from warehouse_udp_bridge.factory.traffic.navigation.actions import NavigationActions
from warehouse_udp_bridge.factory.traffic.navigation.observation import NavigationObservation
import math
from warehouse_udp_bridge.factory.traffic.missions import FleetTraffic
from warehouse_udp_bridge.factory.traffic.recovery.escape import SpatialEscapeMixin
from warehouse_udp_bridge.factory.traffic.recovery.escape import SpatialRecoveryMixin

# 2. Luồng xử lý và các khối chức năng.
class SpatialFleetTraffic(NavigationActions, NavigationObservation, SpatialEscapeMixin, SpatialRecoveryMixin, FleetTraffic):
    'Adapter bất đồng bộ; nhận UDP không phải chờ planner hay robot dừng.'

    def _switch_tick(self, now):
        switch = self.switch
        if switch is None:
            return
        keys = switch['robots']
        if any(self.missions[key].fault for key in keys):
            # Kết quả không rõ vẫn giữ dừng; yêu cầu hủy hợp lệ không phải lỗi
            # của nhiệm vụ còn lại trong cặp tránh nhau.
            switch['failed'] = True
        switch_elapsed = switch.setdefault('budget', WaitBudget()).update(now)
        searching = (switch['kind'] in ('coordinated_yield', 'recovery_pending')
                     or switch.get('wall_replan', False))
        limit = self.map.spatial['recovery_wait_timeout'] if searching and switch.get(
            'stop_confirmed') else 12.
        if switch_elapsed > limit:
            switch['failed'] = True
        if switch['failed']:
            for key in keys:
                if not self.missions[key].cancel_requested and not self.missions[key].fault:
                    self._fault(key, 'no_safe_recovery')
            self.switch = None
            return
        if any(self.missions[key].handle is not None or self.missions[key].sending
               for key in keys):
            return
        canceled = tuple(key for key in keys if self.missions[key].cancel_requested)
        if canceled:
            # Không bỏ khóa của robot bị hủy chỉ dựa vào ACK. Coordinator chỉ
            # chuyển stopping -> idle sau một mẫu odom mới xác nhận đã dừng.
            if any(self.missions[key].record['state'] not in TERMINAL or
                   self.coordinator.robots[key].state != 'idle' or
                   not self.coordinator.robots[key].stopped or
                   not self.coordinator.status(key, now)['fresh'] for key in canceled):
                return
            keys = tuple(key for key in keys if key not in canceled)
            coordinated = switch['kind'] == 'coordinated_yield'
            if coordinated:
                self.coordinator._yield_waiters.clear()
                if len(keys) > 1:
                    # Vòng ba robot còn lại hai thành viên: tiếp tục quyết
                    # định chung, không gửi một replan đơn với hai robot.
                    group = self.yield_group
                    group.update(robots=keys, candidates=[k for k in group['candidates']
                                 if k in keys], candidate=0, mover=None, trimmed=False,
                                 search=None, phase='stopping',
                                 marks={k: group['marks'][k] for k in keys})
                else:
                    self.yield_group = None
            if not keys:
                self.switch = None
                return
            # Đường tránh đôi dựa trên giả định cả hai cùng di chuyển. Khi một
            # robot đứng lại, bỏ đề xuất cũ và xin Nav2 đường mới tới ĐÍCH GỐC
            # của robot còn lại; robot bị hủy vẫn là vật cản thật trong fleet.
            kind = ('coordinated_yield' if coordinated and len(keys) > 1 else
                    'coordinated_resume' if coordinated else 'replan')
            switch.update(robots=keys, kind=kind, routes=None, proposal=None)
            for key in keys:
                self.missions[key].record['reason'] = 'replanning'
        try:
            for key in keys:
                self.coordinator.clear_active_leg(key, now)
        except TrafficError:
            return
        switch['stop_confirmed'] = True
        if switch['kind'] == 'padding_escape':
            if self._start_padding_escape(keys[0], 'resume', now):
                self.switch = None
            return
        if switch['kind'] == 'coordinated_yield':
            self._yield_group_switch(now)
            return
        if switch['kind'] == 'traffic_hold':
            try:
                self._install_traffic_hold(keys[0], now)
                self.switch = None
            except TrafficError:
                switch['failed'] = True
            return
        if switch['kind'] == 'recovery_pending':
            # Chỉ tìm hốc sau khi Nav2 đã terminal VÀ odometry mới chứng
            # minh dừng. Dải/khóa cũ được giữ trong toàn bộ bước hủy này.
            key = keys[0]
            recovery = self._search_single_recovery(key, now)
            if recovery is None:
                return
            self.missions[key].yield_blockers = switch.get('recovery_blockers', ())
            switch.update(kind='yield', routes={key: recovery})
            self.gateway.get_logger().info(
                f'Traffic stopped recovery {key}: waitpoint={recovery.target}')
        if switch['routes'] is None:
            key = keys[0]
            if not self.missions[key].planning:
                self._plan(key, switch['kind'] if switch['kind'] in
                           ('resume_replan', 'coordinated_resume', 'parked_replan') else 'replan')
            return
        try:
            self.coordinator.replace_routes(
                switch['routes'], now,
                maneuver_id=(switch['proposal'] or {}).get('id', ''),
                kind='replan' if switch['kind'] in (
                    'resume_replan', 'coordinated_resume', 'parked_replan') else switch['kind'])
        except TrafficError:
            return
        for key, route in switch['routes'].items():
            still_yielding = switch['kind'] == 'replan' and self.missions[key].yielding
            self._install(key, route, yielding=switch['kind'] == 'yield' or still_yielding)
            if switch['kind'] == 'keep_right':
                self.missions[key].record['reason'] = 'passing_right'
        self._maneuver_cooldown = now + 3
        self.switch = None

    def _progress_stalled(self, robot_id, mission, status, now):
        """Đếm tiến gần đích/góc tốt nhất; dao động không gia hạn mãi một chặng."""
        if (not status['permitted'] or mission.handle is None or not mission.path_valid
                or mission.pending_result is not None or mission.switching):
            mission.progress_watch = None
            return False
        pose = self.contexts[robot_id]._state.pose.snapshot(('x', 'y', 'yaw'), now, .6)
        if pose['state'] != 'fresh':
            mission.progress_watch = None
            return False
        point = mission.route.points[mission.index]
        dx, dy = point[0] - pose['x'], point[1] - pose['y']
        distance = math.hypot(dx, dy)
        watch = mission.progress_watch
        if (watch is None or watch['serial'] != mission.serial or
                watch['index'] != mission.index):
            watch = dict(serial=mission.serial, index=mission.index, since=now,
                         distance_mark=distance, best_distance=distance, heading={})
            mission.progress_watch = watch
        watch['best_distance'] = min(watch['best_distance'], distance)
        # Odom mới và đang tiến chậm: 2 cm tiến gần đích là tiến triển thật.
        # Không lấy tổng quãng đường để tránh đi tới/lùi hoặc dao động gia hạn mãi.
        velocity_source = getattr(self.contexts[robot_id]._state, 'velocity', None)
        velocity = (velocity_source.snapshot(('linear', 'angular'), now, .6)
                    if velocity_source is not None else {})
        slow = (velocity.get('state') == 'fresh'
                and .001 < abs(velocity.get('linear', 0.)) < .02)
        progress_distance = .02 if slow else .05
        if watch['distance_mark'] - watch['best_distance'] >= progress_distance - 1e-9:
            watch['distance_mark'], watch['since'] = watch['best_distance'], now
            # Vị trí thật đã tiến: hướng tới chặng có thể đổi trên đường cong.
            watch['heading'] = {}
        phase = 'align' if distance <= .10 else 'approach'
        if phase == 'approach':
            desired = math.atan2(dy, dx)
        elif mission.index == len(mission.route.points) - 1:
            desired = navigation_target(mission)['yaw']
        else:
            following = mission.route.points[mission.index + 1]
            desired = math.atan2(following[1] - point[1], following[0] - point[0])
        error = abs(math.atan2(math.sin(desired - pose['yaw']),
                               math.cos(desired - pose['yaw'])))
        heading = watch['heading'].get(phase)
        if heading is None:
            # Đổi từ tiến tới điểm sang căn góc không tự xóa hạn chờ cũ.
            heading = dict(mark=error, best=error)
            watch['heading'][phase] = heading
        else:
            heading['best'] = min(heading['best'], error)
            if heading['mark'] - heading['best'] >= .10 - 1e-9:
                heading['mark'], watch['since'] = heading['best'], now
        return now - watch['since'] >= self.map.spatial['progress_timeout']

    def _can_run_prefix(self, key, mission):
        return True

    def _wait_at_departure(self, key, mission, now):
        return False

# 3. Liên kết nội bộ sau định nghĩa để tránh vòng import.
from warehouse_udp_bridge.factory.robot.state import TERMINAL
from warehouse_udp_bridge.factory.traffic.validation import TrafficError
from warehouse_udp_bridge.factory.traffic.recovery.detection import WaitBudget
from warehouse_udp_bridge.factory.traffic.missions import navigation_target
