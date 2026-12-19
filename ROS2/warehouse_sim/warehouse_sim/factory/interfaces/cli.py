"""Các lệnh kiểm tra và điều khiển ở terminal; không phải vòng điều phối Auto."""

# CÁCH ĐỌC CHO NGƯỜI MỚI
# 1. Đọc lớp/hàm chính để biết đầu vào và trạng thái được lưu.
# 2. Đọc các callback/tick để theo dõi dữ liệu và quyết định.
# 3. Đọc nhánh chờ/lỗi cuối cùng; tọa độ dùng mét, góc ROS dùng radian.

# 1. Phụ thuộc và kiểu dữ liệu.
from rclpy.action import ActionClient
from tf2_ros import Buffer
from action_msgs.srv import CancelGoal
from rosgraph_msgs.msg import Clock
from rclpy.qos import DurabilityPolicy
from rclpy.duration import Duration
from lifecycle_msgs.srv import GetState
from action_msgs.msg import GoalStatusArray
from sensor_msgs.msg import LaserScan
from gazebo_msgs.msg import ModelStates
from nav2_msgs.action import NavigateToPose
from rclpy.node import Node
from nav_msgs.msg import OccupancyGrid
from nav_msgs.msg import Odometry
from rclpy.parameter import Parameter
from geometry_msgs.msg import PoseWithCovarianceStamped
from rclpy.qos import QoSProfile
from rclpy.qos import ReliabilityPolicy
from lifecycle_msgs.msg import State
from rclpy.time import Time
from tf2_ros import TransformException
from tf2_ros import TransformListener
from unique_identifier_msgs.msg import UUID
import argparse
from datetime import datetime
import json
import math
from nav_msgs.msg import Path as msg_Path
from pathlib import Path as pathlib_Path
import rclpy
import socket
import time
from datetime import timezone
import uuid
import yaml

# 2. Luồng xử lý và các khối chức năng.
ACTIVE_STATUSES = (1, 2, 3)

def yaw_of(orientation):
    """Convert a ROS quaternion to planar yaw in radians."""
    return math.atan2(2 * (orientation.w * orientation.z + orientation.x * orientation.y),
                      1 - 2 * (orientation.y ** 2 + orientation.z ** 2))

def pose_values(pose):
    """Return planar position and heading from a ROS pose."""
    return {'x': pose.position.x, 'y': pose.position.y, 'yaw': yaw_of(pose.orientation)}

def free_goal(grid, x, y, radius):
    """Require every occupancy cell intersecting the clearance disk to be free."""
    orientation = grid.info.origin.orientation
    origin = grid.info.origin.position
    geometry = (x, y, radius, grid.info.resolution, origin.x, origin.y,
                orientation.x, orientation.y, orientation.z, orientation.w)
    if (not all(math.isfinite(value) for value in geometry) or radius <= 0 or
            grid.info.resolution <= 0 or grid.info.width <= 0 or grid.info.height <= 0 or
            len(grid.data) != grid.info.width * grid.info.height or
            abs(sum(value * value for value in geometry[-4:]) - 1) > 0.001):
        return False
    # Đưa tọa độ map về gốc/chiều ảnh OccupancyGrid trước khi tính chỉ số hàng/cột.
    angle = yaw_of(grid.info.origin.orientation)
    dx, dy = x - grid.info.origin.position.x, y - grid.info.origin.position.y
    mx = math.cos(angle) * dx + math.sin(angle) * dy
    my = -math.sin(angle) * dx + math.cos(angle) * dy
    resolution = grid.info.resolution
    if resolution <= 0 or not all(math.isfinite(v) for v in (x, y, radius)):
        return False
    if (mx - radius < 0 or my - radius < 0 or
            mx + radius >= grid.info.width * resolution or
            my + radius >= grid.info.height * resolution):
        return False
    for row in range(math.floor((my - radius) / resolution),
                     math.floor((my + radius) / resolution) + 1):
        for column in range(math.floor((mx - radius) / resolution),
                            math.floor((mx + radius) / resolution) + 1):
            cx = max(column * resolution - mx, 0, mx - (column + 1) * resolution)
            cy = max(row * resolution - my, 0, my - (row + 1) * resolution)
            if cx * cx + cy * cy <= radius * radius:
                if grid.data[row * grid.info.width + column] != 0:
                    return False
    return True

def canonical_goal_uuid(value):
    """Normalize an exact UUID while rejecting the cancel-all sentinel."""
    if not isinstance(value, str):
        raise ValueError('Goal UUID must be a string')
    identifier = uuid.UUID(value)
    if identifier.int == 0:
        raise ValueError('The all-zero UUID would cancel all goals and is not accepted')
    return identifier.hex

class FleetControl(Node):
    """Observe ROS sources and send commands only to explicitly selected robot endpoints."""

    # use_sim_time làm timestamp ROS theo Gazebo; timeout vẫn dùng đồng hồ thực monotonic.
    # KHỞI TẠO: chuẩn bị dữ liệu, subscription/client/timer cần dùng; đọc phần này trước để biết đối tượng giữ những trạng thái nào.
    def __init__(self, runtime):
        super().__init__('warehouse_fleet_control_' + uuid.uuid4().hex[:8],
                         parameter_overrides=[Parameter('use_sim_time', value=True)])
        self.runtime = runtime
        local = runtime['fleet'].get('localization', {'source': 'amcl'})
        self.localization_source = local['source']
        self.localization_node = ('amcl' if local['source'] == 'amcl'
                                  else 'ground_truth_localizer')
        self.robots = {item['robot']['id']: item for item in runtime['robots']}
        self.odom, self.scans, self.amcl, self.paths, self.statuses = {}, {}, {}, {}, {}
        self.truth = {}
        self.grid = None
        self.clock_stamp = None
        self.clock_advanced_at = None
        self.clock_samples = []
        self.odom_samples = {key: [] for key in self.robots}
        self.command_samples = {key: [] for key in self.robots}
        self.truth_samples = []
        self.pending_goals = {}
        # TF buffer ghép map -> odom -> base_footprint thành pose robot trên bản đồ.
        self.buffer = Buffer(cache_time=Duration(seconds=10))
        self.listener = TransformListener(self.buffer, self)
        # BEST_EFFORT hợp cảm biến; TRANSIENT_LOCAL nhận lại map/status đã giữ khi mới tham gia.
        sensor_qos = QoSProfile(depth=5, reliability=ReliabilityPolicy.BEST_EFFORT)
        retained = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.create_subscription(Clock, '/clock', self._receive_clock, sensor_qos)
        self.create_subscription(OccupancyGrid, '/map', self._map, retained)
        self.create_subscription(ModelStates, '/warehouse_ground_truth/model_states',
                                 self._truth, sensor_qos)
        self.initial_publishers, self.actions, self.states = {}, {}, {}
        # Lambda chốt key=robot_id ở mỗi vòng lặp, tránh callback tất cả ghi vào robot cuối.
        for robot_id, item in self.robots.items():
            prefix = '/' + item['robot']['namespace']
            self.create_subscription(
                Odometry, prefix + '/odom',
                lambda msg, key=robot_id: self._odom(key, msg), sensor_qos)
            self.create_subscription(
                LaserScan, prefix + '/scan',
                lambda msg, key=robot_id: self.scans.update({key: (time.monotonic(), msg)}),
                sensor_qos)
            self.create_subscription(
                PoseWithCovarianceStamped, prefix + (
                    '/amcl_pose' if self.localization_source == 'amcl' else '/localization_pose'),
                lambda msg, key=robot_id: self.amcl.update({key: (time.monotonic(), msg)}), 10)
            self.create_subscription(
                msg_Path, prefix + '/plan',
                lambda msg, key=robot_id: self.paths.update({key: (time.monotonic(), msg)}), 10)
            self.create_subscription(
                GoalStatusArray, prefix + '/navigate_to_pose/_action/status',
                lambda msg, key=robot_id: self.statuses.update({key: msg}), retained)
            # initialpose là topic cho AMCL; navigate_to_pose là action điều hướng có kết quả.
            self.initial_publishers[robot_id] = self.create_publisher(
                PoseWithCovarianceStamped, prefix + '/initialpose', 10)
            self.actions[robot_id] = ActionClient(self, NavigateToPose,
                                                  prefix + '/navigate_to_pose')
            # GetState hỏi lifecycle node đã active chưa; có process chưa có nghĩa đã sẵn sàng.
            for name in (self.localization_node, 'controller_server', 'planner_server',
                         'bt_navigator', 'collision_monitor'):
                self.states[(robot_id, name)] = {
                    'client': self.create_client(GetState, prefix + '/' + name + '/get_state'),
                    'future': None, 'active': False, 'observed_at': None, 'queried_at': 0,
                }

    # Ghi cả thời gian mô phỏng và lúc nó vừa tiến lên để phát hiện Gazebo đang tạm dừng.
    def _receive_clock(self, message):
        value = message.clock.sec + message.clock.nanosec * 1e-9
        now = time.monotonic()
        if value != self.clock_stamp:
            self.clock_advanced_at = now
        self.clock_stamp = value
        self.clock_samples.append((now, value))

    # Lưu OccupancyGrid mới nhất phục vụ kiểm tra đích và điều kiện sẵn sàng.
    def _map(self, message):
        self.grid = message

    # Giữ thêm lịch sử vận tốc: một mẫu tốc độ thấp chưa đủ chứng minh robot đã dừng.
    def _odom(self, robot_id, message):
        now = time.monotonic()
        self.odom[robot_id] = (now, message)
        self.odom_samples[robot_id].append(
            (now, message.twist.twist.linear.x, message.twist.twist.angular.z))

    # Ground truth là vị trí Gazebo dùng để kiểm chứng; có thể không có nếu không bật plugin.
    def _truth(self, message):
        now = time.monotonic()
        for name, pose in zip(message.name, message.pose):
            self.truth[name] = (now, pose_values(pose))
        relevant = {key: self.truth[item['robot']['gazebo_entity']][1]
                    for key, item in self.robots.items()
                    if item['robot']['gazebo_entity'] in self.truth}
        if relevant:
            self.truth_samples.append((now, relevant))

    # call_async trả Future; vòng poll xử lý kết quả mà vẫn tiếp tục nhận cảm biến/action.
    def poll(self, seconds=0.05):
        """Spin once and update asynchronous lifecycle observations using wall time."""
        now = time.monotonic()
        for query in self.states.values():
            future = query['future']
            if future is not None:
                if future.done():
                    query['active'] = (future.exception() is None and
                                       future.result().current_state.id ==
                                       State.PRIMARY_STATE_ACTIVE)
                    query['observed_at'] = now
                    query['future'] = None
                # Hủy truy vấn quá hạn rồi hỏi lại; không dùng trạng thái active cũ mãi mãi.
                elif now - query['queried_at'] > 2:
                    query['client'].remove_pending_request(future)
                    future.cancel()
                    query['future'] = None
                    query['active'] = False
            if query['future'] is None and now - query['queried_at'] > 1:
                if query['client'].service_is_ready():
                    query['future'] = query['client'].call_async(GetState.Request())
                    query['queried_at'] = now
        rclpy.spin_once(self, timeout_sec=seconds)

    # Chờ một điều kiện nhưng vẫn spin node; monotonic không bị ảnh hưởng khi /clock đứng yên.
    def wait(self, condition, seconds, description):
        """Wait with a steady deadline and continue processing sensor/action callbacks."""
        deadline = time.monotonic() + seconds
        while not condition():
            self.poll()
            if time.monotonic() > deadline:
                raise RuntimeError('Timeout: ' + description)
        return True

    # Status có thể còn lưu goal cũ; chỉ bỏ trạng thái cũ nếu có kết quả cuối đúng UUID mình gửi.
    def active_goals(self, robot_id):
        """Reconcile stale active statuses only with this robot's exact owned terminal result."""
        message = self.statuses.get(robot_id)
        if message is None:
            return []
        active = []
        for item in message.status_list:
            if item.status not in ACTIVE_STATUSES:
                continue
            goal_id = bytes(item.goal_info.goal_id.uuid).hex()
            record = self.pending_goals.get(goal_id)
            if (record is not None and record.get('robot_id') == robot_id and
                    record.get('goal_id') == goal_id):
                future = record.get('future')
                try:
                    if (future is not None and future.done() and future.exception() is None and
                            future.result().status in (4, 5, 6)):
                        continue
                except Exception:
                    pass
            active.append(goal_id)
        return active

    # Không thấy UUID trả None (chưa biết), không tự xem là đã thành công hoặc đã hủy.
    def goal_status(self, robot_id, goal_id):
        """Return the observed status of one UUID, preserving unknown as None."""
        message = self.statuses.get(robot_id)
        if message is not None:
            for item in message.status_list:
                if bytes(item.goal_info.goal_id.uuid).hex() == goal_id:
                    return int(item.status)
        return None

    # Hỏi TF đến base đúng tiền tố của robot; thiếu chuỗi TF thì trả None thay vì tạo tọa độ giả.
    def pose(self, robot_id):
        """Read the latest connected map-to-robot transform without blocking."""
        try:
            frame = self.robots[robot_id]['robot']['projected']['frames']['base_footprint']
            transform = self.buffer.lookup_transform('map', frame, Time(), timeout=Duration())
            translation, rotation = transform.transform.translation, transform.transform.rotation
            return {'x': translation.x, 'y': translation.y, 'yaw': yaw_of(rotation),
                    'stamp': transform.header.stamp.sec +
                    transform.header.stamp.nanosec * 1e-9}
        except TransformException:
            return None

    # Chỉ cho thao tác khi clock tiến, cảm biến mới/đúng frame và các lifecycle cần thiết active.
    def source_ready(self, robot_id, navigation=True):
        """Require advancing clock, matching fresh sensors and active lifecycle sources."""
        now = time.monotonic()
        if self.clock_advanced_at is None or now - self.clock_advanced_at > 1:
            return False
        item = self.robots[robot_id]['robot']
        for samples, frame in ((self.odom, item['projected']['frames']['odom']),
                               (self.scans, item['projected']['frames']['base_scan'])):
            sample = samples.get(robot_id)
            if sample is None or now - sample[0] > 2 or sample[1].header.frame_id != frame:
                return False
            # Kiểm tra cả tuổi theo lúc nhận thực và timestamp mô phỏng để loại dữ liệu bị giữ cũ.
            stamp = sample[1].header.stamp
            source_age = self.clock_stamp - stamp.sec - stamp.nanosec * 1e-9
            if source_age > 2 or source_age < -0.5:
                return False
        if self.odom[robot_id][1].child_frame_id != item['projected']['frames']['base_footprint']:
            return False
        required = (self.localization_node, 'controller_server', 'planner_server', 'bt_navigator',
                    'collision_monitor') if navigation else (self.localization_node,)
        for name in required:
            observed = self.states[(robot_id, name)]
            if (not observed['active'] or observed['observed_at'] is None or
                    now - observed['observed_at'] > 3):
                return False
        if navigation:
            pose = self.pose(robot_id)
            if (pose is None or self.grid is None or
                    not -0.6 <= self.clock_stamp - pose['stamp'] <= 2 or
                    not self.actions[robot_id].server_is_ready()):
                return False
        return True

    # Yêu cầu cả khoảng quan sát gần nhất đều chậm, với odom vẫn được cập nhật.
    def stopped(self, robot_id, seconds=0.4):
        """Require fresh odometry and a whole observed interval of low velocity."""
        now = time.monotonic()
        sample = self.odom.get(robot_id)
        if sample is None or now - sample[0] > 1:
            return False
        recent = [entry for entry in self.odom_samples[robot_id] if entry[0] >= now - seconds]
        return bool(recent and recent[0][0] <= now - seconds + 0.12 and
                    all(abs(entry[1]) <= 0.015 and abs(entry[2]) <= 0.03 for entry in recent))

    # Đây là 2D Pose Estimate: đặt niềm tin vị trí cho AMCL, không dịch chuyển robot trong Gazebo.
    def initialize(self, robot_id, pose, timeout=60):
        """Initialize AMCL, or verify automatic ground-truth readiness without changing pose."""
        if self.localization_source == 'ground_truth':
            # Ground truth đã có vị trí thật: initialize chỉ xác nhận, không đổi pose.
            self.wait(lambda: self.source_ready(robot_id) and
                      self.pose(robot_id) is not None, timeout, 'ground truth ready ' + robot_id)
            return self.pose(robot_id)
        publisher = self.initial_publishers[robot_id]
        self.wait(lambda: self.source_ready(robot_id, navigation=False) and
                  self.stopped(robot_id) and publisher.get_subscription_count() > 0,
                  timeout, 'AMCL/sensors/stopped robot ' + robot_id)
        if self.active_goals(robot_id):
            raise RuntimeError(robot_id + ' has an active navigation goal')
        # Hàm này đặt pose đã biết của robot đang dừng trong mô phỏng. Độ
        # lệch chuẩn 5 cm/0,05 rad tránh rải hạt rộng 50 cm quanh spawn đã
        # biết, làm robot lệch sang mép kệ. Covariance là bình phương độ lệch.
        # RViz và 2D Pose Estimate từ SCADA có cấu hình riêng, không qua hàm này.
        message = PoseWithCovarianceStamped()
        message.header.frame_id = 'map'
        message.header.stamp = self.get_clock().now().to_msg()
        message.pose.pose.position.x = float(pose['x'])
        message.pose.pose.position.y = float(pose['y'])
        message.pose.pose.orientation.z = math.sin(pose['yaw'] / 2)
        message.pose.pose.orientation.w = math.cos(pose['yaw'] / 2)
        message.pose.covariance[0] = message.pose.covariance[7] = 0.05 ** 2
        message.pose.covariance[35] = 0.05 ** 2
        sent = time.monotonic()
        publisher.publish(message)

        # Phải có phản hồi AMCL sau lần gửi này và TF gần pose yêu cầu; gửi topic chưa đủ là xong.
        def confirmed():
            amcl = self.amcl.get(robot_id)
            observed = self.pose(robot_id)
            return bool(amcl is not None and amcl[0] >= sent and observed is not None and
                        amcl[1].header.frame_id == 'map' and
                        (amcl[1].header.stamp.sec, amcl[1].header.stamp.nanosec) >=
                        (message.header.stamp.sec, message.header.stamp.nanosec) and
                        observed['stamp'] >= self.clock_stamp - 2 and
                        math.hypot(observed['x'] - pose['x'], observed['y'] - pose['y']) < 0.35 and
                        abs(math.atan2(math.sin(observed['yaw'] - pose['yaw']),
                                       math.cos(observed['yaw'] - pose['yaw']))) < 0.35)
        self.wait(confirmed, timeout, 'new AMCL pose and connected TF for ' + robot_id)
        return self.pose(robot_id)

    # Đợi sẵn sàng/dừng, kiểm tra đích free rồi gửi goal mới; không chen ngang chuyến đang chạy.
    def begin_goal(self, robot_id, x, y, yaw=0, timeout=60):
        """Send a non-preempting goal to this robot's NavigateToPose action server."""
        self.wait(lambda: self.source_ready(robot_id) and self.stopped(robot_id),
                  timeout, 'ready navigation for ' + robot_id)
        if self.active_goals(robot_id):
            raise RuntimeError(robot_id + ' already has an active navigation goal')
        clearance = self.runtime['fleet']['spawn_clearance_radius']
        if not free_goal(self.grid, x, y, clearance):
            raise RuntimeError('Goal clearance disk touches occupied/unknown/outside map cells')
        goal = NavigateToPose.Goal()
        goal.pose.header.frame_id = 'map'
        goal.pose.header.stamp = self.get_clock().now().to_msg()
        goal.pose.pose.position.x, goal.pose.pose.position.y = float(x), float(y)
        goal.pose.pose.orientation.z = math.sin(yaw / 2)
        goal.pose.pose.orientation.w = math.cos(yaw / 2)
        feedback = []
        sent = time.monotonic()
        # Tạo UUID trước lúc gửi để vẫn truy được chuyến nếu ACK chậm hoặc thao tác bị ngắt.
        goal_id = uuid.uuid4()
        record = {'robot_id': robot_id, 'goal_id': goal_id.hex,
                  'feedback': feedback, 'sent_at': sent,
                  'target': {'x': x, 'y': y, 'yaw': yaw}}
        self.pending_goals[goal_id.hex] = record
        future = self.actions[robot_id].send_goal_async(
            goal, feedback_callback=lambda value: feedback.append(
                {'wall_time': time.monotonic(), 'distance_remaining':
                 value.feedback.distance_remaining}), goal_uuid=UUID(uuid=list(goal_id.bytes)))
        # ACK chỉ báo Nav2 nhận goal; kết quả đến đích nằm trong get_result_async riêng.
        record['ack_future'] = future
        self.wait(future.done, 15, 'goal acknowledgement for ' + robot_id)
        handle = future.result()
        if not handle.accepted:
            del self.pending_goals[goal_id.hex]
            raise RuntimeError('Nav2 rejected goal for ' + robot_id)
        record.update(handle=handle, future=handle.get_result_async())
        return record

    # Chờ trạng thái kết thúc thực tế và kèm pose quan sát để báo cáo nghiệm thu.
    def finish_goal(self, record, timeout=150):
        """Wait for the actual terminal action result rather than goal acceptance."""
        self.wait(record['future'].done, timeout, 'navigation result for ' + record['robot_id'])
        result = record['future'].result()
        return {'robot_id': record['robot_id'], 'goal_id': record['goal_id'],
                'status': int(result.status), 'target': record['target'],
                'feedback_count': len(record['feedback']),
                'observed_pose': self.pose(record['robot_id']),
                'elapsed_seconds': time.monotonic() - record['sent_at']}

    # Handle thuộc một goal đã được chấp nhận; kiểm UUID lại trước khi gửi yêu cầu hủy.
    def cancel_handle(self, record):
        """Cancel only the exact accepted goal owned by this local action client."""
        goal_id = canonical_goal_uuid(record['goal_id'])
        handle_id = bytes(record['handle'].goal_id.uuid).hex()
        if goal_id != canonical_goal_uuid(handle_id):
            raise ValueError('The accepted goal handle does not match this exact UUID')
        if record['future'].done():
            result = self.finish_goal(record, timeout=20)
            result.update(self._confirm_terminal_stop(
                record['robot_id'], goal_id, result['status'], 20))
            return result
        future = record['handle'].cancel_goal_async()
        self.wait(future.done, 10, 'exact goal cancellation')
        response = future.result()
        # Robot có thể đến đích cùng lúc bấm hủy; đọc kết quả cuối thay vì khẳng định đã hủy.
        if (response.return_code != 0 or goal_id not in
                [bytes(item.goal_id.uuid).hex() for item in response.goals_canceling]):
            self.wait(lambda: record['future'].done() or
                      self.goal_status(record['robot_id'], goal_id) in (4, 5, 6),
                      20, 'terminal result after exact cancellation race')
            if record['future'].done():
                result = self.finish_goal(record, timeout=20)
            else:
                result = {'status': self.goal_status(record['robot_id'], goal_id)}
            result.update(self._confirm_terminal_stop(
                record['robot_id'], goal_id, result['status'], 20))
            return result
        result = self.finish_goal(record, timeout=20)
        result.update(self._confirm_terminal_stop(
            record['robot_id'], goal_id, result['status'], 20))
        return result

    # Một action kết thúc chưa chứng minh thân robot dừng; vẫn cần odom mới với vận tốc thấp.
    def _confirm_terminal_stop(self, robot_id, goal_id, status, timeout):
        """Report exact terminal state only after fresh stopped odometry is observed."""
        if status not in (4, 5, 6):
            raise RuntimeError('Nav2 did not confirm a terminal state for this UUID')
        self.wait(lambda: self.stopped(robot_id), timeout, 'terminal goal and stopped odometry')
        outcome = {'robot_id': robot_id, 'goal_id': goal_id, 'status': status,
                   'canceled': status == 5}
        if status != 5:
            outcome['outcome'] = 'already_terminal'
        return outcome

    # Hủy UUID cụ thể trên đúng namespace; hỗ trợ dọn goal do phiên công cụ trước gửi.
    def cancel_uuid(self, robot_id, goal_id, timeout=30):
        """Cancel a specified UUID on one selected robot, never all goals."""
        goal_id = canonical_goal_uuid(goal_id)
        identifier = uuid.UUID(goal_id)
        self.wait(lambda: self.goal_status(robot_id, goal_id) in ACTIVE_STATUSES + (4, 5, 6),
                  timeout, 'observed exact goal UUID')
        status = self.goal_status(robot_id, goal_id)
        if status in (4, 5, 6):
            return self._confirm_terminal_stop(robot_id, goal_id, status, timeout)
        endpoint = self.robots[robot_id]['robot']['projected']['actions']['navigate_to_pose']
        client = self.create_client(CancelGoal, endpoint + '/_action/cancel_goal')
        self.wait(client.service_is_ready, timeout, 'CancelGoal service')
        # Không gửi UUID rỗng và không gọi hủy tất cả robot/chuyến.
        request = CancelGoal.Request()
        request.goal_info.goal_id.uuid = list(identifier.bytes)
        future = client.call_async(request)
        self.wait(future.done, timeout, 'CancelGoal response')
        accepted = future.result()
        if (accepted.return_code != 0 or goal_id not in
                [bytes(item.goal_id.uuid).hex() for item in accepted.goals_canceling]):
            self.wait(lambda: self.goal_status(robot_id, goal_id) in (4, 5, 6),
                      timeout, 'terminal status after exact cancellation race')
        else:
            self.wait(lambda: self.goal_status(robot_id, goal_id) in (4, 5, 6),
                      timeout, 'terminal status after accepted cancellation')
        return self._confirm_terminal_stop(
            robot_id, identifier.hex, self.goal_status(robot_id, goal_id), timeout)

    # Chế độ status chỉ quan sát; trả tuổi dữ liệu để người đọc biết trạng thái có còn mới không.
    def snapshot(self):
        """Describe fresh sources and lifecycle state without sending robot commands."""
        now = time.monotonic()
        return {'clock': self.clock_stamp,
                'clock_age': None if self.clock_advanced_at is None else (
                    now - self.clock_advanced_at),
                'robots': {key: {
                    'namespace': item['robot']['namespace'],
                    'ready': self.source_ready(key), 'stopped': self.stopped(key),
                    'pose': self.pose(key), 'active_goals': self.active_goals(key),
                    'odom_age': None if key not in self.odom else now - self.odom[key][0],
                } for key, item in self.robots.items()}}

    # Nếu lỗi/ngắt lệnh, chỉ dọn UUID do node này gửi; không đụng chuyến thuộc client khác.
    # ACK chưa về vẫn phải đối chiếu UUID, vì Nav2 có thể đã bắt đầu chạy.
    def cleanup_owned_goals(self):
        """Reconcile or cancel only UUIDs submitted by this observer, including pending ACKs."""
        outcomes = []
        for goal_id, record in self.pending_goals.items():
            try:
                goal_id = canonical_goal_uuid(goal_id)
                if goal_id != canonical_goal_uuid(record['goal_id']):
                    raise ValueError('Pending goal record does not match its exact UUID')
                if record.get('future') is not None and record['future'].done():
                    outcomes.append(self.finish_goal(record, 1))
                    continue
                if record.get('handle') is not None:
                    outcomes.append(self.cancel_handle(record))
                    continue
                acknowledgement = record.get('ack_future')
                self.wait(lambda: (acknowledgement is not None and acknowledgement.done()) or
                          self.goal_status(record['robot_id'], goal_id) is not None,
                          10, 'reconcile pending goal UUID ' + goal_id)
                if acknowledgement is not None and acknowledgement.done():
                    handle = acknowledgement.result()
                    if not handle.accepted:
                        outcomes.append({'robot_id': record['robot_id'], 'goal_id': goal_id,
                                         'accepted': False, 'outcome': 'rejected'})
                        continue
                    record.update(handle=handle, future=handle.get_result_async())
                    outcomes.append(self.cancel_handle(record))
                    continue
                status = self.goal_status(record['robot_id'], goal_id)
                if status in (4, 5, 6):
                    outcomes.append({'robot_id': record['robot_id'], 'goal_id': goal_id,
                                     'status': status})
                else:
                    outcomes.append(self.cancel_uuid(record['robot_id'], goal_id, 15))
            except Exception as error:
                outcomes.append({'robot_id': record['robot_id'], 'goal_id': goal_id,
                                 'outcome': 'unknown', 'error': str(error)})
        return outcomes

def _finite(value):
    result = float(value)
    if not math.isfinite(result):
        raise argparse.ArgumentTypeError('Must be a finite number')
    return result

def fleet_control_main(arguments=None):
    """Run explicit local ROS commands; UDP bridge ownership/lease policy is unchanged."""
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('mode', choices=['initialize', 'status', 'goal', 'cancel'])
    parser.add_argument('--robot-count', choices=['3', '4', '5'], help='Factory active fleet size')
    parser.add_argument('--config')
    parser.add_argument('--layout', choices=['current', 'regular', 'factory'], default='factory')
    parser.add_argument('--robot', help='Enabled robot ID; required for goal/cancel')
    parser.add_argument('--x', type=_finite)
    parser.add_argument('--y', type=_finite)
    parser.add_argument('--yaw', type=_finite, default=0)
    parser.add_argument('--goal-id')
    parser.add_argument('--timeout', type=_finite, default=150)
    parser.add_argument('--output', type=pathlib_Path)
    args = parser.parse_args(arguments)
    if args.timeout <= 0:
        parser.error('--timeout must be positive')
    if args.mode in ('goal', 'cancel') and not args.robot:
        parser.error('--robot is required for goal/cancel')
    if args.mode == 'goal' and (args.x is None or args.y is None):
        parser.error('goal requires --x and --y')
    if args.mode == 'cancel' and not args.goal_id:
        parser.error('cancel requires --goal-id')
    if args.mode == 'initialize' and (
            (args.x is None) != (args.y is None) or
            (args.x is not None and not args.robot) or
            (args.x is None and args.yaw != 0)):
        parser.error('Explicit initial coordinates require --robot, --x and --y')
    # Chỉ khởi động ROS sau khi cú pháp lệnh hợp lệ để nhập sai không tạo kết nối thừa.
    if args.layout:
        from warehouse_sim.factory.configuration.loader import select
        args.config = select(package_root(), args.layout, args.config or '')[0]
    rclpy.init(args=[])
    node = None
    active = None
    exit_code = 1
    report = {'utc': datetime.now(timezone.utc).isoformat(), 'mode': args.mode}
    try:
        runtime = load_fleet_runtime_config(args.config, robot_ids=[args.robot] if (
            args.robot) else None, robot_count=args.robot_count)
        node = FleetControl(runtime)
        # Không nhập tọa độ thì lấy spawn của từng robot; người dùng phải bảo đảm pose đó còn đúng.
        if args.mode == 'initialize':
            if runtime['fleet']['localization']['source'] == 'ground_truth' and args.x is not None:
                raise ValueError('Ground truth initializes automatically; '
                                 'explicit pose is unsupported')
            report['poses'] = {}
            for key, item in node.robots.items():
                pose = item['robot']['map_spawn'] if args.x is None else {
                    'x': args.x, 'y': args.y, 'yaw': args.yaw}
                report['poses'][key] = node.initialize(key, pose, args.timeout)
            node.wait(lambda: all(node.source_ready(key) for key in node.robots),
                      args.timeout, 'all selected Nav2 stacks active')
        elif args.mode == 'status':
            deadline = time.monotonic() + min(args.timeout, 5)
            while time.monotonic() < deadline:
                node.poll()
            report['snapshot'] = node.snapshot()
        elif args.mode == 'goal':
            active = node.begin_goal(args.robot, args.x, args.y, args.yaw, args.timeout)
            print('Accepted ' + args.robot + ' goal UUID ' + active['goal_id'], flush=True)
            report['navigation'] = node.finish_goal(active, args.timeout)
            if report['navigation']['status'] != 4:
                raise RuntimeError('Navigation did not succeed')
        else:
            report['cancellation'] = node.cancel_uuid(args.robot, args.goal_id, args.timeout)
        report['ok'] = True
        exit_code = 0
    # Lỗi hoặc Ctrl+C vẫn cố hủy goal mình sở hữu.
    # Nếu chưa xác nhận được kết quả thì báo chưa biết, không giả định đã hủy thành công.
    except (Exception, KeyboardInterrupt) as exc:
        report.update(ok=False, error=str(exc) or 'Interrupted')
        if node is not None:
            report['cleanup'] = node.cleanup_owned_goals()
    finally:
        if node is not None:
            node.destroy_node()
        rclpy.shutdown()
    # Báo cáo JSON có thể lưu ra --output để đối chiếu sau khi chạy thử.
    encoded = json.dumps(report, ensure_ascii=False, indent=2) + '\n'
    if args.output:
        args.output.parent.mkdir(parents=True, exist_ok=True)
        args.output.write_text(encoded, encoding='utf-8')
    print(encoded, end='')
    return exit_code

def exchange(sock, endpoint, robot_id, client_id, kind, **fields):
    """Retry cùng request_id; command_id/seq chống thực hiện trùng tại gateway."""
    request = dict(version=2, type=kind, robot_id=robot_id,
                   client_id=client_id, request_id=uuid.uuid4().hex, **fields)
    payload = json.dumps(request, separators=(',', ':')).encode()
    if len(payload) > 1024:
        raise ValueError('Gói tin vượt 1024 byte')
    deadline = time.monotonic()+5.
    while time.monotonic() < deadline:
        sock.sendto(payload, endpoint)
        try:
            raw, sender = sock.recvfrom(1025)
        except socket.timeout:
            continue
        if sender != endpoint or len(raw) > 1024:
            continue
        reply = json.loads(raw)
        if reply.get('request_id') == request['request_id'] and reply.get('robot_id') == robot_id:
            return reply
    raise TimeoutError('Không nhận được phản hồi UDP từ '+str(endpoint))

def factory_control_main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--robot-id', choices=['robot_1', 'robot_2', 'robot_3', 'robot_4', 'robot_5'], default='robot_1')
    parser.add_argument('--point', help='Ví dụ IN_02, OUT_05, Q03 hoặc S1')
    parser.add_argument('--list', action='store_true', help='Chỉ liệt kê tọa độ, không gửi UDP')
    parser.add_argument('--host', default='127.0.0.1')
    parser.add_argument('--port', type=int, default=15000)
    parser.add_argument('--wait', action='store_true', help='Theo dõi kết quả tối đa 300 giây')
    args = parser.parse_args()
    root = package_root()
    poses = points(yaml.safe_load((root/'factory/config/layout.yaml').read_text()))
    if args.list:
        print('Điểm       X (m)   Y (m)  Góc (độ)')
        for name, (x, y, yaw) in poses.items():
            print(f'{name:8} {x:7.2f} {y:7.2f} {yaw:7.1f}')
        return
    if args.point not in poses:
        parser.error('--point cần có tên hợp lệ; dùng --list để xem')
    client_id = uuid.uuid4().hex
    expected = select(root, 'factory')[2]
    endpoint = (socket.gethostbyname(args.host), args.port)
    with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as sock:
        sock.settimeout(.25)

        # TRUY VẤN: tạo phản hồi cho SCADA từ trạng thái hiện có; đây không phải yêu cầu cho robot di chuyển.
        def query(kind, **fields):
            return exchange(sock, endpoint, args.robot_id, client_id, kind, **fields)

        layout = query('get_layout')
        if any(layout.get(k) != expected[k] for k in ('layout_id', 'layout_revision')):
            raise SystemExit('Gateway đang chạy bố cục/phiên bản khác factory trên máy này.')
        state = query('get_control_state')
        if not state.get('can_navigate'):
            raise SystemExit('Chưa được gửi đích: '+str(state.get('reason', state)))
        x, y, yaw = poses[args.point]
        command_id = uuid.uuid4().hex
        reply = query('navigate', command_id=command_id, command_seq=state['seq_floor']+1,
                      bridge_id=state['bridge_id'], lease_id=state['lease_id'],
                      layout_id='factory', layout_revision=expected['layout_revision'],
                      label=args.point, pose=dict(x=x, y=y, yaw=math.radians(yaw)))
        print(json.dumps(reply, ensure_ascii=False))
        deadline = time.monotonic()+300.
        while True:
            command = reply.get('command', {})
            status = command.get('state')
            if reply.get('type') != 'command_state' or status in (
                    'rejected', 'aborted', 'canceled'):
                raise SystemExit('Lệnh chưa thành công: '+str(command.get('reason', reply)))
            if status == 'succeeded':
                # Phản hồi terminal từ CHÍNH client sở hữu lệnh để lưu bằng chứng.
                print(json.dumps(reply, ensure_ascii=False))
                return
            if not args.wait:
                return
            if time.monotonic() >= deadline:
                # Không tự hủy một chuyến vẫn còn hợp lệ chỉ vì CLI ngừng chờ.
                raise SystemExit('CLI ngừng chờ; chuyến vẫn được gateway theo dõi: '+command_id)
            time.sleep(.5)
            reply = query('get_command', command_id=command_id)
            print(command_id, reply.get('command', {}).get('state'), flush=True)

# 3. Liên kết nội bộ sau định nghĩa để tránh vòng import.
from warehouse_sim.factory.configuration.robot_builder import load_fleet_runtime_config
from warehouse_sim.factory.configuration.robot_builder import package_root
from warehouse_sim.factory.configuration.geometry import points
from warehouse_sim.factory.configuration.loader import select
