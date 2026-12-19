"""Công cụ chẩn đoán costmap khi cần; không nằm trong vòng điều phối robot."""
# CÁCH ĐỌC: xem vai trò file ở trên, sau đó lần lượt đọc các khối bên dưới.
# Các hàm/lớp giữ nguyên thuật toán; chỉ đổi vị trí, gom chức năng và diễn giải.
# Đơn vị: tọa độ mét, góc ROS radian; UTC là giờ thực, /clock là giờ mô phỏng.

# 1. Thư viện nền dùng trong file này.
from tf2_ros import Buffer
from rclpy.clock import Clock
from rclpy.clock import ClockType
from nav2_msgs.msg import Costmap
from rclpy.qos import DurabilityPolicy
from nav2_msgs.srv import GetCostmap
from action_msgs.msg import GoalStatusArray
from sensor_msgs.msg import LaserScan
from rclpy.node import Node
from nav_msgs.msg import OccupancyGrid
from nav_msgs.msg import Odometry
from pathlib import Path
from geometry_msgs.msg import PoseWithCovarianceStamped
from rclpy.qos import QoSProfile
from rclpy.qos import ReliabilityPolicy
from std_msgs.msg import String
from concurrent.futures import ThreadPoolExecutor
from rclpy.time import Time
from tf2_ros import TransformListener
from std_srvs.srv import Trigger
from collections import deque
import json
import math
import os
import rclpy
import time


# ────────────────────────────────────────────────────────────────────────
# 2. Khối costmap_diagnostics: Chụp dữ liệu khi Nav2 lỗi/kẹt; không xóa costmap hoặc điều khiển robot.
# ────────────────────────────────────────────────────────────────────────
def grid_patch(width, height, resolution, origin, data, point, cells=8):
    """Lưu ô quanh tâm robot cùng giá trị gốc; không diễn giải màu RViz."""
    x, y, yaw = origin
    dx, dy = point[0]-x, point[1]-y
    gx = math.floor((math.cos(yaw)*dx+math.sin(yaw)*dy)/resolution)
    gy = math.floor((-math.sin(yaw)*dx+math.cos(yaw)*dy)/resolution)
    low_x, high_x = max(0, gx-cells), min(width, gx+cells+1)
    low_y, high_y = max(0, gy-cells), min(height, gy+cells+1)
    center = int(data[gy*width+gx]) if 0 <= gx < width and 0 <= gy < height else None
    return dict(width=width, height=height, resolution=resolution, origin=origin,
                robot_cell=[gx, gy],
                center_cost=center,
                patch_origin_cell=[low_x, low_y],
                rows=[[int(data[row*width+col]) for col in range(low_x, high_x)]
                      for row in range(low_y, high_y)])

def yaw_of(q):
    return math.atan2(2*(q.w*q.z+q.x*q.y), 1-2*(q.y*q.y+q.z*q.z))

# LỚP CostmapDiagnostics: đọc __init__ để thấy dữ liệu giữ lại,
# rồi đọc các callback/tick để thấy dữ liệu được cập nhật và điều kiện cho phép hành động.
class CostmapDiagnostics(Node):
    """Ghi snapshot có giới hạn khi action thất bại hoặc gate chặn kéo dài."""

    def __init__(self):
        super().__init__('costmap_diagnostics')
        namespace = self.get_namespace().strip('/')
        self.declare_parameter('base_frame', namespace+'/base_footprint')
        self.declare_parameter('output_directory', '')
        self.base_frame = self.get_parameter('base_frame').value
        path = self.get_parameter('output_directory').value
        self.output = Path(path or os.environ.get('ROS_LOG_DIR', str(Path.home()/'.ros/log')))
        self.output = self.output/'warehouse_diagnostics'/namespace
        self.buffer = Buffer()
        self.listener = TransformListener(self.buffer, self)
        self.steady = Clock(clock_type=ClockType.STEADY_TIME)
        self.worker = ThreadPoolExecutor(max_workers=1, thread_name_prefix='costmap_evidence')
        self.sources, self.recent, self.statuses = {}, deque(maxlen=20), {}
        self.last_capture, self.pending, self.counter = -math.inf, None, 0
        self.blocked_since = None
        self.motion_idle_since = None
        self.costmap_history = {name: deque(maxlen=2) for name in ('global', 'local')}
        durable = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                             durability=DurabilityPolicy.TRANSIENT_LOCAL)
        sensor = QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT)
        self.subscriptions_owned = [
            self.create_subscription(
                OccupancyGrid, '/map', lambda m: self._save('map', m), durable),
            self.create_subscription(
                OccupancyGrid, 'peer_costmap', lambda m: self._save('peer', m), durable),
            self.create_subscription(LaserScan, 'scan', lambda m: self._save('scan', m), sensor),
            self.create_subscription(
                LaserScan, 'scan_costmap', lambda m: self._save('scan_costmap', m), sensor),
            self.create_subscription(Odometry, 'odom', lambda m: self._save('odom', m), sensor),
            self.create_subscription(
                PoseWithCovarianceStamped, 'amcl_pose', lambda m: self._save('amcl', m), durable),
            self.create_subscription(String, 'navigation_diagnostic', self._event, 10),
            self.create_subscription(String, 'safe_path_state', self._event, 10),
            self.create_subscription(String, 'traffic_gate_state', self._gate, 10),
            self.create_subscription(
                GoalStatusArray, 'navigate_to_pose/_action/status', self._status, durable)]
        for name in self.costmap_history:
            self.subscriptions_owned.append(self.create_subscription(
                Costmap, name+'_costmap/costmap_raw',
                lambda message, identity=name: self.costmap_history[identity].append(
                    (time.monotonic(), message)), sensor))
        # Chỉ có dữ liệu thật Gazebo khi sim bật publish_entity_states. Không
        # dùng ground truth để điều hướng, chỉ để đối chiếu sai lệch AMCL.
        from gazebo_msgs.msg import ModelStates
        self.entity = namespace+'_burger'
        self.subscriptions_owned.append(self.create_subscription(
            ModelStates, '/warehouse_ground_truth/model_states',
            lambda m: self._save('ground_truth', m), sensor))
        self.costmap_clients = {
            name: self.create_client(GetCostmap, name+'_costmap/get_costmap')
            for name in ('global', 'local')}
        self.service = self.create_service(Trigger, 'capture_costmap_diagnostic', self._manual)
        self.timer = self.create_timer(.2, self._tick, clock=self.steady)

    def _save(self, name, message):
        self.sources[name] = (time.monotonic(), message)
        if name == 'odom':
            moving = (abs(message.twist.twist.linear.x) > .01
                      or abs(message.twist.twist.angular.z) > .03)
            self.motion_idle_since = None if moving else self.motion_idle_since or time.monotonic()

    def _manual(self, request, response):
        response.success = self.capture('manual')
        response.message = ('Snapshot requested' if response.success else
                            'Capture busy or rate limited')
        return response

    def _event(self, message):
        try:
            event = json.loads(message.data)
            self.recent.append(event)
            self.capture('planner_failure')
        except (ValueError, TypeError):
            pass

    def _status(self, message):
        for row in message.status_list:
            identity = bytes(row.goal_info.goal_id.uuid).hex()
            if row.status == 6 and self.statuses.get(identity) != 6:
                self.capture('navigate_aborted')
            self.statuses[identity] = row.status
        if len(self.statuses) > 64:
            self.statuses = dict(list(self.statuses.items())[-32:])

    def _gate(self, message):
        try:
            value = json.loads(message.data)
            self.recent.append(value)
            requested = abs(value.get('linear', 0)) > .01 or abs(value.get('angular', 0)) > .03
            stopped = (abs(value.get('output_linear', 0)) < .001
                       and abs(value.get('output_angular', 0)) < .001)
            if requested and stopped:
                self.blocked_since = self.blocked_since or time.monotonic()
            else:
                self.blocked_since = None
        except (ValueError, TypeError):
            pass

    def _transform(self, target, source):
        transform = self.buffer.lookup_transform(target, source, Time())
        p, q = transform.transform.translation, transform.transform.rotation
        stamp = transform.header.stamp.sec+transform.header.stamp.nanosec/1e9
        return dict(frame=target, stamp=stamp,
                    x=p.x, y=p.y, yaw=yaw_of(q))

    def capture(self, reason):
        now = time.monotonic()
        if self.pending is not None or now-self.last_capture < 10.:
            return False
        self.last_capture = now
        try:
            pose = self._transform('map', self.base_frame)
        except Exception as error:
            pose = dict(error=str(error))
        record = dict(reason=reason, recorded_unix=time.time(), pose=pose,
                      sim_time=self.get_clock().now().nanoseconds/1e9,
                      events=list(self.recent), sources={}, costmaps={}, cached_costmaps={})
        # Service có thể trả sau khi BT đã clear costmap. Giữ thêm hai mẫu
        # raw nhận trước lỗi để phân biệt dữ liệu trước/sau phục hồi.
        for name, history in self.costmap_history.items():
            record['cached_costmaps'][name] = []
            for seen, message in history:
                try:
                    current = (pose if message.header.frame_id == 'map' else
                               self._transform(message.header.frame_id, self.base_frame))
                    info = message.metadata
                    origin = [info.origin.position.x, info.origin.position.y,
                              yaw_of(info.origin.orientation)]
                    patch = grid_patch(
                        info.size_x, info.size_y, info.resolution, origin,
                        message.data, (current['x'], current['y']))
                    patch.update(
                        frame=message.header.frame_id, receive_age_s=now-seen,
                        stamp=message.header.stamp.sec+message.header.stamp.nanosec/1e9,
                        pose_used=current)
                    record['cached_costmaps'][name].append(patch)
                except Exception as error:
                    record['cached_costmaps'][name].append(dict(error=str(error)))
        for name, (seen, message) in self.sources.items():
            source = record['sources'][name] = dict(receive_age_s=now-seen)
            if name in ('map', 'peer') and 'x' in pose:
                info = message.info
                origin = [info.origin.position.x, info.origin.position.y,
                          yaw_of(info.origin.orientation)]
                source.update(grid_patch(
                    info.width, info.height, info.resolution, origin,
                    message.data, (pose['x'], pose['y'])))
                source['frame'] = message.header.frame_id
            elif name.startswith('scan'):
                source.update(
                    frame=message.header.frame_id,
                    stamp=message.header.stamp.sec+message.header.stamp.nanosec/1e9,
                    angle_min=message.angle_min, angle_increment=message.angle_increment,
                    range_min=message.range_min, range_max=message.range_max,
                    ranges=[float(v) if math.isfinite(v) else None for v in message.ranges])
                try:
                    source['sensor_pose'] = self._transform('map', message.header.frame_id)
                except Exception as error:
                    source['transform_error'] = str(error)
            elif name == 'amcl':
                p = message.pose.pose
                source.update(x=p.position.x, y=p.position.y, yaw=yaw_of(p.orientation),
                              covariance=list(message.pose.covariance))
            elif name == 'odom':
                source.update(linear=message.twist.twist.linear.x,
                              angular=message.twist.twist.angular.z)
            elif name == 'ground_truth' and self.entity in message.name:
                p = message.pose[message.name.index(self.entity)]
                source.update(x=p.position.x, y=p.position.y, yaw=yaw_of(p.orientation))
        futures = {}
        for name, client in self.costmap_clients.items():
            if client.service_is_ready():
                futures[name] = client.call_async(GetCostmap.Request())
            else:
                record['costmaps'][name] = dict(error='service_not_ready')
        self.pending = (now, record, futures)
        return True

    def _tick(self):
        if self.blocked_since and time.monotonic()-self.blocked_since >= 3.:
            self.capture('gate_blocked_3s')
        if (self.motion_idle_since is not None
                and time.monotonic()-self.motion_idle_since >= 8.
                and any(status in (1, 2, 3) for status in self.statuses.values())):
            # DWB có thể không tạo được Twist nên gate không có lệnh để
            # chặn. Vẫn chụp khi action active và odom đứng yên kéo dài.
            self.capture('nav2_stationary_8s')
        if self.pending is None:
            return
        began, record, futures = self.pending
        if not all(f.done() for f in futures.values()) and time.monotonic()-began < 2.:
            return
        self.pending = None
        for name, future in futures.items():
            try:
                if not future.done():
                    future.cancel()
                    raise TimeoutError('costmap_snapshot_timeout')
                message = future.result().map
                pose = record['pose']
                if message.header.frame_id != 'map':
                    pose = self._transform(message.header.frame_id, self.base_frame)
                info = message.metadata
                origin = [info.origin.position.x, info.origin.position.y,
                          yaw_of(info.origin.orientation)]
                record['costmaps'][name] = grid_patch(
                    info.size_x, info.size_y, info.resolution, origin,
                    message.data, (pose['x'], pose['y']))
                record['costmaps'][name].update(
                    frame=message.header.frame_id,
                    stamp=message.header.stamp.sec+message.header.stamp.nanosec/1e9,
                    captured_pose=pose)
            except Exception as error:
                record['costmaps'][name] = dict(error=str(error))
        self.counter += 1
        self.worker.submit(self._write, record, self.counter)

    def _write(self, record, counter):
        # Ghi đè vòng 16 file để không tăng vô hạn dung lượng đĩa hay hàng đợi UI.
        self.output.mkdir(parents=True, exist_ok=True)
        path = self.output/f'snapshot_{counter % 16:02d}.json'
        temporary = path.with_suffix('.tmp')
        content = json.dumps(record, ensure_ascii=False, allow_nan=False, indent=2)
        temporary.write_text(content+'\n')
        temporary.replace(path)
        self.get_logger().info('Đã lưu chẩn đoán costmap: '+str(path))

    def destroy_node(self):
        self.worker.shutdown(wait=True)
        return super().destroy_node()

def main(args=None):
    rclpy.init(args=args)
    node = CostmapDiagnostics()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


# PHỤ THUỘC NỘI BỘ: nạp sau các định nghĩa để tránh vòng import giữa
# hình học, trạng thái và điều phối; import chỉ nạp một lần, không tạo thêm node.
