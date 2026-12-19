"""Ground truth Gazebo → pose robot trong map → TF; tọa độ spawn không thay cho việc cập nhật pose liên tục."""

# CÁCH ĐỌC CHO NGƯỜI MỚI
# 1. Đọc lớp/hàm chính để biết đầu vào và trạng thái được lưu.
# 2. Đọc các callback/tick để theo dõi dữ liệu và quyết định.
# 3. Đọc nhánh chờ/lỗi cuối cùng; tọa độ dùng mét, góc ROS dùng radian.

# 1. Phụ thuộc và kiểu dữ liệu.
from rclpy.clock import ClockType
from rclpy.executors import ExternalShutdownException
from rclpy.lifecycle import LifecycleNode
from nav_msgs.msg import Odometry
from geometry_msgs.msg import PoseWithCovarianceStamped
from rclpy.qos import QoSProfile
from rclpy.qos import ReliabilityPolicy
from tf2_ros import TransformBroadcaster
from geometry_msgs.msg import TransformStamped
from rclpy.lifecycle import TransitionCallbackReturn
from rclpy.clock import Clock as clock_Clock
from collections import deque
import math
from rosgraph_msgs.msg import Clock as msg_Clock
import rclpy
import time

# 2. Luồng xử lý và các khối chức năng.
def planar_pose(position, quaternion):
    """Chuẩn hóa quaternion; lấy x/y/yaw của robot di chuyển trên sàn phẳng."""
    values = (position.x, position.y, quaternion.x, quaternion.y,
              quaternion.z, quaternion.w)
    if not all(math.isfinite(value) for value in values):
        raise ValueError('Nonfinite ground-truth pose')
    norm = math.hypot(quaternion.x, quaternion.y, quaternion.z, quaternion.w)
    if norm < 1e-9:
        raise ValueError('Invalid ground-truth quaternion')
    x, y, z, w = (value/norm for value in values[2:])
    return position.x, position.y, math.atan2(2*(w*z+x*y), 1-2*(y*y+z*z))

def compose(left, right):
    """Ghép hai phép biến đổi phẳng: T_ac = T_ab nhân T_bc."""
    x, y, yaw = left
    c, s = math.cos(yaw), math.sin(yaw)
    angle = yaw + right[2]
    return (x+c*right[0]-s*right[1], y+s*right[0]+c*right[1],
            math.atan2(math.sin(angle), math.cos(angle)))

def inverse(pose):
    """Đảo phép biến đổi; không chỉ đổi dấu x/y khi hệ tọa độ đã quay."""
    x, y, yaw = pose
    c, s = math.cos(yaw), math.sin(yaw)
    return -c*x-s*y, s*x-c*y, -yaw

def stamp_ns(stamp):
    """Giữ dấu thời gian bằng số nguyên nano giây, tránh sai số float."""
    return stamp.sec*1000000000 + stamp.nanosec

def odometry_at(samples, stamp, max_span=200000000):
    """Nội suy odom đúng stamp; cần hai mẫu bao quanh, không ngoại suy."""
    previous = None
    for current, pose in samples:
        if current == stamp:
            return pose
        if current > stamp:
            if previous is None or current-previous[0] > max_span:
                return None
            before, left = previous
            fraction = (stamp-before)/(current-before)
            delta = math.atan2(math.sin(pose[2]-left[2]), math.cos(pose[2]-left[2]))
            angle = left[2]+fraction*delta
            return (left[0]+fraction*(pose[0]-left[0]),
                    left[1]+fraction*(pose[1]-left[1]),
                    math.atan2(math.sin(angle), math.cos(angle)))
        previous = (current, pose)
    return None

class GroundTruthLocalizer(LifecycleNode):
    """Chỉ phát map -> odom; plugin động cơ tiếp tục sở hữu odom -> base."""

    # KHỞI TẠO: chuẩn bị dữ liệu, subscription/client/timer cần dùng; đọc phần này trước để biết đối tượng giữ những trạng thái nào.
    def __init__(self):
        super().__init__('ground_truth_localizer')
        self.map_frame = self.declare_parameter('map_frame', 'map').value
        self.odom_frame = self.declare_parameter('odom_frame', 'odom').value
        self.base_frame = self.declare_parameter('base_frame', 'base_footprint').value
        self.offset = tuple(self.declare_parameter('map_from_world', [0., 0., 0.]).value)
        if len(self.offset) != 3 or not all(math.isfinite(v) for v in self.offset):
            raise ValueError('map_from_world needs three finite doubles')
        lead = self.declare_parameter('clock_lead_tolerance', .1).value
        if type(lead) not in (int, float) or not math.isfinite(lead) or not 0 <= lead <= .1:
            raise ValueError('clock_lead_tolerance must be between 0 and 0.1 seconds')
        self.clock_lead_ns = int(lead*10**9)
        self.active = False
        self.pending = deque(maxlen=30)
        self.last_published = None
        self.clock_stamp = None
        self.clock_at = None
        self.received_at = None
        # Odometry đã chứa odom -> base của chính robot. Đọc trực tiếp để
        # không phải nghe TF của cả đội và đợi lại phép biến đổi đầu vào.
        self.odometry = deque(maxlen=90)
        self.odom_at = None
        self.broadcaster = TransformBroadcaster(self)
        self.pose_publisher = self.create_publisher(
            PoseWithCovarianceStamped, 'localization_pose', 10)
        qos = QoSProfile(depth=10, reliability=ReliabilityPolicy.BEST_EFFORT)
        self.truth_subscription = self.create_subscription(
            Odometry, 'ground_truth/odom', self.on_truth, qos)
        self.odom_subscription = self.create_subscription(
            Odometry, 'odom', self.on_odometry, qos)
        self.clock_subscription = self.create_subscription(
            msg_Clock, '/clock', self.on_clock, qos)
        # Steady timer còn chạy khi Gazebo pause; không làm mới timestamp nguồn cũ.
        self.steady = clock_Clock(clock_type=ClockType.STEADY_TIME)
        # Các callback nguồn thử ghép ngay khi dữ liệu tới; timer chỉ dự phòng.
        self.timer = self.create_timer(.1, self.tick, clock=self.steady)

    def on_configure(self, state):
        """Lifecycle manager cấu hình node trước khi cho phép phát định vị."""
        return TransitionCallbackReturn.SUCCESS

    def on_activate(self, state):
        """Active chưa chứng minh pose hợp lệ; bridge còn kiểm TF/clock còn mới."""
        self.active = True
        return super().on_activate(state)

    def on_deactivate(self, state):
        """Thu quyền phát TF ngay khi lifecycle manager dừng localizer."""
        self.active = False
        return super().on_deactivate(state)

    def on_cleanup(self, state):
        """Không giữ mẫu định vị của lần kích hoạt trước."""
        self.active = False
        self.pending.clear()
        self.odometry.clear()
        self.odom_at = None
        self.last_published = None
        return TransitionCallbackReturn.SUCCESS

    def on_clock(self, message):
        """Reset mô phỏng phải bỏ mẫu cũ và chờ odometry/ground truth mới."""
        value = stamp_ns(message.clock)
        if self.clock_stamp is not None and value < self.clock_stamp:
            self.pending.clear()
            self.odometry.clear()
            self.odom_at = None
            self.last_published = None
            self.received_at = None
        if value != self.clock_stamp:
            self.clock_stamp, self.clock_at = value, time.monotonic()
        self.tick()

    def on_odometry(self, message):
        """Chỉ nhận odom của đúng robot và stamp thực sự tiến lên."""
        if (message.header.frame_id != self.odom_frame
                or message.child_frame_id != self.base_frame):
            return
        stamp = stamp_ns(message.header.stamp)
        if stamp <= 0 or self.odometry and stamp <= self.odometry[-1][0]:
            return
        try:
            pose = planar_pose(message.pose.pose.position, message.pose.pose.orientation)
        except ValueError:
            return
        self.odometry.append((stamp, pose))
        self.odom_at = time.monotonic()
        self.tick()

    def on_truth(self, message):
        """P3D phát pose world có stamp; không dùng twist world làm vận tốc thân xe."""
        if message.header.frame_id != 'world' or message.child_frame_id not in (
                'base_footprint', self.base_frame):
            return
        stamp = stamp_ns(message.header.stamp)
        if stamp <= 0 or self.last_published is not None and stamp <= self.last_published:
            return
        try:
            pose = planar_pose(message.pose.pose.position, message.pose.pose.orientation)
        except ValueError:
            return
        self.pending.append((stamp, message.header.stamp, compose(self.offset, pose)))
        self.received_at = time.monotonic()
        self.tick()

    # VÒNG TRẠNG THÁI: mỗi lượt xét dữ liệu hiện có rồi tiến một bước; robot vẫn được Nav2 điều khiển qua action/topic.
    def tick(self):
        """Ghép pose thật với odom cùng stamp, giữ nguyên timestamp của nguồn."""
        now = time.monotonic()
        if (not self.active or self.clock_at is None or now-self.clock_at > .5
                or self.received_at is None or now-self.received_at > .5
                or self.odom_at is None or now-self.odom_at > .5):
            return
        # Hai plugin có thể phát lệch stamp vài mili giây. Nội suy odom từ
        # hai mẫu bao quanh giống phép nội suy TF, không lấy mẫu 'latest'.
        for stamp, ros_stamp, truth in reversed(tuple(self.pending)):
            # P3D và odom có stamp vật lý thật có thể tới trước /clock
            # 10 Hz tối đa một nhịp. Chỉ nhận cặp nguồn khớp trong 100 ms;
            # không ngoại suy và không đổi stamp. Hạn nguồn 0,5 s thực giữ nguyên.
            if not -self.clock_lead_ns <= self.clock_stamp-stamp <= 500000000:
                continue
            if self.last_published is not None and stamp <= self.last_published:
                break
            odom = odometry_at(self.odometry, stamp)
            if odom is None:
                continue
            correction = compose(truth, inverse(odom))
            message = TransformStamped()
            message.header.stamp = ros_stamp
            message.header.frame_id, message.child_frame_id = self.map_frame, self.odom_frame
            message.transform.translation.x, message.transform.translation.y = correction[:2]
            message.transform.rotation.z = math.sin(correction[2]/2)
            message.transform.rotation.w = math.cos(correction[2]/2)
            self.broadcaster.sendTransform(message)
            pose = PoseWithCovarianceStamped()
            pose.header = message.header
            pose.pose.pose.position.x, pose.pose.pose.position.y = truth[:2]
            pose.pose.pose.orientation.z = math.sin(truth[2]/2)
            pose.pose.pose.orientation.w = math.cos(truth[2]/2)
            self.pose_publisher.publish(pose)
            self.last_published = stamp
            while self.pending and self.pending[0][0] <= stamp:
                self.pending.popleft()
            return

def main(args=None):
    """Chạy node lifecycle; launch tạo lifecycle manager kích hoạt tự động."""
    rclpy.init(args=args)
    node = None
    try:
        node = GroundTruthLocalizer()
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        if node is not None:
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
