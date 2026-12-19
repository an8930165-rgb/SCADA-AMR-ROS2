"""Chuẩn bị profile RViz và marker/danh tính nhà máy để hiển thị."""

# CÁCH ĐỌC CHO NGƯỜI MỚI
# 1. Đọc lớp/hàm chính để biết đầu vào và trạng thái được lưu.
# 2. Đọc các callback/tick để theo dõi dữ liệu và quyết định.
# 3. Đọc nhánh chờ/lỗi cuối cùng; tọa độ dùng mét, góc ROS dùng radian.

# 1. Phụ thuộc và kiểu dữ liệu.
import copy
from rclpy.qos import DurabilityPolicy
from visualization_msgs.msg import Marker
from visualization_msgs.msg import MarkerArray
from rclpy.node import Node
from pathlib import Path
from rclpy.qos import QoSProfile
from rclpy.qos import ReliabilityPolicy
from std_msgs.msg import String
import json
import rclpy
import uuid
import yaml

# 2. Luồng xử lý và các khối chức năng.
ROBOT_COLORS = ('0; 220; 255', '255; 180; 0', '190; 100; 255',
                '100; 230; 100', '255; 100; 150', '230; 230; 100')

def _rewrite(value, namespace):
    if isinstance(value, dict):
        return {_rewrite(key, namespace): _rewrite(item, namespace)
                for key, item in value.items()}
    if isinstance(value, list):
        return [_rewrite(item, namespace) for item in value]
    if isinstance(value, str):
        if value.startswith('/robot_1/'):
            return '/' + namespace + '/' + value[len('/robot_1/'):]
        if value.startswith('robot_1/'):
            return namespace + '/' + value[len('robot_1/'):]
        if value == 'robot_1':
            return namespace
    return value

def _robot_display(value):
    if isinstance(value, dict):
        return any(_robot_display(item) for item in value.values())
    if isinstance(value, list):
        return any(_robot_display(item) for item in value)
    return isinstance(value, str) and value.startswith(('/robot_1/', 'robot_1/'))

def build_fleet_rviz_profile(template, robots, selected_robot_id, configured_ids=None):
    """Copy scoped displays per robot and bind initial-pose tools to the selection."""
    if not robots:
        raise ConfigError('RViz requires at least one enabled robot')
    selected = next((robot for robot in robots if robot['id'] == selected_robot_id), None)
    if selected is None:
        raise ConfigError('RViz selected robot_id must be included in robot_ids: ' +
                          str(selected_robot_id))
    profile = copy.deepcopy(template)
    manager = profile['Visualization Manager']
    # shared chứa map/thành phần chung; scoped được nhân bản theo số robot.
    shared = [display for display in manager['Displays'] if not _robot_display(display)]
    scoped = [display for display in manager['Displays'] if _robot_display(display)]
    color_ids = configured_ids or [robot['id'] for robot in robots]
    for robot in robots:
        color = ROBOT_COLORS[color_ids.index(robot['id']) % len(ROBOT_COLORS)]
        displays = _rewrite(scoped, robot['namespace'])
        if robot['projected'].get('localization', {}).get('source') == 'ground_truth':
            # Không hiển thị hạt AMCL khi nguồn định vị là pose thật Gazebo.
            displays = [display for display in displays
                        if 'Particle' not in display.get('Class', '')
                        and 'amcl' not in str(display).lower()]
        for display in displays:
            if display['Class'] in ('rviz_default_plugins/LaserScan',
                                    'rviz_default_plugins/Path',
                                    'rviz_default_plugins/Polygon'):
                display['Color'] = color
            # Chỉ bật costmap của robot được chọn để lớp màu của cả đội không che nhau.
            if display['Name'] in ('Global costmap', 'Local costmap'):
                display['Enabled'] = robot['id'] == selected_robot_id
        suffix = ' [selected]' if robot['id'] == selected_robot_id else ''
        shared.append({'Class': 'rviz_common/Group', 'Enabled': True,
                       'Name': '{} (/{}{})'.format(robot['id'], robot['namespace'], suffix),
                       'Displays': displays})
    manager['Displays'] = shared
    # 2D Pose Estimate và công cụ theo mẫu trỏ vào namespace robot đang chọn.
    # Khi traffic:=true, gửi đích điều phối qua SCADA; goal trực tiếp RViz không đặt chỗ tuyến.
    manager['Tools'] = _rewrite(manager['Tools'], selected['namespace'])
    if selected['projected'].get('localization', {}).get('source') == 'ground_truth':
        manager['Tools'] = [tool for tool in manager['Tools']
                            if tool.get('Class') != 'rviz_default_plugins/SetInitialPose']
    for panel in profile['Panels']:
        if panel['Class'] == 'nav2_rviz_plugins/Navigation 2':
            panel['Name'] = 'Navigation 2: ' + selected_robot_id
    return profile

def selected_robot_remappings(robot):
    """Return explicit action and shared-TF remappings for every RViz plugin node."""
    return [('/' + action, endpoint)
            for action, endpoint in robot['projected']['actions'].items()] + [
                ('/tf', '/tf'), ('/tf_static', '/tf_static')]

def layout_state_main(args=None):
    rclpy.init(args=args)
    node = Node('warehouse_layout_state')
    node.declare_parameter('identity_json', '')
    node.declare_parameter('topic', '')
    qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                     durability=DurabilityPolicy.TRANSIENT_LOCAL)
    publisher = node.create_publisher(String, node.get_parameter('topic').value, qos)
    identity = json.loads(node.get_parameter('identity_json').value)
    # Chỉ SIM tạo mã phiên; NAV/monitor khởi động lại không làm reset tồn kho.
    if node.get_parameter('topic').value == '/warehouse/sim_layout':
        identity['sim_session_id'] = uuid.uuid4().hex
    message = String(data=json.dumps(identity))
    timer = node.create_timer(1., lambda: publisher.publish(message))
    publisher.publish(message)
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    finally:
        timer.cancel()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()

class FactoryMarkers(Node):
    # KHỞI TẠO: chuẩn bị dữ liệu, subscription/client/timer cần dùng; đọc phần này trước để biết đối tượng giữ những trạng thái nào.
    def __init__(self):
        super().__init__('factory_layout_markers')
        source = self.declare_parameter('stations_file', '').value
        spec = yaml.safe_load(Path(source).read_text())
        retained = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.publisher = self.create_publisher(MarkerArray, '/factory/layout_markers', retained)
        self.message = MarkerArray()
        labels = [(name, pose[0], pose[1], .22) for name, pose in points(spec).items()]
        for cell in spec['cells']:
            x, y, width, height = cell['area']
            labels.append((cell['id']+' '+cell['name'], x+width/2, y+height/2, .40))
        for index, (text, x, y, size) in enumerate(labels):
            marker = Marker()
            marker.header.frame_id = 'map'
            marker.ns, marker.id = 'factory_names', index
            marker.type, marker.action = Marker.TEXT_VIEW_FACING, Marker.ADD
            marker.pose.position.x, marker.pose.position.y = float(x), float(y)
            marker.pose.position.z = .15
            marker.pose.orientation.w = 1.
            marker.scale.z = size
            marker.color.r, marker.color.g, marker.color.b, marker.color.a = .1, .15, .25, 1.
            marker.text = text
            self.message.markers.append(marker)
        # Phát định kỳ cả khi RViz mở sau sim. Đây chỉ là chú thích tĩnh trong map.
        self.timer = self.create_timer(1., self.publish)
        self.publish()

    def publish(self):
        self.publisher.publish(self.message)

def factory_markers_main():
    rclpy.init()
    node = FactoryMarkers()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()

# 3. Liên kết nội bộ sau định nghĩa để tránh vòng import.
from warehouse_sim.factory.configuration.loader import ConfigError
from warehouse_sim.factory.configuration.geometry import points
