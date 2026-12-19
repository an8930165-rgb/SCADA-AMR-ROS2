"""Mô phỏng pin từ quãng đường và trạng thái sạc, sau đó phát dữ liệu ROS cho bridge; dùng thời gian mô phỏng."""

# CÁCH ĐỌC CHO NGƯỜI MỚI
# 1. Đọc lớp/hàm chính để biết đầu vào và trạng thái được lưu.
# 2. Đọc các callback/tick để theo dõi dữ liệu và quyết định.
# 3. Đọc nhánh chờ/lỗi cuối cùng; tọa độ dùng mét, góc ROS dùng radian.

# 1. Phụ thuộc và kiểu dữ liệu.
from sensor_msgs.msg import BatteryState
from rclpy.clock import ClockType
from rclpy.qos import DurabilityPolicy
from rclpy.node import Node
from nav_msgs.msg import Odometry
from pathlib import Path
from rclpy.qos import QoSProfile
from rclpy.qos import ReliabilityPolicy
from std_srvs.srv import SetBool
from std_msgs.msg import String
from rclpy.clock import Clock as clock_Clock
import json
import math
from rosgraph_msgs.msg import Clock as msg_Clock
import rclpy
import re
import yaml

# 2. Luồng xử lý và các khối chức năng.
def load_battery_config(path):
    with open(path, encoding='utf-8') as stream:
        config = yaml.safe_load(stream)
    if config.get('schema_version') != 1:
        raise ValueError('invalid_battery_schema')
    limits = {'range_m': (1., 1e7), 'low_percent': (1., 90.),
              'reserve_percent': (0., 20.), 'charge_percent_per_second': (.001, 100.),
              'minimum_charge_seconds': (1., 3600.), 'source_timeout_seconds': (1., 30.)}
    for key, (lo, hi) in limits.items():
        value = config.get(key)
        if type(value) not in (int, float) or not math.isfinite(value) or not lo <= value <= hi:
            raise ValueError('invalid_battery_parameter:'+key)
    if not isinstance(config.get('initial_percent'), dict):
        raise ValueError('invalid_initial_battery')
    for value in config['initial_percent'].values():
        if type(value) not in (int, float) or not math.isfinite(value) or not 0 <= value <= 100:
            raise ValueError('invalid_initial_battery')
    return config

class BatteryModel:
    # KHỞI TẠO: chuẩn bị dữ liệu, subscription/client/timer cần dùng; đọc phần này trước để biết đối tượng giữ những trạng thái nào.
    def __init__(self, config, percent):
        self.config = config
        self.percent = float(percent)
        self.distance_m = self.charge_seconds = 0.
        self.enabled = False
        self.last_pose = self.last_pose_stamp = self.last_clock = None

    # QUAN SÁT: đọc dữ liệu robot để phục vụ quyết định; quan sát không đồng nghĩa gửi thêm goal.
    def observe(self, stamp, point):
        """Quãng đường tiến và lùi đều tiêu hao; bỏ bước nhảy/reset odometry."""
        if self.last_pose_stamp is not None and stamp <= self.last_pose_stamp:
            return
        if self.last_pose is not None:
            elapsed = stamp-self.last_pose_stamp
            distance = math.dist(point, self.last_pose)
            if 0 < elapsed <= 1. and .0001 < distance <= elapsed*.6+.02:
                self.distance_m += distance
                self.percent = max(0., self.percent-100.*distance/self.config['range_m'])
        self.last_pose, self.last_pose_stamp = tuple(point), stamp

    def advance(self, stamp, docked):
        elapsed = 0. if self.last_clock is None else stamp-self.last_clock
        self.last_clock = stamp
        # Mất clock/pose lâu không được cộng bù một khoảng sạc chưa xác nhận.
        if self.enabled and docked and 0 < elapsed <= 1.:
            self.percent = min(100., self.percent+elapsed*self.config['charge_percent_per_second'])
            if self.percent >= 100.-1e-9: self.percent = 100.
            self.charge_seconds += elapsed

    def departed(self):
        self.enabled = False
        self.charge_seconds = 0.

    def restore(self, value):
        for name in ('percent', 'distance_m', 'charge_seconds'):
            number = value[name]
            if type(number) not in (int, float) or not math.isfinite(number) or number < 0:
                raise ValueError('invalid_saved_battery')
        if value['percent'] > 100 or type(value['enabled']) is not bool:
            raise ValueError('invalid_saved_battery')
        self.percent, self.distance_m = float(value['percent']), float(value['distance_m'])
        self.charge_seconds, self.enabled = float(value['charge_seconds']), value['enabled']

    def snapshot(self):
        return dict(percent=round(self.percent, 4), distance_m=round(self.distance_m, 4),
                    charge_seconds=round(self.charge_seconds, 3), enabled=self.enabled)

class BatterySimulator(Node):
    # KHỞI TẠO: chuẩn bị dữ liệu, subscription/client/timer cần dùng; đọc phần này trước để biết đối tượng giữ những trạng thái nào.
    def __init__(self):
        super().__init__('warehouse_battery_simulator')
        for key, default in [('config_file', ''), ('stations_file', ''), ('robots_json', '[]'),
                             ('state_directory', str(Path.home()/'.local/state/warehouse_sim/battery'))]:
            self.declare_parameter(key, default)
        self.config = load_battery_config(self.get_parameter('config_file').value)
        geometry = yaml.safe_load(Path(self.get_parameter('stations_file').value).read_text())
        self.robots = json.loads(self.get_parameter('robots_json').value)
        self.pads = {p['robot']: p for p in geometry['chargers']}
        self.models, self.poses, self.battery_publishers, self.metadata = {}, {}, {}, {}
        self.charge_services, self.subs = [], []
        self.session = None
        self.sim = None
        self.folder = Path(self.get_parameter('state_directory').value).expanduser()
        self.folder.mkdir(parents=True, exist_ok=True)
        best = QoSProfile(depth=5, reliability=ReliabilityPolicy.BEST_EFFORT)
        durable = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.subs.append(self.create_subscription(String, '/warehouse/sim_layout', self.on_layout, durable))
        self.subs.append(self.create_subscription(msg_Clock, '/clock', self.on_clock, best))
        for row in self.robots:
            key, ns = row['id'], '/'+row['namespace'].strip('/')
            if key not in self.pads or key not in self.config['initial_percent']:
                raise ValueError('battery_robot_not_configured:'+key)
            self.battery_publishers[key] = self.create_publisher(BatteryState, ns+'/battery_state', 1)
            self.metadata[key] = self.create_publisher(String, ns+'/battery_sim_status', 1)
            self.subs.append(self.create_subscription(Odometry, ns+'/ground_truth/odom',
                             lambda msg, k=key: self.on_odometry(k, msg), best))
            self.charge_services.append(self.create_service(SetBool, ns+'/battery/set_charging',
                                 lambda req, res, k=key: self.set_charging(k, req, res)))
        # Publish theo giây thật để không tạo burst UDP; mức pin vẫn tính theo /clock.
        self.timer = self.create_timer(1., self.publish, clock=clock_Clock(clock_type=ClockType.STEADY_TIME))

    def on_layout(self, message):
        try:
            value = json.loads(message.data)
            session = value.get('sim_session_id')
        except (ValueError, AttributeError): return
        if (not isinstance(session, str) or re.fullmatch('[0-9a-f]{32}', session) is None
                or session == self.session):
            return
        self.session, self.sim, self.poses = session, None, {}
        self.models = {r['id']: BatteryModel(self.config, self.config['initial_percent'][r['id']])
                       for r in self.robots}
        path = self.folder/('battery_'+session+'.json')
        if path.exists():
            saved = json.loads(path.read_text())
            for key, model in self.models.items():
                if key in saved: model.restore(saved[key])

    def on_odometry(self, key, msg):
        if key not in self.models: return
        stamp = msg.header.stamp.sec+msg.header.stamp.nanosec/1e9
        p, q = msg.pose.pose.position, msg.pose.pose.orientation
        yaw = math.atan2(2*(q.w*q.z+q.x*q.y), 1-2*(q.y*q.y+q.z*q.z))
        if not all(math.isfinite(v) for v in (p.x, p.y, yaw, stamp)): return
        old = self.poses.get(key)
        if old and stamp <= old['stamp']: return
        stopped = abs(msg.twist.twist.linear.x) <= .015 and abs(msg.twist.twist.angular.z) <= .03
        since = old['since'] if old and stopped and old['stopped'] else stamp
        self.poses[key] = dict(stamp=stamp, x=p.x, y=p.y, yaw=yaw, stopped=stopped, since=since)
        model = self.models[key]
        model.observe(stamp, (p.x, p.y))
        if math.dist((p.x, p.y), self.pads[key]['pose'][:2]) > .12:
            model.departed()

    def docked(self, key):
        pose = self.poses.get(key)
        if self.sim is None or not pose or abs(self.sim-pose['stamp']) > .5+1e-6:
            return False
        pad = self.pads[key]['pose']
        angle = pose['yaw']-math.radians(pad[2])
        return (pose['stopped'] and self.sim-pose['since'] >= .4
                and math.dist((pose['x'], pose['y']), pad[:2]) <= .05
                and abs(math.atan2(math.sin(angle), math.cos(angle))) <= .05)

    def on_clock(self, message):
        stamp = message.clock.sec+message.clock.nanosec/1e9
        if self.sim is not None and stamp < self.sim:
            # Chờ session SIM mới khi reset; không biến clock lùi thành thời gian sạc.
            self.poses.clear()
            for model in self.models.values():
                model.enabled = False; model.last_clock = None
                model.last_pose = model.last_pose_stamp = None
        self.sim = stamp
        for key, model in self.models.items(): model.advance(stamp, self.docked(key))

    def set_charging(self, key, request, response):
        model = self.models.get(key)
        if model is None or (request.data and not self.docked(key)):
            response.success, response.message = False, 'not_docked_or_source_missing'
        else:
            model.enabled = bool(request.data)
            response.success, response.message = True, 'charging' if request.data else 'released'
            self.publish()
        return response

    def publish(self):
        if self.sim is None or not self.session: return
        saved = {}
        for key, model in self.models.items():
            value = model.snapshot(); saved[key] = value
            valid = key in self.poses and abs(self.sim-self.poses[key]['stamp']) <= .5+1e-6
            # NaN là unknown của BatteryState; JSON riêng chỉ chứa số hữu hạn.
            msg = BatteryState()
            stamp = int(round(self.sim*1e9))
            msg.header.stamp.sec, msg.header.stamp.nanosec = divmod(stamp, 1000000000)
            msg.header.frame_id = 'map'; msg.present = True
            msg.percentage = model.percent/100.; msg.voltage = float('nan')
            msg.current = msg.charge = msg.capacity = msg.design_capacity = msg.temperature = float('nan')
            msg.power_supply_status = (BatteryState.POWER_SUPPLY_STATUS_FULL if model.percent >= 100
                else BatteryState.POWER_SUPPLY_STATUS_CHARGING if model.enabled and self.docked(key)
                else BatteryState.POWER_SUPPLY_STATUS_DISCHARGING)
            self.battery_publishers[key].publish(msg)
            self.metadata[key].publish(String(data=json.dumps(dict(value, session=self.session,
                sim_time=round(self.sim, 6), valid=valid, docked=self.docked(key), charger=self.pads[key]['id']))))
        path = self.folder/('battery_'+self.session+'.json')
        temporary = path.with_suffix('.tmp'); temporary.write_text(json.dumps(saved)); temporary.replace(path)

def main(args=None):
    rclpy.init(args=args); node = None
    try:
        node = BatterySimulator(); rclpy.spin(node)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException): pass
    finally:
        if node is not None:
            if rclpy.ok(): node.publish()
            node.destroy_node()
        if rclpy.ok(): rclpy.shutdown()
