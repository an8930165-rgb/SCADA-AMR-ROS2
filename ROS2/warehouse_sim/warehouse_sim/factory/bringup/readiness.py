"""Chỉ báo sẵn sàng khi map, TF và nguồn dữ liệu của Nav2 đã đầy đủ."""

# CÁCH ĐỌC CHO NGƯỜI MỚI
# 1. Đọc lớp/hàm chính để biết đầu vào và trạng thái được lưu.
# 2. Đọc các callback/tick để theo dõi dữ liệu và quyết định.
# 3. Đọc nhánh chờ/lỗi cuối cùng; tọa độ dùng mét, góc ROS dùng radian.

# 1. Phụ thuộc và kiểu dữ liệu.
import json
import time

# 2. Luồng xử lý và các khối chức năng.
def required_maps(namespaces, operating_area=True, traffic=True, stationary=True, flow_global=False):
    """Tên topic phải trùng các lớp được launch gắn vào costmap."""
    topics = {'/map': 'map'}
    if operating_area:
        topics['/warehouse/operating_area'] = 'map'
    for ns in namespaces:
        if traffic:
            topics['/'+ns+'/peer_costmap'] = 'map'
            if flow_global:
                topics['/'+ns+'/global_peer_costmap'] = 'map'
            topics['/'+ns+'/parked_costmap'] = 'map'
            if stationary:
                topics['/'+ns+'/stationary_body_costmap'] = 'map'
        topics['/'+ns+'/local_costmap/costmap_raw'] = ns+'/odom'
        topics['/'+ns+'/global_costmap/costmap_raw'] = 'map'
    return topics

class NavDataReadiness:
    # KHỞI TẠO: chuẩn bị dữ liệu, subscription/client/timer cần dùng; đọc phần này trước để biết đối tượng giữ những trạng thái nào.
    def __init__(self, node, namespaces, *, operating_area=True, traffic=True,
                 stationary=True, flow_global=False):
        from lifecycle_msgs.srv import GetState
        from nav2_msgs.msg import Costmap
        from nav_msgs.msg import OccupancyGrid
        from rclpy.qos import QoSProfile
        from rclpy.qos import ReliabilityPolicy
        from rclpy.qos import DurabilityPolicy
        from rosgraph_msgs.msg import Clock
        from tf2_ros import Buffer
        from tf2_ros import TransformListener
        from warehouse_sim.factory.configuration.robot_builder import NAVIGATION_NODES
        self.node, self.namespaces = node, namespaces
        self.clock = self.clock_at = None
        self.maps, self.pose_stamps = {}, {}
        self.required = required_maps(namespaces, operating_area, traffic, stationary, flow_global)
        self.tf = Buffer()
        self.listener = TransformListener(self.tf, node)
        self.subscriptions = []
        latched = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                             durability=DurabilityPolicy.TRANSIENT_LOCAL)
        live = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE)
        for topic in self.required:
            raw = topic.endswith('/costmap_raw')
            self.subscriptions.append(node.create_subscription(
                Costmap if raw else OccupancyGrid, topic,
                lambda msg, key=topic, is_raw=raw: self._map(key, msg, is_raw),
                live if raw else latched))
        self.subscriptions.append(node.create_subscription(
            Clock, '/clock', self._clock,
            QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT)))
        targets = ['/map_server']+(['/operating_area_map'] if operating_area else [])
        for ns in namespaces:
            targets += ['/'+ns+'/ground_truth_localizer']
            targets += ['/'+ns+'/'+name for _, name in NAVIGATION_NODES]
        self.clients = {target: node.create_client(GetState, target+'/get_state')
                        for target in targets}
        self.pending, self.states, self.next_query = {}, {}, 0.

    def _clock(self, msg):
        stamp = msg.clock.sec*10**9+msg.clock.nanosec
        if self.clock is not None and stamp < self.clock:
            self.tf.clear()
            self.maps.clear()
            self.pose_stamps.clear()
        if stamp != self.clock:
            self.clock_at = time.monotonic()
        self.clock = stamp

    def _map(self, topic, msg, raw):
        meta = msg.metadata if raw else msg.info
        width, height = (meta.size_x, meta.size_y) if raw else (meta.width, meta.height)
        if width <= 0 or height <= 0 or len(msg.data) != width*height:
            return
        stamp = msg.header.stamp.sec*10**9+msg.header.stamp.nanosec
        old = self.maps.get(topic)
        advanced = old[2] if old and old[0] == stamp else time.monotonic()
        self.maps[topic] = (stamp, msg.header.frame_id.lstrip('/'), advanced)

    def missing(self, now=None):
        from lifecycle_msgs.srv import GetState
        from rclpy.time import Time
        from tf2_ros import TransformException
        now = time.monotonic() if now is None else now
        missing = []
        if self.clock_at is None or now-self.clock_at > .6:
            missing.append('/clock:not_advancing')
        for topic, frame in self.required.items():
            item = self.maps.get(topic)
            if item is None:
                missing.append(topic+':missing')
            elif item[1] != frame:
                missing.append(topic+':wrong_frame')
            elif topic not in ('/map', '/warehouse/operating_area') and (
                    now-item[2] > 4. or self.clock is None or
                    abs(self.clock-item[0]) > 4_000_000_000):
                missing.append(topic+':stale')
        for ns in self.namespaces:
            try:
                transform = self.tf.lookup_transform('map', ns+'/base_footprint', Time())
                stamp = transform.header.stamp.sec*10**9+transform.header.stamp.nanosec
                old = self.pose_stamps.get(ns)
                advanced = old[1] if old and old[0] == stamp else now
                self.pose_stamps[ns] = (stamp, advanced)
                if (self.clock is None or abs(self.clock-stamp) > 500_000_000
                        or now-advanced > .6):
                    missing.append(ns+':tf_stale')
            except TransformException as error:
                missing.append(ns+':'+type(error).__name__)
        for name, (future, sent) in list(self.pending.items()):
            if future.done():
                try:
                    self.states[name] = (future.result().current_state.id, now)
                except Exception:
                    self.states.pop(name, None)
            elif now-sent <= 3.:
                continue
            else:
                future.cancel()
                self.states.pop(name, None)
            self.clients[name].remove_pending_request(future)
            self.pending.pop(name)
        if now >= self.next_query:
            self.next_query = now+1.
            for name, client in self.clients.items():
                if name not in self.pending and client.service_is_ready():
                    self.pending[name] = (client.call_async(GetState.Request()), now)
        for name in self.clients:
            state = self.states.get(name)
            if not state or state[0] != 3 or now-state[1] > 4.:
                missing.append(name+':not_verified_active')
        return missing

def nav_readiness_main(args=None):
    import rclpy
    from rclpy.node import Node
    rclpy.init(args=args)
    node = Node('warehouse_nav_data_guard')
    try:
        namespaces = json.loads(node.declare_parameter('namespaces_json', '[]').value)
        timeout = node.declare_parameter('timeout', 60.).value
        guard = NavDataReadiness(node, namespaces,
            operating_area=node.declare_parameter('operating_area', True).value,
            traffic=node.declare_parameter('traffic', True).value,
            stationary=node.declare_parameter('stationary', True).value,
            flow_global=node.declare_parameter('flow_global', False).value)
        began, stable, reported, report_at = time.monotonic(), None, None, 0.
        while rclpy.ok() and time.monotonic()-began < timeout:
            rclpy.spin_once(node, timeout_sec=.05)
            now = time.monotonic()
            missing = guard.missing(now)
            if not missing:
                stable = stable or now
                if now-stable >= 1.:
                    node.get_logger().info('NAV data ready: '+json.dumps(dict(
                        robots=namespaces, verified_topics=sorted(guard.required),
                        data_wait_seconds=round(now-began, 3))))
                    return 0
            else:
                stable = None
                message = ', '.join(missing)
                if message != reported and now >= report_at:
                    node.get_logger().info('NAV waiting for data: '+message)
                    reported, report_at = message, now+3.
        node.get_logger().error('NAV data startup blocked: '+', '.join(guard.missing()))
        return 2
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        return 130
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
