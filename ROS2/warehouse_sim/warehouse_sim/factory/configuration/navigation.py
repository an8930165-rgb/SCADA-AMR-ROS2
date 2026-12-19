"""Ghép tham số Nav2 factory trước khi tạo các node.

Đầu vào: cấu hình một robot, hình học giao thông và lựa chọn của launch.
Đầu ra: cập nhật nav_params tại chỗ; không tạo node và không phát vận tốc.
"""
from warehouse_sim.factory.configuration.robot_builder import package_root


def configure_navigation(robot_runtime, topology, *, traffic, operating_map, fleet_count):
    # 1. Xác định robot; các topic/frame phải thuộc đúng namespace này.
    namespace = robot_runtime['robot']['namespace']
    # 2. Nạp các giá trị cố định từ YAML; phần dưới chỉ ghép tính năng/namespace.
    profile = robot_runtime.get('factory_profile', {})
    if fleet_count == 5:
        # 5 BT chạy 100 Hz tạo nhiều tick không cần thiết: controller
        # vẫn 10 Hz và RateController XML vẫn xin đường 1 Hz. Chỉ đội
        # 5 xe dùng BT 20 Hz; 3/4 xe giữ đúng giá trị YAML hiện tại.
        robot_runtime['nav_params']['bt_navigator']['ros__parameters'][
            'bt_loop_duration'] = profile.get('bt_loop_duration_five_ms', 50)
    if operating_map:
        # Vùng hoạt động là quy tắc mặt bằng, vẫn áp dụng khi người vận
        # hành tắt traffic để gửi goal trực tiếp từ RViz.
        for kind in ('local_costmap', 'global_costmap'):
            costmap = robot_runtime['nav_params'][kind][kind]['ros__parameters']
            costmap['plugins'].insert(0, 'operating_area_layer')
            costmap['use_maximum'] = True
            costmap['operating_area_layer'] = {
                'plugin': 'nav2_costmap_2d::StaticLayer', 'enabled': True,
                'map_topic': '/warehouse/operating_area',
                'map_subscribe_transient_local': True,
                'subscribe_to_updates': False,
                'footprint_clearing_enabled': False}
    # Khi bật gate, Collision Monitor nhận cmd_vel_traffic thay cho cmd_vel_raw.
    # Chuỗi: controller → smoother → traffic_gate → collision_monitor → Gazebo.
    if traffic:
        robot_runtime['nav_params']['collision_monitor']['ros__parameters'][
            'cmd_vel_in_topic'] = 'cmd_vel_traffic'
        if getattr(topology, 'spatial', {}).get('native_navigation', False):
            # Gate giữ nguyên scan bình thường. Chỉ khi có quyền lùi,
            # nó kiểm đoạn quét để bỏ phần đệm đang rời xa an toàn.
            robot_runtime['nav_params']['collision_monitor']['ros__parameters'][
                'scan']['topic'] = '/' + namespace + '/scan_collision'
        if topology.policy == 'spatial_horizon':
            navigator = robot_runtime['nav_params']['bt_navigator']['ros__parameters']
            navigator['default_nav_to_pose_bt_xml'] = str(
                package_root() / ('legacy/resources/config/navigate_to_pose_continuous.xml'
                                  if topology.spatial.get('continuous_tracking', False)
                                  else 'legacy/resources/config/navigate_to_pose_safe.xml'))
            if topology.spatial.get('simple_traffic'):
                navigator['default_nav_to_pose_bt_xml'] = str(package_root() / 'factory/behavior_trees/navigate.xml')
                # Khai báo riêng plugin_lib_names thay thế mặc định của Humble.
                # Nạp đủ thư viện chuẩn trước khi thêm node chờ của factory.
                if 'plugin_lib_names' not in navigator:
                    import yaml
                    from pathlib import Path
                    from ament_index_python.packages import get_package_share_directory
                    defaults = Path(get_package_share_directory('nav2_bringup')) / 'params/nav2_params.yaml'
                    navigator['plugin_lib_names'] = yaml.safe_load(defaults.read_text())[
                        'bt_navigator']['ros__parameters']['plugin_lib_names']
                navigator['plugin_lib_names'].append('warehouse_traffic_wait_bt_node')
            # Proxy lập đường là node Python bất đồng bộ. Hạn ACK 20 ms
            # của mẫu quá ngắn khi ba stack chạy cùng lúc, khiến BT gọi
            # spin/backup dù đường vẫn hợp lệ. Đây là hạn ACK (ms), không
            # thay hạn tìm đường 6 s hoặc bỏ kiểm tra độ mới/safety gate.
            navigator['default_server_timeout'] = profile.get('bt_server_timeout_ms', 1000)
            controller = robot_runtime['nav_params']['controller_server']['ros__parameters']
            # Nav2 dừng trong 4 cm, chừa 1 cm cho sai lệch AMCL lúc bridge
            # xác nhận giới hạn công khai 5 cm. Giữ stateful để bước quay
            # cuối thống nhất với RotateToGoal của DWB, không khóa hai cơ chế.
            stop_xy = .8 * topology.spatial['arrival_xy_tolerance']
            stop_yaw = .8 * topology.spatial['arrival_yaw_tolerance']
            controller['goal_checker']['xy_goal_tolerance'] = stop_xy
            controller['goal_checker']['yaw_goal_tolerance'] = stop_yaw
            # RotateToGoal chỉ chốt quay khi còn cách đích 3 cm, chừa 1 cm
            # so với goal checker 4 cm. Nếu hai ngưỡng bằng nhau, bước đầu
            # quay có thể làm XY trôi ra ngoài nhưng critic đã khóa tiến.
            controller['FollowPath']['xy_goal_tolerance'] = .75 * stop_xy
            if topology.spatial.get('native_navigation'):
                # Path mới đã giữ đúng đích gốc. DWB và goal checker
                # phải cùng chuyển sang quay trong 4 cm; lệch 3/4 cm
                # khiến robot ở khoảng giữa cố chỉnh XY thay vì căn yaw.
                controller['FollowPath']['xy_goal_tolerance'] = stop_xy
                docking = getattr(topology, 'dock_routes', None)
                if docking is not None and docking.enabled:
                    # Shim xoay theo hướng đầu tuyến rồi giao lại DWB.
                    # Dùng API Humble: controller chính chia sẻ namespace
                    # FollowPath, giữ các tham số bám đường/goal checker.
                    controller['FollowPath'].update(profile['rotation_shim'])
                    # Hai controller riêng giữ trạng thái RotateToGoal
                    # riêng; không đổi tham số runtime giữa hai chặng.
                    from copy import deepcopy
                    controller['controller_plugins'].append('FollowWaypoint')
                    controller['FollowWaypoint'] = deepcopy(controller['FollowPath'])
                    controller['FollowWaypoint']['xy_goal_tolerance'] = (
                        docking.waypoint_xy_tolerance)
                    controller['goal_checker_plugins'].append('waypoint_goal_checker')
                    controller['waypoint_goal_checker'] = deepcopy(controller['goal_checker'])
                    controller['waypoint_goal_checker'].update(
                        xy_goal_tolerance=docking.waypoint_xy_tolerance,
                        yaw_goal_tolerance=docking.waypoint_yaw_tolerance)

            # Chuyển động chậm hợp lệ vẫn phải được ghi nhận. Adapter còn
            # kiểm tiến gần đích để dao động tại chỗ không được tính tiến triển.
            controller['progress_checker']['required_movement_radius'] = profile.get('progress_radius_m', .02)
            # Khi bị giới hạn gia tốc, cùng co vận tốc tiến/quay để
            # giữ độ cong quỹ đạo thay vì làm lệch cung ở đầu góc rẽ.
            if topology.spatial.get('continuous_tracking', False):
                robot_runtime['nav_params']['velocity_smoother'][
                    'ros__parameters']['scale_velocities'] = True
            # Gazebo cung cấp odometry không có nhiễu encoder thực. Alpha
            # 0,2 của mẫu làm tập hạt trôi quá rộng khi đi sát kệ.
            # Chỉ tuning fleet mô phỏng; mẫu single vẫn được giữ nguyên.
            amcl = robot_runtime['nav_params']['amcl']['ros__parameters']
            for alpha in ('alpha1', 'alpha2', 'alpha3', 'alpha4', 'alpha5'):
                amcl[alpha] = 0.01
            # NavFn có thể lặp gradient khi costmap động chứa robot khác:
            # có potential hợp lệ nhưng không trích xuất được đường đi.
            # Smac2D dùng A* lưới và smoother của Nav2, vẫn đọc đúng costmap
            # của robot này. Chỉ đổi YAML tạm cho fleet có điều phối spatial;
            # giữ tên GridBased để BT/action và mẫu single robot dùng như cũ.
            planner = robot_runtime['nav_params']['planner_server']['ros__parameters']
            planner['GridBased'] = {
                'plugin': 'nav2_smac_planner/SmacPlanner2D',
                'tolerance': topology.spatial['arrival_xy_tolerance'],
                'allow_unknown': False,
                'downsample_costmap': False, 'downsampling_factor': 1,
                # Hệ số 16 ưu tiên tuyến có khoảng hở ở góc kệ.
                # Proxy vẫn kiểm riêng đĩa thân + biên 0,16 m trên PGM.
                'cost_travel_multiplier': 16.0, 'max_iterations': 1000000,
                'max_on_approach_iterations': 1000, 'max_planning_time': 2.0,
                'use_final_approach_orientation': False,
                'smoother': {'max_iterations': 1000, 'tolerance': 1.0e-10,
                             'w_smooth': 0.3, 'w_data': 0.2, 'do_refinement': True}}
            if topology.spatial.get('native_navigation'):
                # NavFn là mẫu trước điều phối và đã được thử đối chứng.
                # Smac có thể từ chối start ở cost 253 dù local/lidar còn
                # khoảng hở vật lý. Native mode không thêm A* riêng hoặc
                # sửa chi phí bản đồ để ép planner chấp nhận.
                planner['GridBased'] = {
                    'plugin': 'nav2_navfn_planner/NavfnPlanner',
                    'tolerance': topology.spatial['arrival_xy_tolerance'],
                    'use_astar': False, 'allow_unknown': False}
            padding = topology.spatial['wall_margin']
        for kind in ('local_costmap', 'global_costmap'):
            costmap = robot_runtime['nav_params'][kind][kind]['ros__parameters']
            # Planner và coordinator phải thống nhất kích thước. Nếu planner
            # dùng thân nhỏ hơn, đường hợp lệ của Nav2 có thể bị từ chối vì
            # sát kệ khi bridge kiểm tra lại. Chỉ áp dụng bản tham số tạm.
            costmap['robot_radius'] = (
                topology.navigation_robot_radius
                if topology.policy == 'spatial_horizon' else topology.robot_radius)
            if topology.policy == 'spatial_horizon':
                # Gate kiểm đĩa thân + biên với hình vuông ô PGM trên toàn
                # đoạn. Global không cần đệm một ô của workaround NavFn cũ.
                if not topology.spatial.get('native_navigation'):
                    costmap['footprint_padding'] = padding
                # Native giữ padding từ YAML mẫu (0,01 m). Gate chỉ kiểm
                # quyền; biên tường của các tuyến nhường tự tạo vẫn riêng.
                # Dùng đúng YAML, không tự nâng 0,25 lên 0,30 m. Từ chối
                # cấu hình quá nhỏ thay vì cắt mất vùng cấm quanh thân.
                inflation = costmap['inflation_layer']['inflation_radius']
                minimum_radius = costmap['robot_radius'] + costmap['footprint_padding']
                if inflation < minimum_radius:
                    raise ValueError(
                        f'{namespace}/{kind}: inflation_radius={inflation} nhỏ hơn '
                        f'robot_radius + footprint_padding={minimum_radius}')
            layers = costmap['plugins']
            layers.insert(layers.index('inflation_layer'), 'peer_layer')
            # Humble đọc use_maximum ở cấp costmap. Không overwrite lớp
            # tường/lidar khi gộp snapshot peer; ô -1 của peer không xóa map.
            costmap['use_maximum'] = True
            costmap['peer_layer'] = {
                'plugin': 'nav2_costmap_2d::StaticLayer', 'enabled': True,
                'map_topic': '/' + namespace + '/peer_costmap',
                'map_subscribe_transient_local': True,
                'subscribe_to_updates': False,
                'footprint_clearing_enabled': False}
            if kind == 'global_costmap' and topology.spatial.get('same_direction', {}).get('enabled'):
                # Chỉ planner được bỏ peer cùng chiều đang di chuyển đã có
                # hợp đồng flow. Local/lidar/collision monitor giữ đủ thân.
                costmap['peer_layer']['map_topic'] = '/'+namespace+'/global_peer_costmap'
            if kind == 'local_costmap' and topology.spatial.get('stationary_yield'):
                layers.insert(layers.index('inflation_layer'), 'stationary_peer_layer')
                costmap['stationary_peer_layer'] = {
                    'plugin': 'nav2_costmap_2d::StaticLayer', 'enabled': True,
                    'map_topic': '/' + namespace + '/stationary_body_costmap',
                    'map_subscribe_transient_local': True,
                    'subscribe_to_updates': False,
                    'footprint_clearing_enabled': False}
            if (kind == 'global_costmap' and topology.policy == 'spatial_horizon'
                    and topology.spatial.get('native_navigation')):
                # Vùng cấm cho TÂM xe quanh robot đã đỗ: planner phải tìm
                # đường vòng đáp ứng cùng khoảng cách với coordinator.
                # Đặt sau inflation để không cộng footprint lần thứ hai;
                # local costmap và lidar vẫn xử lý thân xe/vật cản thật.
                layers.append('parked_layer')
                costmap['parked_layer'] = {
                    'plugin': 'nav2_costmap_2d::StaticLayer', 'enabled': True,
                    'map_topic': '/' + namespace + '/parked_costmap',
                    'map_subscribe_transient_local': True,
                    'subscribe_to_updates': False,
                    'footprint_clearing_enabled': False}
                if topology.spatial.get('factory_coordination') and not topology.spatial.get('simple_traffic'):
                    # Vùng cấm cho TÂM planner tránh quyền đã cấp của peer.
                    # Đặt sau inflation để không cộng biên hai lần; local
                    # vẫn dùng lidar/thân xe và gate kiểm chuyển động thật.
                    layers.append('traffic_reservation_layer')
                    costmap['traffic_reservation_layer'] = {
                        'plugin': 'nav2_costmap_2d::StaticLayer', 'enabled': True,
                        'map_topic': '/' + namespace + '/traffic_reservation_costmap',
                        'map_subscribe_transient_local': True,
                        'subscribe_to_updates': False,
                        'footprint_clearing_enabled': False}
            # Chỉ costmap nhận lidar đã bỏ điểm thuộc thân peer. AMCL và
            # Collision Monitor giữ /scan gốc để định vị và kiểm va chạm.
            scan = costmap['obstacle_layer']['scan']
            scan['topic'] = '/' + namespace + '/scan_costmap'
            scan['expected_update_rate'] = 0.5
        monitor = robot_runtime['nav_params']['collision_monitor']['ros__parameters']
        monitor['observation_sources'].append('peer_scan')
        monitor['peer_scan'] = {'type': 'scan',
                                'topic': '/' + namespace + '/peer_scan', 'enabled': True}
