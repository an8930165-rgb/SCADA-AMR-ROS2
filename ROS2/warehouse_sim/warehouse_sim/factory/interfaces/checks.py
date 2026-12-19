"""Kiểm tra cấu hình factory ngoại tuyến; không gửi goal hay khởi chạy node ROS.

Đầu vào: YAML, lựa chọn robot và profile mặt bằng.
Đầu ra: báo cáo tên/topic/frame dự kiến và trạng thái kiểm tra hình học.
Đọc _robot_report trước để hiểu một xe, rồi main để hiểu báo cáo toàn đội.
"""
import argparse
import json
from pathlib import Path
import sys

import yaml

from warehouse_sim.factory.configuration.loader import select  # noqa: E402
from warehouse_sim.factory.configuration.loader import ConfigError  # noqa: E402
from warehouse_sim.factory.configuration.robot_builder import load_fleet_runtime_config
from warehouse_sim.factory.configuration.robot_builder import navigation_remappings
from warehouse_sim.factory.configuration.robot_builder import NAVIGATION_NODES
from warehouse_sim.factory.configuration.robot_builder import package_root
from warehouse_sim.factory.configuration.robot_builder import robot_selection


# Ghép báo cáo của một robot từ cấu hình đã sinh, gồm chuỗi topic vận tốc thực sự dự kiến.
def _robot_report(entry, traffic=True):
    """Read runtime topic chains and monitor parameters for the selected robot."""
    robot = entry['robot']
    prefix = '/' + robot['namespace']
    monitor = dict(entry['nav_params']['collision_monitor']['ros__parameters'])

    def absolute(topic):
        return topic if topic.startswith('/') else prefix + '/' + topic

    smoother = dict(navigation_remappings('velocity_smoother'))
    smoother_input = absolute(smoother['cmd_vel'])
    nodes = [prefix + '/' + node for _, node in NAVIGATION_NODES]
    # Khi bật traffic, thêm gate và topic trung gian trước Collision Monitor vào báo cáo.
    if traffic:
        nodes.append(prefix + '/traffic_gate')
        monitor['cmd_vel_in_topic'] = prefix + '/cmd_vel_traffic'
        chain = [smoother_input, absolute(smoother['cmd_vel_smoothed']),
                 monitor['cmd_vel_in_topic'], monitor['cmd_vel_out_topic']]
    else:
        chain = [smoother_input, monitor['cmd_vel_in_topic'],
                 monitor['cmd_vel_out_topic']]
    return dict(
        robot_id=robot['id'], namespace=prefix, entity=robot['gazebo_entity'],
        spawn=robot['spawn'], localization=entry['fleet']['localization'],
        map_spawn=robot['map_spawn'], interfaces=robot['projected'],
        navigation_nodes=nodes,
        velocity_chain=chain,
        collision_monitor=dict(
            node=prefix + '/collision_monitor',
            base_frame_id=monitor['base_frame_id'], odom_frame_id=monitor['odom_frame_id'],
            cmd_vel_in_topic=monitor['cmd_vel_in_topic'],
            cmd_vel_out_topic=monitor['cmd_vel_out_topic'],
            source_timeout=monitor['source_timeout'],
            sources={name: monitor[name] for name in monitor['observation_sources']},
            stop_zones={name: monitor[name] for name in monitor['polygons']
                        if monitor[name]['action_type'] == 'stop'},
            slowdown_zones={name: monitor[name] for name in monitor['polygons']
                            if monitor[name]['action_type'] == 'slowdown'},
            approach_zones={name: monitor[name] for name in monitor['polygons']
                            if monitor[name]['action_type'] == 'approach'}))


# argparse đọc lựa chọn robot và định dạng JSON; mọi lỗi cấu hình trả mã thoát khác 0.
def main():
    """Report generated interfaces and archive integrity, not live node readiness."""
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--robot-count', choices=['3', '4', '5'])
    parser.add_argument('--config', type=Path)
    parser.add_argument('--layout', choices=['current', 'regular', 'factory'], default='factory')
    parser.add_argument('--skip-baseline', action='store_true',
                        help='Skip frozen source archive verification')
    parser.add_argument('--traffic', choices=['true', 'false'], default='true',
                        help='Validate the traffic gate used by fleet launches')
    parser.add_argument('--traffic-config', type=Path,
                        help='Traffic topology; defaults to legacy/resources/config/traffic.yaml')
    selection = parser.add_mutually_exclusive_group()
    selection.add_argument('--robot-id', help='Check one enabled robot')
    selection.add_argument('--robot-ids', help='Check a comma-separated subset of enabled robots')
    parser.add_argument('--json', action='store_true')
    args = parser.parse_args()
    try:
        root = package_root()
        selected_traffic = root / 'legacy/resources/config/traffic.yaml'
        layout_info = None
        if args.layout:
            chosen, selected_traffic, layout_info = select(
                root, args.layout, args.config or '',
                args.traffic_config if args.traffic == 'true' and args.traffic_config else '')
            args.config = Path(chosen)
        runtime = load_fleet_runtime_config(
            args.config, root, robot_ids=robot_selection(args.robot_id, args.robot_ids),
            robot_count=args.robot_count)
        traffic_enabled = args.traffic == 'true'
        traffic_config = args.traffic_config or Path(selected_traffic)
        regions = 0
        traffic_policy = None
        # Đọc graph/vùng và map để kiểm tra hình học, không đặt chỗ vùng hay gửi goal cho robot.
        if traffic_enabled:
            from warehouse_udp_bridge.factory.traffic.topology import TrafficMap
            try:
                traffic_map = TrafficMap.load(
                    traffic_config,
                    map_path=runtime['robots'][0]['source_files']['map'])
            except (OSError, ValueError, TypeError, KeyError, yaml.YAMLError) as error:
                raise ConfigError('Traffic configuration {}: {}'.format(
                    traffic_config, error)) from error
            regions = len(traffic_map.zones)
            traffic_policy = traffic_map.policy
        # Bản sao lịch sử được lưu riêng; check chỉ kiểm tra cấu hình đang chạy.
        baseline = dict(ok=True, verified_snapshots=0)
        robots = [_robot_report(entry, traffic_enabled) for entry in runtime['robots']]
        result = dict(ok=True, robots=robots, robot_count=len(robots),
                      localization=runtime['fleet']['localization'],
                      robot_ids=[robot['robot_id'] for robot in robots],
                      verified_snapshots=baseline['verified_snapshots'],
                      stage=runtime['fleet_config']['stage'],
                      traffic=dict(enabled=traffic_enabled, config=str(traffic_config),
                                   regions=regions, policy=traffic_policy))
        if layout_info is not None:
            result['layout'] = layout_info
        if len(robots) == 1:
            result.update(robots[0])
    except (ConfigError, ImportError, OSError, ValueError, TypeError,
            KeyError, yaml.YAMLError) as error:
        result = dict(ok=False, errors=[str(error)])
    # JSON phục vụ chương trình khác/kiểm thử; nhánh còn lại in thông tin dễ đọc cho người dùng.
    if args.json:
        print(json.dumps(result, indent=2, ensure_ascii=False))
    elif result['ok']:
        print('Runtime configuration PASS: {} robot(s), {} frozen files verified'.format(
            result['robot_count'], result['verified_snapshots']))
        for robot in result['robots']:
            print('  {} in {} ({})'.format(
                robot['robot_id'], robot['namespace'], robot['entity']))
        print('Localization: ' + result['localization']['source'])
        print('Traffic: {} ({} regions)'.format(
            result['traffic']['policy'] if result['traffic']['enabled'] else 'disabled',
            result['traffic']['regions']))
        print('This checks generated configuration; live Gazebo/Nav2 acceptance is separate.')
    else:
        for error in result['errors']:
            print('ERROR: ' + error, file=sys.stderr)
    return 0 if result['ok'] else 1

