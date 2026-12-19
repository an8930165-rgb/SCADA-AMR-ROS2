# SIM của đội robot: mở một Gazebo/world, rồi tạo từng robot từ robots.yaml.
# Gazebo mô phỏng vật lý/cảm biến và P3D khi chọn ground truth; nav chạy localizer/Nav2.

"""Launch one shared warehouse and the selected Burgers with isolated ROS names."""

from pathlib import Path
import tempfile
import json

from ament_index_python.packages import get_package_share_directory
from warehouse_sim.factory.configuration.loader import from_launch

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction
from launch.actions import RegisterEventHandler
from launch.event_handlers import OnProcessExit, OnShutdown
from launch.events import Shutdown
from launch.actions import EmitEvent
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue

from warehouse_sim.factory.configuration.robot_builder import load_fleet_runtime_config
from warehouse_sim.factory.configuration.robot_builder import package_root
from warehouse_sim.factory.configuration.robot_builder import robot_selection
from warehouse_sim.factory.configuration.robot_builder import write_ground_truth_world
from warehouse_sim.factory.configuration.robot_builder import write_runtime_files


# Hàm được OpaqueFunction gọi sau khi launch đã đọc các đối số từ terminal.
def _launch(context):
    config_path, selected_traffic, layout_info = from_launch(context, package_root())
    selected = robot_selection(LaunchConfiguration('robot_id').perform(context),
                               LaunchConfiguration('robot_ids').perform(context))
    # Đọc robot được bật và tạo dữ liệu riêng: namespace, frame, SDF và URDF.
    runtime = load_fleet_runtime_config(
        config_path, package_root(),
        robot_ids=selected, robot_count=context.launch_configurations.get('robot_count', ''))
    if layout_info['layout_id'] == 'factory':
        layout_info['active_robot_ids'] = [item['robot']['id'] for item in runtime['robots']]
    # File mô hình được sinh trong thư mục tạm; không sửa mô hình TurtleBot3 gốc.
    temporary = tempfile.TemporaryDirectory(prefix='warehouse_fleet_sim_')
    world = runtime['source_files']['world']
    # Tùy chọn phục vụ đo kiểm: tạo bản world tạm có topic vị trí thật của Gazebo.
    # Vị trí thật này không thay cho vị trí AMCL dùng trong điều hướng/SCADA.
    if LaunchConfiguration('publish_entity_states').perform(context).lower() == 'true':
        world = str(write_ground_truth_world(world, temporary.name))

    def cleanup(_context):
        temporary.cleanup()
        return []

    # IncludeLaunchDescription gọi tiếp launch Gazebo có sẵn, truyền đường dẫn world.
    gazebo_launch = Path(get_package_share_directory('gazebo_ros')) / 'launch/gazebo.launch.py'
    simulator = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(str(gazebo_launch)),
        launch_arguments={
            'world': world,
            'gui': LaunchConfiguration('gui'),
            'server_required': 'true',
            'params_file': str(package_root()/'factory/config/simulation.yaml'),
        }.items())

    # Spawn là tiến trình ngắn hạn: tạo entity xong thì thoát. Thoát lỗi sẽ dừng launch.
    def spawn_finished(event, _context):
        if event.returncode:
            return [EmitEvent(event=Shutdown(reason='Fleet robot spawn failed'))]
        return []

    actions = [
        RegisterEventHandler(OnShutdown(on_shutdown=[OpaqueFunction(function=cleanup)])),
        simulator,
    ]
    # Mỗi vòng lặp tạo một entity và một robot_state_publisher trong namespace riêng.
    for robot_runtime in runtime['robots']:
        robot = robot_runtime['robot']
        paths = write_runtime_files(robot_runtime, temporary.name)
        # Đọc cấu trúc URDF và phát TF giữa các bộ phận robot; TF dùng topic chung, frame có
        # tiền tố.
        state_publisher = Node(
            package='robot_state_publisher', executable='robot_state_publisher',
            name='robot_state_publisher', namespace=robot['namespace'], output='screen',
            parameters=[{'use_sim_time': True,
                         'publish_frequency': robot_runtime['publication_rates'].get('state', 20.),
                         'robot_description': ParameterValue(
                             robot_runtime['urdf_xml'], value_type=str),
                         'frame_prefix': robot_runtime['frame_prefix']}],
            remappings=[('tf', '/tf'), ('tf_static', '/tf_static')])
        # Đặt robot vào world tại x/y/yaw cấu hình (mét/radian). Plugin trong SDF sẽ phát
        # scan/odom.
        spawn = Node(
            package='gazebo_ros', executable='spawn_entity.py', name='spawn_entity',
            namespace=robot['namespace'], output='screen',
            arguments=['-entity', robot['gazebo_entity'], '-file', str(paths['sdf']),
                       '-x', str(robot['spawn']['x']), '-y', str(robot['spawn']['y']),
                       '-z', '0.01', '-Y', str(robot['spawn']['yaw']), '-timeout', '60.0'])
        actions.extend([
            RegisterEventHandler(OnProcessExit(target_action=spawn, on_exit=spawn_finished)),
            state_publisher, spawn,
        ])
    actions.append(Node(
        package='warehouse_sim', executable='warehouse_layout_state',
        name='warehouse_sim_layout', output='screen',
        parameters=[{'identity_json': json.dumps(layout_info),
                     'topic': '/warehouse/sim_layout'}]))
    if layout_info['layout_id'] == 'factory':
        if context.launch_configurations.get('battery', 'true').lower() == 'true':
            battery_config = context.launch_configurations.get('battery_config', '')
            actions.append(Node(
                package='warehouse_sim', executable='warehouse_battery_simulator', output='screen',
                parameters=[{'use_sim_time': True,
                             'config_file': battery_config or str(package_root()/'factory/config/battery.yaml'),
                             'stations_file': str(package_root()/'factory/config/layout.yaml'),
                             'robots_json': ParameterValue(json.dumps([
                                 dict(id=r['robot']['id'], namespace=r['robot']['namespace'])
                                 for r in runtime['robots']]), value_type=str)}]))
        actions.append(
            Node(
                package='warehouse_sim', executable='warehouse_factory_markers', output='screen',
                parameters=[{'use_sim_time': True,
                             'stations_file': str(
                                 package_root() / 'factory/config/layout.yaml')}]))
    return actions


# Đây là điểm vào mà ros2 launch tìm. Các đối số chỉ khai báo cách chạy, chưa tạo robot ngay.
def generate_launch_description():
    """Expose configuration selection and an optional headless Gazebo client."""
    return LaunchDescription([
        DeclareLaunchArgument(
            'layout', default_value='factory', choices=[
                '', 'current', 'regular', 'factory']),
        DeclareLaunchArgument('robot_count', default_value='', choices=['', '3', '4', '5'],
                              description='Factory: number of active robots; empty uses YAML'),
        DeclareLaunchArgument('battery', default_value='true', choices=['true', 'false']),
        DeclareLaunchArgument('battery_config', default_value=''),
        DeclareLaunchArgument('config', default_value='',
                              description='Fleet YAML; launch all enabled robots by default'),
        DeclareLaunchArgument('robot_id', default_value='',
                              description='Optional single enabled robot ID'),
        DeclareLaunchArgument('robot_ids', default_value='',
                              description='Comma-separated enabled IDs; exclusive with robot_id'),
        DeclareLaunchArgument('gui', default_value='true',
                              description='Start the Gazebo graphical client'),
        DeclareLaunchArgument('publish_entity_states', default_value='false',
                              choices=['true', 'false'],
                              description='Publish optional /warehouse_ground_truth/model_states'),
        OpaqueFunction(function=_launch),
    ])
