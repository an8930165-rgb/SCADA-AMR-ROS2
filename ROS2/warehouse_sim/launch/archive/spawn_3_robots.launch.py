# Launch ba robot kiểu cũ dùng tên tb1/tb2/tb3, giữ để tham khảo.
# warehouse_fleet hiện dùng warehouse_fleet_sim.launch.py và robots.yaml với robot_1/2/3.
# Không chạy hai launch mô phỏng cùng lúc trên cùng Gazebo/domain.

import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription, GroupAction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import Node, PushRosNamespace


# SDF mô tả mô hình và plugin Gazebo. Bản tạm sửa frame odom/base để robot không trùng tên TF.
def patch_sdf_frames(sdf_path, namespace, tmp_dir='/tmp'):
    """Ghi bản SDF tạm với các frame riêng theo namespace của robot."""
    with open(sdf_path, 'r') as f:
        content = f.read()

    insert = (
        f'<odometry_frame>{namespace}/odom</odometry_frame>\n'
        f'      <robot_base_frame>{namespace}/base_footprint</robot_base_frame>'
    )
    # Chèn cấu hình frame vào plugin phát odometry; dữ liệu mô hình gốc không bị ghi đè.
    content = content.replace(
        '<publish_odom_tf>true</publish_odom_tf>',
        '<publish_odom_tf>true</publish_odom_tf>\n      ' + insert
    )

    out_path = os.path.join(tmp_dir, f'{namespace}_model.sdf')
    with open(out_path, 'w') as f:
        f.write(content)
    return out_path


def generate_launch_description():
    pkg_warehouse_sim = get_package_share_directory('warehouse_sim')
    pkg_tb3_gazebo = get_package_share_directory('turtlebot3_gazebo')

    tb3_model = os.environ.get('TURTLEBOT3_MODEL', 'burger')
    base_sdf_path = os.path.join(
        pkg_tb3_gazebo, 'models', f'turtlebot3_{tb3_model}', 'model.sdf'
    )

    world_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(pkg_warehouse_sim, 'launch', 'warehouse_world.launch.py')
        )
    )

    # Danh sách cứng gồm tên và vị trí; khác bản fleet mới đọc cấu hình YAML.
    robots = [
        {'name': 'tb1', 'x': -1.5, 'y': 0.0},
        {'name': 'tb2', 'x': 0.0,  'y': 0.0},
        {'name': 'tb3', 'x': 1.5,  'y': 0.0},
    ]

    actions = [world_launch]

    for r in robots:
        patched_sdf_path = patch_sdf_frames(base_sdf_path, r['name'])

        # GroupAction gom các tác vụ của một robot, PushRosNamespace thêm tiền tố cho tên ROS.
        # Namespace tên topic và tiền tố frame trong bản tin là hai việc phải cấu hình riêng.
        group = GroupAction([
            PushRosNamespace(r['name']),
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(
                    os.path.join(pkg_tb3_gazebo, 'launch', 'robot_state_publisher.launch.py')
                ),
                launch_arguments={
                    'use_sim_time': 'true',
                    'frame_prefix': r['name'],
                }.items()
            ),
            # spawn_entity.py tạo một entity từ SDF đã sửa và vị trí tương ứng.
            Node(
                package='gazebo_ros',
                executable='spawn_entity.py',
                arguments=[
                    '-entity', f"{r['name']}_{tb3_model}",
                    '-file', patched_sdf_path,
                    '-robot_namespace', r['name'],
                    '-x', str(r['x']),
                    '-y', str(r['y']),
                    '-z', '0.01',
                ],
                output='screen',
            ),
        ])
        actions.append(group)

    return LaunchDescription(actions)
