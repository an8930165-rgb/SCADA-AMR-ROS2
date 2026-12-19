# Cấu hình đóng gói Python cho colcon; không phải chương trình mô phỏng chạy liên tục.
# console_scripts nối tên ros2 run với hàm main trong module tương ứng.
from setuptools import find_packages, setup

package_name = 'warehouse_udp_bridge'

setup(
    name=package_name,
    version='0.3.0',
    packages=find_packages(exclude=['test']),
    # Bảng chuyển tên import cũ; thuật toán thực nằm trong factory/.
    package_data={package_name: ['factory/module_index.json']},
    # Chép metadata vào share để ROS 2 nhận diện package sau khi colcon build.
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml', 'README.md']),
        ('share/' + package_name + '/docs', ['docs/CODE_READING_GUIDE.md']),
        ('share/' + package_name + '/warehouse_udp_bridge',
         ['warehouse_udp_bridge/README.md']),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='vietanh',
    maintainer_email='vietanh@todo.todo',
    description='ROS telemetry and deliberate Nav2 operator control over UDP.',
    license='UNLICENSED',
    tests_require=['pytest'],
    entry_points={
        # Ví dụ ros2 run warehouse_udp_bridge udp_fleet sẽ gọi factory.application.gateway.main().
        'console_scripts': [
            'udp_probe = warehouse_udp_bridge.tools.udp_probe_node:main',
            'udp_monitor = warehouse_udp_bridge.factory.robot.context:main',
            'udp_fleet = warehouse_udp_bridge.factory.application.gateway:main',
            'udp_fleet_legacy = warehouse_udp_bridge.factory.application.backend:legacy_main',
            'fleet_runtime = warehouse_udp_bridge.factory.application.runtime:main',
            'traffic_service = warehouse_udp_bridge.factory.application.traffic_service:main',
            'traffic_gate = warehouse_udp_bridge.factory.traffic.gate:main',
            'safe_path_server = warehouse_udp_bridge.legacy.safe_path_server:main',
            'fleet_peer_obstacles = warehouse_udp_bridge.factory.traffic.obstacles:main',
        ],
    },
)
