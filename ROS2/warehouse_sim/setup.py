# Khai báo cách colcon/setuptools cài package Python và các tài nguyên mô phỏng.
# File này phục vụ build/cài đặt; không tạo node ROS khi chỉ khai báo setup.

import os
from glob import glob
from setuptools import find_packages, setup

package_name = 'warehouse_sim'


def factory_data_files():
    """Giữ cây tài nguyên khi cài vào share/warehouse_sim/factory."""
    result = []
    for directory, subdirectories, files in os.walk('factory'):
        subdirectories[:] = [name for name in subdirectories if name != '__pycache__']
        sources = [os.path.join(directory, name) for name in sorted(files)
                   if not name.endswith('.pyc')]
        if sources:
            result.append((os.path.join('share', package_name, directory), sources))
    return sorted(result)


setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(exclude=['test', 'test.*', 'warehouse_sim.legacy', 'warehouse_sim.legacy.*']),
    # Bảng chuyển tên import cũ; thuật toán thực nằm trong factory/.
    package_data={package_name: ['factory/module_index.json']},
    # launch/world/map/param/config là tài nguyên dùng lúc chạy, cần cài vào
    # share/warehouse_sim.
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml', 'README.md']),
        (os.path.join('share', package_name, 'launch'), glob('launch/*.launch.py')),
        (os.path.join('share', package_name, 'docs'), ['docs/CODE_READING_GUIDE.md']),
    ] + factory_data_files(),
    # Đăng ký các lối tắt để ros2 run tìm được sau khi build và source workspace.
    scripts=['scripts/warehouse_layout_state',
             'scripts/warehouse_config_check',
             'scripts/warehouse_fleet', 'scripts/warehouse_fleet_check',
             'scripts/warehouse_fleet_control', 'scripts/warehouse_costmap_diagnostics',
             'scripts/warehouse_traffic_path_proxy', 'scripts/warehouse_ground_truth_localizer',
             'scripts/warehouse_fleet_startup', 'scripts/warehouse_nav_data_guard',
             'scripts/warehouse_factory_markers',
             'scripts/warehouse_factory_goal'],
    install_requires=['setuptools', 'PyYAML'],
    zip_safe=True,
    maintainer='vietanh',
    maintainer_email='vietanh@todo.todo',
    description='TODO: Package description',
    license='TODO: License declaration',
    extras_require={
        'test': [
            'pytest',
        ],
    },
    entry_points={
        'console_scripts': [
            'warehouse_battery_simulator = warehouse_sim.factory.simulation.battery:main',
        ],
    },
)
