from setuptools import find_packages, setup

package_name = 'inspection_pkg'

setup(
    name=package_name,
    version='0.1.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/launch', ['launch/inspection.launch.py']),
        ('share/' + package_name + '/config', ['config/waypoints.yaml',
                                               'config/calibration_poses.yaml',
                                               'config/site_markers_base_provisional.yaml']),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='inspection',
    maintainer_email='you@example.com',
    description='巡检任务包：arm_node + vision_node + task_node + calib_node',
    license='Apache-2.0',
    entry_points={
        'console_scripts': [
            'arm_node = inspection_pkg.arm_node:main',
            'vision_node = inspection_pkg.vision_node:main',
            'task_node = inspection_pkg.task_node:main',
            'record_waypoint = inspection_pkg.record_waypoint:main',
            'calib_node = inspection_pkg.calib_node:main',
            'align_node = inspection_pkg.align_node:main',
            'tf_from_calibration = inspection_pkg.tf_from_calibration:main',
            'site_inspection_walkthrough = inspection_pkg.site_inspection_walkthrough:main',
            'hardware_auto_inspection_v2 = inspection_pkg.hardware_auto_inspection_v2:main',
            'hardware_auto_inspection_v2_continuous = inspection_pkg.hardware_auto_inspection_v2_continuous:main',
        ],
    },
)
# 添加实机自动巡检入口点
# 在 console_scripts 中添加：
#     'hardware_auto_inspection = inspection_pkg.hardware_auto_inspection:main',
