from glob import glob

from setuptools import find_packages, setup

package_name = 'drone_slam_nav'

setup(
    name=package_name,
    version='0.1.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/config', glob('config/*.yaml') + glob('config/*.rviz')),
        ('share/' + package_name + '/launch', glob('launch/*.launch.py')),
    ],
    install_requires=['setuptools'],
    extras_require={'test': ['pytest']},
    zip_safe=True,
    maintainer='jofrelazaro',
    maintainer_email='jofrelazaro@todo.todo',
    description='EKF, mapa d\'ocupació i A* per navegar un x500 amb PX4 (Offboard).',
    license='TODO',
    entry_points={
        'console_scripts': [
            'offboard_test = drone_slam_nav.offboard_test:main',
            'ground_truth = drone_slam_nav.ground_truth:main',
            'beacon_sensor = drone_slam_nav.beacon_sensor:main',
            'ekf_node = drone_slam_nav.ekf_node:main',
            'ekf_monitor = drone_slam_nav.ekf_monitor:main',
            'mapper = drone_slam_nav.mapper:main',
            'planner_node = drone_slam_nav.planner_node:main',
            'path_follower = drone_slam_nav.path_follower:main',
            'nav_monitor = drone_slam_nav.nav_monitor:main',
            'odom_monitor = drone_slam_nav.odom_monitor:main',
            'ground_filter = drone_slam_nav.ground_filter_node:main',
            'lidar_stabilizer = drone_slam_nav.lidar_stabilizer:main',
            'ev_publisher = drone_slam_nav.ev_publisher:main',
            'ev_monitor = drone_slam_nav.ev_monitor:main',
            'vigilant = drone_slam_nav.vigilant:main',
            'gps_attacker = drone_slam_nav.gps_attacker:main',
            'fdir_node = drone_slam_nav.fdir_node:main',
            'fdir_monitor = drone_slam_nav.fdir_monitor:main',
            'px4_pose = drone_slam_nav.px4_pose_node:main',
            'waypoint_flyer = drone_slam_nav.waypoint_flyer:main',
            'mapper_3d = drone_slam_nav.mapper_3d:main',
            'planner_3d_node = drone_slam_nav.planner_3d_node:main',
            'path_follower_3d = drone_slam_nav.path_follower_3d:main',
            'smoke_sim_node = drone_slam_nav.smoke_sim_node:main',
            'mmwave_radar_node = drone_slam_nav.mmwave_radar_node:main',
            'doppler_ego = drone_slam_nav.doppler_ego_node:main',
        ],
    },
)
