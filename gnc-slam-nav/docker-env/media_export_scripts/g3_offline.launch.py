"""G3: A/B offline amb els NODES REALS de la 5d alimentats per un rosbag del vol d1 (sense Gazebo ni PX4).

Mateixos nodes i paràmetres que fita5d_smoke.launch.py (+ fita5c_nav3d.launch.py) per a la part de mapa:
  smoke_sim_node (scenario)          /lidar3d/points (bag, net) + /ground_truth/pose -> /lidar3d/points_degraded
  mmwave_radar_node                  /lidar3d/points + /ground_truth/pose -> /radar/points
  mapper_3d                          cloud_topic=/lidar3d/points_degraded, use_radar, smoke_filter=use_radar
  planner_3d_node (nice -n 5)        goal, pose_topic=/px4/pose, time_budget_ms=100 (com la 5d)
No hi ha path_follower_3d: res no vola. El bag aporta /px4/pose i /fmu/out/vehicle_attitude.

Ús (dins px4_ros2_sim):
  ros2 launch /workspace/media_export/g3_offline.launch.py use_radar:=false   # A (LiDAR sol)
  ros2 launch /workspace/media_export/g3_offline.launch.py use_radar:=true    # B (fusió)
"""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    def f(nom):
        return ParameterValue(LaunchConfiguration(nom), value_type=float)

    radar = ParameterValue(LaunchConfiguration('use_radar'), value_type=bool)
    return LaunchDescription([
        DeclareLaunchArgument('use_radar', default_value='true'),
        DeclareLaunchArgument('smoke_scenario', default_value='sector_hesco'),
        DeclareLaunchArgument('goal_x', default_value='-9.125'),
        DeclareLaunchArgument('goal_y', default_value='-2.75'),
        DeclareLaunchArgument('goal_z', default_value='2.0'),
        Node(package='drone_slam_nav', executable='smoke_sim_node', output='screen',
             parameters=[{'scenario': LaunchConfiguration('smoke_scenario')}]),
        Node(package='drone_slam_nav', executable='mmwave_radar_node', output='screen'),
        Node(package='drone_slam_nav', executable='mapper_3d', output='screen',
             parameters=[{'cloud_topic': '/lidar3d/points_degraded', 'use_radar': radar,
                          'smoke_filter': radar}]),
        Node(package='drone_slam_nav', executable='planner_3d_node', output='screen',
             prefix='nice -n 5',
             parameters=[{'goal_x': f('goal_x'), 'goal_y': f('goal_y'), 'goal_z': f('goal_z'),
                          'pose_topic': '/px4/pose', 'time_budget_ms': 100.0}]),
    ])
