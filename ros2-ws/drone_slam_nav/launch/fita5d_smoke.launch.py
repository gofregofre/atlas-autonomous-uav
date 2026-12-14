"""Fita 5d, Fase 38: navegació 3D SENSE GPS amb FUM + radar mmWave de 77 GHz (fusió 2 capes).

Requisit: el mateix que la 5c (fita5c_nav3d.launch.py): simulació amb start_px4_lidar3d.sh,
PX4_GZ_MODEL_SDF=x500_lidar3d_rng, PX4_PARAMS=sense_gps_rng, i QGroundControl connectat.

Engega en UN sol `ros2 launch` (cap procés nou en vol, D8 / DIARI §24/§25):
  - fita5c_nav3d.launch.py (5a + 5c, sense el seu RViz) amb:
      lidar_input  = /lidar3d/points_degraded si smoke_odom:=true (D2: KISS-ICP veu el fum)
      mapper_cloud = /lidar3d/points_degraded (el mapa veu el fum)
      use_radar / smoke_filter -> mapper_3d (fusió L_lidar + L_radar, D7)
  - "MÓN" (com Gazebo; el cervell no els llegeix mai):
      smoke_sim_node     /lidar3d/points (net) + /ground_truth/pose -> /lidar3d/points_degraded,
                         /smoke/markers (escenari `smoke_scenario` de config/smoke_zones.yaml)
      mmwave_radar_node  /lidar3d/points (net: 77 GHz travessa el fum) -> /radar/points,
                         /radar/fov_marker
  - doppler_ego (cervell): /radar/points -> /radar/ego_velocity (només es mesura; no va a PX4)
  - path_follower_3d NOMÉS amb follower:=true (VOLA!). Per defecte follower:=false.
  - RViz2 (rviz:=true) amb config/fita5d.rviz

Comparativa A/B amb UN sol paràmetre:
  use_radar:=false  -> mapper de la 5c (LiDAR sol, sense detector de fum): mur fantasma al fum
  use_radar:=true   -> detector de fum + radar + ray-clearing D7 (per defecte)
  (smoke_filter per defecte = use_radar; smoke_filter:=true use_radar:=false = detector sol)

Ús:
  ros2 launch drone_slam_nav fita5d_smoke.launch.py                               # només calcula
  ros2 launch drone_slam_nav fita5d_smoke.launch.py use_radar:=false              # A (LiDAR sol)
  ros2 launch drone_slam_nav fita5d_smoke.launch.py goal_x:=-9.125 goal_y:=-2.75  # objectiu
  ... follower:=true land_after:=8        # VOLA (només des de scripts/vol_fita5d_smoke.sh)
Pressupost de l'A*: plan_budget_ms (per defecte 100 ms; 5c 60 ms, DIARI §58).
MAI canviar l'escenari de fum ni use_radar amb el dron en l'aire (D8): es fixen en engegar.
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, GroupAction, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PythonExpression
from launch_ros.actions import Node

DEGRADAT = '/lidar3d/points_degraded'


def generate_launch_description():
    share = get_package_share_directory('drone_slam_nav')
    reenviats = ['follower', 'goal_x', 'goal_y', 'goal_z', 'lookahead', 'start_delay',
                 'land_after', 'spawn_obstacles', 'csv', 'ev_csv', 'vigilant_csv',
                 'plan_budget_ms']

    return LaunchDescription([
        DeclareLaunchArgument('rviz', default_value='true'),
        DeclareLaunchArgument('smoke_scenario', default_value='sector_hesco',
                              description='escenari de config/smoke_zones.yaml (cap, '
                                          'sector_hesco, sector_building, immersio_360)'),
        DeclareLaunchArgument('use_radar', default_value='true',
                              description='false = A (LiDAR sol, mapper de la 5c)'),
        DeclareLaunchArgument('smoke_filter', default_value=LaunchConfiguration('use_radar'),
                              description='detector de fum del mapper (per defecte = use_radar)'),
        DeclareLaunchArgument('smoke_odom', default_value='true',
                              description='D2: KISS-ICP rep el núvol amb fum (false = net, '
                                          'NOMÉS per comparar; cal dir-ho)'),
        DeclareLaunchArgument('doppler', default_value='true',
                              description='doppler_ego (ego-velocitat del radar, només mesura)'),
        DeclareLaunchArgument('follower', default_value='false',
                              description='true = el dron vola seguint el pla 3D'),
        DeclareLaunchArgument('goal_x', default_value='nan', description='m ENU (opcional)'),
        DeclareLaunchArgument('goal_y', default_value='nan', description='m ENU (opcional)'),
        DeclareLaunchArgument('goal_z', default_value='2.0', description='m ENU (EKF2)'),
        DeclareLaunchArgument('lookahead', default_value='0.75'),
        DeclareLaunchArgument('start_delay', default_value='45.0'),
        DeclareLaunchArgument('land_after', default_value='-1.0'),
        DeclareLaunchArgument('spawn_obstacles', default_value='false'),
        DeclareLaunchArgument('csv', default_value=''),
        DeclareLaunchArgument('ev_csv', default_value=''),
        DeclareLaunchArgument('vigilant_csv', default_value=''),
        # DIARI §58: amb la capa del radar l'A* necessita ~4.400-4.900 expansions (~55-60 ms amb
        # tota la pila) i el pressupost de la 5c (60 ms) el deixava fins a 7 s seguits sense camí.
        DeclareLaunchArgument('plan_budget_ms', default_value='100.0',
                              description="ms màx. de l'A* del planner_3d_node (5c: 60)"),

        GroupAction([IncludeLaunchDescription(
            PythonLaunchDescriptionSource(os.path.join(share, 'launch',
                                                       'fita5c_nav3d.launch.py')),
            launch_arguments=dict(
                {k: LaunchConfiguration(k) for k in reenviats},
                rviz='false',
                lidar_input=PythonExpression([
                    "'" + DEGRADAT + "' if '", LaunchConfiguration('smoke_odom'),
                    "'.lower() == 'true' else '/lidar3d/points'"]),
                mapper_cloud=DEGRADAT,
                use_radar=LaunchConfiguration('use_radar'),
                smoke_filter=LaunchConfiguration('smoke_filter'),
            ).items())]),

        # Món simulat (fum i radar): llegeixen la realitat, com Gazebo
        Node(package='drone_slam_nav', executable='smoke_sim_node', output='screen',
             parameters=[{'scenario': LaunchConfiguration('smoke_scenario')}]),
        Node(package='drone_slam_nav', executable='mmwave_radar_node', output='screen'),
        # Cervell: ego-velocitat Doppler (es mesura; no s'envia a PX4)
        Node(package='drone_slam_nav', executable='doppler_ego', output='screen',
             condition=IfCondition(LaunchConfiguration('doppler'))),

        Node(package='rviz2', executable='rviz2', output='log',
             arguments=['-d', os.path.join(share, 'config', 'fita5d.rviz')],
             condition=IfCondition(LaunchConfiguration('rviz'))),
    ])
