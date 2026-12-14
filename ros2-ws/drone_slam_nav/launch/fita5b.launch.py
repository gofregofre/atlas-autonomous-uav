"""Fita 5b: vol AMB GPS, visió LiDAR en hot-standby i FDIR que aïlla el GPS si l'ataquen.

Requisit: simulació oberta amb
  PX4_PARAMS=fita5b PX4_GZ_MODEL_SDF=x500_lidar3d_fdir scripts/start_px4_lidar3d.sh
(el script engega gps_attacker abans de PX4: és l'únic camí del GPS cap a PX4) i QGroundControl
connectat.

Per defecte aquest launch NOMÉS ESCOLTA I CALCULA: no fa volar el dron (regla de seguretat: no volar sense ordre explícita). El
FDIR sí que ACTUA sobre PX4 si detecta un atac (ordre 43006 + porta EV): és la seva feina.

Engega:
  - fita5.launch.py amb ev:=true, ev_gate_open:=false, ev_gate_topic:=/fdir/ev_gate i
    fdir_mode:=true: LiDAR -> KISS-ICP -> ev_publisher (porta TANCADA: només /ev/shadow_odometry),
    ground_truth, jutges (odom_monitor, ev_monitor, nav_monitor) i vigilant en mode FDIR
  - fdir_node:    GPS vs LiDAR -> /fdir/state, /fdir/ev_gate, ordre 43006
  - fdir_monitor: el jutge independent (csv a fdir_csv i VEREDICTE al log)
  - waypoint_flyer (dins de fita5.launch.py): NOMÉS si es dona `route` (VOLA!)
  - `ros2 topic pub --once /gps_attack/cmd` NOMÉS si es dona `attack`: programa l'atac de
    gps_attacker en engegar (dron a terra); ha de ser "after_arm S <atac>" (l'atac el dispara
    després el mateix gps_attacker, sense cap procés nou en vol, DIARI §25/§28)

Ús:
  ros2 launch drone_slam_nav fita5b.launch.py                       # només escolta i calcula
  ros2 launch drone_slam_nav fita5b.launch.py fdir_csv:=/tmp/fdir.csv spawn_obstacles:=true
  ros2 launch drone_slam_nav fita5b.launch.py route:='2,4.5;0,0' attack:='after_arm 20 jamming'
Per volar, millor scripts/vol_fita5b.sh (comprova l'estat abans d'enlairar-se).
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, ExecuteProcess, GroupAction,
                            IncludeLaunchDescription, OpaqueFunction)
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PythonExpression
from launch_ros.actions import Node

PASSA = ('rviz', 'spawn_obstacles', 'csv', 'ev_csv', 'vigilant_csv', 'route', 'route_speed',
         'route_hold', 'route_pause', 'start_delay')


def _check_attack(context):
    attack = LaunchConfiguration('attack').perform(context).strip()
    if attack and not attack.lower().startswith('after_arm '):
        raise RuntimeError(
            f"attack:='{attack}' no val: ha de ser un programa 'after_arm S <atac>' "
            "(p. ex. 'after_arm 24 jamming'). Un atac immediat s'envia a mà a /gps_attack/cmd."
        )
    return []


def generate_launch_description():
    share = get_package_share_directory('drone_slam_nav')
    return LaunchDescription([
        DeclareLaunchArgument('rviz', default_value='false'),
        DeclareLaunchArgument('spawn_obstacles', default_value='false',
                              description='crea la zona de combat (1 cop per Gazebo nou)'),
        DeclareLaunchArgument('csv', default_value='', description='csv de odom_monitor'),
        DeclareLaunchArgument('ev_csv', default_value='', description='csv de ev_monitor'),
        DeclareLaunchArgument('vigilant_csv', default_value='', description='csv del vigilant'),
        DeclareLaunchArgument('fdir_csv', default_value='', description='csv de fdir_monitor'),
        DeclareLaunchArgument('route', default_value='',
                              description="ruta 'x,y[,yaw];...' ENU ('' = no engega waypoint_flyer)"),
        DeclareLaunchArgument('route_speed', default_value='1.0',
                              description='velocitat de la consigna de waypoint_flyer (m/s)'),
        DeclareLaunchArgument('route_hold', default_value='8.0',
                              description="s a l'últim punt abans d'aterrar"),
        DeclareLaunchArgument('route_pause', default_value='3.0',
                              description='s de pausa a cada punt intermedi'),
        DeclareLaunchArgument('start_delay', default_value='45.0',
                              description='s de vida de waypoint_flyer abans de prendre el control'),
        DeclareLaunchArgument('attack', default_value='',
                              description="programa d'atac 'after_arm S <atac>' ('' = cap)"),
        OpaqueFunction(function=_check_attack),

        # GroupAction = àmbit tancat: els arguments que passem a fita5 no s'escapen cap aquí.
        GroupAction([IncludeLaunchDescription(
            PythonLaunchDescriptionSource(os.path.join(share, 'launch', 'fita5.launch.py')),
            launch_arguments=dict(
                {k: LaunchConfiguration(k) for k in PASSA},
                ev='true', ev_gate_open='false', ev_gate_topic='/fdir/ev_gate',
                fdir_mode='true').items())]),

        Node(package='drone_slam_nav', executable='fdir_node', output='screen'),
        Node(package='drone_slam_nav', executable='fdir_monitor', output='screen',
             parameters=[{'csv': LaunchConfiguration('fdir_csv')}]),

        # Programa l'atac a gps_attacker (un sol missatge, en engegar, amb el dron a terra)
        ExecuteProcess(
            cmd=['ros2', 'topic', 'pub', '--once', '/gps_attack/cmd', 'std_msgs/msg/String',
                 ["{data: '", LaunchConfiguration('attack'), "'}"]],
            output='screen',
            condition=IfCondition(PythonExpression(
                ["'", LaunchConfiguration('attack'), "' != ''"]))),
    ])
