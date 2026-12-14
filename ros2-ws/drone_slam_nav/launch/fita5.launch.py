"""Fita 5a: odometria LiDAR (KISS-ICP) + jutges, sense volar.

Requisit: simulació oberta amb scripts/start_px4_lidar3d.sh (model x500_lidar3d_0).
Per defecte aquest launch NOMÉS ESCOLTA: no fa volar el dron ni envia res a PX4.
Amb ev:=true (Fase 24) SÍ que envia l'odometria LiDAR a PX4 com a visió externa
(/fmu/in/vehicle_visual_odometry). Mentre EKF2_EV_CTRL = 0, PX4 la rep però l'EKF2 no la fa
servir; ev_monitor (el jutge) mesura la innovació que veuria l'EKF2.

Engega:
  - ground_truth: pose real del dron (Gazebo -> /ground_truth/pose)
  - ros_gz_bridge: /lidar3d/points (Gazebo PointCloudPacked -> ROS 2 PointCloud2)
  - ground_filter: treu el terra -> /lidar3d/points_filtered (ground_filter:=false = núvol sencer)
  - lidar_stabilizer: gira el núvol amb l'actitud de PX4 abans de KISS-ICP i desfà el gir al
    resultat -> /lidar_odom/odometry (stabilize:=false = sense; DIARI_ERRORS §11)
  - kiss_icp_node: núvol (filtrat i estabilitzat) -> /kiss/odometry
  - odom_monitor: el jutge de l'odometria (error, deriva, latència; trajectòries per a RViz2)
  - nav_monitor: el jutge de la navegació (distància real a la zona de combat; només live)
  - RViz2 amb config/fita5.rviz (rviz:=false = sense): obstacles reals, núvol del LiDAR
    col·locat amb la pose ESTIMADA, trajectòries i poses real (verd) i estimada (taronja)

  - ev_publisher (NOMÉS amb ev:=true): /lidar_odom/odometry -> /fmu/in/vehicle_visual_odometry
  - ev_monitor (per defecte amb ev:=true): jutge de la visió externa contra l'EKF2
  - vigilant (per defecte amb ev:=true, només live): PX4 contra la realitat; publica
    /vigilant/estat i, si cal, mata offboard_test i demana LAND (vigilant_csv:=fitxer)

Ús:
  ros2 launch drone_slam_nav fita5.launch.py
  ros2 launch drone_slam_nav fita5.launch.py ev:=true ev_csv:=/tmp/ev.csv   # envia a PX4
  ros2 launch drone_slam_nav fita5.launch.py csv:=/tmp/odom.csv
  ros2 launch drone_slam_nav fita5.launch.py model:=x500_lidar3d_0 max_range:=30.0
  ros2 launch drone_slam_nav fita5.launch.py spawn_obstacles:=true   # 1a vegada després d'obrir Gazebo

spawn_obstacles: crea la zona de combat (config/obstacles.yaml) a Gazebo; NOMÉS si encara no hi és.
Les columnes de les Fites 2–4 (spawn_beacons) NO formen part de la Fita 5.

Reproducció d'un rosbag (sense Gazebo): live:=false no engega ni ground_truth
ni el pont; el núvol i la pose real venen del bag. Un altre domini ROS perquè
la reproducció no es barregi amb la simulació en directe:
  ROS_DOMAIN_ID=42 ros2 launch drone_slam_nav fita5.launch.py live:=false voxel_size:=0.15 csv:=/tmp/x.csv
  ROS_DOMAIN_ID=42 ros2 bag play <bag>
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, GroupAction, IncludeLaunchDescription,
                            SetEnvironmentVariable)
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PythonExpression
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    share = get_package_share_directory('drone_slam_nav')
    # núvol "net" (amb o sense filtre de terra), com a expressió Python per a PythonExpression
    nuvol_net_py = ["('/lidar3d/points_filtered' if '", LaunchConfiguration('ground_filter'),
                    "'.lower() == 'true' else '/lidar3d/points')"]
    nuvol_net = PythonExpression(nuvol_net_py)
    return LaunchDescription([
        DeclareLaunchArgument('model', default_value='x500_lidar3d_0',
                              description='nom del model a Gazebo'),
        DeclareLaunchArgument('csv', default_value='',
                              description="fitxer csv del monitor ('' = no)"),
        DeclareLaunchArgument('max_range', default_value='30.0',
                              description='abast màxim del LiDAR per a KISS-ICP (m)'),
        DeclareLaunchArgument('voxel_size', default_value='1.0',
                              description='mida del voxel del mapa local de KISS-ICP (m); amb '
                                          '0.3 (defecte de KISS) els girs quiets fallen '
                                          '(DIARI_ERRORS §11)'),
        DeclareLaunchArgument('initial_threshold', default_value='2.0',
                              description='llindar adaptatiu inicial de KISS-ICP (m)'),
        DeclareLaunchArgument('min_motion_th', default_value='0.1',
                              description='moviment mínim per considerar que el dron es mou (m)'),
        DeclareLaunchArgument('live', default_value='true',
                              description="'false' = núvol i pose real d'un rosbag: ni "
                                          "ground_truth ni el pont de Gazebo no s'engeguen"),

        DeclareLaunchArgument('ground_filter', default_value='true',
                              description="treu el terra abans de KISS-ICP ('false' = núvol "
                                          'sencer, per comparar)'),
        DeclareLaunchArgument('lidar_input', default_value='/lidar3d/points',
                              description="núvol d'entrada del filtre de terra (cadena de "
                                          "KISS-ICP); Fita 5d (D2): '/lidar3d/points_degraded'"),
        DeclareLaunchArgument('z_min', default_value='-1.0',
                              description='filtre de terra: tall en m respecte del LiDAR anivellat'),
        DeclareLaunchArgument('stabilize', default_value='true',
                              description="girar el núvol amb l'actitud de PX4 abans de KISS-ICP "
                                          "('false' = KISS-ICP sol, per comparar)"),
        DeclareLaunchArgument('level', default_value='true',
                              description="filtre de terra: anivellar amb l'actitud de PX4 "
                                          "('false' = tallar en el marc del LiDAR)"),
        DeclareLaunchArgument('z_source', default_value='px4',
                              description="alçada de la pose estimada: 'px4' (EKF2; sense GPS, "
                                          "baròmetre) o 'kiss' (KISS-ICP, la perd sense terra)"),
        DeclareLaunchArgument('rviz', default_value='true',
                              description='obrir RViz2 amb config/fita5.rviz'),
        DeclareLaunchArgument('ev', default_value='false',
                              description="'true' = ENVIA l'odometria LiDAR a PX4 "
                                          '(/fmu/in/vehicle_visual_odometry, Fase 24); '
                                          'requereix stabilize:=true'),
        DeclareLaunchArgument('ev_monitor', default_value=LaunchConfiguration('ev'),
                              description='jutge de la visió externa (per defecte = ev)'),
        DeclareLaunchArgument('ev_pos_std', default_value='0.1',
                              description='σ horitzontal enviada a PX4 (m)'),
        DeclareLaunchArgument('ev_yaw_std_deg', default_value='2.0',
                              description='σ del yaw enviada a PX4 (graus)'),
        DeclareLaunchArgument('ev_csv', default_value='',
                              description="fitxer csv del jutge ev_monitor ('' = no)"),
        DeclareLaunchArgument('vigilant', default_value=LaunchConfiguration('ev'),
                              description='vigilant de seguretat (per defecte = ev): aterra si '
                                          'PX4 i la realitat difereixen > 1 m (Fase 27)'),
        DeclareLaunchArgument('vigilant_csv', default_value='',
                              description="fitxer csv del vigilant ('' = no)"),
        DeclareLaunchArgument('ev_gate_open', default_value='true',
                              description="porta EV d'ev_publisher en néixer ('false' = "
                                          'hot-standby de la Fita 5b: res a PX4 fins que '
                                          "s'obri)"),
        DeclareLaunchArgument('ev_gate_topic', default_value='',
                              description="tòpic Bool latched que obre/tanca la porta EV "
                                          "('' = porta fixa, com a la Fita 5a)"),
        DeclareLaunchArgument('fdir_mode', default_value='false',
                              description="'true' = el vigilant accepta volar amb GPS mentre "
                                          'el FDIR (/fdir/state) el doni per bo (Fita 5b)'),
        DeclareLaunchArgument('route', default_value='',
                              description="ruta 'x,y[,yaw];...' ENU ('' = no engega waypoint_flyer)"),
        DeclareLaunchArgument('route_speed', default_value='1.0',
                              description='velocitat de la consigna de waypoint_flyer (m/s)'),
        DeclareLaunchArgument('route_hold', default_value='8.0',
                              description="s a l'últim punt abans d'aterrar"),
        DeclareLaunchArgument('route_pause', default_value='3.0',
                              description='s de pausa a cada punt intermedi'),
        DeclareLaunchArgument('start_delay', default_value='45.0',
                              description='s de vida del node abans de prendre el control'),
        DeclareLaunchArgument('spawn_obstacles', default_value='false',
                              description='crea la zona de combat a Gazebo (1 cop per sessió)'),

        # El pont i ground_truth parlen amb Gazebo, que corre amb GZ_IP=127.0.0.1.
        SetEnvironmentVariable('GZ_IP', '127.0.0.1'),

        # Zona de combat (dins d'un GroupAction: els arguments no s'escapen cap a fora)
        GroupAction([IncludeLaunchDescription(
            PythonLaunchDescriptionSource(os.path.join(share, 'launch', 'obstacles.launch.py')))],
            condition=IfCondition(LaunchConfiguration('spawn_obstacles'))),

        # Realitat
        Node(package='drone_slam_nav', executable='ground_truth', output='screen',
             parameters=[{'log_period': 5.0, 'model': LaunchConfiguration('model')}],
             condition=IfCondition(LaunchConfiguration('live'))),
        # Sensor: núvol del LiDAR 3D. '[' = només de Gazebo cap a ROS 2.
        Node(package='ros_gz_bridge', executable='parameter_bridge', output='log',
             name='lidar3d_bridge',
             arguments=['/lidar3d/points@sensor_msgs/msg/PointCloud2'
                        '[gz.msgs.PointCloudPacked'],
             condition=IfCondition(LaunchConfiguration('live'))),
        # Filtre de terra: sense terra, l'ICP no queda "enganxat" (Fase 22)
        Node(package='drone_slam_nav', executable='ground_filter', output='screen',
             parameters=[{'input': ParameterValue(LaunchConfiguration('lidar_input'),
                                                  value_type=str),
                          'z_min': ParameterValue(LaunchConfiguration('z_min'), value_type=float),
                          'use_attitude': ParameterValue(LaunchConfiguration('level'),
                                                         value_type=bool)}],
             condition=IfCondition(LaunchConfiguration('ground_filter'))),
        # Núvol estabilitzat amb l'actitud de PX4 (punt de partida de KISS-ICP)
        Node(package='drone_slam_nav', executable='lidar_stabilizer', output='screen',
             parameters=[{'input': nuvol_net}],
             condition=IfCondition(LaunchConfiguration('stabilize'))),
        # Odometria LiDAR (sense TF ni núvols de depuració)
        Node(package='kiss_icp', executable='kiss_icp_node', output='screen',
             name='kiss_icp_node',
             remappings=[('pointcloud_topic', PythonExpression([
                 "'/lidar3d/points_stabilized' if '", LaunchConfiguration('stabilize'),
                 "'.lower() == 'true' else "] + nuvol_net_py))],
             parameters=[{
                 'data.deskew': False,
                 'data.max_range': ParameterValue(LaunchConfiguration('max_range'),
                                                  value_type=float),
                 'data.min_range': 0.5,
                 'mapping.voxel_size': ParameterValue(LaunchConfiguration('voxel_size'),
                                                      value_type=float),
                 'adaptive_threshold.initial_threshold': ParameterValue(
                     LaunchConfiguration('initial_threshold'), value_type=float),
                 'adaptive_threshold.min_motion_th': ParameterValue(
                     LaunchConfiguration('min_motion_th'), value_type=float),
                 'publish_odom_tf': False,
                 'invert_odom_tf': False,
                 'publish_debug_clouds': False,
                 'use_sim_time': False,
             }]),
        # Jutges
        Node(package='drone_slam_nav', executable='odom_monitor', output='screen',
             parameters=[{'csv': LaunchConfiguration('csv'),
                          'cloud_topic': nuvol_net,
                          'z_source': LaunchConfiguration('z_source'),
                          'odom_topic': PythonExpression([
                              "'/lidar_odom/odometry' if '", LaunchConfiguration('stabilize'),
                              "'.lower() == 'true' else '/kiss/odometry'"])}]),
        Node(package='drone_slam_nav', executable='nav_monitor', output='screen',
             parameters=[{'use_beacons': False, 'use_obstacles': True, 'log_period': 5.0}],
             condition=IfCondition(LaunchConfiguration('live'))),
        # Visió externa cap a PX4: NOMÉS amb ev:=true (i stabilize:=true, que dona
        # /lidar_odom/odometry)
        Node(package='drone_slam_nav', executable='ev_publisher', output='screen',
             parameters=[{'pos_std': ParameterValue(LaunchConfiguration('ev_pos_std'),
                                                    value_type=float),
                          'yaw_std_deg': ParameterValue(LaunchConfiguration('ev_yaw_std_deg'),
                                                        value_type=float),
                          'ev_gate_open': ParameterValue(LaunchConfiguration('ev_gate_open'),
                                                         value_type=bool),
                          'gate_topic': ParameterValue(LaunchConfiguration('ev_gate_topic'),
                                                       value_type=str)}],
             condition=IfCondition(PythonExpression([
                 "'", LaunchConfiguration('ev'), "'.lower() == 'true' and '",
                 LaunchConfiguration('stabilize'), "'.lower() == 'true' and '",
                 LaunchConfiguration('live'), "'.lower() == 'true'"]))),
        Node(package='drone_slam_nav', executable='ev_monitor', output='screen',
             parameters=[{'csv': LaunchConfiguration('ev_csv')}],
             condition=IfCondition(LaunchConfiguration('ev_monitor'))),
        # Vigilant de seguretat (Fase 27): publica /vigilant/estat i aterra el dron si cal
        Node(package='drone_slam_nav', executable='vigilant', output='screen',
             parameters=[{'limit_m': 1.0, 'csv': LaunchConfiguration('vigilant_csv'),
                          'fdir_mode': ParameterValue(LaunchConfiguration('fdir_mode'),
                                                      value_type=bool)}],
             condition=IfCondition(PythonExpression([
                 "'", LaunchConfiguration('vigilant'), "'.lower() == 'true' and '",
                 LaunchConfiguration('live'), "'.lower() == 'true'"]))),
        # Vol per punts en un sol procés (Fase 28): NOMÉS si es dona `route` (regla de seguretat: no volar sense ordre explícita)
        Node(package='drone_slam_nav', executable='waypoint_flyer', output='screen',
             parameters=[{
                 'route': ParameterValue(LaunchConfiguration('route'), value_type=str),
                 'speed': ParameterValue(LaunchConfiguration('route_speed'), value_type=float),
                 'hold': ParameterValue(LaunchConfiguration('route_hold'), value_type=float),
                 'pause': ParameterValue(LaunchConfiguration('route_pause'), value_type=float),
                 'start_delay': ParameterValue(LaunchConfiguration('start_delay'),
                                               value_type=float),
                 'vigilant_topic': '/vigilant/estat',
             }],
             condition=IfCondition(PythonExpression([
                 "'", LaunchConfiguration('route'), "' != ''"]))),
        Node(package='rviz2', executable='rviz2', output='log',
             arguments=['-d', os.path.join(share, 'config', 'fita5.rviz')],
             condition=IfCondition(LaunchConfiguration('rviz'))),
    ])
