#!/bin/bash
# G3: una passada A o B (s'executa al HOST). Nodes reals de la 5d alimentats pel rosbag d1_g3, fins a t*.
#   ./g3_passada.sh A   -> use_radar:=false (LiDAR sol)
#   ./g3_passada.sh B   -> use_radar:=true  (fusió LiDAR + radar)
# Sortida: ~/atlas_media_export/G3_fum_<X>.png (estat congelat a t*), G3_fum_<X>.mp4 (8 s fins a t*),
#          media_export/bags/g3_<X>_out (rosbag de sortida: graella, pla, núvols de RViz).
set -u
X=$1; RADAR=false; [ "$X" = B ] && RADAR=true
SUFIX=${SUFIX:-}         # opcional (p. ex. _t72): no sobreescriu les sortides de t* = 62 s
NOM=$([ "$X" = A ] && echo G3_fum_A_lidar_sol || echo G3_fum_B_fusio)$SUFIX
OB=g3_${X}${SUFIX}_out
ME=/home/jofrelazaro/drone_sim_ws/media_export
PY=~/miniconda3/envs/atlas_media/bin/python
S="source /opt/ros/jazzy/setup.bash && source /workspace/ros2_ws/install/setup.bash"
UNTIL_NS=${UNTIL_NS:?cal UNTIL_NS = t0 del bag + temps del primer /ground_truth/pose + t*}
ABANS=${ABANS:-54.6}      # s de rellotge des que arrenca el play fins que comença el vídeo de 8 s
IN="/lidar3d/points /ground_truth/pose /px4/pose /fmu/out/vehicle_attitude /obstacles/markers \
/odom_monitor/path_real /odom_monitor/path_est /odom_monitor/pose_est /tf /tf_static"
OUTT="/map3d/grid_bytes /map3d/occupied /map3d/smoke_points /map3d/radar_occupied /radar/points_map \
/radar/fov_map /smoke/markers /plan /ground_truth/pose /odom_monitor/path_real /odom_monitor/path_est"

docker exec -d px4_ros2_sim bash -c "source /opt/ros/jazzy/setup.bash && exec rviz2 --fullscreen -d /workspace/media_export/g3_fum.rviz > /workspace/media_export/bags/rviz_g3_$X$SUFIX.log 2>&1"
docker exec -d px4_ros2_sim bash -c "$S && exec ros2 launch /workspace/media_export/g3_offline.launch.py use_radar:=$RADAR > /workspace/media_export/bags/launch_g3_$X$SUFIX.log 2>&1"
sleep 8
docker exec px4_ros2_sim rm -rf /workspace/media_export/bags/$OB
docker exec -d px4_ros2_sim bash -c "$S && cd /workspace/media_export/bags && exec ros2 bag record -s mcap -o $OB $OUTT > /workspace/media_export/bags/record_g3_$X$SUFIX.log 2>&1"
sleep 4
cd $ME
$PY captura.py --finestra RViz --sortida ~/atlas_media_export/$NOM.mp4 --durada 8 --abans "$ABANS" \
  --cmd "docker exec px4_ros2_sim bash -c '$S && ros2 bag play /workspace/media_export/bags/d1_g3 --topics $IN --playback-until-nsec $UNTIL_NS > /workspace/media_export/bags/play_g3_$X$SUFIX.log 2>&1'"
sleep 4
$PY captura.py --finestra RViz --no-colocar --png --sortida ~/atlas_media_export/$NOM.png
sleep 1
docker exec px4_ros2_sim bash -c "kill -INT \$(pgrep -f '^/usr/bin/python3 /opt/ros/jazzy/bin/ros2 bag record -s mcap -o $OB')"
sleep 3
docker exec px4_ros2_sim bash -c "kill -INT \$(pgrep -f '^/usr/bin/python3 /opt/ros/jazzy/bin/ros2 launch /workspace/media_export/g3_offline')"
docker exec px4_ros2_sim pkill -INT -f "rviz2 --fullscreen -d /workspace/media_export/g3_fum.rviz"
sleep 5
docker exec px4_ros2_sim bash -c "pgrep -af 'lib/drone_slam_nav/|ros2 bag|rviz2' | grep -v pgrep" || true
echo "passada $X feta"
