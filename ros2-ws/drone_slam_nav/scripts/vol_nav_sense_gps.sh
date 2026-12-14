#!/bin/bash
# Vol de NAVEGACIÓ SENSE GPS (Fita 5a, Fase 27, pas B7): engega fita5_nav.launch.py AMB el seguidor
# (follower:=true, que espera 45 s i el vigilant), mira com vola, espera ATERRAT, tanca la pila i escriu els
# resums dels jutges.
# Ús (dins del contenidor, PX4 amb PX4_PARAMS=sense_gps, dron DESARMAT a terra, QGC connectat):
#   [HOLD=8] vol_nav_sense_gps.sh <nom> <x> <y> [args del launch, p. ex. spawn_obstacles:=true rviz:=false]
#   (x, y) = objectiu en ENU (m); el dron hi va a 2 m, s'hi està HOLD s i aterra. Logs a /workspace/vols_fita5.
# De l'arrencada fins a l'aterratge NO neix cap procés nou de ROS 2 (DIARI §25): el seguidor neix amb la
# pila i aterra ell mateix; aquest script només llegeix fitxers de log.
# Cap eina px4-* amb la pila engegada (DIARI §23): els flags de l'EKF2 es llegeixen del csv de l'ev_monitor.
source /opt/ros/jazzy/setup.bash; source /workspace/ros2_ws/install/setup.bash; export GZ_IP=127.0.0.1
if [ $# -lt 3 ]; then sed -n '2,9p' "$0" | sed 's/^# \{0,1\}//'; exit 1; fi
D=/workspace/vols_fita5; mkdir -p $D; X=$1; GX=$2; GY=$3; shift 3; HOLD=${HOLD:-8}
pos=$(gz model -m x500_lidar3d_0 -p 2>/dev/null | grep -A1 'XYZ' | tail -1 | tr -d '[]')
echo "$(date +%T) dron a Gazebo (x y z): $pos | objectiu ($GX, $GY)"
rm -f $D/ALARMA
setsid ros2 launch drone_slam_nav fita5_nav.launch.py follower:=true land_after:=$(printf '%.1f' $HOLD) goal_x:=$GX goal_y:=$GY "$@" \
  csv:=$D/odom_$X.csv ev_csv:=$D/ev_$X.csv vigilant_csv:=$D/vig_$X.csv > $D/launch_$X.log 2>&1 & L=$!
echo "$(date +%T) engegat fita5_nav amb el seguidor (pid $L); prendrà el control d'aquí a 45 s"
# Els patrons porten el camí de l'executable (DIARI §34): no es troben a si mateixos (§17) ni l'ordre
# que ha cridat l'script, i no toquen gps_attacker (del simulador).
NODES='lib/drone_slam_nav/(odom_monitor|ground_filter|nav_monitor|ground_truth|ev_publisher|ev_monitor|lidar_stabilizer|vigilant|px4_pose|mapper|planner_node|path_follower)|lib/kiss_icp/kiss_icp_node|ros_gz_bridge/parameter_bridge|lib/rviz2/rviz2'
tancar() { kill -INT -- -$L 2>/dev/null; sleep 8
  pkill -TERM -f "$NODES" 2>/dev/null
  sleep 2; echo "$(date +%T) pila tancada; processos vius: $(pgrep -fc "$NODES")"; }
# Comprovació als 38 s, NOMÉS amb fitxers: el vigilant ha fixat el desplaçament i l'EKF2 fusiona la visió
sleep 38
flags=$(tail -1 $D/ev_$X.csv 2>/dev/null | awk -F, '{print "cs_ev_pos: "$(NF-2)" cs_ev_yaw: "$(NF-1)" cs_gnss_pos: "$NF}')
vig=$(grep -o 'desplaçament real-PX4.*' $D/launch_$X.log | head -1)
echo "$(date +%T) abans d'enlairar: $flags | vigilant: ${vig:-SENSE DESPLAÇAMENT}"
if [ -z "$vig" ] || ! echo "$flags" | grep -q 'cs_ev_pos: True' || ! echo "$flags" | grep -q 'cs_gnss_pos: False'; then
  echo "ABORTAT: no s'enlaira"; tancar; exit 1; fi
t0=$(date +%s); fi=""; vist=0
while [ $(( $(date +%s) - t0 )) -lt 180 ]; do
  n=$(wc -l < $D/launch_$X.log)
  if [ $n -gt $vist ]; then sed -n "$((vist+1)),${n}p" $D/launch_$X.log | grep 'path_follower\]' | grep -E 'Aterraré|control|ESCALFAMENT|ENLAIRAR|SEGUIR|Giro|Aturat|Reprenc|reprenc|assolit|ATERRA|LAND|INTERROMPUT|ERROR|Traceback' | sed 's/^\[path_follower-[0-9]*\] //' | cut -c1-170; vist=$n; fi
  grep -q -- '-> ATERRAT' $D/launch_$X.log && { fi=aterrat; break; }
  grep -q 'INTERROMPUT\|Traceback' $D/launch_$X.log && { fi=interromput; break; }
  [ -f $D/ALARMA ] && { echo "ALARMA: $(cat $D/ALARMA)"; fi=alarma; break; }
  sleep 0.5
done
echo "$(date +%T) final del seguidor: ${fi:-TEMPS ESGOTAT ($(( $(date +%s) - t0 )) s)}"
if [ "$fi" != aterrat ]; then   # xarxa de seguretat: només si el seguidor no ha aterrat ell mateix
  echo "$(date +%T) aterro amb aterra.py (EMERGÈNCIA: el vol NO compta)"; python3 "$(dirname "$(readlink -f "$0")")/aterra.py" | tail -1; fi
sleep 5
echo "$(date +%T) dron a Gazebo: $(gz model -m x500_lidar3d_0 -p 2>/dev/null | grep -A1 'XYZ' | tail -1)"
tancar
grep -o 'RESUM.*\|Vigilant: estat final.*' $D/launch_$X.log | tail -6 | cut -c1-420
echo "$(date +%T) fet $X"
