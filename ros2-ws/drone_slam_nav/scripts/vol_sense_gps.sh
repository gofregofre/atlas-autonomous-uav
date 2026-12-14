#!/bin/bash
# Vol automàtic per punts SENSE GPS (Fita 5a, Fase 28) en UN SOL PROCÉS (`waypoint_flyer`),
# amb visió externa LiDAR (`ev:=true`), jutges i vigilant. S'executa DINS del contenidor, amb
# PX4 arrencat amb `PX4_PARAMS=sense_gps`, el dron DESARMAT a terra i QGroundControl connectat.
#
# Ús:  [OUT=carpeta] [HOLD=s] [PAUSE=s] [SPEED=m/s] [SPAWN=1] [RVIZ=1] [NAV=1] vol_sense_gps.sh <nom> <punt> [<punt> ...]
#      punt = x,y[,yaw_deg] en ENU (m), a 2 m d'altura. (0, 0) = punt d'enlairament.
#   OUT    carpeta dels logs i csv (per defecte /workspace/vols_fita5)
#   HOLD   segons a l'últim punt abans d'aterrar (8)        PAUSE  segons a cada punt intermedi (3)
#   SPEED  velocitat de la consigna (1.0 m/s)               SPAWN  1 = crea la zona de combat (Gazebo nou)
#   RVIZ   1 = obre RViz2 i en acabar espera Enter          NAV    1 = fita5_nav (+ càmera, px4_pose, mapper, planner)
# Exemple (ruta de demostració, 43,4 m, passa sota la llosa de building_frame_e):
#   NAV=1 RVIZ=1 SPEED=0.7 vol_sense_gps.sh demo 2,4.5 -4,4.5 -4.8,-4.5 2.5,-5.5 5.5,-1.5 8.2,-1.5 5.5,-1.5 0,0
#
# Seguretat (DIARI §19, §20, §22, §23, §24, §25, §28):
#  - `waypoint_flyer` neix amb la pila, espera 45 s (`start_delay`) i `/vigilant/estat == PREPARAT`,
#    fa tots els punts a 20 Hz i aterra ell mateix. No neix cap procés nou ROS 2 / `px4-*` / `gz`
#    des de 5 s abans d'armar fins després de desarmar.
#  - Als 38 s l'script comprova NOMÉS amb fitxers que el vigilant ha fixat el desplaçament i que
#    l'EKF2 fusiona la visió sense GPS; si no, tanca la pila abans dels 45 s (`ABORTAT`).
#  - Logs: launch_<nom>.log (inclou vigilant i waypoint_flyer), vig_<nom>.csv, ev_<nom>.csv, odom_<nom>.csv.
if [ $# -lt 2 ]; then sed -n '2,21p' "$0" | sed 's/^# \{0,1\}//'; exit 1; fi
source /opt/ros/jazzy/setup.bash; source /workspace/ros2_ws/install/setup.bash; export GZ_IP=127.0.0.1
S="$(cd "$(dirname "$(readlink -f "$0")")" && pwd)"
D=${OUT:-/workspace/vols_fita5}; mkdir -p "$D"
nom=$1; shift
N_PUNTS=$#
ROUTE=$(IFS=';'; echo "$*")
HOLD=${HOLD:-8}; PAUSE=${PAUSE:-3}; SPEED=${SPEED:-1.0}
rm -f "$D/ALARMA"

EXTRA=""; [ -n "${SPAWN:-}" ] && EXTRA="spawn_obstacles:=true"
RV=false; [ -n "${RVIZ:-}" ] && RV=true
LAUNCH="fita5.launch.py ev:=true"; [ -n "${NAV:-}" ] && LAUNCH="fita5_nav.launch.py"

pos=$(gz model -m x500_lidar3d_0 -p 2>/dev/null | grep -A1 'XYZ' | tail -1 | tr -d '[]')
echo "$(date +%T) dron a Gazebo (x y z): ${pos:-N/D} | ruta ($N_PUNTS punts): $ROUTE"

setsid ros2 launch drone_slam_nav $LAUNCH rviz:=$RV $EXTRA \
  "route:=$ROUTE" "route_speed:=$SPEED" "route_hold:=$HOLD" "route_pause:=$PAUSE" \
  "ev_csv:=$D/ev_$nom.csv" "csv:=$D/odom_$nom.csv" "vigilant_csv:=$D/vig_$nom.csv" \
  > "$D/launch_$nom.log" 2>&1 &
L=$!
echo "$(date +%T) engegat $LAUNCH amb waypoint_flyer (pid $L); prendrà el control d'aquí a 45 s"

# Els patrons porten el camí de l'executable (DIARI §34): no es troben a si mateixos (§17) ni l'ordre
# que ha cridat l'script, i no toquen gps_attacker (del simulador).
NODES='lib/drone_slam_nav/(odom_monitor|ground_filter|nav_monitor|ground_truth|ev_publisher|ev_monitor|lidar_stabilizer|vigilant|px4_pose|mapper|planner_node|path_follower|waypoint_flyer)|lib/kiss_icp/kiss_icp_node|ros_gz_bridge/parameter_bridge|lib/rviz2/rviz2'
tancar() {
  kill -INT -- -$L 2>/dev/null || true
  sleep 8
  pkill -TERM -f "$NODES" 2>/dev/null || true
  sleep 2
  echo "$(date +%T) pila tancada; processos vius: $(pgrep -fc "$NODES" || true)"
}

# Comprovació als 38 s, NOMÉS amb fitxers (cap ordre ros2 ni px4-*):
# el vigilant ha fixat el desplaçament, l'EKF2 fusiona visió sense GPS i waypoint_flyer no ha fallat.
sleep 38
flags=$(tail -1 "$D/ev_$nom.csv" 2>/dev/null | awk -F, '{print "cs_ev_pos: "$(NF-2)" cs_ev_yaw: "$(NF-1)" cs_gnss_pos: "$NF}')
vig=$(grep -o 'desplaçament real-PX4.*' "$D/launch_$nom.log" | head -1)
err_wf=$(grep -o '\[waypoint_flyer\] ERROR:.*' "$D/launch_$nom.log" | head -1)
echo "$(date +%T) abans d'enlairar: ${flags:-SENSE EV_CSV} | vigilant: ${vig:-SENSE DESPLAÇAMENT}"
if [ -n "$err_wf" ] || [ -z "$vig" ] \
   || ! echo "$flags" | grep -q 'cs_ev_pos: True' \
   || ! echo "$flags" | grep -q 'cs_gnss_pos: False'; then
  [ -n "$err_wf" ] && echo "$(date +%T) $err_wf"
  echo "$(date +%T) ABORTAT: no s'enlaira"
  tancar
  exit 1
fi

MAX_S=$((60 + 40 * N_PUNTS))
t0=$(date +%s); fi=""; vist=0
while [ $(( $(date +%s) - t0 )) -lt $MAX_S ]; do
  n=$(wc -l < "$D/launch_$nom.log")
  if [ "$n" -gt "$vist" ]; then
    sed -n "$((vist+1)),${n}p" "$D/launch_$nom.log" \
      | grep 'waypoint_flyer' \
      | grep -E 'Ruta|control|ESCALFAMENT|ACTIVAR|ENLAIRAR|RUTA|Tram|Punt|ATERRAR|ATERRANT|ATERRAT|LAND|INTERROMPUT|ERROR|Traceback' \
      | sed 's/^\[waypoint_flyer-[0-9]*\] //' \
      | cut -c1-170
    vist=$n
  fi
  grep 'waypoint_flyer' "$D/launch_$nom.log" | grep -q -- '-> ATERRAT' && { fi=aterrat; break; }
  grep 'waypoint_flyer' "$D/launch_$nom.log" | grep -q 'INTERROMPUT\|Traceback\|\[waypoint_flyer\] ERROR:' && { fi=interromput; break; }
  [ -f "$D/ALARMA" ] && { echo "$(date +%T) ALARMA: $(cat "$D/ALARMA")"; fi=alarma; break; }
  sleep 0.5
done

echo "$(date +%T) final de waypoint_flyer: ${fi:-TEMPS ESGOTAT ($(( $(date +%s) - t0 )) s)}"
if [ "$fi" != aterrat ]; then
  echo "$(date +%T) aterro amb aterra.py (EMERGÈNCIA: el vol NO compta)"
  python3 "$S/aterra.py" | tail -1 & A=$!
  for _ in $(seq 1 20); do
    grep 'waypoint_flyer' "$D/launch_$nom.log" | grep -q 'INTERROMPUT' && break
    kill -0 "$A" 2>/dev/null || break
    sleep 0.5
  done
  pkill -TERM -f 'lib/drone_slam_nav/[w]aypoint_flyer' 2>/dev/null || true
  wait "$A"
fi

sleep 5
echo "$(date +%T) dron a Gazebo: $(gz model -m x500_lidar3d_0 -p 2>/dev/null | grep -A1 'XYZ' | tail -1)"
if [ "$fi" = aterrat ] && [ "$RV" = true ] && [ -t 0 ]; then
  read -r -p "Aterrat. Mira RViz2 i prem Enter per tancar-ho tot... "
fi
tancar
grep -o 'RESUM.*\|Vigilant: estat final.*' "$D/launch_$nom.log" | tail -6 | cut -c1-420
echo "$(date +%T) fet $nom | logs a $D"
