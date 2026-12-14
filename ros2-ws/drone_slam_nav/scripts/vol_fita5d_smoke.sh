#!/bin/bash
# Vol 5d (Fase 39): NAVEGACIÓ 3D SENSE GPS AMB FUM + RADAR mmWave 77 GHz. Engega fita5d_smoke.launch.py
# AMB el seguidor 3D (follower:=true: espera 45 s i el vigilant, s'enlaira 2 m RELATIUS, replanifica des
# de l'aire i segueix el /plan 3D), mira com vola, espera ATERRAT, tanca la pila i escriu els resums
# dels jutges. Mateix patró que vol_nav3d_sense_gps.sh (5c). S'executa DINS del contenidor, amb PX4
# arrencat amb PX4_GZ_MODEL_SDF=x500_lidar3d_rng PX4_PARAMS=sense_gps_rng, dron DESARMAT i QGC connectat.
#
# Ús:  [OUT=carpeta] [HOLD=s] [SPAWN=1] [RVIZ=1] [SMOKE=escenari] [RADAR=true|false]
#        vol_fita5d_smoke.sh <nom> <x> <y> [z]
#   (x, y, z) = objectiu ENU (m, marc de l'EKF2; z per defecte 2.0). HOLD s a l'objectiu i aterra (8).
#   SMOKE = escenari de config/smoke_zones.yaml (per defecte sector_hesco); RADAR per defecte true.
#   El fum i el radar es fixen en engegar (D8): MAI es canvien en vol.
# Exemple (vol estrella d1):  SPAWN=1 RVIZ=1 vol_fita5d_smoke.sh d1 -9.125 -2.75 2.0
#
# Seguretat (DIARI §19, §22, §24, §25, §28, §49, §57):
#  - De l'arrencada fins a l'aterratge NO neix cap procés nou de ROS 2 / px4-* / gz: el seguidor neix
#    amb la pila i aterra ell mateix. L'script només llegeix fitxers.
#  - Als 38 s comprova NOMÉS amb fitxers que el vigilant ha fixat el desplaçament i que l'EKF2 fusiona
#    la visió sense GPS; si no, tanca la pila abans dels 45 s (ABORTAT).
#  - Tancar: SIGINT NOMÉS al `ros2 launch` (no al grup: cada node rebria 2 SIGINT, §57) i després
#    pkill -TERM com a xarxa de seguretat.
#  - Logs: launch_<nom>.log (tots els nodes), vig_<nom>.csv, ev_<nom>.csv, odom_<nom>.csv.
if [ $# -lt 3 ]; then sed -n '2,15p' "$0" | sed 's/^# \{0,1\}//'; exit 1; fi
source /opt/ros/jazzy/setup.bash; source /workspace/ros2_ws/install/setup.bash; export GZ_IP=127.0.0.1
S="$(cd "$(dirname "$(readlink -f "$0")")" && pwd)"
D=${OUT:-/workspace/vols_fita5}; mkdir -p "$D"
nom=$1; GX=$2; GY=$3; GZ=${4:-2.0}
HOLD=${HOLD:-8}
rm -f "$D/ALARMA"

EXTRA=""; [ -n "${SPAWN:-}" ] && EXTRA="spawn_obstacles:=true"
RV=false; [ -n "${RVIZ:-}" ] && RV=true
SMOKE=${SMOKE:-sector_hesco}; RADAR=${RADAR:-true}

pos=$(gz model -m x500_lidar3d_0 -p 2>/dev/null | grep -A1 'XYZ' | tail -1 | tr -d '[]')
echo "$(date +%T) dron a Gazebo (x y z): ${pos:-N/D} | objectiu ENU ($GX, $GY, $GZ) | fum $SMOKE | radar $RADAR"

setsid ros2 launch drone_slam_nav fita5d_smoke.launch.py follower:=true rviz:=$RV $EXTRA \
  "smoke_scenario:=$SMOKE" "use_radar:=$RADAR" \
  "land_after:=$(printf '%.1f' "$HOLD")" "goal_x:=$GX" "goal_y:=$GY" "goal_z:=$GZ" \
  "ev_csv:=$D/ev_$nom.csv" "csv:=$D/odom_$nom.csv" "vigilant_csv:=$D/vig_$nom.csv" \
  > "$D/launch_$nom.log" 2>&1 &
L=$!
echo "$(date +%T) engegat fita5d_smoke amb path_follower_3d (pid $L); prendrà el control d'aquí a 45 s"

# Els patrons porten el camí de l'executable (DIARI §34): no es troben a si mateixos (§17) ni l'ordre
# que ha cridat l'script, i no toquen gps_attacker (del simulador).
NODES='lib/drone_slam_nav/(odom_monitor|ground_filter|nav_monitor|ground_truth|ev_publisher|ev_monitor|lidar_stabilizer|vigilant|px4_pose|mapper_3d|planner_3d_node|path_follower_3d|smoke_sim_node|mmwave_radar_node|doppler_ego)|lib/kiss_icp/kiss_icp_node|ros_gz_bridge/parameter_bridge|lib/rviz2/rviz2'
tancar() {
  kill -INT "$L" 2>/dev/null || true      # NOMÉS al ros2 launch (DIARI §57)
  for _ in $(seq 1 20); do kill -0 "$L" 2>/dev/null || break; sleep 0.5; done
  pkill -TERM -f "$NODES" 2>/dev/null || true
  sleep 2
  echo "$(date +%T) pila tancada; processos vius: $(pgrep -fc "$NODES" || true)"
}

# Comprovació als 38 s, NOMÉS amb fitxers (cap ordre ros2 ni px4-*):
# el vigilant ha fixat el desplaçament, l'EKF2 fusiona visió sense GPS i el seguidor no ha fallat.
sleep 38
flags=$(tail -1 "$D/ev_$nom.csv" 2>/dev/null | awk -F, '{print "cs_ev_pos: "$(NF-2)" cs_ev_yaw: "$(NF-1)" cs_gnss_pos: "$NF}')
vig=$(grep -o 'desplaçament real-PX4.*' "$D/launch_$nom.log" | head -1)
err_pf=$(grep -o '\[path_follower_3d\] ERROR:.*\|path_follower_3d.*Traceback' "$D/launch_$nom.log" | head -1)
echo "$(date +%T) abans d'enlairar: ${flags:-SENSE EV_CSV} | vigilant: ${vig:-SENSE DESPLAÇAMENT}"
if [ -n "$err_pf" ] || [ -z "$vig" ] \
   || ! echo "$flags" | grep -q 'cs_ev_pos: True' \
   || ! echo "$flags" | grep -q 'cs_gnss_pos: False'; then
  [ -n "$err_pf" ] && echo "$(date +%T) $err_pf"
  echo "$(date +%T) ABORTAT: no s'enlaira"
  tancar
  exit 1
fi

MAX_S=240
t0=$(date +%s); fi=""; vist=0
while [ $(( $(date +%s) - t0 )) -lt $MAX_S ]; do
  n=$(wc -l < "$D/launch_$nom.log")
  if [ "$n" -gt "$vist" ]; then
    sed -n "$((vist+1)),${n}p" "$D/launch_$nom.log" \
      | grep -E 'path_follower_3d\]|planner_3d_node\].*(Pla #|Sense camí|Objectiu nou|moc a)' \
      | grep -E 'Làser cap avall|Aterraré|control|ESCALFAMENT|ACTIVAR|ENLAIRAR|Enlairat|REPLANIFICAR|pla nou|Pla nou|Pla #|Sense camí|Objectiu nou|moc a|SEGUIR|Giro|Aturat|Reprenc|reprenc|Frenada|ENCALLAT|assolit|ATERRA|LAND|INTERROMPUT|ERROR|Traceback' \
      | sed -E 's/^\[(path_follower_3d|planner_3d_node)-[0-9]+\] //' \
      | cut -c1-200
    vist=$n
  fi
  grep 'path_follower_3d' "$D/launch_$nom.log" | grep -q -- '-> ATERRAT' && { fi=aterrat; break; }
  grep 'path_follower_3d' "$D/launch_$nom.log" | grep -q 'INTERROMPUT\|Traceback\|\[path_follower_3d\] ERROR:' && { fi=interromput; break; }
  [ -f "$D/ALARMA" ] && { echo "$(date +%T) ALARMA: $(cat "$D/ALARMA")"; fi=alarma; break; }
  sleep 0.5
done

echo "$(date +%T) final de path_follower_3d: ${fi:-TEMPS ESGOTAT ($(( $(date +%s) - t0 )) s)}"
if grep -q "L'objectiu NO s'ha assolit" "$D/launch_$nom.log"; then
  echo "$(date +%T) ATENCIÓ: el seguidor ha aterrat per ENCALLAMENT, no a l'objectiu (el vol NO compta)"
fi
if [ "$fi" != aterrat ]; then   # xarxa de seguretat: només si el seguidor no ha aterrat ell mateix
  echo "$(date +%T) aterro amb aterra.py (EMERGÈNCIA: el vol NO compta)"
  python3 "$S/aterra.py" | tail -1 & A=$!
  for _ in $(seq 1 20); do
    grep 'path_follower_3d' "$D/launch_$nom.log" | grep -q 'INTERROMPUT' && break
    kill -0 "$A" 2>/dev/null || break
    sleep 0.5
  done
  pkill -TERM -f 'lib/drone_slam_nav/[p]ath_follower_3d' 2>/dev/null || true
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
