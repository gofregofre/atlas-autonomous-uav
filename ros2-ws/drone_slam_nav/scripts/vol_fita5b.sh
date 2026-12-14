#!/bin/bash
# Vol automàtic per punts de la Fita 5b (Fase 31): AMB GPS, visió LiDAR en hot-standby i FDIR,
# en UN SOL PROCÉS de vol (`waypoint_flyer`), amb un atac al GPS opcional disparat per `gps_attacker`.
# S'executa DINS del contenidor, amb la simulació ACABADA D'ENGEGAR amb
#   PX4_PARAMS=fita5b PX4_GZ_MODEL_SDF=x500_lidar3d_fdir start_px4_lidar3d.sh
# (que engega gps_attacker), el dron DESARMAT a terra i QGroundControl connectat.
#
# Ús:  [ATTACK="jamming"|"step N E"|"drift N E"] [AFTER=s] [OUT=carpeta] [HOLD=s] [PAUSE=s] [SPEED=m/s]
#      [SPAWN=1] [RVIZ=1] vol_fita5b.sh <nom> <punt> [<punt> ...]
#      punt = x,y[,yaw_deg] en ENU (m), a 2 m d'altura. (0, 0) = punt d'enlairament.
#   ATTACK atac al GPS (sense ATTACK = vol de control amb GPS sa)
#   AFTER  segons que el dron ha de portar ARMAT quan comença l'atac (20)
#   OUT    carpeta dels logs i csv (per defecte /workspace/vols_fita5)
#   HOLD   segons a l'últim punt abans d'aterrar (8)        PAUSE  segons a cada punt intermedi (3)
#   SPEED  velocitat de la consigna (1.0 m/s)               SPAWN  1 = crea la zona de combat (Gazebo nou)
#   RVIZ   1 = obre RViz2 i en acabar espera Enter
# Exemple (Ruta E, deriva de 0,40 m/s cap al nord als 66 s d'armat):
#   SPAWN=1 SPEED=0.7 ATTACK="drift 0.40 0" AFTER=66 vol_fita5b.sh rana 2,4.5 -4,4.5 -4.8,-4.5 2.5,-5.5 5.5,-1.5 8.2,-1.5 5.5,-1.5 0,0
#
# Seguretat (DIARI §19, §20, §22-§25, §28):
#  - `waypoint_flyer` neix amb la pila, espera 45 s (`start_delay`) i `/vigilant/estat == PREPARAT`, fa tots
#    els punts a 20 Hz i aterra ell mateix. L'atac es PROGRAMA en engegar (dron a terra) i el dispara
#    `gps_attacker` tot sol: no neix cap procés nou des de 5 s abans d'armar fins després de desarmar.
#  - Als 38 s l'script comprova NOMÉS amb fitxers que l'EKF2 fusiona el GPS, que el FDIR és NOMINAL amb la
#    porta EV tancada, que l'atac demanat és el programat i que el vigilant ha fixat el desplaçament; si no,
#    tanca la pila abans dels 45 s (`ABORTAT`).
#  - Després d'un vol amb atac el GPS queda APAGAT a l'EKF2 (EKF2_SENS_EN): reinicia la simulació amb
#    PX4_PARAMS=fita5b (o amb_gps) abans del vol següent.
#  - Logs: launch_<nom>.log (inclou fdir_node, fdir_monitor, vigilant i waypoint_flyer), fdir_<nom>.csv,
#    vig_<nom>.csv, ev_<nom>.csv, odom_<nom>.csv.
if [ $# -lt 2 ]; then sed -n '2,30p' "$0" | sed 's/^# \{0,1\}//'; exit 1; fi
source /opt/ros/jazzy/setup.bash; source /workspace/ros2_ws/install/setup.bash; export GZ_IP=127.0.0.1
S="$(cd "$(dirname "$(readlink -f "$0")")" && pwd)"
D=${OUT:-/workspace/vols_fita5}; mkdir -p "$D"
nom=$1; shift
N_PUNTS=$#
ROUTE=$(IFS=';'; echo "$*")
HOLD=${HOLD:-8}; PAUSE=${PAUSE:-3}; SPEED=${SPEED:-1.0}; AFTER=${AFTER:-20}
ATTACK=$(echo "${ATTACK:-}" | xargs)
PROG=""; ARG_ATAC=()            # sense atac no es passa `attack:=` (buit, ros2 launch el rebutja)
[ -n "$ATTACK" ] && { PROG="after_arm $AFTER $ATTACK"; ARG_ATAC=("attack:=$PROG"); }
rm -f "$D/ALARMA"

if ! pgrep -f 'lib/drone_slam_nav/[g]ps_attacker' > /dev/null; then
  echo "$(date +%T) ERROR: gps_attacker no està en marxa (simulació engegada amb PX4_GZ_MODEL_SDF=x500_lidar3d_fdir?)"
  exit 1
fi
EXTRA=""; [ -n "${SPAWN:-}" ] && EXTRA="spawn_obstacles:=true"
RV=false; [ -n "${RVIZ:-}" ] && RV=true

pos=$(gz model -m x500_lidar3d_0 -p 2>/dev/null | grep -A1 'XYZ' | tail -1 | tr -d '[]')
echo "$(date +%T) dron a Gazebo (x y z): ${pos:-N/D} | ruta ($N_PUNTS punts): $ROUTE | atac: ${PROG:-CAP (vol de control)}"

setsid ros2 launch drone_slam_nav fita5b.launch.py rviz:=$RV $EXTRA \
  "route:=$ROUTE" "route_speed:=$SPEED" "route_hold:=$HOLD" "route_pause:=$PAUSE" "${ARG_ATAC[@]}" \
  "fdir_csv:=$D/fdir_$nom.csv" "ev_csv:=$D/ev_$nom.csv" "csv:=$D/odom_$nom.csv" "vigilant_csv:=$D/vig_$nom.csv" \
  > "$D/launch_$nom.log" 2>&1 &
L=$!
echo "$(date +%T) engegat fita5b.launch.py amb waypoint_flyer (pid $L); prendrà el control d'aquí a 45 s"

# Els patrons porten el camí de l'executable: ni es troben a si mateixos (DIARI §17) ni toquen
# gps_attacker, que és del simulador i ha de seguir reenviant el GPS.
NODES='lib/drone_slam_nav/(odom_monitor|ground_filter|nav_monitor|ground_truth|ev_publisher|ev_monitor|lidar_stabilizer|vigilant|fdir_node|fdir_monitor|waypoint_flyer)|lib/kiss_icp/kiss_icp_node|ros_gz_bridge/parameter_bridge|lib/rviz2/rviz2'
tancar() {
  kill -INT -- -$L 2>/dev/null || true
  sleep 8
  pkill -TERM -f "$NODES" 2>/dev/null || true
  sleep 2
  echo "$(date +%T) pila tancada; processos vius: $(pgrep -fc "$NODES" || true)"
}

# Treu l'atac i el programa pendent de gps_attacker. NOMÉS amb el dron a terra (és un procés ROS 2 nou):
# sense això, un programa no disparat atacaria el primer vol que armés després.
neteja_atac() {
  timeout 10 ros2 topic pub --once /gps_attack/cmd std_msgs/msg/String "{data: 'none'}" > /dev/null 2>&1 \
    && echo "$(date +%T) gps_attacker: atac i programa anul·lats (GPS transparent)" \
    || echo "$(date +%T) ATENCIÓ: no he pogut anul·lar l'atac de gps_attacker (envia 'none' a /gps_attack/cmd)"
}

# Valor d'un camp (pel nom de la capçalera) a l'última fila del csv del jutge fdir_monitor.
camp() {
  awk -F, -v c="$1" 'NR==1 {for (i = 1; i <= NF; i++) if ($i == c) k = i} END {if (k) print $k}' "$D/fdir_$nom.csv" 2>/dev/null
}

# Comprovació als 38 s, NOMÉS amb fitxers (cap ordre ros2 ni px4-*).
sleep 38
gnss=$(camp cs_gnss_pos); evp=$(camp cs_ev_pos); fdir=$(camp fdir); porta=$(camp porta); atac=$(camp atac); prog=$(camp atac_prog)
vig=$(grep -o 'desplaçament real-PX4.*' "$D/launch_$nom.log" | head -1)
err_wf=$(grep -o '\[waypoint_flyer\] ERROR:.*' "$D/launch_$nom.log" | head -1)
PROG_ESPERAT=""
[ -n "$ATTACK" ] && PROG_ESPERAT=$(echo "$ATTACK" | LC_ALL=C awk -v s="$AFTER" '{printf "%s_%g_%g@%g", toupper($1), $2 + 0, $3 + 0, s}')
echo "$(date +%T) abans d'enlairar: cs_gnss_pos ${gnss:-?} cs_ev_pos ${evp:-?} | FDIR ${fdir:-?} porta ${porta:-?} | atac actiu ${atac:-?}, programat '${prog}' (esperat '${PROG_ESPERAT}') | vigilant: ${vig:-SENSE DESPLAÇAMENT}"
if [ -n "$err_wf" ] || [ -z "$vig" ] || [ "$gnss" != True ] || [ "$evp" != False ] || [ "$fdir" != NOMINAL ] \
   || [ "$porta" != False ] || [ "$atac" != NONE ] || [ "$prog" != "$PROG_ESPERAT" ]; then
  [ -n "$err_wf" ] && echo "$(date +%T) $err_wf"
  echo "$(date +%T) ABORTAT: no s'enlaira"
  tancar
  neteja_atac
  exit 1
fi

MAX_S=$((60 + 40 * N_PUNTS))
t0=$(date +%s); fi=""; vist=0
while [ $(( $(date +%s) - t0 )) -lt $MAX_S ]; do
  n=$(wc -l < "$D/launch_$nom.log")
  if [ "$n" -gt "$vist" ]; then
    sed -n "$((vist+1)),${n}p" "$D/launch_$nom.log" \
      | grep -E '\[(waypoint_flyer|fdir_node|fdir_monitor)\]' \
      | grep -E 'Ruta|control|ESCALFAMENT|ACTIVAR|ENLAIRAR|RUTA|Tram|Punt|ATERRAR|ATERRANT|ATERRAT|LAND|INTERROMPUT|ERROR|Traceback| -> |ACK|porta EV|ATAC' \
      | sed 's/^\[[a-z_]*-[0-9]*\] //' \
      | cut -c1-190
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
  pkill -TERM -f 'lib/drone_slam_nav/waypoint_flyer' 2>/dev/null || true
  wait "$A"
fi

sleep 5
echo "$(date +%T) dron a Gazebo: $(gz model -m x500_lidar3d_0 -p 2>/dev/null | grep -A1 'XYZ' | tail -1)"
if [ "$fi" = aterrat ] && [ "$RV" = true ] && [ -t 0 ]; then
  read -r -p "Aterrat. Mira RViz2 i prem Enter per tancar-ho tot... "
fi
tancar
neteja_atac
grep -o 'VEREDICTE FDIR.*\|RESUM.*\|Vigilant: estat final.*\|FDIR: transicions.*' "$D/launch_$nom.log" | awk '!vist[$0]++' | tail -14 | cut -c1-460
[ -n "$ATTACK" ] && echo "$(date +%T) ATENCIÓ: el GPS queda apagat a l'EKF2 (EKF2_SENS_EN): reinicia la simulació abans del vol següent"
echo "$(date +%T) fet $nom | logs a $D"
