#!/usr/bin/env bash
# Tornada als paràmetres AMB GPS (desfà px4_sense_gps.env i px4_fita5b.env) sobre el PX4 EN MARXA i A TERRA.
# Posa els valors de px4_amb_gps.env. Tot es llegeix en calent (SIM_GPS_USED 10 = el receptor
# torna a tenir fix; EKF2_EV_CTRL 0 = l'EKF2 deixa la visió): NO cal reiniciar PX4.
# Ús (des del host):
#   docker exec px4_ros2_sim /workspace/ros2_ws/src/drone_slam_nav/scripts/px4_tornar_gps.sh
# Alternativa sense PX4 en marxa: arrencar amb PX4_PARAMS=amb_gps (start_px4_lidar3d.sh).
set -u
BUILD=/workspace/PX4-Autopilot/build/px4_sitl_default
DIR="$(cd "$(dirname "$(readlink -f "$0")")" && pwd)"
cd "$BUILD/rootfs" || exit 1
if ! pgrep -f "$BUILD/bin/px4" > /dev/null; then
    echo "PX4 no està en marxa. Arrenca'l amb PX4_PARAMS=amb_gps (start_px4_lidar3d.sh)."
    exit 1
fi
# Seguretat: mai amb el dron armat (treure la visió externa en vol sense GPS = dron perdut)
estat=$("$BUILD/bin/px4-listener" vehicle_status -n 1 2>/dev/null | grep -E "^ *arming_state:" | awk '{print $2}')
if [ "$estat" != "1" ]; then
    echo "ATURAT: arming_state='$estat' (1 = desarmat). Aterra i desarma abans (QGC)."
    exit 1
fi
while IFS= read -r linia; do
    case "$linia" in
        PX4_PARAM_*=*) nom=${linia%%=*}; nom=${nom#PX4_PARAM_}; val=${linia#*=}
                       "$BUILD/bin/px4-param" set "$nom" "$val" > /dev/null && echo "    $nom = $val" ;;
    esac
done < "$DIR/px4_amb_gps.env"
sleep 1
# Fita 5b (PRE_AUDITORIA C2): el GPS no pot quedar apagat a l'EKF2 a parameters.bson. El bit 0
# d'EKF2_SENS_EN és el GPS (GNSS 0); el bit 1 és un segon receptor que no tenim, i PX4 el torna a
# posar a 0 sol: per això el valor "sa" que queda desat tant pot ser 8191 com 8189.
sens=$("$BUILD/bin/px4-param" show EKF2_SENS_EN 2>/dev/null | grep -E "^ *x" | awk '{print $NF}')
case "$sens" in
    ''|*[!0-9]*) echo "ATENCIÓ: no puc llegir EKF2_SENS_EN ('$sens')."; exit 1 ;;
esac
if [ $(( sens & 1 )) -ne 1 ]; then
    echo "ATENCIÓ: EKF2_SENS_EN = $sens: el bit 0 (GPS) és a 0. Arrenca PX4 amb PX4_PARAMS=amb_gps."
    exit 1
fi
echo "    comprovat: EKF2_SENS_EN = $sens (bit 0 = GPS habilitat a l'EKF2)"
echo "Fet: el GPS torna a tenir fix en uns segons (sense reiniciar PX4)."
echo "Comprovació: $DIR/px4_params_estat.sh"
