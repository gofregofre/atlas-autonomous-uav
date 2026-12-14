#!/usr/bin/env bash
# NOMÉS LLEGEIX: estat dels paràmetres de la Fita 5a al PX4 en marxa i a parameters.bson.
# Ús (des del host):
#   docker exec px4_ros2_sim /workspace/ros2_ws/src/drone_slam_nav/scripts/px4_params_estat.sh
set -u
BUILD=/workspace/PX4-Autopilot/build/px4_sitl_default
cd "$BUILD/rootfs" || exit 1
if ! pgrep -f "$BUILD/bin/px4" > /dev/null; then
    echo "PX4 no està en marxa: només es mira parameters.bson."
else
    echo "Valors al PX4 en marxa ('+' = desat a parameters.bson, '*' = canviat i no desat):"
    for p in SIM_GPS_USED SIM_GZ_EN_GPS SIM_GZ_EN_MAG SENS_EN_MAGSIM EKF2_EV_CTRL EKF2_HGT_REF EKF2_EV_DELAY EKF2_GND_EFF_DZ EKF2_GPS_CTRL EKF2_SENS_EN EKF2_MAG_DECL EKF2_DECL_TYPE \
             EKF2_RNG_CTRL EKF2_RNG_A_HMAX EKF2_RNG_A_VMAX EKF2_RNG_POS_Z SIM_GZ_EN_LIDAR; do
        "$BUILD/bin/px4-param" show "$p" 2>/dev/null | grep -E "^ *x" | sed 's/^/    /'
    done
    echo "Estat de l'EKF2 (cs_*: fusiona o no):"
    "$BUILD/bin/px4-listener" estimator_status_flags -n 1 2>/dev/null \
        | grep -E "cs_(gnss_pos|ev_pos|ev_yaw|mag_hdg|mag_3d|baro_hgt|gps_hgt|rng_hgt|rng_terrain|gnd_effect|rng_fault|rng_stuck)\b" | sed 's/^/    /'
fi
echo "Paràmetres desats a parameters.bson (noms):"
strings -n 4 parameters.bson | grep -E '^[A-Z0-9_]+$' | tr '\n' ' ' | fold -w 95 | sed 's/^/    /'; echo
ls -la parameters*.bson | sed 's/^/    /'
