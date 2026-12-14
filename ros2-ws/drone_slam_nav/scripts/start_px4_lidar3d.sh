#!/usr/bin/env bash
# Engega Gazebo (món baylands) + model x500_lidar3d + PX4 SITL (airframe 4002).
# Substitueix NOMÉS el "terminal 2" (make px4_sitl gz_x500_depth): la resta
# (MicroXRCEAgent, QGC, tòpics /fmu/*) és idèntica. No modifica PX4-Autopilot.
#
# Ús (des del host):
#   docker exec -it px4_ros2_sim /workspace/ros2_ws/src/drone_slam_nav/scripts/start_px4_lidar3d.sh
# Opcions: HEADLESS=1 (sense GUI), PX4_GZ_WORLD=<món> (per defecte baylands),
#          PX4_PARAMS=sense_gps | sense_gps_rng | amb_gps | fita5b (aplica scripts/px4_<nom>.env en arrencar PX4;
#          QUEDA DESAT a parameters.bson: es desfà amb PX4_PARAMS=amb_gps o
#          scripts/px4_tornar_gps.sh),
#          PX4_GZ_MODEL_SDF=<carpeta de models/> (per defecte x500_lidar3d; amb
#          x500_lidar3d_fdir el GPS surt per /navsat_raw i AQUEST SCRIPT engega gps_attacker
#          ABANS de PX4 perquè el reenvii; log a GPS_ATTACKER_LOG, per defecte /tmp/gps_attacker.log),
#          x500_lidar3d_rng = x500_lidar3d + sensor de distància 1D cap avall (Fita 5c, amb PX4_PARAMS=sense_gps_rng),
#          PX4_DAEMON=1 (PX4 sense consola pxh>: per engegar-lo en segon pla sense omplir el log).
#   docker exec -it -e PX4_PARAMS=sense_gps px4_ros2_sim /workspace/ros2_ws/src/drone_slam_nav/scripts/start_px4_lidar3d.sh

set -u

PKG_DIR="$(cd "$(dirname "$(readlink -f "$0")")/.." && pwd)"
PX4_DIR=/workspace/PX4-Autopilot
BUILD="$PX4_DIR/build/px4_sitl_default"
WORLD="${PX4_GZ_WORLD:-baylands}"
NAME="x500_lidar3d_0"
MODEL_SDF="${PX4_GZ_MODEL_SDF:-x500_lidar3d}"
export GZ_IP=127.0.0.1

# El SDF del model ha d'existir ABANS d'obrir Gazebo (millor fallar aquí que en crear el model)
if [ ! -f "$PKG_DIR/models/$MODEL_SDF/model.sdf" ]; then
    echo "ERROR: no existeix $PKG_DIR/models/$MODEL_SDF/model.sdf (PX4_GZ_MODEL_SDF=$MODEL_SDF)."
    exit 1
fi
if [ "$MODEL_SDF" != "x500_lidar3d" ] && [ "$MODEL_SDF" != "x500_lidar3d_fdir" ] && [ "$MODEL_SDF" != "x500_lidar3d_rng" ]; then
    echo "AVÍS: si el model $MODEL_SDF envia el GPS a /navsat_raw, PX4 no rebrà GPS fins que"
    echo "      gps_attacker estigui en marxa i el reenvii (només s'engega sol amb x500_lidar3d_fdir)."
fi

# Paràmetres de PX4 opcionals (Fita 5a, Fase 25). Es comprova ABANS d'obrir Gazebo.
if [ -n "${PX4_PARAMS:-}" ]; then
    PARAMS_ENV="$PKG_DIR/scripts/px4_${PX4_PARAMS}.env"
    if [ ! -f "$PARAMS_ENV" ]; then
        echo "ERROR: no existeix $PARAMS_ENV (valors: sense_gps, sense_gps_rng, amb_gps, fita5b)."
        exit 1
    fi
    # Còpia de seguretat de parameters.bson (només la primera vegada: és la bona)
    BSON="$BUILD/rootfs/parameters.bson"
    if [ -f "$BSON" ] && [ ! -f "$BUILD/rootfs/parameters_abans_sense_gps.bson" ]; then
        cp -p "$BSON" "$BUILD/rootfs/parameters_abans_sense_gps.bson"
        echo "Còpia de seguretat: $BUILD/rootfs/parameters_abans_sense_gps.bson"
    fi
    echo "Paràmetres de PX4 ($PX4_PARAMS), es desaran a parameters.bson:"
    while IFS= read -r linia; do
        case "$linia" in
            PX4_PARAM_*=*) export "$linia"; echo "    ${linia#PX4_PARAM_}" ;;
        esac
    done < "$PARAMS_ENV"
fi

# No pot haver-hi un món Gazebo obert (el comprova com fa px4-rc.gzsim)
if gz topic -l 2>/dev/null | grep -q '^/world/'; then
    echo "ERROR: Ja hi ha un Gazebo en marxa: tanca'l abans d'executar aquest script."
    exit 1
fi

# Entorn gz de PX4 (PX4_GZ_MODELS, PX4_GZ_WORLDS, GZ_SIM_RESOURCE_PATH, plugins)
# (gz_env.sh llegeix aquestes dues variables encara que no existeixin: amb set -u cal crear-les buides)
export GZ_SIM_RESOURCE_PATH="${GZ_SIM_RESOURCE_PATH:-}"
export GZ_SIM_SYSTEM_PLUGIN_PATH="${GZ_SIM_SYSTEM_PLUGIN_PATH:-}"
. "$BUILD/rootfs/gz_env.sh"
export GZ_SIM_RESOURCE_PATH="$GZ_SIM_RESOURCE_PATH:$PKG_DIR/models"

# Gazebo servidor (+ GUI si no és HEADLESS); el trap evita gz sim orfes
gz sim --verbose=1 -r -s "$PX4_GZ_WORLDS/$WORLD.sdf" &
GZ_SRV_PID=$!
GZ_GUI_PID=""
ATT_PID=""
if [ -z "${HEADLESS:-}" ]; then
    gz sim -g > /dev/null 2>&1 &
    GZ_GUI_PID=$!
fi
cleanup() {
    [ -n "$ATT_PID" ] && kill "$ATT_PID" 2>/dev/null
    [ -n "$GZ_GUI_PID" ] && kill "$GZ_GUI_PID" 2>/dev/null
    kill "$GZ_SRV_PID" 2>/dev/null
    # El servidor de Gazebo sovint no fa cas de SIGTERM ni de SIGINT i quedava orfe (DIARI §18,
    # 3 cops): se li donen 3 s i, si encara és viu, SIGKILL.
    for _ in 1 2 3 4 5 6; do
        kill -0 "$GZ_SRV_PID" 2>/dev/null || return
        sleep 0.5
    done
    echo "El servidor de Gazebo (pid $GZ_SRV_PID) no ha plegat amb SIGTERM: SIGKILL."
    kill -KILL "$GZ_SRV_PID" 2>/dev/null
}
trap cleanup EXIT
# Tancar el terminal (SIGHUP) o un kill (TERM/INT) mataria bash SENSE passar pel trap EXIT i
# deixaria el servidor gz orfe (passat el 5/12): els convertim en una sortida normal.
trap 'exit 1' HUP INT TERM

# Espera que el món estigui a punt (màx. 60 s)
t=0
until gz service -i --service "/world/$WORLD/scene/info" 2>/dev/null | grep -q "Service providers"; do
    sleep 1; t=$((t+1))
    if [ "$t" -ge 60 ]; then
        echo "ERROR: el món $WORLD no ha arrancat en 60 s."
        exit 1
    fi
done

# Crea el model (igual que px4-rc.gzsim, però amb el nostre SDF)
gz service -s "/world/$WORLD/create" --reqtype gz.msgs.EntityFactory \
    --reptype gz.msgs.Boolean --timeout 5000 \
    --req "name: \"$NAME\", allow_renaming: false, sdf: '<sdf version=\"1.6\"> <include> <uri>file://$PKG_DIR/models/$MODEL_SDF/model.sdf</uri> </include> </sdf>'"

sleep 2
if ! gz model --list 2>/dev/null | grep -q "$NAME"; then
    echo "ERROR: el model $NAME no s'ha creat a Gazebo."
    exit 1
fi

# Fita 5b: amb el model _fdir el sensor navsat publica a /navsat_raw i gps_attacker és l'ÚNIC
# camí del GPS cap a PX4. Ha d'estar reenviant ABANS que PX4 arrenqui: el gz_bridge fixa la seva
# referència i el magnetòmetre simulat amb la primera mostra (PRE_AUDITORIA §5.3). Viu tant com el
# simulador: així mai no és un procés nou amb el dron a l'aire (DIARI §25/§28).
if [ "$MODEL_SDF" = "x500_lidar3d_fdir" ]; then
    NAVSAT_OUT="/world/$WORLD/model/$NAME/link/base_link/sensor/navsat_sensor/navsat"
    ATT_LOG="${GPS_ATTACKER_LOG:-/tmp/gps_attacker.log}"
    ( set +u
      source /opt/ros/jazzy/setup.bash
      source /workspace/ros2_ws/install/setup.bash
      exec /workspace/ros2_ws/install/drone_slam_nav/lib/drone_slam_nav/gps_attacker \
          --ros-args -p "out_topic:=$NAVSAT_OUT" ) > "$ATT_LOG" 2>&1 &
    ATT_PID=$!
    t=0
    until timeout 3 gz topic -e -n 1 -t "$NAVSAT_OUT" > /dev/null 2>&1; do
        t=$((t+1))
        if [ "$t" -ge 10 ] || ! kill -0 "$ATT_PID" 2>/dev/null; then
            echo "ERROR: gps_attacker no reenvia el GPS a $NAVSAT_OUT (log: $ATT_LOG)."
            exit 1
        fi
    done
    echo "gps_attacker (pid $ATT_PID) reenvia /navsat_raw -> PX4 (log: $ATT_LOG)."
fi

# Càmera que segueix el dron (igual que px4-rc.gzsim)
if [ -z "${HEADLESS:-}" ]; then
    gz topic -t /gui/track -m gz.msgs.CameraTrack \
        -p "track_mode: FOLLOW, follow_target: {name: '$NAME'}, follow_offset: {x: -2, y: -2, z: 2}, follow_pgain: 1.0, track_pgain: 1.0"
fi

# PX4 SITL enganxat al model (mateix directori de treball que make px4_sitl)
cd "$BUILD/src/modules/simulation/gz_bridge"
PX4_SYS_AUTOSTART=4002 PX4_GZ_MODEL_NAME="$NAME" PX4_GZ_WORLD="$WORLD" \
    PX4_GZ_STANDALONE=1 GZ_IP=127.0.0.1 "$BUILD/bin/px4" ${PX4_DAEMON:+-d}
