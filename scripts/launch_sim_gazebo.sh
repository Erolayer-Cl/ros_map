#!/bin/bash
# Simulación con Gazebo Harmonic + PX4 v1.17 SITL + este stack + panel HTTP.
#
# Normalmente se usa `rmap sim`, que lee config/sala.yaml y llama a esto.
#
#   scripts/launch_sim_gazebo.sh                         # casa cerrada, dron con lidar 3D
#   SENSOR=ideal scripts/launch_sim_gazebo.sh            # el dron recomendado: cámara + flujo óptico + TF-Luna
#   SENSOR=actual scripts/launch_sim_gazebo.sh           # el dron de hoy: estéreo pasiva IMX219-83 (SGBM)
#   SENSOR=actual_tfluna scripts/launch_sim_gazebo.sh    # el de hoy + TF-Luna al frente
#   SENSOR=camara scripts/launch_sim_gazebo.sh           # x500_depth: cámara de profundidad al frente
#   ESCENARIO=06_habitacion scripts/launch_sim_gazebo.sh # cualquier escenario de src/uav_sim/scenarios
#   HEADLESS=1 scripts/launch_sim_gazebo.sh              # sin ventana de Gazebo (sólo servidor)
#   GZ_RENDER=cpu scripts/launch_sim_gazebo.sh           # render por software (si d3d12 falla en WSL2)
#   AUTO=1 scripts/launch_sim_gazebo.sh                  # la misión de mapeo arranca sola
#   POSICION=gps scripts/launch_sim_gazebo.sh            # EKF con GPS simulado (por defecto: visión;
#                                                  # con SENSOR=ideal, flujo óptico)
#
# Después: abrir https://localhost:8443/ y apretar "Mapear sala" (o
# `ros2 service call /mission/map std_srvs/srv/Trigger`). Ctrl-C para todo.
#
# Qué levanta (logs en $LOG_DIR):
#   1. el mundo .sdf generado desde el escenario YAML (uav_sim.gazebo_world)
#   2. gz sim con ese mundo
#   3. MicroXRCEAgent udp4 -p 8888 (PX4 <-> ROS 2 por uXRCE-DDS)
#   4. PX4 SITL en modo "standalone": se engancha al Gazebo ya abierto y crea el dron
#   5. ros2 launch uav_sim gazebo.launch.py: puente gz->ROS del sensor, mapper,
#      misión y panel
#
# Variables: PX4_DIR (por defecto <UAV_lab>/dependencias/PX4-Autopilot, ver
# scripts/setup_workspace.sh), AGENT (MicroXRCEAgent), PANEL_PORT (8443), LOG_DIR,
# ROS_SETUP, INSTALL_DIR (install/ de este workspace), SALA (config/sala.yaml:
# altura, velocidad, tamaño del dron y panel; el área es la del escenario).
#
# Otro dron (de extras/, p. ej. extras/dron_lab/sim.sh) con los sensores de SENSOR:
#   EXTRA_DIR      carpeta con models/<modelo>/ y airframes/<n>_gz_<modelo>
#   EXTRA_MODEL    nombre del modelo de Gazebo (en vez del x500 del SENSOR)
#   EXTRA_AIRFRAME número del airframe de PX4 (lo copia a la build de PX4)
#   EXTRA_MAPPER   YAML del mapper con el montaje de sus sensores (ruta absoluta)
set -eo pipefail

SCRIPT_DIR=$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)   # raíz del repo (el script está en scripts/)
UAV_LAB_DIR=$(cd "$SCRIPT_DIR/../.." && pwd)
ESCENARIO="${ESCENARIO:-15_casa_cerrada}"
SENSOR="${SENSOR:-lidar}"
PANEL_PORT="${PANEL_PORT:-8443}"
SALA="${SALA:-}"
PX4_DIR="${PX4_DIR:-$UAV_LAB_DIR/dependencias/PX4-Autopilot}"
AGENT="${AGENT:-MicroXRCEAgent}"
LOG_DIR="${LOG_DIR:-/tmp/ros_map_gazebo}"
# El ROS instalado: Humble en la Jetson, Jazzy en Ubuntu 24.04 (ROS_DISTRO manda si está).
if [ -z "${ROS_SETUP:-}" ]; then
  for distro in ${ROS_DISTRO:-} humble jazzy; do
    [ -f "/opt/ros/$distro/setup.bash" ] && { ROS_SETUP=/opt/ros/$distro/setup.bash; break; }
  done
  ROS_SETUP="${ROS_SETUP:-/opt/ros/humble/setup.bash}"
fi
INSTALL_DIR="${INSTALL_DIR:-$SCRIPT_DIR/install}"

case "$SENSOR" in
  lidar) MODEL=x500_lidar3d; AIRFRAME=4001 ;;   # 4001 = gz_x500 (mismo dron, otro modelo)
  depth|camara) MODEL=x500_depth_vio; AIRFRAME=4002 ;; # 4002 = gz_x500_depth (+ odometría)
  ideal) MODEL=x500_ideal; AIRFRAME=4001 ;;            # docs/dron-minimo.md
  actual|actual_tfluna) MODEL=x500_estereo; AIRFRAME=4001 ;;  # IMX219-83 (+ TF-Luna)
  *) echo "❌ SENSOR=$SENSOR: tiene que ser ideal, actual, actual_tfluna, lidar o camara"; exit 1 ;;
esac
# Un dron de extras/ cambia el modelo y el airframe; los sensores siguen siendo los del SENSOR.
MODEL="${EXTRA_MODEL:-$MODEL}"
AIRFRAME="${EXTRA_AIRFRAME:-$AIRFRAME}"

# Fuente de posición del EKF de PX4.
#   vision: la pose de Gazebo (OdometryPublisher del modelo) entra como visión
#     externa y no se usan GPS ni magnetómetro. Es lo que tendría el dron real
#     en un interior cerrado (VIO, flujo óptico o captura de movimiento).
#   gps: GPS + magnetómetro simulados, como al aire libre. Ojo: la posición del
#     EKF deriva ~0.1-0.3 m y el rumbo un par de grados, y con eso las paredes
#     del mapa salen gruesas y se clasifican irregulares (probado: 0 planas).
#   flujo: flujo óptico + telémetro hacia abajo (como un ARK Flow), sin GPS ni
#     visión: lo que tendría el dron recomendado. Sólo con SENSOR=ideal (el
#     flujo lo emula uav_sim/flow_sensor.py, ver x500_ideal/model.sdf).
if [ "$SENSOR" = "ideal" ]; then POSICION="${POSICION:-flujo}"; else POSICION="${POSICION:-vision}"; fi
# PX4 guarda los parámetros en parameters.bson entre corridas: cada modo parte
# de los defaults de PX4 (si no, después de una corrida con flujo la de visión
# queda sin odometría ni GPS). En `env` la última asignación gana.
EKF_DEFAULTS=(PX4_PARAM_SYS_HAS_GPS=1 PX4_PARAM_SIM_GPS_USED=10 PX4_PARAM_SIM_GZ_EN_ODOM=1
              PX4_PARAM_EKF2_GPS_CTRL=7 PX4_PARAM_EKF2_EV_CTRL=0 PX4_PARAM_EKF2_HGT_REF=1
              PX4_PARAM_EKF2_MAG_TYPE=0 PX4_PARAM_SYS_HAS_MAG=1
              PX4_PARAM_EKF2_OF_CTRL=1 PX4_PARAM_EKF2_RNG_CTRL=1)
case "$POSICION" in
  vision) EKF_PARAMS=(PX4_PARAM_EKF2_EV_CTRL=15 PX4_PARAM_EKF2_GPS_CTRL=0
                      PX4_PARAM_EKF2_HGT_REF=3 PX4_PARAM_EKF2_MAG_TYPE=5
                      PX4_PARAM_EKF2_EV_DELAY=0) ;;
  flujo)
    [ "$SENSOR" = "ideal" ] && [ -z "${EXTRA_MODEL:-}" ] \
      || { echo "❌ POSICION=flujo necesita SENSOR=ideal (y su modelo, x500_ideal)"; exit 1; }
    EKF_PARAMS=(PX4_PARAM_SYS_HAS_GPS=0 PX4_PARAM_SIM_GPS_USED=0 PX4_PARAM_EKF2_GPS_CTRL=0
                PX4_PARAM_EKF2_EV_CTRL=0 PX4_PARAM_SIM_GZ_EN_ODOM=0 PX4_PARAM_EKF2_OF_CTRL=1
                PX4_PARAM_EKF2_RNG_CTRL=1 PX4_PARAM_EKF2_HGT_REF=0
                PX4_PARAM_EKF2_MAG_TYPE=5 PX4_PARAM_SYS_HAS_MAG=0) ;;   # sin brújula, explícito
  gps) EKF_PARAMS=() ;;
  *) echo "❌ POSICION=$POSICION: tiene que ser vision, flujo o gps"; exit 1 ;;
esac

# --- entorno ---
if [ -f "$ROS_SETUP" ]; then source "$ROS_SETUP"; fi
if [ ! -f "$INSTALL_DIR/setup.bash" ]; then
  echo "❌ Falta compilar el workspace: cd $SCRIPT_DIR && colcon build"
  exit 1
fi
source "$INSTALL_DIR/setup.bash"
# WSL2 (sobre todo con networkingMode=mirrored): el descubrimiento UDP de
# Fast DDS no anda y ni los nodos ni el agente se ven. Todo corre en la misma
# máquina, así que va por memoria compartida (config/fastdds_shm.xml).
# DDS_SHM=0 lo apaga; DDS_SHM=1 lo fuerza fuera de WSL.
# El agente no aplica el perfil por defecto al participante que PX4 arma por
# XML: con UXRCE_DDS_PTCFG=2 PX4 pide el perfil "px4_participant" del mismo
# archivo. Se pone siempre (0 si no), porque PX4 guarda los parámetros.
PX4_PTCFG=0
if [ "${DDS_SHM:-auto}" = "1" ] || { [ "${DDS_SHM:-auto}" = "auto" ] && grep -qi microsoft /proc/version 2>/dev/null; }; then
  PX4_PTCFG=2
  export FASTRTPS_DEFAULT_PROFILES_FILE="$SCRIPT_DIR/config/fastdds_shm.xml"
  export FASTDDS_DEFAULT_PROFILES_FILE="$FASTRTPS_DEFAULT_PROFILES_FILE"
  # Con LOCALHOST (o ROS_LOCALHOST_ONLY=1) rmw_fastrtps impone su transporte UDP
  # local y pisa el perfil: los nodos no ven al agente (probado: 0 tópicos de
  # PX4). Con SUBNET respeta el perfil; por SHM igual nada sale de la máquina.
  export ROS_AUTOMATIC_DISCOVERY_RANGE=SUBNET
  unset ROS_LOCALHOST_ONLY ROS_STATIC_PEERS
  echo "🔗 DDS sólo por memoria compartida ($FASTRTPS_DEFAULT_PROFILES_FILE). En otra terminal:"
  echo "   export FASTRTPS_DEFAULT_PROFILES_FILE=$FASTRTPS_DEFAULT_PROFILES_FILE ROS_AUTOMATIC_DISCOVERY_RANGE=SUBNET"
  echo "   ros2 topic list --no-daemon"
fi
# Sin el daemon de ros2: en WSL suele colgarse y con él `ros2 topic list` no vuelve.
topic_list() { timeout 10 ros2 topic list --no-daemon 2>/dev/null; }
command -v gz >/dev/null || { echo "❌ No está gz (Gazebo Harmonic). Ver docs/gazebo.md §1"; exit 1; }
command -v "$AGENT" >/dev/null || { echo "❌ No está $AGENT (Micro-XRCE-DDS-Agent). Ver docs/gazebo.md §1"; exit 1; }
PX4_BIN="$PX4_DIR/build/px4_sitl_default/bin/px4"
if [ ! -x "$PX4_BIN" ]; then
  echo "❌ No está PX4 SITL compilado en $PX4_BIN"
  echo "   cd $PX4_DIR && make px4_sitl_default   (o PX4_DIR=/ruta/a/PX4-Autopilot $0)"
  exit 1
fi
SHARE=$(ros2 pkg prefix uav_sim)/share/uav_sim
mkdir -p "$LOG_DIR"
# Airframe de un dron de extras/: PX4 los busca por número en su build. Se
# copia en cada corrida: un `make` de PX4 lo borra.
AIRFRAMES_DIR="$PX4_DIR/build/px4_sitl_default/etc/init.d-posix/airframes"
if [ -n "${EXTRA_DIR:-}" ]; then
  cp "$EXTRA_DIR"/airframes/* "$AIRFRAMES_DIR"/ 2>/dev/null || true
fi
if ! ls "$AIRFRAMES_DIR/${AIRFRAME}_"* >/dev/null 2>&1; then
  echo "❌ PX4 no tiene el airframe $AIRFRAME ($AIRFRAMES_DIR)"; exit 1
fi

# --- 1. mundo ---
WORLD=$(python3 -c "from uav_sim.gazebo_world import world_name_for; print(world_name_for('$ESCENARIO'))")
WORLD_SDF="$LOG_DIR/$WORLD.sdf"
ros2 run uav_sim scenario_to_sdf --escenario "$ESCENARIO" -o "$WORLD_SDF" >/dev/null
echo "🌍 Mundo '$WORLD' (escenario $ESCENARIO) -> $WORLD_SDF"

# Modelos: los de PX4 (x500, x500_depth, OakD-Lite...) y x500_lidar3d de este repo.
export GZ_SIM_RESOURCE_PATH="${EXTRA_DIR:+$EXTRA_DIR/models:}$SHARE/gazebo/models:$PX4_DIR/Tools/simulation/gz/models:$PX4_DIR/Tools/simulation/gz/worlds${GZ_SIM_RESOURCE_PATH:+:$GZ_SIM_RESOURCE_PATH}"

PIDS=()
cleanup() {
  echo; echo "🛑 Cerrando (mission_node con SIGINT para que aterrice)..."
  for pid in "${PIDS[@]}"; do kill -INT "$pid" 2>/dev/null || true; done
  sleep 3
  for pid in "${PIDS[@]}"; do kill -TERM "$pid" 2>/dev/null || true; done
  pkill -f "gz sim.*$WORLD_SDF" 2>/dev/null || true
  pkill -f "gz sim -g" 2>/dev/null || true   # la ventana va aparte
  wait 2>/dev/null || true
}
trap cleanup EXIT INT TERM

# --- 2. Gazebo ---
# Render por GPU en WSL2: Mesa no elige solo el driver d3d12 de WSLg y cae a
# llvmpipe (software). Con las cámaras de la estéreo eso dejaba la simulación
# a ~0.6x del tiempo real (2026-12, RTX 4060 al 0 %). GZ_RENDER=cpu lo deja en
# software por si Ogre2 falla con d3d12.
# Sólo para gz sim (PX4 y ROS no las necesitan).
GZ_ENV=()
if [ "${GZ_RENDER:-gpu}" != "cpu" ] && [ -e /dev/dxg ] && [ -e /usr/lib/wsl/lib/libd3d12.so ]; then
  GZ_ENV=(GALLIUM_DRIVER="${GALLIUM_DRIVER:-d3d12}"
          MESA_D3D12_DEFAULT_ADAPTER_NAME="${MESA_D3D12_DEFAULT_ADAPTER_NAME:-NVIDIA}"
          LD_LIBRARY_PATH="/usr/lib/wsl/lib${LD_LIBRARY_PATH:+:$LD_LIBRARY_PATH}")
fi
# El servidor (física + cámaras) va SIEMPRE solo y sin ventana, y la ventana
# aparte (start_gui). Juntos en un `gz sim`, cuando la ventana no lograba su
# contexto OpenGL con d3d12 ("glx: failed to create drisw screen", pasa a
# veces en WSLg) Qt abortaba y se llevaba al servidor: no arrancaba nada.
env ${GZ_ENV[@]+"${GZ_ENV[@]}"} gz sim -s -r --headless-rendering "$WORLD_SDF" \
  > "$LOG_DIR/gazebo.log" 2>&1 &
PIDS+=($!)

# Ventana de Gazebo: primero con la GPU; si se cae al abrir, otra vez por
# software (llvmpipe: dibuja la vista en la CPU, alcanza para mirar). Que se
# caiga la ventana ya no frena la simulación.
GUI_CRASH_WINDOW=10   # s: si muere antes de esto, fue al crear el contexto
start_gui() {
  local start pid
  start=$(date +%s)
  env ${GZ_ENV[@]+"${GZ_ENV[@]}"} gz sim -g > "$LOG_DIR/gazebo_gui.log" 2>&1 &
  pid=$!
  wait "$pid" 2>/dev/null || true
  if [ ${#GZ_ENV[@]} -gt 0 ] && [ $(( $(date +%s) - start )) -lt "$GUI_CRASH_WINDOW" ]; then
    echo "⚠️  La ventana de Gazebo no abrió con la GPU (ver $LOG_DIR/gazebo_gui.log):"
    echo "    la reabro por software. La simulación sigue en la GPU."
    gz sim -g > "$LOG_DIR/gazebo_gui_cpu.log" 2>&1
  fi
}
if [ "${HEADLESS:-0}" != "1" ]; then
  start_gui &
  PIDS+=($!)
fi
echo -n "⏳ Esperando a Gazebo"
for _ in $(seq 1 60); do
  if gz topic -l 2>/dev/null | grep -q "/world/$WORLD/clock"; then break; fi
  echo -n "."; sleep 1
done
echo
gz topic -l 2>/dev/null | grep -q "/world/$WORLD/clock" || { echo "❌ Gazebo no arrancó: $LOG_DIR/gazebo.log"; exit 1; }

# Qué render quedó. El servidor dibuja las cámaras y carga el driver recién
# cuando aparece la primera (después de que PX4 crea el dron): se mira al final.
report_render() {
  local pid
  pid=$(pgrep -f "gz sim (server|-s )" | head -1 || true)   # -s: el servidor va solo
  [ -n "$pid" ] && [ -r "/proc/$pid/maps" ] || return 0
  if grep -q libd3d12 "/proc/$pid/maps"; then
    echo "🎮 Gazebo renderiza en la GPU (d3d12)"
  elif grep -q libnvidia-glcore "/proc/$pid/maps"; then
    echo "🎮 Gazebo renderiza en la GPU (NVIDIA)"
  elif grep -q libgallium "/proc/$pid/maps"; then
    echo "⚠️  Gazebo renderiza por SOFTWARE (llvmpipe): la simulación va a ir más lenta que el"
    echo "    tiempo real (las cámaras se dibujan en la CPU). Ver docs/gazebo.md §7."
  fi
}

# --- 3. agente uXRCE-DDS ---
"$AGENT" udp4 -p 8888 > "$LOG_DIR/agent.log" 2>&1 &
PIDS+=($!)

# --- 4. PX4 SITL (standalone: el Gazebo ya está abierto) ---
# UXRCE_DDS_SYNCT=0: en SITL el reloj de PX4 ES el tiempo simulado de Gazebo
# (lockstep); así sus timestamps quedan en la misma base que las nubes y que
# /clock (los nodos usan use_sim_time). Con 1 los pasa al reloj del sistema y
# el mapa sale corrido al girar (probado).
# Sin RC en simulación: que no haga failsafe por eso (como en settings.json de AirSim).
# El dron aparece mirando al norte del escenario (yaw ENU = 90°): los escenarios
# y sala.yaml dicen "norte = hacia donde mira el dron al despegar". Sin brújula
# (flujo óptico: EKF2_MAG_TYPE=5, como el dron real en interiores, donde la
# brújula se perturba) el EKF toma ese rumbo como 0;
# mirando al este (el default de PX4) el plano salía girado 90° y la misión
# daba por terminada el área con 29 % mapeado.
(

  cd "$PX4_DIR"
  PX4_SYS_AUTOSTART=$AIRFRAME PX4_SIM_MODEL="gz_$MODEL" PX4_GZ_STANDALONE=1 PX4_GZ_WORLD="$WORLD" \
  PX4_GZ_MODEL_POSE="${PX4_GZ_MODEL_POSE:-0,0,0,0,0,1.5708}" \
  PX4_PARAM_COM_RCL_EXCEPT=4 PX4_PARAM_NAV_RCL_ACT=0 PX4_PARAM_UXRCE_DDS_SYNCT=0 \
  PX4_PARAM_UXRCE_DDS_PTCFG=$PX4_PTCFG \
    exec env "${EKF_DEFAULTS[@]}" ${EKF_PARAMS[@]+"${EKF_PARAMS[@]}"} "$PX4_BIN" -d > "$LOG_DIR/px4.log" 2>&1
) &
PIDS+=($!)
echo -n "⏳ Esperando a PX4 (EKF con posición)"
# Tope de 90 s reales: cada `topic_list` puede tardar hasta 10 s (timeout).
deadline=$((SECONDS + 90))
while [ "$SECONDS" -lt "$deadline" ]; do
  if topic_list | grep -q /fmu/out/vehicle_local_position_v1; then break; fi
  echo -n "."; sleep 1
done
echo
topic_list | grep -q /fmu/out/vehicle_local_position_v1 \
  || echo "⚠️  Todavía no aparece /fmu/out/vehicle_local_position_v1: revisar $LOG_DIR/px4.log y agent.log"
# Sin estación de tierra: NAV_DLL_ACT=0 o no arma ("No connection to the GCS").
# No sirve PX4_PARAM_NAV_DLL_ACT=0: el airframe 4001 hace `param set-default
# NAV_DLL_ACT 2` DESPUÉS, y como 0 era el default viejo queda en 2.
"$PX4_DIR/build/px4_sitl_default/bin/px4-param" set NAV_DLL_ACT 0 >/dev/null 2>&1 \
  || echo "⚠️  No se pudo poner NAV_DLL_ACT=0 (sin QGroundControl, PX4 no va a armar)"

# --- 5. stack ROS + panel ---
AUTO_ARG=false; [ "${AUTO:-0}" = "1" ] && AUTO_ARG=true
if [ "${STACK:-1}" = "0" ]; then
  # Sólo Gazebo + PX4 + sensores: el stack lo lanza `PX4_SITL=1 rmap hitl <etapa>`.
  ros2 launch uav_sim gazebo.launch.py escenario:="$ESCENARIO" sensor:="$SENSOR" stack:=false \
    > "$LOG_DIR/ros.log" 2>&1 &
  PIDS+=($!)
  echo "🧪 Sin stack (STACK=0). En otra terminal: PX4_SITL=1 rmap hitl <etapa>"
  (sleep 15; report_render) &
  wait
  exit 0
fi
echo "🚁 Stack: mapper ($SENSOR, posición por $POSICION), misión y panel en https://localhost:$PANEL_PORT/"
ros2 launch uav_sim gazebo.launch.py escenario:="$ESCENARIO" sensor:="$SENSOR" \
  auto:="$AUTO_ARG" panel_port:="$PANEL_PORT" ${SALA:+sala:="$SALA"} posicion:="$POSICION" \
  ${EXTRA_MAPPER:+mapper_extra:="$EXTRA_MAPPER"} 2>&1 | tee "$LOG_DIR/ros.log" &
PIDS+=($!)
echo "📋 Logs en $LOG_DIR (gazebo.log, px4.log, agent.log, ros.log). Ctrl-C para cerrar todo."
(sleep 15; report_render) &
wait
