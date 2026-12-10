#!/bin/bash
# Un solo comando para mapear una sala. Todo se configura en config/sala.yaml.
#
#   ./sala.sh sitl         simulación completa (Gazebo + PX4 SITL); el dron despega y mapea solo
#                          (gazebo = sitl, nombre viejo)
#   ./sala.sh falso        simulación liviana sin Gazebo (PX4 y sensor falsos, sólo ROS 2)
#   ./sala.sh dron         en la Jetson del dron real: agente uXRCE-DDS por serie + stack + panel
#   ./sala.sh parar        corta todo (la misión aterriza primero)
#   ./sala.sh revisar      revisa config/sala.yaml sin volar
#   ./sala.sh certificado  crea (o muestra) el certificado HTTPS del panel
#
# Otro archivo: SALA=/ruta/otra_sala.yaml ./sala.sh sitl
# Variables: ROS_SETUP, INSTALL_DIR (install/ del workspace), PX4_DIR, LOG_DIR.
# El panel queda en https://<ip>:8443/ (puerto en sala.yaml). El navegador avisa
# la primera vez porque el certificado es autofirmado: "Avanzado" -> "Continuar".
set -eo pipefail

DIR=$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)
SALA="${SALA:-$DIR/config/sala.yaml}"
SALA=$(cd "$(dirname "$SALA")" && pwd)/$(basename "$SALA")
ROS_SETUP="${ROS_SETUP:-/opt/ros/${ROS_DISTRO:-humble}/setup.bash}"
INSTALL_DIR="${INSTALL_DIR:-$DIR/install}"
export ROS_SETUP INSTALL_DIR
export PYTHONPATH="$DIR/src/uav_mission:$DIR/src/uav_dashboard${PYTHONPATH:+:$PYTHONPATH}"

# Valor de sala.yaml (ya validado).
valor() { python3 -m uav_mission.sala "$SALA" --valor "$1"; }

revisar() {
  [ -f "$SALA" ] || { echo "❌ No existe $SALA"; exit 1; }
  python3 -m uav_mission.sala "$SALA" --revisar
}

ros_listo() {
  # shellcheck disable=SC1090
  [ -f "$ROS_SETUP" ] && source "$ROS_SETUP"
  if [ ! -f "$INSTALL_DIR/setup.bash" ]; then
    echo "❌ Falta compilar: cd $DIR && colcon build --symlink-install"
    exit 1
  fi
  # shellcheck disable=SC1091
  source "$INSTALL_DIR/setup.bash"
}

aviso_panel() {
  local proto=https
  [ "$(valor panel.https)" = "true" ] || proto=http
  local ip
  ip=$(hostname -I 2>/dev/null | awk '{print $1}')
  echo "🖥️  Panel: $proto://localhost:$(valor panel.puerto)/  (desde otra PC: $proto://${ip:-<ip>}:$(valor panel.puerto)/)"
}

case "${1:-}" in
  revisar)
    revisar
    ;;

  sitl|gazebo)
    revisar >/dev/null
    ros_listo
    aviso_panel
    ventana=$(valor simulacion.ventana)
    auto=$(valor simulacion.arranque_automatico)
    export SALA
    ESCENARIO=$(valor simulacion.escenario) SENSOR=$(valor simulacion.dron) \
    POSICION=$(valor simulacion.posicion_efectiva) PANEL_PORT=$(valor panel.puerto) \
    HEADLESS=$([ "$ventana" = "true" ] && echo 0 || echo 1) \
    AUTO=$([ "$auto" = "true" ] && echo 1 || echo 0) \
      exec "$DIR/launch_sim_gazebo.sh"
    ;;

  falso)
    revisar >/dev/null
    ros_listo
    aviso_panel
    auto=$(valor simulacion.arranque_automatico)
    export SALA
    AUTO=$auto exec "$DIR/launch_fake_sim.sh" "$(valor simulacion.escenario)"
    ;;

  dron)
    revisar >/dev/null
    ros_listo
    puerto=$(valor dron.puerto_px4)
    baudios=$(valor dron.baudios)
    AGENT="${AGENT:-MicroXRCEAgent}"
    command -v "$AGENT" >/dev/null || { echo "❌ No está $AGENT (docs/jetson-px4-1.17.md)"; exit 1; }
    [ -e "$puerto" ] || { echo "❌ No existe $puerto (dron.puerto_px4 en sala.yaml)"; exit 1; }
    [ -r "$puerto" ] && [ -w "$puerto" ] || {
      echo "❌ Sin permiso sobre $puerto: sudo usermod -aG dialout \$USER (y volver a entrar)"; exit 1; }
    LOG_DIR="${LOG_DIR:-$HOME/ros_map_logs/$(date +%Y%m%d_%H%M%S)}"
    mkdir -p "$LOG_DIR"
    PIDS=()
    cleanup() {
      echo; echo "🛑 Cerrando (la misión aterriza con SIGINT)..."
      for pid in "${PIDS[@]}"; do kill -INT "$pid" 2>/dev/null || true; done
      sleep 3
      for pid in "${PIDS[@]}"; do kill -TERM "$pid" 2>/dev/null || true; done
      wait 2>/dev/null || true
    }
    trap cleanup EXIT INT TERM
    "$AGENT" serial --dev "$puerto" -b "$baudios" > "$LOG_DIR/agent.log" 2>&1 &
    PIDS+=($!)
    echo -n "⏳ Esperando a la Pixhawk por $puerto"
    deadline=$((SECONDS + 30))   # cada intento puede tardar hasta 10 s
    while [ "$SECONDS" -lt "$deadline" ]; do
      timeout 10 ros2 topic list --no-daemon 2>/dev/null | grep -q /fmu/out/vehicle_status && break
      echo -n "."; sleep 1
    done
    echo
    timeout 10 ros2 topic list --no-daemon 2>/dev/null | grep -q /fmu/out/vehicle_status \
      || echo "⚠️  No llegan tópicos de PX4: revisar cable a TELEM2, UXRCE_DDS_CFG=102 y SER_TEL2_BAUD ($LOG_DIR/agent.log)"
    aviso_panel
    echo "🚁 El dron NO despega solo: apretar \"Mapear sala\" en el panel. Tener el control RC a mano."
    ros2 launch uav_sim dron.launch.py sala:="$SALA" 2>&1 | tee "$LOG_DIR/ros.log" &
    PIDS+=($!)
    echo "📋 Logs en $LOG_DIR. Ctrl-C para cerrar (aterriza)."
    wait
    ;;

  parar)
    exec "$DIR/stop_sim.sh"
    ;;

  certificado)
    python3 -m uav_dashboard.certs
    ;;

  *)
    sed -n '2,15p' "$0" | sed 's/^# \{0,1\}//'
    exit 1
    ;;
esac
