#!/bin/bash
# Un solo comando para mapear una sala. Todo se configura en config/sala.yaml.
#
#   ./sala.sh sitl         simulación completa (Gazebo + PX4 SITL); el dron despega y mapea solo
#                          (gazebo = sitl, nombre viejo)
#   ./sala.sh mapear       lo mismo, pero SIEMPRE despega y mapea solo; guarda el mapa en ~/ros_map_mapas
#   ./sala.sh mapas        lista los mapas guardados (nombre, fecha, paredes)
#   ./sala.sh ruta <mapa>  simulación con ese mapa cargado, el dron en tierra esperando:
#                          en el panel se marcan los puntos y se vuela la ruta (docs/mapa-y-ruta.md)
#   ./sala.sh falso        simulación liviana sin Gazebo (PX4 y sensor falsos, sólo ROS 2)
#   ./sala.sh dron         en la Jetson del dron real: agente uXRCE-DDS por serie + stack + panel
#   ./sala.sh hitl <etapa> prueba física por etapas (banco, a_mano, manual, hover, obstaculo,
#                          sala): chequeo previo, límites, grabación (docs/pruebas-fisicas.md)
#   ./sala.sh repetir <carpeta>  vuelve a pasar una grabación por el mapper y el panel
#   ./sala.sh parar        corta todo (la misión aterriza primero)
#   ./sala.sh revisar      revisa config/sala.yaml sin volar
#   ./sala.sh certificado  crea (o muestra) el certificado HTTPS del panel
#
# Otro archivo: SALA=/ruta/otra_sala.yaml ./sala.sh sitl
# Variables: ROS_SETUP, INSTALL_DIR (install/ del workspace), PX4_DIR, LOG_DIR,
#   PRUEBAS (~/ros_map_pruebas), VELOCIDAD (repetir), PX4_SITL=1 (ensayar hitl en la compu
#   con `STACK=0 ./launch_sim_gazebo.sh` corriendo en otra terminal).
# El panel queda en https://<ip>:8443/ (puerto en sala.yaml). El navegador avisa
# la primera vez porque el certificado es autofirmado: "Avanzado" -> "Continuar".
set -eo pipefail

DIR=$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)
SALA="${SALA:-$DIR/config/sala.yaml}"
SALA=$(cd "$(dirname "$SALA")" && pwd)/$(basename "$SALA")
ROS_SETUP="${ROS_SETUP:-/opt/ros/${ROS_DISTRO:-humble}/setup.bash}"
INSTALL_DIR="${INSTALL_DIR:-$DIR/install}"
export ROS_SETUP INSTALL_DIR
export PYTHONPATH="$DIR/src/uav_mission:$DIR/src/uav_dashboard:$DIR/src/uav_wall_mapping${PYTHONPATH:+:$PYTHONPATH}"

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

# Etapas de las pruebas físicas (uav_mission/hitl.py).
hitl_py() { python3 -m uav_mission.hitl --pruebas "$PRUEBAS" "$@"; }
PRUEBAS="${PRUEBAS:-$HOME/ros_map_pruebas}"
CHEQUEO_S="${CHEQUEO_S:-5}"

# ---------- piezas del dron real (las usan dron, hitl y repetir) ----------
PIDS=()

# Cierra lo que se lanzó, en orden inverso: primero la misión (aterriza con
# SIGINT; rclpy también aterriza con SIGTERM) y la grabación, al final el agente.
cerrar_todo() {
  [ ${#PIDS[@]} -eq 0 ] && return
  echo; echo "🛑 Cerrando (la misión aterriza)..."
  local i
  for ((i=${#PIDS[@]}-1; i>=0; i--)); do kill -INT "${PIDS[i]}" 2>/dev/null || true; done
  sleep 3
  for pid in "${PIDS[@]}"; do kill -TERM "$pid" 2>/dev/null || true; done
  wait 2>/dev/null || true
  PIDS=()
}

# Ensayo en la compu: PX4_SITL=1 con `STACK=0 ./launch_sim_gazebo.sh` corriendo
# (ese ya tiene su agente, Gazebo y los sensores). Si no, el dron real.
ensayo() { [ "${PX4_SITL:-0}" = "1" ]; }

# Agente uXRCE-DDS por serie a la Pixhawk. $1 = carpeta de logs.
iniciar_agente() {
  local carpeta=$1
  if ensayo; then
    echo "🧪 Ensayo contra PX4 SITL: se usa el agente de launch_sim_gazebo.sh"
    esperar_px4 "$carpeta"
    return
  fi
  AGENT="${AGENT:-MicroXRCEAgent}"
  command -v "$AGENT" >/dev/null || { echo "❌ No está $AGENT (docs/jetson-px4-1.17.md)"; exit 1; }
  local puerto baudios
  puerto=$(valor dron.puerto_px4)
  baudios=$(valor dron.baudios)
  [ -e "$puerto" ] || { echo "❌ No existe $puerto (dron.puerto_px4 en sala.yaml)"; exit 1; }
  [ -r "$puerto" ] && [ -w "$puerto" ] || {
    echo "❌ Sin permiso sobre $puerto: sudo usermod -aG dialout \$USER (y volver a entrar)"; exit 1; }
  "$AGENT" serial --dev "$puerto" -b "$baudios" > "$carpeta/agent.log" 2>&1 &
  PIDS+=($!)
  esperar_px4 "$carpeta"
}

esperar_px4() {
  echo -n "⏳ Esperando a la Pixhawk"
  local deadline=$((SECONDS + 30))   # cada intento puede tardar hasta 10 s
  while [ "$SECONDS" -lt "$deadline" ]; do
    timeout 10 ros2 topic list --no-daemon 2>/dev/null | grep -q /fmu/out/vehicle_status && break
    echo -n "."; sleep 1
  done
  echo
  timeout 10 ros2 topic list --no-daemon 2>/dev/null | grep -q /fmu/out/vehicle_status \
    || echo "⚠️  No llegan tópicos de PX4: revisar cable a TELEM2, UXRCE_DDS_CFG=102 y SER_TEL2_BAUD ($1/agent.log)"
}

# "a.yaml,b.yaml" -> rutas completas en src/uav_wall_mapping/config, con coma.
rutas_perfil() {
  local IFS=, out=() name
  for name in $1; do out+=("$DIR/src/uav_wall_mapping/config/$name"); done
  echo "${out[*]}"
}

# mapper + misión + panel (dron.launch.py). $1 = carpeta de logs; el resto, argumentos del launch.
# El PID guardado es el de ros2 launch (con `| tee` sería el de tee y no se podría cerrar).
lanzar_stack() {
  local carpeta=$1; shift
  ensayo && set -- "$@" simulado:=true
  ros2 launch uav_sim dron.launch.py sala:="$SALA" "$@" > >(tee "$carpeta/ros.log") 2>&1 &
  PIDS+=($!)
}

case "${1:-}" in
  revisar)
    revisar
    ;;

  mapas)
    python3 - "${MAPAS_DIR:-$HOME/ros_map_mapas}" <<'PY'
import sys
from uav_wall_mapping.prior_map import list_maps
maps = list_maps(sys.argv[1])
print(f'Mapas en {sys.argv[1]}: {len(maps)}')
for m in maps:
    print(f"  {m['name']}  {m.get('fecha', '')}  planas={m.get('planas', '?')} "
          f"irregulares={m.get('irregulares', '?')} obstaculos={m.get('obstaculos', '?')}")
PY
    ;;

  sitl|gazebo|mapear|ruta)
    if [ "$1" = "ruta" ]; then
      NOMBRE="${2:-}"
      [ -n "$NOMBRE" ] || { echo "❌ Uso: ./sala.sh ruta <mapa>   (los nombres: ./sala.sh mapas)"; exit 1; }
      [ -f "${MAPAS_DIR:-$HOME/ros_map_mapas}/${NOMBRE%_grid.npz}_grid.npz" ] \
        || { echo "❌ No existe el mapa '$NOMBRE'. Los que hay: ./sala.sh mapas"; exit 1; }
    fi
    if [ "$1" = "mapear" ] || [ "$1" = "ruta" ]; then
      # Copia de sala.yaml con lo que pide el modo; la del usuario no se toca.
      COPIA=$(mktemp /tmp/sala_XXXXXX.yaml)
      if [ "$1" = "ruta" ]; then
        sed -e "s|^  mapa_previo: .*|  mapa_previo: '${NOMBRE%_grid.npz}'|" \
            -e 's|^  arranque_automatico: .*|  arranque_automatico: false|' "$SALA" > "$COPIA"
        grep -q "^  mapa_previo: '" "$COPIA" || { echo "❌ Falta 'mapa_previo:' en $SALA"; exit 1; }
      else
        sed -e 's|^  arranque_automatico: .*|  arranque_automatico: true|' \
            -e "s|^  mapa_previo: .*|  mapa_previo: ''|" "$SALA" > "$COPIA"
      fi
      SALA="$COPIA"
    fi
    revisar >/dev/null
    ros_listo
    aviso_panel
    ventana=$(valor simulacion.ventana)
    auto=$(valor simulacion.arranque_automatico)
    [ "$1" = "ruta" ] && echo "🗺️  Mapa cargado: $NOMBRE. Panel → 'Marcar puntos' → 'Revisar ruta' → 'Volar ruta'"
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
    python3 -m uav_mission.sala "$SALA" --vuelo-autonomo || exit 1
    ros_listo
    CARPETA="${LOG_DIR:-$HOME/ros_map_logs/$(date +%Y%m%d_%H%M%S)}"
    mkdir -p "$CARPETA"
    trap cerrar_todo EXIT INT TERM
    iniciar_agente "$CARPETA"
    aviso_panel
    echo "🚁 El dron NO despega solo: apretar \"Mapear sala\" en el panel. Tener el control RC a mano."
    lanzar_stack "$CARPETA"
    echo "📋 Logs en $CARPETA. Ctrl-C para cerrar (aterriza)."
    wait
    ;;

  hitl)
    etapa="${2:-}"
    if [ -z "$etapa" ]; then
      hitl_py --lista
      echo; echo "Uso: ./sala.sh hitl <etapa>   (en orden; docs/pruebas-fisicas.md)"
      exit 1
    fi
    revisar >/dev/null
    ros_listo
    hitl_py --etapa "$etapa" --describir || exit 1
    echo
    if [ "$(hitl_py --etapa "$etapa" --mision)" = "true" ] && ! ensayo; then
      python3 -m uav_mission.sala "$SALA" --vuelo-autonomo || exit 1
    fi

    # 1. ¿Se aprobaron las etapas anteriores? Saltear se puede, pero con motivo.
    nota=""
    faltan=$(hitl_py --etapa "$etapa" --faltan)
    if [ -n "$faltan" ]; then
      echo "⚠️  Antes de \"$etapa\" falta aprobar: $faltan"
      read -r -p "Si igual querés seguir, escribí el motivo (vacío = salir): " nota
      [ -n "$nota" ] || exit 1
    fi

    # 2. Hélices: lo confirma una persona, no el código.
    if [ "$(hitl_py --etapa "$etapa" --helices)" = "true" ]; then
      pregunta="¿Hélices puestas, zona despejada y piloto con la radio en la mano? (s/n) "
    else
      pregunta="¿Hélices SACADAS? (s/n) "
    fi
    read -r -p "$pregunta" ok
    [ "$ok" = "s" ] || { echo "Cancelado."; exit 1; }

    # 3. Carpeta de la prueba: config, versión del código, chequeo, grabación y logs.
    CARPETA="$PRUEBAS/$(date +%Y%m%d_%H%M%S)_$etapa"
    mkdir -p "$CARPETA"
    cp "$SALA" "$CARPETA/sala.yaml"
    git -C "$DIR" log -1 --format='%H %s' > "$CARPETA/version.txt" 2>/dev/null || true
    [ -n "$nota" ] && echo "$nota" > "$CARPETA/motivo_salteo.txt"
    trap cerrar_todo EXIT INT TERM
    iniciar_agente "$CARPETA"

    # 4. Chequeo previo: si algo está mal, no se lanza nada.
    # Perfil del mapper (y sus agregados). Queda anotado para `repetir`.
    perfiles=$(valor "$(ensayo && echo simulacion || echo dron).perfil_mapper")
    echo "$perfiles" > "$CARPETA/perfil_mapper.txt"
    ensayo && touch "$CARPETA/ensayo_sitl"
    perfil=$(rutas_perfil "$perfiles")
    telemetro=$(hitl_py --telemetro "$perfil")
    echo "🔎 Chequeo previo (${CHEQUEO_S} s): no tocar el dron..."
    ros2 run uav_mission hitl_check_node --ros-args -p duration:="$CHEQUEO_S" \
        -p cloud_topic:="$(hitl_py --nube "${perfil%%,*}")" -p disk_path:="$CARPETA" \
        ${telemetro:+-p range_topic:="$telemetro"} \
        -p output:="$CARPETA/chequeo.json" $(ensayo && echo "-p use_sim_time:=true") \
        > "$CARPETA/chequeo.log" 2>&1 || true
    # (pipefail: si hitl_py falla, falla el if aunque tee ande bien)
    if ! hitl_py --etapa "$etapa" --evaluar "$CARPETA/chequeo.json" $(ensayo && echo --simulado) | tee "$CARPETA/chequeo.txt"; then
      exit 1
    fi

    # 5. Grabar y lanzar.
    # shellcheck disable=SC2046
    ros2 bag record -o "$CARPETA/grabacion" $(hitl_py --topicos "$perfil" $(ensayo && echo --simulado)) > "$CARPETA/bag.log" 2>&1 &
    PIDS+=($!)
    lanzar_stack "$CARPETA" etapa:="$etapa"
    aviso_panel
    if [ "$(hitl_py --etapa "$etapa" --mision)" = "true" ]; then
      echo "🚁 Apretar \"Empezar prueba\" en el panel (en la etapa sala: \"Mapear sala\")."
    else
      echo "🎮 La misión NO está lanzada: el dron sólo obedece a la radio."
    fi
    echo "⏺️  Grabando en $CARPETA. Ctrl-C para terminar."
    wait || true      # hasta Ctrl-C (el agente no termina solo)
    cerrar_todo

    # 6. ¿Salió bien? Lo decide quien miró la prueba.
    echo
    hitl_py --etapa "$etapa" --describir | sed -n '/Se aprueba/,$p'
    read -r -p "¿Se cumplió todo? (s/n) " ok
    if [ "$ok" = "s" ]; then
      hitl_py --etapa "$etapa" --aprobar "$CARPETA" --nota "$nota"
    else
      read -r -p "¿Qué pasó? (queda en la carpeta) " que
      echo "$que" > "$CARPETA/que_paso.txt"
      echo "📋 Revisar en la compu: ./sala.sh repetir $CARPETA"
    fi
    ;;

  repetir)
    CARPETA="${2:-}"
    [ -d "$CARPETA/grabacion" ] || { echo "Uso: ./sala.sh repetir <carpeta de ~/ros_map_pruebas>"; exit 1; }
    CARPETA=$(cd "$CARPETA" && pwd)
    ros_listo
    # La config y el perfil del mapper de esa prueba, no los de hoy.
    [ -f "$CARPETA/sala.yaml" ] && SALA="$CARPETA/sala.yaml"
    perfiles=$(cat "$CARPETA/perfil_mapper.txt" 2>/dev/null || valor dron.perfil_mapper)
    perfil=$(rutas_perfil "$perfiles")
    # Ensayo con Gazebo: los datos traen el reloj simulado, que está grabado en
    # /clock. Si no, el reloj es el de la grabación (--clock).
    if [ -f "$CARPETA/ensayo_sitl" ]; then simulado=--simulado; reloj=""; else simulado=""; reloj=--clock; fi
    trap cerrar_todo EXIT INT TERM
    lanzar_stack "$CARPETA" repetir:=true perfil:="$perfiles"
    aviso_panel
    sleep 3   # que el mapper esté suscripto antes de la primera nube
    # shellcheck disable=SC2046,SC2086
    ros2 bag play $reloj -r "${VELOCIDAD:-1}" "$CARPETA/grabacion" \
        --topics $(hitl_py --topicos "$perfil" --repetir $simulado)
    echo "✅ Fin de la grabación. El mapa queda en el panel; Ctrl-C para cerrar."
    wait
    ;;

  parar)
    exec "$DIR/stop_sim.sh"
    ;;

  certificado)
    python3 -m uav_dashboard.certs
    ;;

  *)
    sed -n '2,19p' "$0" | sed 's/^# \{0,1\}//'
    exit 1
    ;;
esac
