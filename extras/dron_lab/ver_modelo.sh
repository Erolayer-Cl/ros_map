#!/bin/bash
# Abre un modelo de dron solo, en Gazebo, sobre un piso vacío: para mirarlo
# (proporciones, hélices, patas, dónde van los sensores) sin PX4 ni ROS.
#
#   extras/dron_lab/ver_modelo.sh            # el dron del laboratorio
#   extras/dron_lab/ver_modelo.sh x500_estereo   # o cualquier modelo de src/uav_sim/gazebo/models
#
# Sin PX4 los motores no giran: el dron queda apoyado en el piso. Sirve para
# ver la forma y que las patas toquen el piso, no para ver cómo vuela
# (para eso, extras/dron_lab/sim.sh).
#
# Lee los modelos de las carpetas del repo (no de install/): se ve lo último
# que generó drone_model.py sin compilar nada.
set -eo pipefail

HERE=$(cd "$(dirname "$(readlink -f "${BASH_SOURCE[0]}")")" && pwd)   # extras/dron_lab
SCRIPT_DIR=$(cd "$HERE/../.." && pwd)                                 # raíz del repo
UAV_LAB_DIR=$(cd "$SCRIPT_DIR/../.." && pwd)
PX4_DIR="${PX4_DIR:-$UAV_LAB_DIR/dependencias/PX4-Autopilot}"
MODELS_DIRS=("$HERE/models" "$SCRIPT_DIR/src/uav_sim/gazebo/models")
MODEL="${1:-dron_lab}"
WORLD="${TMPDIR:-/tmp}/rmap_model_${MODEL}.sdf"

if [ ! -f "${MODELS_DIRS[0]}/$MODEL/model.sdf" ] && [ ! -f "${MODELS_DIRS[1]}/$MODEL/model.sdf" ]; then
  echo "❌ No existe el modelo '$MODEL'. Los que hay:"
  ls "${MODELS_DIRS[@]}"
  exit 1
fi
command -v gz >/dev/null || { echo "❌ Falta Gazebo (comando gz)."; exit 1; }

# Las hélices usan la malla del x500 de PX4 (model://x500_base).
export GZ_SIM_RESOURCE_PATH="${MODELS_DIRS[0]}:${MODELS_DIRS[1]}:$PX4_DIR/Tools/simulation/gz/models${GZ_SIM_RESOURCE_PATH:+:$GZ_SIM_RESOURCE_PATH}"

# Mundo mínimo: física, luz, piso gris y los sistemas que piden los sensores
# del modelo (si faltan, Gazebo avisa pero igual lo muestra).
cat > "$WORLD" <<SDF
<?xml version="1.0"?>
<sdf version="1.9">
  <world name="ver_modelo">
    <physics type="ode"><max_step_size>0.004</max_step_size><real_time_factor>1</real_time_factor></physics>
    <plugin filename="gz-sim-physics-system" name="gz::sim::systems::Physics"/>
    <plugin filename="gz-sim-scene-broadcaster-system" name="gz::sim::systems::SceneBroadcaster"/>
    <plugin filename="gz-sim-user-commands-system" name="gz::sim::systems::UserCommands"/>
    <plugin filename="gz-sim-sensors-system" name="gz::sim::systems::Sensors"><render_engine>ogre2</render_engine></plugin>
    <plugin filename="gz-sim-imu-system" name="gz::sim::systems::Imu"/>
    <plugin filename="gz-sim-air-pressure-system" name="gz::sim::systems::AirPressure"/>
    <plugin filename="gz-sim-magnetometer-system" name="gz::sim::systems::Magnetometer"/>
    <plugin filename="gz-sim-navsat-system" name="gz::sim::systems::NavSat"/>
    <scene><ambient>0.5 0.5 0.5 1</ambient><background>0.75 0.85 0.95 1</background></scene>
    <light type="directional" name="sol">
      <cast_shadows>true</cast_shadows><pose>0 0 10 0 0 0</pose>
      <diffuse>0.9 0.9 0.9 1</diffuse><direction>-0.5 0.1 -0.9</direction>
    </light>
    <model name="piso"><static>true</static><link name="piso">
      <collision name="c"><geometry><plane><normal>0 0 1</normal><size>20 20</size></plane></geometry></collision>
      <visual name="v"><geometry><plane><normal>0 0 1</normal><size>20 20</size></plane></geometry>
        <material><ambient>0.6 0.6 0.6 1</ambient><diffuse>0.6 0.6 0.6 1</diffuse></material></visual>
    </link></model>
    <include><uri>model://$MODEL</uri><pose>0 0 0 0 0 0</pose></include>
  </world>
</sdf>
SDF

echo "🚁 Abriendo '$MODEL' en Gazebo (rueda: zoom; clic derecho → Move to; Ctrl-C para cerrar)"
exec gz sim -r "$WORLD"
