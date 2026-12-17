#!/bin/bash
# Stack completo SIN Unreal ni GPU: PX4 + lidar falsos (mismo escenario YAML
# que en Unreal), mapper y misión. Sirve en cualquier PC con ROS 2.
#
#   scripts/launch_fake_sim.sh 06_habitacion          # y después: ros2 service call /mission/map std_srvs/srv/Trigger
#   AUTO=true scripts/launch_fake_sim.sh 05_trampa_U  # arranca sola la misión del escenario
set -e
SCRIPT_DIR=$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)   # raíz del repo (el script está en scripts/)
ROS_SETUP="${ROS_SETUP:-/opt/ros/${ROS_DISTRO:-humble}/setup.bash}"
INSTALL_DIR="${INSTALL_DIR:-$SCRIPT_DIR/install}"
ESCENARIO="${1:-06_habitacion}"
set +u
[ -f "$ROS_SETUP" ] && source "$ROS_SETUP"
source "$INSTALL_DIR/setup.bash"
exec ros2 launch uav_sim fake_sim.launch.py escenario:="$ESCENARIO" auto:="${AUTO:-false}" \
  lidar_pitch:="${LIDAR_PITCH:-0.0}" sala:="${SALA:-}"
