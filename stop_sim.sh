#!/bin/bash
# Para la simulación. mission_node NO se mata con -9: con -9 no corre su
# land_on_shutdown() y el dron quedaría armado. Cerralo con Ctrl-C en su panel.
tmux kill-session -t uav_map 2>/dev/null || true
# Gazebo: mission_node primero con SIGINT (aterriza) y después lo demás.
pkill -INT -f "ros2 launch uav_sim gazebo" 2>/dev/null && sleep 3 || true
for p in px4_sitl "PX4-Autopilot/build" "px4_sitl_default/bin/px4" MicroXRCEAgent airsim_node foxglove_bridge \
         mapper_node fake_px4_world dashboard_node parameter_bridge "gz sim" "gz-sim"; do
  pkill -9 -f "$p" 2>/dev/null || true
done
echo "✅ Todo parado."
