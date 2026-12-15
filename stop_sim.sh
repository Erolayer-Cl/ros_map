#!/bin/bash
# Para la simulación. mission_node NO se mata con -9: con -9 no corre su
# land_on_shutdown() y el dron quedaría armado. Cerralo con Ctrl-C en su panel.
tmux kill-session -t uav_map 2>/dev/null || true
# Gazebo: mission_node primero con SIGINT (aterriza) y después lo demás.
pkill -INT -f "ros2 launch uav_sim gazebo" 2>/dev/null && sleep 3 || true
# Si el launch no le reenvió la señal (pasó en 2026-12: quedó un mission_node
# vivo 40 min, gastando CPU y listo para publicar a la PX4 de la corrida
# siguiente): SIGINT directo y después SIGTERM. rclpy atrapa los dos y corre
# land_on_shutdown(); nunca -9.
for sig in INT TERM; do
  pgrep -f "uav_mission/lib/uav_mission/mission_node" >/dev/null || break
  pkill "-$sig" -f "uav_mission/lib/uav_mission/mission_node" 2>/dev/null || true
  for _ in 1 2 3 4 5; do
    pgrep -f "uav_mission/lib/uav_mission/mission_node" >/dev/null || break
    sleep 1
  done
done
pgrep -f "uav_mission/lib/uav_mission/mission_node" >/dev/null \
  && echo "⚠️  mission_node sigue vivo: cerralo con Ctrl-C en su terminal (pgrep -af mission_node)"
for p in px4_sitl "PX4-Autopilot/build" "px4_sitl_default/bin/px4" MicroXRCEAgent airsim_node foxglove_bridge \
         mapper_node fake_px4_world dashboard_node parameter_bridge "gz sim" "gz-sim"; do
  pkill -9 -f "$p" 2>/dev/null || true
done
echo "✅ Todo parado."
