# Probar en Gazebo (SITL)

El dron de hoy (cámara estéreo IMX219-83 + TF-Luna) en una casa simulada.
Despega solo, mapea, vuelve y aterriza.

## 1. Instalar (una vez)

Ubuntu 22.04 + ROS 2 Humble. Gazebo Harmonic, PX4 y el agente: ver
[docs/gazebo.md](docs/gazebo.md) §1 (son 6 comandos). Después:

```bash
scripts/setup_workspace.sh                      # clona PX4 v1.17 y el agente uXRCE-DDS
sudo apt install python3-opencv           # la estéreo simulada
colcon build --symlink-install
```

## 2. Volar

```bash
rmap sim
```

Abrí el panel en el navegador: **https://localhost:8443/** (la 1.a vez:
"Avanzado" → "Continuar"). Sin clave. Desde la terminal: `rmap panel`
(estado), `rmap panel abort` (aterrizar); más en docs/panel.md.

Tiene que pasar, en ~10 min:
despega → gira 360° → recorre la casa → vuelve a la cruz roja → aterriza (`DONE`).
En el mapa: paredes azules (planas), naranjas (irregulares), magenta (obstáculos).

Cortar: **Ctrl-C** (aterriza primero) o `rmap stop`.

## 2b. Pipeline: mapear → guardar → volar una ruta marcada en el panel

```
1. rmap map        el dron despega, mapea solo, vuelve y aterriza
        │                  → guarda el mapa en ~/ros_map_mapas/mapa_<fecha>_*  (incluye _grid.npz)
2. rmap maps         lista los mapas guardados
3. rmap route <mapa>   arranca de nuevo, el mapa YA cargado, el dron en tierra
        │                  (mismo despegue y rumbo que al mapear: en simulación es automático)
4. Panel https://localhost:8443/ → "Mapa guardado y ruta":
        Marcar puntos (clic en el plano) → Revisar ruta → Volar ruta
5. despega → gira 360° → "mapa confirmado" → recorre los puntos → vuelve → aterriza
```

Comandos (desde `~/Workspace/UAV_lab/Code/ros_map`, en Ubuntu/WSL):

```bash
export ROS_SETUP=/opt/ros/jazzy/setup.bash   # Jazzy; con Humble no hace falta
rmap stop                              # limpiar corridas viejas

rmap scenarios                         # casas/salas que se pueden abrir en Gazebo
rmap map 16_casa_obstaculos          # 1. abre ESA casa en Gazebo, la mapea (~2-10 min) y guarda
                                             #    ~/ros_map_mapas/16_casa_obstaculos_<fecha>_*  (sin nombre: usa sala.yaml)
rmap stop
rmap maps                              # 2. anotar el nombre

rmap route 16_casa_obstaculos_<fecha>     # 3. vuela una ruta sobre ese mapa (la casa se toma de sala.yaml;
                                             #    para otra: rmap route <mapa> <escenario>)
rmap route mapa_20261215_145914          #    ej.: casa 15 (vacía)  -> panel, marcar y volar
rmap stop                              #    (siempre parar antes de otra corrida: PX4 guarda estado)
rmap route mapa_20261215_144622          #    casa 16 (amueblada)
```

Ya hay dos mapas hechos con el dron `lidar` (cobertura 86 %):
`mapa_20261215_145914` = casa 15 vacía, `mapa_20261215_144622` = casa 16 amueblada.
Para hacer uno con otro escenario o dron, editar `simulacion.escenario` /
`simulacion.dron` en `config/sala.yaml` y correr `rmap map`. Ojo: con el
dron de hoy (`actual_tfluna`, estéreo) la cobertura es menor y el mapa tiene huecos;
en una ruta el dron no entra a lo que no está mapeado (la validación lo rechaza).

En el panel:
1. Elegir el mapa en la lista y **Cargar mapa** (ya viene cargado con `rmap route`; sirve para cambiar).
2. **Marcar puntos**: cada clic agrega un punto (arrastrar mueve la vista). Probar con
   unos 3-4 puntos dentro de la casa, p. ej. cerca de (4.5, 1), (11.5, 0.5), (13, -3).
3. **Revisar ruta**: dibuja el camino A* o dice qué punto falla (pared, sin mapear, pegado a un obstáculo...).
4. **Volar ruta**.

Sin panel (misma ruta de ejemplo, x = norte, y = este, en metros desde el despegue):

```bash
source /opt/ros/jazzy/setup.bash && source install/setup.bash
export FASTRTPS_DEFAULT_PROFILES_FILE=$PWD/config/fastdds_shm.xml ROS_AUTOMATIC_DISCOVERY_RANGE=SUBNET
ros2 service call /mission/route uav_map_msgs/srv/SetRoute \
  "{points: [{x: 4.5, y: 1.0}, {x: 11.5, y: 0.5}, {x: 13.0, y: -3.0}, {x: 2.0, y: 2.0}], fly: false}"   # false = sólo revisa
ros2 topic echo --once /map/prior          # concordancia del mapa con lo que ve el dron
```

Pruebas sin Gazebo (segundos): `rmap test quick` y
`PYTHONPATH=src/uav_wall_mapping:src/uav_mission:src/uav_sim python3 -m unittest src/uav_sim/test/test_route.py`.

Tiene que pasar: concordancia ≈ 100 % ("mapa confirmado") y `DONE` al final. Para
ver la protección: mover el dron del despegue (en Gazebo,
`PX4_GZ_MODEL_POSE="0.8,0,0,0,0,1.5708" rmap route <mapa>`): el dron gira,
dice "el mapa no coincide" y aterriza sin recorrer la ruta.
Detalle y límites: [docs/mapa-y-ruta.md](docs/mapa-y-ruta.md).

## 3. Cambiar algo (todo en `config/sala.yaml`)

| Qué | Clave | Valores |
|---|---|---|
| Casa | `simulacion.escenario` | `15_casa_cerrada` (vacía), `16_casa_obstaculos` (amueblada), `17_sala_pared_lisa` |
| Dron | `simulacion.dron` | `actual_tfluna` (el de hoy), `actual` (sin TF-Luna), `ideal` (cámara de profundidad), `lidar` |
| Sin ventana de Gazebo | `simulacion.ventana` | `false` (más rápido) |
| Esperar la orden | `simulacion.arranque_automatico` | `false` → botón "Mapear sala" |
| Mapa para la ruta | `sala.mapa_previo` | nombre de un mapa guardado (o "Cargar mapa" en el panel) |
| Casa con un mueble movido | `simulacion.escenario` | `18_casa_obstaculos_movidos` (para volar el mapa de la 16) |

## Si algo falla

- Logs: `/tmp/ros_map_gazebo/` (`ros.log` = misión y mapper, `px4.log`).
- Revisar la config sin volar: `rmap check`.
- Va lento: en la consola tiene que salir "🎮 Gazebo renderiza en la GPU";
  `ros.log` dice "simulación a N x del tiempo real" (tiene que ser ~1.0).
  Con "⚠️ SOFTWARE" o < 1: `simulacion.ventana: false` y docs/gazebo.md §7.
- Más detalle: [docs/gazebo.md](docs/gazebo.md) (§7 problemas comunes).

Unreal no hace falta (quedó aparte en `extras/unreal/`).
