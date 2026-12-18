# CLAUDE.md

Guía para trabajar con código de este repositorio.

## Qué es

Workspace ROS 2 (Humble; también compila en Jazzy) para un dron con PX4 v1.17
por uXRCE-DDS (sin MAVROS): detecta paredes planas e irregulares con un lidar 3D
o cámara de profundidad, las esquiva (VFH+ + A* sobre el mapa) y tiene una
misión de mapeo (`/mission/map`) que explora un área y guarda el plano con las
paredes clasificadas. Tomado como referencia: `Laboratorio-VNT/UAV_ros2-beta`.

Comentarios, docstrings, logs y docs en español; identificadores en inglés.

**Antes de trabajar, leer `docs/bitacora.md`** (qué se hizo y por qué, en orden).
Al terminar un trabajo, agregar ahí una entrada corta: Qué / Por qué / Dónde.

Código fácil de leer (pedido del usuario): funciones cortas con nombres que
digan lo que hacen, una docstring que explique el *por qué* (no repetir el
código), constantes con nombre en vez de números sueltos, y tablas de datos
(dicts) antes que cadenas de if.

## Hardware del dron real (lo que se sabe, 2026-11)

Fuentes: el usuario + sus repos `UAVinformaticaignacio/UAV_wiki` (vault de
Obsidian), `UAVinformaticaignacio/Jetson_pruebas` y la organización
`Laboratorio-VNT/UAV_ros2-beta` (ramas `main`, `chore/team-setup`,
`feat/yolo-y-mision`). Ninguno trae una lista de componentes con modelos.

- **Cámaras: una mirando al frente y una mirando abajo** (dicho por el usuario).
  La frontal es una **Waveshare IMX219-83** (foto del usuario, 2026-12): estéreo
  PASIVA, dos IMX219 de 8 MP, base 60 mm, 73° H x 50° V, IMU ICM20948, CSI a
  la Orin NX. No da profundidad: la nube se calcula en la Jetson
  (`stereo_image_proc` o Isaac ROS ESS) → perfil `mapper_imx219_stereo.yaml`
  (4 m, `no_hit_free_range` 0: una pared lisa no da puntos y no puede quedar
  "libre"). Error ≈ z²·0.25/(f·0.06): 4 cm a 2 m, 15 cm a 4 m (640 px).
  QA 9e/9f: esquiva bien, pero mapea sólo el 41 % de la habitación. Falta un
  telémetro frontal que confirme el espacio libre. Abajo, para posición sin
  GPS: un sensor de flujo óptico con telémetro (Holybro H-Flow / ARK Flow,
  DroneCAN a la 6C), o VIO con la misma estéreo + su IMU.
- **No hay lidar.** Ningún repo lo nombra como componente: la wiki sólo dice
  "sensores (GPS, cámara, lidar)" de forma genérica, y la rama de la org esquiva
  con 5 sensores `Distance` (rangefinders 1D) de AirSim + cámara frontal para YOLO.
- Computadora de compañía: **Jetson Orin NX** con **JetPack 6 (Ubuntu 22.04) +
  ROS 2 Humble nativo** por apt (Python 3.10). El repo `Jetson_pruebas` es de
  una Jetson Nano anterior (JetPack 4.6, Docker `dustynv`): no aplica.
- Controladora: **Pixhawk 6C con PX4 v1.17** (dicho por el usuario).
  uXRCE-DDS por **TELEM2** (`UXRCE_DDS_CFG` 102, `SER_TEL2_BAUD` 921600) a un
  UART de la Jetson o adaptador USB-serie. La 6C **no tiene Ethernet** (eso es
  la 6X): sólo serie. `px4_msgs` en `release/1.17` ya coincide.

Consecuencias para este stack:
- El mapeo y la evasión necesitan **puntos 3D**. Una cámara RGB sola no sirve:
  la frontal tiene que dar profundidad: la IMX219-83 estéreo la da calculándola
  en la Jetson (`mapper_imx219_stereo.yaml`); una activa (RealSense/OAK-D/Orbbec,
  `mapper_realsense.yaml`) ve también paredes lisas.
  Con una webcam común sólo queda YOLO, no paredes.
- Con cámara frontal el dron ve ~73°: hay que girar para ver los costados (la
  exploración ya lo hace) y no hay nada atrás. Considerar 2-4 rangefinders
  laterales/traseros a `/fmu/in/obstacle_distance` o como sectores extra.
- La cámara de abajo no entra al mapper (la franja de altura descarta el piso):
  sirve para flujo óptico (posición sin GPS en interiores, con un telémetro
  hacia abajo) y aterrizaje de precisión/ArUco. En interiores sin GPS **la
  posición es requisito** (docs/sensores.md §4).
- Orin NX: sobra para este stack (Python + numpy) con la cámara de profundidad
  a 10-15 Hz, y deja margen para YOLO (TensorRT) sobre la cámara frontal o
  VIO/flujo óptico con la de abajo. Modo de energía máximo (`sudo nvpmodel -m 0`,
  `sudo jetson_clocks`) para que el mapper no tenga picos de latencia.
- UART con la Pixhawk: el del header de 40 pines (`ls /dev/ttyTHS*`); quitar la
  consola serie de ese puerto si la tiene (`systemctl disable nvgetty`) y
  agregar el usuario al grupo `dialout`.

## Probar

```sh
rmap test quick     # unitarias, segundos, sin ROS (python3 + numpy + pyyaml)
rmap test robust   # fuzzer + los 3 nodos sobre un ROS falso con basura en vuelo
rmap test            # + 6 escenarios de lazo cerrado
rmap test all       # los 18 escenarios (~4 min)
PYTHONPATH=src/uav_wall_mapping:src/uav_mission:src/uav_sim python3 -m uav_sim.closed_loop --escenario 06_habitacion -v
rmap demo 16 --gif   # video MP4/GIF del mapeo (matplotlib + ffmpeg, sólo PC)
```

Para presentar el proyecto: `docs/informe-mvp.md` (videos en `docs/img/demo/`,
se regeneran con los `rmap demo` de su §6). `closed_loop.run(on_frame=...)`
es el gancho del video: no puede cambiar el resultado de la corrida.

Estructura: `rmap` (Room MAPper, ex `sala.sh`) en la raíz es el único comando
para el usuario (`rmap help`; `./rmap install` lo enlaza en ~/.local/bin, por
eso resuelve su carpeta con `readlink -f`). Lo que llama por dentro está en
`scripts/` (que usan la raíz del repo como `SCRIPT_DIR`). Índice de docs:
`docs/README.md`. Mapas guardados fuera del repo: `~/ros_map_mapas`
(`rmap maps`, `rmap view [mapa] [png|svg]`, `rmap open`). Un comando nuevo
va en el `case` de `rmap`, en su cabecera (es la ayuda) y en `COMANDOS`.

Uso: `config/sala.yaml` + `rmap sim|fake|drone|stop|check`. Subcomandos en inglés;
los nombres viejos en español (y `sitl`/`gazebo`) son alias ocultos (`ALIAS` en `rmap`)
(`uav_mission/sala.py` lo valida y traduce; en simulación el escenario manda en
área, altura y sus `parametros`). Panel HTTPS autofirmado en 8443.
Con ROS: `colcon build --symlink-install`, `scripts/launch_fake_sim.sh <escenario>`.
Gazebo + PX4 SITL + panel: `scripts/launch_sim_gazebo.sh` (docs/gazebo.md); panel sin
ROS: `python3 -m uav_sim.closed_loop --escenario 15_casa_cerrada --panel 8080`.
Después de cambiar un `.msg`: `rm -rf build/uav_map_msgs install/uav_map_msgs`.
Compilar con `rmap build` (o `PYTHONNOUSERSITE=1 colcon build --symlink-install`):
en esta máquina hay un setuptools 81 en ~/.local que hace que colcon COPIE los
paquetes Python, y `install/` queda viejo (rmap sim usa install/, rmap check src/).

## Arquitectura (ver docs/arquitectura.md)

- **Toda la lógica es Python puro** (sin rclpy): `mapper_core`, `occupancy`,
  `walls`, `sectors`, `export`, `geometry`, `cloud` (uav_wall_mapping) y
  `mission_core`, `avoidance`, `planner`, `exploration` (uav_mission). Los nodos
  (`mapper_node`, `mission_node`, `fake_px4_world`) son adaptadores. Mantenerlo
  así: es lo que permite `closed_loop.py` y las pruebas sin ROS.
- `mission_node` es el **único** que publica en `/fmu/in/trajectory_setpoint`,
  `offboard_control_mode` y `vehicle_command`. El A* corre en otro hilo; el lazo
  de control (20 Hz) nunca debe bloquearse ni dejar escapar excepciones.
- NED/FRD adentro; ENU sólo en lo publicado para visualizar. `waypoints` y
  `map_mission.area` son relativos al despegue.
- PX4 v1.17: `/fmu/out/vehicle_local_position_v1` y `/fmu/out/vehicle_status_v1`
  (MESSAGE_VERSION = 1 → sufijo `_v1`). QoS BEST_EFFORT para `/fmu/out/*`.
- Los escenarios YAML de `src/uav_sim/scenarios/` son la única fuente de
  geometría para offline, `fake_px4_world` y `spawn_unreal.py`. Cada uno tiene un
  bloque `esperado:` que verifica `test_closed_loop.py`.

- `uav_dashboard`: panel HTTP (stdlib, sin dependencias). `dashboard_core` es
  puro Python (estado + servidor); `dashboard_node` y `closed_loop --panel` lo
  alimentan. Órdenes por POST con cabecera `X-Panel: 1`, sin token (se quitó:
  entorpecía las pruebas). `rmap panel <orden>` = los botones desde la
  terminal (`panel_cli.py`); uso en docs/panel.md.
- Gazebo: los mundos `.sdf` se generan de los escenarios (`gazebo_world.py`,
  NED→ENU); `test_gazebo_world.py` exige que los de `gazebo/worlds/` estén al día.

## Trampas conocidas (no deshacer)

- ROS real (encontradas en Gazebo, el ROS falso de `qa/` ahora las reproduce):
  cada paquete Python necesita `__init__.py` (si no, `colcon build` sin
  symlink no instala nada); un parámetro con default `[]` se declara con tipo
  (`Parameter.Type.DOUBLE_ARRAY`) y se lee con fallback; no usar
  `self._clients` en un `Node` (es de rclpy); un mismo renglón de logger no
  puede cambiar de severidad (if/elif con una llamada por nivel).
- Gazebo: las nubes del lidar y de la cámara de profundidad vienen en FLU
  (no óptico). Todo en tiempo simulado: `UXRCE_DDS_SYNCT=0`, puente de
  `/clock`, `use_sim_time` en mapper y misión. `NAV_DLL_ACT=0` se pone con
  `px4-param set` después del arranque (el airframe lo pisa). Con GPS simulado
  el EKF deriva 0.1–0.3 m y las paredes salen todas irregulares: por eso
  `POSICION=vision` (odometría de Gazebo como visión externa) es el default.

- WSL2 (`networkingMode=mirrored`): el descubrimiento UDP de Fast DDS no anda;
  `scripts/launch_sim_gazebo.sh` pasa todo a memoria compartida (`config/fastdds_shm.xml`,
  PX4 `UXRCE_DDS_PTCFG=2`, `ROS_AUTOMATIC_DISCOVERY_RANGE=SUBNET`; `DDS_SHM=0/1`).
  Otra terminal necesita el mismo perfil para ver tópicos. `ros2 topic list`
  siempre `--no-daemon` y con timeout.
- SITL `ideal` (`x500_ideal`, `POSICION=flujo`): el flujo óptico lo emula
  `flow_sensor_sim` (el plugin de PX4 necesita OpenCV). Brújula apagada
  (`EKF2_MAG_TYPE=5`): el rumbo 0 del EKF es el del despegue: el dron aparece mirando al
  norte del escenario (`PX4_GZ_MODEL_POSE` yaw 90° ENU); mirando al este el
  plano salía girado y la misión cortaba al 29 %. El modelo no lleva la RGB de
  1080p de la OAK-D (con llvmpipe la nube bajaba a 2 Hz). PX4 guarda los
  parámetros entre corridas: cada `POSICION` parte de `EKF_DEFAULTS`.
- Objetos bajos (caso 16): la grilla guarda la altura de lo visto (`top`) y un
  rayo que pasó > `pass_over_margin` por encima no vacía la celda; la altura
  del rayo es la del canal MÁS BAJO que llegó a esa superficie (con otra quedaba
  el fantasma de una persona, QA 7d). Sin esto el dron pasaba sobre una caja
  de 1.2 m a 0.4 m. `pass_over_margin` = 0.05, no 0.15: el `top` visto queda
  hasta ~0.2 m bajo la tapa real (separación entre canales) y con 0.15 los
  rayos que rozaban la tapa borraban la caja (choque del caso 18, 0.41 m).
- VFH entre muebles: con todo tapado, `_creep` avanza despacio por un corredor
  donde el dron entra (`creep_min_travel`); su tope de velocidad no se
  recalcula con `stop_distance` (daba 0 y el dron quedaba quieto).

- Ejecutor: los nodos giran con `guard.spin_lanes()` y separan lo pesado con
  `self.lane('nombre')` como `callback_group=`. No volver a
  `MultiThreadedExecutor`: gasta ~85 % de un núcleo sólo en despachar /clock y
  `vehicle_attitude` (250 Hz); con carriles, misión 79→26 % y panel 75→6 %
  (docs/optimizacion-2026-12.md). Un carril es un nodo `<nodo>_<nombre>` sin
  argumentos globales (si no, el `__node:=` del launch le pone el mismo nombre):
  un `remappings=` del launch no le llega; los tópicos van por parámetro.
- `mission_node` arranca rclpy SIN sus manejadores de señales
  (`SignalHandlerOptions.NO`): con ellos el contexto se apagaba al primer Ctrl-C
  y el LAND de `land_on_shutdown()` no salía ("publisher's context is invalid").
  Probado con ROS real, no lo cubre el ROS falso.
- Hardening (docs/hardening.md): NaN es "no sé", nunca "libre" (`inf` sí es
  libre). Todo nodo hereda `GuardedNodeMixin` ANTES que `Node` (una excepción
  en un callback de rclpy mata el nodo en vuelo). Ningún setpoint sale sin
  `_publishable_setpoint()`. `validate_params()` / `MapperConfig.problems()`:
  con errores no se despega / no arranca; regla nueva = agregarla ahí y en
  `test_hardening.py`.

- Tallado de espacio libre: los sectores vacíos se limitan por los vecinos y los
  rayos rasantes se acortan; si no, las paredes se borran (ver `sectors.py`).
- Celdas ocupadas se vacían más lento (`occupied_miss_scale`): objetos bajos.
- La planitud se mide **por cara** usando el lado de observación guardado en
  grilla y vóxeles; sin eso una pared gruesa vista de ambos lados sale
  irregular y una dentada sale plana.
- `free_ray_bins` no puede ser más fino que la resolución horizontal del sensor.
- Debounce en todas las decisiones de evasión (lección de la referencia).
- `cloud.mount_*` tiene que coincidir con el `settings.json` de AirSim o con el
  montaje real: un error de signo espeja el mapa.
- Evasión en entornos reales (docs/evasion-entornos-reales.md):
  - Cada nube se transforma con la pose de su `header.stamp` (`pose_buffer.py`)
    y los sectores se recalculan contra la pose ACTUAL desde puntos guardados en
    NED. No volver a "última pose" ni a distancias relativas guardadas.
  - `ObstacleSectors.header.stamp` es la CAPTURA, no la publicación; la edad
    entra en el frenado. QoS de `/obstacles/sectors` BEST_EFFORT/KEEP_LAST 1 en
    los dos nodos (si uno queda RELIABLE no se conectan).
  - El corredor del frenado (`free_travel`) tiene el mismo ancho que el
    agrandado del VFH; con uno más ancho el dron se traba al bordear.
  - `avoid.emergency_distance` < `robot_radius + safety_margin`: si no, bordear
    dispara la huida. La emergencia se decide con `live_ranges` (no la memoria).
  - La zanahoria se recorta SÓLO en la dirección de avance (`_limit_along_lead`)
    y `_freeze()` sostiene donde empezó a frenar: recortar lo lateral o
    re-anclar en el dron cada ciclo deja al control sin autoridad contra el
    viento (choque en QA 6a).
  - El error de seguimiento cuenta sólo el pasarse por delante (y la altura):
    frenar por desvío lateral con viento lo empujaba a la pared.
  - Nube vacía = sensor ciego sólo si el campo es >= 180°: una cámara mirando a
    un espacio abierto está sana (si no, la misión queda en HOLD). Excepción:
    si un telémetro tiene eco dentro del alcance y la cámara trae menos de
    `blind_min_points` durante `blind_after` (3 s), está ciega (lente tapada).
    Sin la espera, una pared lisa la disparaba y el dron pasaba más cerca (QA 9h).
  - La grilla 2D va del piso a 1 m sobre el dron y el piso sube d·tan(2°): sin
    eso el techo tapa la grilla y el piso lejano con 1-2° de error de actitud se
    vuelve pared.
  - El A* mide la distancia en la grilla fina; en la gruesa las puertas < 2.4 m
    no pasaban.
  - Sectores no vistos van a PX4 como UINT16_MAX, nunca como libres.
  - Los rayos "sin eco" (sectores vacíos tallados hasta `no_hit_free_range`)
    son evidencia débil: no vacían celdas con impactos en los últimos
    `weak_protect_sec` (2 s). Sin esto un cable fino visto de vez en cuando se
    borraba entre detecciones y el dron chocaba (QA 1d); protegerlas para
    siempre deja fantasmas de lo que se mueve (QA 7a/7c/7d).
  - No agregar histéresis al debounce del desvío: se probó para el cable y
    produjo un choque con ráfagas (QA 6e).
  - `nav.max_yaw_rate` se queda en 0.8: con 1.2 la estéreo choca en QA 9g y
    9i tarda 36 s más (2026-12; no acelera el mapeo).
  - `no_hit_free_range` del lidar se queda en 6 m: con 15 m se borraba el rastro
    de lo que se movió (QA 7b) pero aparecieron 2 choques (1f, 5f).
  - El espacio por el que pasó el dron se da por conocido (`traversed_radius`,
    sólo celdas desconocidas, valor 50 % para no crear fronteras): con una cámara
    lo pegado al dron nunca se ve y la exploración volvía a esas "fronteras".
  - Fronteras: libre = conocido y < 50 % (con cámara los bordes se ven una vez y
    quedan en ~40 %). Una frontera elegida 3 veces en el mismo lugar se descarta.
  - Fronteras: una de más de 3 m se parte en trozos (`max_extent`), cada uno con
  su objetivo. Con una cámara todo lo visto queda rodeado por un anillo cuyo
  objetivo caía al lado del dron, se descartaba y el mapeo cortaba "completo"
  con 30 % (QA 9i).
- Dron real con `dron.sensor: estereo` y `dron.telemetro: ninguno`: la misión
  no despega (`sala.autonomous_flight_problems`; la estéreo no ve paredes
  lisas, QA 9g). Las etapas banco/a_mano/manual igual se pueden hacer.
- Posición imprecisa = perdida: `eph` > `nav.max_position_error` (1 m) frena y
  aterriza, salvo en TAKEOFF (con flujo óptico el eph en tierra es grande).
- Sitios cerrados (`sala.cerrado` de sala.yaml -> `nav.indoor`, true): no se despega si el EKF usa GPS
  (`estimator_status_flags`, solo o mezclado); en vuelo, sin visión ni flujo
  = posición perdida (salvo TAKEOFF). Sin banderas no se juzga (sim sin PX4).
  Sólo Gazebo con `posicion: gps` lo apaga. No relajarlo: adentro el GPS salta.
- Fuera de una etapa de `rmap hitl`, el dron real sólo permite "Mapear
  sala" (`allowed_missions: mapeo`): los waypoints por defecto van a 15 m.
- Logger: tampoco `(a if ok else b)(msg)`: es el mismo renglón (rompió los
  rechazos de servicio; `qa/nodos/run_inject.py` lo prueba).
- Telémetros de un rayo (`range.topics`, o un LaserScan de 1-3 rayos): sin eco
  = libre hasta `range.no_hit_free_range` (débil); NaN o bajo el mínimo = "no
  sé", no se integra (`cloud.classify_range`). Así el TF-Luna confirma lo que
  la estéreo no puede (`no_hit_free_range` 0) y ve paredes lisas (QA 9g/9h).
- Estéreo en Gazebo (`stereo_node`): sin textura no hay puntos; los mundos
  llevan textura de grano fino y el visual de cada pared va en tramos (si no,
  Gazebo la estira y SGBM ve el 6 %). Se descartan los píxeles pegados a zonas
  sin textura (borde pared/cielo = puntos falsos a 0.5 m). Un `stereo_node`
  viejo vivo publica en el mismo tópico: matar todo antes de otra corrida.
- Dron del lab (`extras/dron_lab/`): extra aparte, el stack no lo conoce
  (sólo las variables `EXTRA_*` de `scripts/launch_sim_gazebo.sh`). NO editar
  su `.sdf`, su airframe 4050 ni `mapper_gazebo_lab.yaml`: se cambia
  `dron_lab.yaml` y se corre `python3 extras/dron_lab/drone_model.py`.
  Origen del modelo en el piso. Editar `rmap` desde Windows le saca el bit
  de ejecución (`chmod +x rmap`).
- Paredes con la estéreo (caso 18): los perfiles estéreo llevan `flat_max_bow` 0.10
  además de `flat_max_rms` (con 0.06 del lidar las paredes rectas salían irregulares por
  flecha de ruido). Las irregulares se cortan en las esquinas (`corner_pieces`, giro >
  `corner_angle_deg` entre tramos ≥ 2 m: 50° por defecto, 40° en la estéreo); sin eso daban
  la vuelta a la sala. Con 40° en el caso 16 offline el macetero se separa de los escombros
  y quedan 4 irregulares (máximo 3): no bajar el default. `stereo_node`
  saca los puntos voladores de los bordes (`drop_depth_edges`): unían columna y mesa.
- Paredes lisas en escenarios: `lisa: true`; la estéreo simulada
  (`smooth_dropout`) no les saca puntos, el lidar y el telémetro sí.
- Mapa previo (docs/mapa-y-ruta.md): se siembra como evidencia en la misma
  grilla, sólo en celdas desconocidas; libre débil (−0.2) para que un objeto
  nuevo aparezca con un impacto. Ocupadas con `hit_count` = `PRIOR_HIT_COUNT`
  (si no, `forget_transient` las borra). Cargar y descargar sólo en tierra.
  La concordancia sola no detecta un mapa corrido (sala cuadrada: 69 % con
  1.5 m): la misión mira también `estimate_offset`. `/mission/map` con
  `reset_map` borra el previo: con un mapa cargado, no auto-arrancar el mapeo.
- Paso angosto: el A* marca `narrow` sólo si el camino pasa entre obstáculos
    A AMBOS LADOS a menos de radio + margen del VFH (marcarlo junto a una sola
    pared bajaba los márgenes en la trampa en U). En ese modo el VFH usa margen
    chico y la prueba de corredor, con histéresis de `plan.narrow_hold`.

## Trabajo en curso: evasión para entornos reales

Pedido: buscar código de ejemplo de evasión que se use en vuelos reales, ver
qué consideran, y mejorar este stack.

Estado:
- Rama única: `main` (2026-12-18 se unieron ahí `claude/ros2-px4-wall-detection-mapping-taoqhe`
  y `ccr-88dfc3da-9dyrez`, que se borraron). Antes: rama `claude/...-taoqhe`, publicada en
  `Erolayer-Cl/ros_map` (la GitHub App ya está instalada; el push funciona).
- Ola 1 (hecha): investigación, análisis de brechas y QA adversarial. Los
  reportes están en `docs/investigacion/` (01 planificadores, 02 autopilotos y
  entorno real, 03 brechas); el arnés de QA está en `qa/` (ver `qa/README.md`).
- Ola 2 (hecha e integrada en la rama): frenado físico, tiempos (historial de
  poses + edad del dato), franja relativa al dron, filtros de auto-impactos y
  ruido, sectores vistos/scaleToFOV, failsafes, mapper sin bloqueo, simulación
  de entorno real (5 escenarios nuevos), puertas de 2 m, rayos sin eco como
  evidencia débil, y `docs/evasion-entornos-reales.md`.
- Revisión con pruebas y arreglos: `rmap test all` OK (84 unitarias
  + 14 escenarios). Arnés de QA ahora en el repo (`qa/`, ver `qa/README.md`):
  61/65 sin falla y 0 choques (original: 39/65 y 5 choques). Arreglado en la
  última ronda: puerta de 1.5 m (modo de paso angosto), mapeo con cámara que
  quedaba en un ciclo o a medias (espacio recorrido, umbral de frontera,
  límite de repeticiones, `no_hit_free_range` 3 m en la config de cámara).
  Límites conocidos: puertas de 1.2 m (2a/2f), rastro de una caja que se fue
  lejos del camino (7b), cámara configurada como lidar (9d, lenta).
- Hardening (hecho, docs/hardening.md): 111 unitarias, fuzzer 29/29, los 3
  nodos con basura en vuelo terminan la misión; QA sin cambios (61/65).
- Gazebo + panel HTTP (rama `ccr-88dfc3da-9dyrez`): escenario cerrado
  `15_casa_cerrada`, `scripts/launch_sim_gazebo.sh`, paquete `uav_dashboard`. Probado
  con ROS 2 real (Humble y Jazzy) y Gazebo Harmonic + PX4 v1.17 SITL: mapeo
  completo con lidar (5 planas, 87 %) y con cámara (3 planas, 83 %).
  `16_casa_obstaculos` (casa amueblada): DONE en offline y en Gazebo (89 %,
  despeje 0.52 m). QA ahora 62/65, 0 choques.
- Plan SITL/HITL (docs/plan-sitl-hitl.md): fase A (paredes cortadas en
  esquinas) y B (`rmap sim` con el dron ideal, flujo óptico, aviso de
  fuente de posición en el panel) hechas. Con flujo: 84-85 % pero paredes
  irregulares por deriva. Fase C en curso: TF-Luna + paredes lisas offline,
  Gazebo `actual`/`actual_tfluna` (`x500_estereo` + `stereo_node` SGBM +
  texturas) hechos; estéreo sola 14–27 % en el caso 15, con TF-Luna ~64 % (docs/gazebo.md §5.2);
  en las dos la vuelta al despegue falla ("sin progreso").
  Falta 16/17 en Gazebo y la latencia del flujo; después D (HITL). QA 65/72,
  0 choques (tras los arreglos de la revisión de casos de falla).
- Fase D (hecha en la compu): `rmap hitl <etapa>` y `rmap replay`,
  `uav_mission/hitl.py`, `hitl_check_node`, docs/pruebas-fisicas.md. Ensayada
  contra PX4 SITL (`STACK=0` + `PX4_SITL=1`). Revisión de casos de falla en
  docs/revision-casos-falla.md: con la estéreo sola una pared lisa no se ve.
- Ruta sobre un mapa guardado (2026-12-15, docs/mapa-y-ruta.md): `_grid.npz`
  al guardar, `/map/load` + `/map/prior`, misión `ruta` (`/mission/route`,
  `SetRoute`) validada en tierra, chequeo del ancla tras el giro, panel con
  clic-a-punto. Offline R1–R4 OK; anclado por "mismo despegue y rumbo" (sin
  relocalización). Dron real: `allowed_missions: mapeo,ruta`. Probado también
  con ROS real y en Gazebo SITL (dron lidar, casa 16, DONE).
- Pendiente: probar en vuelo (primero `rmap hitl banco`); ruta en Gazebo
  SITL con la estéreo; etapa `ruta` en hitl.
  Lo no cubierto (vidrio, cables, deskew por punto → FAST-LIO2, evasión
  vertical, batería, predicción de dinámicos, mapeo con cámara: livelock entre
  fronteras en QA 9c) está en docs/evasion-entornos-reales.md §4.
