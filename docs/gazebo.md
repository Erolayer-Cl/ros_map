# Gazebo (Harmonic) + PX4 SITL + panel de control HTTP

Cómo correr el stack completo en **Gazebo Harmonic** con **PX4 v1.17 SITL**,
en un **plano cerrado**, viendo el mapa 2D con las paredes en un **panel web**.
Para el panel solo (sin Gazebo), ver §6.

```
 Gazebo Harmonic ──(gz /lidar/points)──► ros_gz_bridge ──► /gz/lidar/points ─┐
   │  mundo .sdf generado desde el escenario YAML                              │
   │  x500_lidar3d (o x500_depth)                                              ▼
   └──(gz_bridge de PX4)──► PX4 SITL ──uXRCE-DDS──► /fmu/out/* ──► mapper_node ──► /map, /walls
                              ▲                                   mission_node ──► /fmu/in/*
                              └──────────── /fmu/in/* ◄────────────┘      │
                                                                  dashboard_node ──► https://:8443/
```

## 1. Instalar (Ubuntu 22.04 + Humble, o 24.04 + Jazzy)

PX4 v1.17 usa **Gazebo Harmonic** (gz-sim 8). En Humble, el puente gz↔ROS de
Harmonic viene del repositorio de OSRF (no el `ros-humble-ros-gz` de rosdep,
que es para Fortress y no habla con Harmonic):

```bash
# Gazebo Harmonic
sudo curl https://packages.osrfoundation.org/gazebo.gpg --output /usr/share/keyrings/pkgs-osrf-archive-keyring.gpg
echo "deb [arch=$(dpkg --print-architecture) signed-by=/usr/share/keyrings/pkgs-osrf-archive-keyring.gpg] \
  http://packages.osrfoundation.org/gazebo/ubuntu-stable $(lsb_release -cs) main" \
  | sudo tee /etc/apt/sources.list.d/gazebo-stable.list
sudo apt update && sudo apt install gz-harmonic
# puente gz <-> ROS para Harmonic
sudo apt install ros-humble-ros-gzharmonic-bridge      # Jazzy: ros-jazzy-ros-gz-bridge
```

PX4 y el agente, como para Unreal (`scripts/setup_workspace.sh` los clona en
`<UAV_lab>/dependencias/`):

```bash
cd ../../dependencias/PX4-Autopilot && bash Tools/setup/ubuntu.sh   # una vez
make px4_sitl_default                                               # compila SITL
cd ../micro/Micro-XRCE-DDS-Agent && mkdir -p build && cd build
cmake .. && make -j$(nproc) && sudo make install && sudo ldconfig
```

Y este workspace (sin `--symlink-install` también anda):

```bash
cd ~/Workspace/UAV_lab/Code/ros_map && colcon build && source install/setup.bash
```

## 2. Correr

```bash
scripts/launch_sim_gazebo.sh                          # casa cerrada, dron con lidar 3D
rmap sim     # o directamente este script; abrir https://localhost:8443/ -> "Mapear sala"
```

| Variable | Valor por defecto | Para qué |
|---|---|---|
| `ESCENARIO` | `15_casa_cerrada` | cualquier YAML de `src/uav_sim/scenarios` (se convierte a `.sdf`) |
| `SENSOR` | `lidar` | `ideal` = `x500_ideal` (el dron propuesto: cámara de profundidad + TF-Luna + flujo óptico, §5.1); `actual` / `actual_tfluna` = `x500_estereo` (la IMX219-83 de hoy, sin o con TF-Luna, §5.2); `lidar` = `x500_lidar3d` (360°); `camara`/`depth` = `x500_depth_vio` (el `x500_depth` de PX4: cámara al frente) |
| `POSICION` | `vision` (`flujo` con `ideal`) | de dónde saca posición el EKF de PX4: `vision` = pose de Gazebo como visión externa (sin GPS ni brújula, como en un interior); `flujo` = flujo óptico + telémetro abajo, sin GPS, visión ni brújula (sólo `ideal`); `gps` = GPS + magnetómetro simulados (ver §5) |
| `PX4_GZ_MODEL_POSE` | `0,0,0,0,0,1.5708` | dónde aparece el dron: mirando al norte del escenario (sin brújula, ese rumbo es el 0 del EKF) |
| `HEADLESS` | `0` | `1` = Gazebo sin ventana. El simulador va siempre aparte de la ventana: si ésta no abre con la GPU, se reabre por software y la simulación sigue |
| `AUTO` | `0` | `1` = la misión de mapeo arranca sola |
| `PANEL_PORT` | `8443` | puerto del panel |
| `PX4_DIR` | `<UAV_lab>/dependencias/PX4-Autopilot` | dónde está PX4 compilado |

El script hace, en orden: genera el mundo, abre `gz sim`, arranca
`MicroXRCEAgent udp4 -p 8888`, arranca PX4 en modo **standalone**
(`PX4_GZ_STANDALONE=1`: se engancha al Gazebo ya abierto y crea el dron
`PX4_SIM_MODEL`) y por último `ros2 launch uav_sim gazebo.launch.py`
(puente del sensor, `mapper_node`, `mission_node`, `dashboard_node`). Los
logs quedan en `/tmp/ros_map_gazebo/`. Ctrl-C cierra todo (a `mission_node`
con SIGINT, para que aterrice).

A mano, por partes (útil para ver cada log en su terminal):

```bash
ros2 run uav_sim scenario_to_sdf --escenario 15_casa_cerrada -o /tmp/casa_cerrada.sdf
export GZ_SIM_RESOURCE_PATH=$(ros2 pkg prefix uav_sim)/share/uav_sim/gazebo/models:$PX4_DIR/Tools/simulation/gz/models
gz sim -r /tmp/casa_cerrada.sdf
MicroXRCEAgent udp4 -p 8888
cd $PX4_DIR && PX4_SYS_AUTOSTART=4001 PX4_SIM_MODEL=gz_x500_lidar3d PX4_GZ_STANDALONE=1 \
  PX4_GZ_WORLD=casa_cerrada PX4_PARAM_UXRCE_DDS_SYNCT=0 \
  PX4_PARAM_EKF2_EV_CTRL=15 PX4_PARAM_EKF2_GPS_CTRL=0 PX4_PARAM_EKF2_HGT_REF=3 \
  PX4_PARAM_EKF2_MAG_TYPE=5 ./build/px4_sitl_default/bin/px4
# en la consola de PX4 (pxh>):  param set NAV_DLL_ACT 0     (si no, no arma sin QGC)
ros2 launch uav_sim gazebo.launch.py escenario:=15_casa_cerrada sensor:=lidar
```

## 3. El mapa cerrado (`15_casa_cerrada`)

Perímetro de 18 × 12 m **sin salidas**, dos ambientes unidos por una puerta
de 2.4 m, una caja de 1.2 m en el ambiente sur, una columna y escombros contra
el muro oeste en el norte. El dron despega adentro (cruz roja del panel), gira
360°, explora por fronteras, dibuja las paredes y vuelve a aterrizar.

En la simulación offline (misma geometría): `DONE` en ~40 s, 31 m recorridos,
6 paredes planas + 1 irregular + 2 obstáculos, 83 % del área, distancia
mínima a un obstáculo 0.82 m. Está en las pruebas de lazo cerrado
(`rmap test`).

**Vuelo completo en Gazebo** (Harmonic 8.10 + PX4 v1.17 SITL + agente
uXRCE-DDS + los nodos en Jazzy, `SENSOR=lidar`, `POSICION=vision`, orden
"Mapear área" desde el panel): despega, gira, explora los dos ambientes, vuelve
y aterriza (`DONE`), 87 % del área, **5 paredes planas** (sur, este, norte y
las dos mitades del tabique, rms 0.08–0.12 m), los escombros como
**irregular** y la caja y la columna como **obstáculos**. El muro oeste sale
irregular porque queda unido a los escombros que tiene pegados (es un solo
trazo en el mapa). Captura al final de §6.

Con `SENSOR=depth` (cámara al frente, 73°): también `DONE`, 83 %, 68 m
recorridos (gira más para ver los costados), 3 planas (este y las dos mitades
del tabique), 2 irregulares (un trazo largo que une varias paredes del
perímetro, y los escombros) y los 2 obstáculos.

### Casa amueblada (`16_casa_obstaculos`)

`ESCENARIO=16_casa_obstaculos scripts/launch_sim_gazebo.sh`: la misma casa con
mesa baja (0.8 m, por debajo del vuelo), estante, barril, columna fina, cajas
apiladas, dos columnas, escombros, un muro en L y una pila de cajas. Hay pasos
de sólo 1.4 m entre muebles.

En Gazebo (lidar, `POSICION=vision`): `DONE`, 89 % del área, 69 m, vuelve y
aterriza en el despegue; despeje mínimo 0.52 m (radio del dron: 0.45 m).
Detecta la mesa baja, el barril, las columnas, el estante (plano), la pila de
cajas, el muro en L y los escombros.

![Panel al terminar la casa amueblada en Gazebo](img/panel_casa_obstaculos.png)

Este mapa sacó a la luz dos errores, ya arreglados (ver
docs/evasion-entornos-reales.md):

- **Objetos bajos borrados**: con el dron a 1.6 m el lidar deja de ver una
  caja de 1.2 m a menos de ~4 m (sus haces pasan por encima y chocan la pared
  del fondo), y esos rayos la "vaciaban" del mapa. El dron terminaba pasando
  **por encima de la caja a 0.4 m**. Ahora la grilla guarda la altura de lo
  visto en cada celda y un rayo que la cruzó por encima no la vacía
  (`map.pass_over_margin`).
- **"Rodeado" entre muebles**: el VFH agranda cada obstáculo angularmente y,
  con algo a menos de 4 m en todas las direcciones, veía todo tapado aunque
  hubiera un hueco de 1.4 m: el regreso fallaba y aterrizaba donde estaba.
  Ahora, si todo se ve tapado, avanza despacio (0.4 m/s) por el rumbo más
  cercano al objetivo donde el cuerpo del dron entra de verdad
  (`avoid.creep_min_travel`, `avoid.creep_speed`).

Otros mundos: cualquier escenario sirve (`ESCENARIO=06_habitacion`). Para uno
propio, copiar un YAML de `src/uav_sim/scenarios/` (paredes, cajas, cilindros,
paredes irregulares/dentadas/curvas; ver `scenario.py`) y poner su nombre.

## 4. Cómo se arma el mundo

`uav_sim/gazebo_world.py` (Python puro, probado en `test_gazebo_world.py`)
convierte el escenario en SDF 1.9: cada caja/pared es un `<model>` estático con
colisión y visual, cada cilindro igual, más piso, sol, coordenadas esféricas y
los plugins de sistema que necesita PX4 (física, IMU, barómetro, magnetómetro,
NavSat, sensores con ogre2: la misma lista que `server.config` de PX4).

Marcos: el escenario es NED relativo al despegue; Gazebo es ENU con el dron
apareciendo en el origen. Un punto `(n, e, d)` va a `(x=e, y=n, z=-d)` y la
rotación a `T·R` con `T = [[0,1,0],[1,0,0],[0,0,-1]]`. PX4 hace la conversión
inversa en su `gz_bridge`, así que `map_mission.area` del escenario coincide
con lo que ve PX4 en `vehicle_local_position`.

Los `.sdf` de `src/uav_sim/gazebo/worlds/` son generados (la prueba
`test_mundos_incluidos_al_dia` avisa si quedan viejos):

```bash
python3 -m uav_sim.gazebo_world --escenario 15_casa_cerrada -o src/uav_sim/gazebo/worlds/casa_cerrada.sdf
```

## 5. Sensores en Gazebo

| `SENSOR` | Modelo | Nube | Config del mapper |
|---|---|---|---|
| `lidar` | `x500_lidar3d` (este repo): `x500` + `gpu_lidar` 360 × 16 canales, −7°..+52°, 10 Hz, 0.15 m arriba | gz `/lidar/points` → `/gz/lidar/points` | `mapper_gazebo_lidar.yaml` |
| `depth` | `x500_depth_vio` = `x500_depth` de PX4 (OAK-D Lite al frente, 73°) + odometría | gz `/depth_camera/points` → `/gz/depth_camera/points` | `mapper_gazebo_depth.yaml` |
| `ideal` | `x500_ideal` (este repo) = `x500_depth` + telémetro abajo + TF-Luna al frente + odometría (§5.1) | igual que `depth` | `mapper_gazebo_depth.yaml` + `mapper_gazebo_tfluna.yaml` |
| `actual` | `x500_estereo` (este repo): dos cámaras 640x480 a 60 mm + TF-Luna + odometría (§5.2) | gz `/stereo/{left,right}/image_raw` → `stereo_node` (SGBM) → `/stereo/points2` | `mapper_gazebo_stereo.yaml` |
| `actual_tfluna` | igual que `actual` | igual + `/gz/tfluna/scan` | `mapper_gazebo_stereo.yaml` + `mapper_gazebo_tfluna.yaml` |

Verificado con Gazebo Harmonic (gz-sim 8.10, render por software llvmpipe):

- **Las dos nubes vienen en el marco del sensor con ejes FLU** (x adelante,
  y izquierda, z arriba). Ojo: la cámara de profundidad de Gazebo **no** usa el
  marco óptico como una RealSense real; por eso `mapper_gazebo_depth.yaml`
  tiene `axes: ['flu']` y `mapper_realsense.yaml` `['optical']`.
- Con el dron quieto en el despegue de `casa_cerrada`, mirando al este (antes
  de la fase B; ahora aparece mirando al norte), una sola
  nube del lidar pasada por `WallMapper` da las paredes donde están: sur en
  n = −1.88 (cara de la pared de n = −2 y 0.25 de espesor), este en e = 5.92,
  oeste en e = −5.92 y el tabique en n = 6.9. Con un error de signo en el
  montaje el mapa sale espejado: ésa es la prueba a repetir si se cambia el
  modelo.
- Tiempos: todo en **tiempo simulado**. La nube trae el tiempo de Gazebo; PX4
  en SITL va en lockstep (su reloj ES el de Gazebo) y con
  `UXRCE_DDS_SYNCT=0` manda esos tiempos sin corregirlos al reloj del sistema;
  el puente pasa `/clock` y `mapper_node`/`mission_node` corren con
  `use_sim_time: True` (lo pone `gazebo.launch.py`). Con `SYNCT=1` (el
  default de PX4) las poses quedan en otra base que las nubes y el historial de
  poses no encuentra la pose de cada nube: el mapa se corre al girar.
- **Posición del EKF**: con el GPS y la brújula simulados (`POSICION=gps`) la
  posición de PX4 deriva 0.1–0.3 m y el rumbo un par de grados durante el
  vuelo. Para la evasión alcanza, pero cada pasada pone la pared en un lugar un
  poco distinto: en el vuelo de prueba salieron **todas las paredes gruesas y
  clasificadas irregulares (0 planas, rms ~0.25 m)**, también girando 3 veces
  más lento (así se descartó que fuera un problema de tiempos). Con
  `POSICION=vision` (el default) el modelo publica su pose con el plugin
  `OdometryPublisher`, el `gz_bridge` de PX4 la pasa a
  `vehicle_visual_odometry` y el EKF la usa como visión externa
  (`EKF2_EV_CTRL=15`, `EKF2_GPS_CTRL=0`, `EKF2_HGT_REF=3`,
  `EKF2_MAG_TYPE=5`): 5 planas (§3). Es lo mismo que necesita el dron real en
  un interior (VIO, flujo óptico o captura de movimiento; ver
  `docs/sensores.md` §4), y es la conclusión para el vuelo real: **la calidad
  del plano depende de la deriva de la posición**, no sólo del sensor.

Montajes (FRD, metros) en las configs: lidar `(0, 0, -0.15)`; cámara
`(0.132, 0, -0.261)` (la OAK-D en `(.12, .03, .242)` del `x500_depth` más el
sensor de profundidad dentro de ella).

### 5.1 El dron ideal (`SENSOR=ideal`, `simulacion.dron: ideal`)

El dron propuesto en [dron-minimo.md](dron-minimo.md), para decidir la compra
antes de comprar. Modelo `x500_ideal` (`src/uav_sim/gazebo/models/`):

- `x500_depth` de PX4: cámara de profundidad al frente (73°), la misma nube y
  el mismo perfil del mapper que `SENSOR=camara`.
- **Telémetro hacia abajo**: `gpu_lidar` de un rayo en el link
  `lidar_sensor_link`, sensor `lidar`. Son los nombres que lee el `gz_bridge`
  de PX4, así que llega solo a `distance_sensor` (orientación hacia abajo).
- **TF-Luna al frente** (0.2–8 m, 10 Hz) → `/gz/tfluna/scan`, y de ahí al
  mapper como telémetro (`mapper_gazebo_tfluna.yaml`, fase C).
- **Flujo óptico emulado**: el plugin `optical_flow` de PX4 necesita OpenCV y no
  siempre compila. `flow_sensor_sim` (`uav_sim/flow_sensor.py`, Python puro y
  con pruebas) calcula, desde la pose real de Gazebo y la distancia al piso, lo
  que mediría un ARK Flow (`pixel_flow = ∫(ω − v/h)`), le suma ruido y lo
  publica en `/fmu/in/sensor_optical_flow` a 50 Hz. PX4 le agrega su giróscopo
  y su telémetro como con un sensor real. No hace falta piso con textura (E9).
- `POSICION=flujo` (el default con `ideal`): `SYS_HAS_GPS=0`, `EKF2_GPS_CTRL=0`,
  `EKF2_EV_CTRL=0`, `SIM_GZ_EN_ODOM=0`, `EKF2_OF_CTRL=1`, `EKF2_RNG_CTRL=1` y la
  brújula apagada (`EKF2_MAG_TYPE=5`, `SYS_HAS_MAG=0`; adentro se perturba con
  el hierro de la casa): **el rumbo 0 del EKF es hacia donde mira el
  dron al despegar**, igual que en el dron real en un interior. Por eso el dron
  aparece mirando al norte del escenario (`PX4_GZ_MODEL_POSE`); mirando al este
  el plano salía girado 90° y la misión cortaba con 29 % mapeado.
- El panel muestra la fuente de posición que usa PX4 de verdad
  (`estimator_status_flags`): "posición: flujo óptico" en verde; en tierra
  "todavía ninguna" (PX4 empieza a usar el flujo al despegar); "NINGUNA (a
  ciegas)" en rojo si la pierde en vuelo; "GPS (adentro deriva)" en amarillo.

Resultados (2026-12, Jazzy + Gazebo Harmonic con render por software, PX4
v1.17, `rmap sim` sin tocar nada más que el escenario):

| Caso | Dron / posición | Fin | Área | Planas / irreg. / obstáculos | Recorrido | Error al volver |
|---|---|---|---|---|---|---|
| 15 casa cerrada | `ideal` / flujo | completo | 84 % | 5 / 5 / 2 | 58 m | 0.66 m |
| 16 casa amueblada | `ideal` / flujo | INCOMPLETO (1 zona sin llegar) | 85 % | 2 / 8 / 5 | 113 m | 0.71 m |
| 16 casa amueblada | `lidar` / visión (fase A, referencia) | completo | 86 % | 7 / 5 / 8 | — | 0 (pose exacta) |

Qué dice para el dron real:
- **Con flujo óptico solo, el dron vuela, esquiva y cubre la sala** igual que
  con la pose perfecta (84–85 %).
- **Las paredes salen gruesas y la mayoría irregulares**: la posición deriva
  ~1 % de lo recorrido (y el rumbo, sin brújula, sólo con el giróscopo), así que
  cada pasada pone la pared un poco corrida. Para un plano limpio hace falta
  corregir la deriva: VIO con la misma IMX219-83 + su IMU (o flujo + VIO
  juntos), o volver a pasar por zonas ya vistas. Es la recomendación de
  [dron-minimo.md](dron-minimo.md).
- El render por software deja la nube a ~3 Hz con huecos de hasta 1.4 s: el
  dron frena seguido ("se cortaron los datos de obstáculos", ~40–100 veces por
  vuelo). Es una limitación de esta PC, no del stack; con GPU va a 30 Hz.

### 5.2 El dron de hoy (`SENSOR=actual` / `actual_tfluna`)

La estéreo PASIVA Waveshare IMX219-83 tal cual está en el dron. Modelo
`x500_estereo`:

- **Dos cámaras** `camera` de Gazebo, 640x480 en gris, 73° (1.274 rad), base
  60 mm (izquierda en y = +0.03), 5 Hz (lo que procesa SGBM; con 10 Hz la mitad
  de los cuadros se dibujaba para nada y la sim iba a 0.75x en vez de 0.90x), ruido de imagen. Gazebo las da ya
  rectificadas (pinhole ideal).
- **`stereo_node`** (`uav_wall_mapping`, necesita `python3-opencv`): disparidad
  OpenCV SGBM → `/stereo/points2` en el marco óptico de la izquierda, lo mismo
  que `stereo_image_proc` en la Jetson. Descarta los píxeles sin textura y los
  pegados a una zona sin textura (en el borde pared/cielo SGBM inventaba puntos a
  0.5 m del dron). Con el dron quieto a 3 m de una pared: 0 puntos a más de
  0.2 m de una superficie, sesgo de 8 cm. Usa ~1.5 núcleos (en la Orin NX
  conviene la disparidad en GPU: VPI o Isaac ROS ESS).
- **Texturas** en los mundos (`gazebo_world.py`, modelo `ros_map_texturas`):
  revoque y madera, grano fino, el visual de cada pared partido en tramos (si
  no, la textura se estira a lo ancho y SGBM encuentra el 6 % de los píxeles) y
  dos luces de relleno. Las superficies `lisa: true` quedan sin textura: la
  estéreo no las ve, como una pared blanca real.
- `actual_tfluna` suma el TF-Luna frontal al mapper
  (`mapper_gazebo_tfluna.yaml`: un rayo, sin eco = libre hasta 6 m como
  evidencia débil). El dron `ideal` también lo usa.
- Posición: `vision` (la pose de Gazebo, como un VIO con la misma cámara).

Resultados (2026-12, mismo equipo que §5.1):

| Caso | Dron | Fin | Área | Nota |
|---|---|---|---|---|
| 15 casa cerrada | `actual` | INCOMPLETO | 14–27 % (2 corridas) | Desde el despegue casi todo está a más de 4 m: no ve, no puede dar nada por libre y no avanza; ni siquiera volvió al despegue (aterrizó en el lugar). La nube 3D está limpia (mediana 3 cm a la pared, 0 fantasmas). |
| 15 casa cerrada | `actual_tfluna` | INCOMPLETO (tiempo máximo, 600 s) | ~64 % (celdas conocidas del área en el `.pgm`; las de `actual` dan 12 y 23 % medidas igual) | Cruza la puerta y mapea los dos ambientes del este: 5 planas / 6 irregulares / 3 obstáculos. Al volver tampoco llegó al despegue (aterrizó en el lugar). |

| 15 casa cerrada | `actual_tfluna`, tras los arreglos de la bitácora 12 | **DONE** (completo, volvió y aterrizó en el despegue) | **83 %** en ~450 s, 100 m | 7 planas / 6 irregulares / 3 obstáculos. Las filas de arriba eran con el rumbo de la cámara óptica girado 90° (el mapper marcaba como visto el costado). |

Offline (QA, misma estéreo simulada): 9j estéreo sola en la casa 41 %; 9k con
TF-Luna llega al 80 % (lento, 157 s).

**Para la compra**: con la IMX219-83 sola el dron no mapea una casa con
ambientes de más de 4 m (12–27 %); con el TF-Luna (≈ USD 25) llega a ~64 % en
el mismo tiempo, casi 3 veces más. Sigue siendo lento y en las dos variantes
la vuelta al despegue falla por "sin progreso": queda para la fase D (la
cámara de profundidad del dron `ideal` llega a 84 %, §5.1).

### 5.3 El dron del laboratorio (extra aparte)

El dron que armamos en el lab (6 kg, hélices de 17") vive en
`extras/dron_lab/` y no cambia la simulación de siempre: `extras/dron_lab/sim.sh`
corre `rmap sim` con su modelo, y `extras/dron_lab/ver_modelo.sh` lo muestra
solo. Ver `extras/dron_lab/README.md`.

Para eso, `scripts/launch_sim_gazebo.sh` acepta un dron de afuera con los
sensores de `SENSOR`:

| Variable | Qué hace |
|---|---|
| `EXTRA_DIR` | carpeta con `models/<modelo>/` (se agrega a `GZ_SIM_RESOURCE_PATH`) y `airframes/` (se copia a la build de PX4) |
| `EXTRA_MODEL` | modelo de Gazebo, en vez del x500 que corresponde al `SENSOR` |
| `EXTRA_AIRFRAME` | número de airframe de PX4 |
| `EXTRA_MAPPER` | YAML del mapper con el montaje de sus sensores (`gazebo.launch.py mapper_extra:=`, va al final) |

## 6. Panel de control HTTP (`uav_dashboard`)

`dashboard_node` sirve una página en `https://<ip>:8443/` (certificado autofirmado, `certs.py`) (sin dependencias
externas: funciona sin internet en la estación de tierra) con:

- **Mapa 2D**: la grilla de ocupación (`/map`), las paredes clasificadas
  (azul plana, naranja irregular, magenta obstáculo), el recorrido del dron,
  el camino del A*, los sectores de obstáculos en vivo, el área de mapeo y el
  despegue. Arrastrar = mover, rueda = zoom, "Seguir" / "Ajustar", "PNG"
  descarga la vista.
- **Estado**: estado de la misión y mensaje, altura, velocidad, objetivo,
  obstáculo más cercano, cobertura y fronteras, conteo de paredes, tabla de
  paredes (largo, alturas, rms; al pasar el mouse se resalta en el mapa),
  eventos.
- **Órdenes**: Mapear área, Pausar, Seguir, Volver a casa, Waypoints, Guardar
  mapa, Borrar mapa, Aterrizar YA (las dos últimas piden confirmación). Llaman
  a los mismos servicios de siempre (`/mission/*`, `/map/*`); el panel no
  publica en `/fmu/in/*`.

API (por si se quiere otra interfaz): `GET /api/state` (JSON), `GET
/api/map.png` (la grilla, norte arriba, 1 px = 1 celda), `POST /api/cmd/<orden>`
con la cabecera `X-Panel: 1`.

Seguridad: el panel puede mandar a despegar o aterrizar. Por defecto escucha
en todas las interfaces (para verlo desde la notebook en la misma red). En una
red que no es de confianza (no hay token desde 2026-12, docs/panel.md):
`host:=127.0.0.1` y un túnel `ssh -L 8443:localhost:8443 jetson`;
`allow_commands:=false` lo deja de sólo lectura. Ver `config/dashboard.yaml`.

Se lanza solo con `gazebo.launch.py` y `fake_sim.launch.py` (`panel_port:=0`
lo apaga); en el dron real: `ros2 launch uav_dashboard dashboard.launch.py`.

**Sin ROS ni Gazebo** (para ver el panel en cualquier PC con Python + numpy):

```bash
PYTHONPATH=src/uav_wall_mapping:src/uav_mission:src/uav_sim:src/uav_dashboard \
  python3 -m uav_sim.closed_loop --escenario 15_casa_cerrada --panel 8080
# --velocidad 3 = 3x tiempo real; --esperar-orden = arrancar desde el botón
```

Panel al terminar el vuelo en Gazebo (`SENSOR=lidar`, `POSICION=vision`):

![Panel al terminar el mapeo de la casa cerrada en Gazebo](img/panel_casa_cerrada.png)

## 7. Problemas comunes

- **WSL2: se queda en "Esperando a PX4" sin puntos / `ros2 topic list` no
  vuelve / los nodos no se ven entre sí**: con `networkingMode=mirrored` el
  descubrimiento UDP de Fast DDS no anda (los anuncios multicast llegan, pero
  los nodos nunca se emparejan) y el daemon de `ros2` se cuelga. En WSL el
  script pasa todo a memoria compartida (`config/fastdds_shm.xml`, y a PX4
  `UXRCE_DDS_PTCFG=2` para que el agente use el perfil `px4_participant`; con
  el participante por XML que arma PX4 el agente ignora el perfil por defecto).
  En otra terminal, para ver tópicos:
  `export FASTRTPS_DEFAULT_PROFILES_FILE=$PWD/config/fastdds_shm.xml
  ROS_AUTOMATIC_DISCOVERY_RANGE=SUBNET` y `ros2 topic list --no-daemon`. Ojo
  con `ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST` (o `ROS_LOCALHOST_ONLY=1`) en
  el `~/.bashrc`: hace que ROS pise el perfil y no vea a PX4 (el script lo
  cambia a `SUBNET`). `DDS_SHM=0` lo apaga (p. ej. si hay que ver
  los tópicos desde otra máquina).
- **`No module named 'px4_msgs'`**: falta el submódulo:
  `git submodule update --init src/px4_msgs && colcon build`.

- **El dron no aparece / PX4 dice que no encuentra el mundo**: `PX4_GZ_WORLD`
  tiene que ser el `name` del `<world>` (el script lo calcula: `casa_cerrada`
  para `15_casa_cerrada`). Gazebo tiene que estar abierto antes que PX4.
- **`model://x500` no se encuentra**: falta `$PX4_DIR/Tools/simulation/gz/models`
  en `GZ_SIM_RESOURCE_PATH` (el script lo agrega).
- **No llega `/gz/lidar/points`**: `gz topic -l | grep points`; el puente es
  perezoso (sin suscriptores no convierte). En Humble el puente tiene que ser
  el de Harmonic (`ros-humble-ros-gzharmonic-bridge`).
- **El mapa sale espejado o rotado**: el `mount_*`/`axes` de la config no
  coincide con el modelo (ver §5).
- **No arma ("No connection to the GCS")**: el script pone
  `COM_RCL_EXCEPT=4` al arrancar y `NAV_DLL_ACT=0` con `px4-param set` cuando
  PX4 ya está andando: `PX4_PARAM_NAV_DLL_ACT=0` no sirve porque el airframe
  4001 hace `param set-default NAV_DLL_ACT 2` después. Con QGroundControl
  abierto no hace falta.
- **Paredes gruesas / todo irregular**: ¿`POSICION=gps`? (§5).
- **"Gazebo no arrancó"**: suele quedar un `gz sim` viejo (`pkill -f "gz sim";
  pkill -f ruby`).
- **Gazebo va lento** (factor de tiempo real < 1 en `gz sim` o en el panel de
  Gazebo): PX4 va en lockstep así que es seguro, sólo más lento. Sin GPU usar
  `HEADLESS=1`.
- **WSL2: render por software aunque haya GPU (render por GPU)**: Mesa no
  elige solo el driver d3d12 de WSLg y Gazebo dibuja las cámaras en la CPU con
  llvmpipe (2026-12, RTX 4060 al 0 %, `gz sim` ~450 % de CPU y la estéreo a
  ~0.6x del tiempo real). El script le pasa a `gz sim`
  `GALLIUM_DRIVER=d3d12`, `MESA_D3D12_DEFAULT_ADAPTER_NAME=NVIDIA` y
  `/usr/lib/wsl/lib` en `LD_LIBRARY_PATH` cuando existe `/dev/dxg`, y a los 15 s
  dice qué render quedó ("🎮 GPU" o "⚠️ SOFTWARE"). Si Ogre2 falla con d3d12
  (Gazebo no arranca o las cámaras salen negras): `GZ_RENDER=cpu`. Medirlo:
  `stereo_node` informa cada 10 s "simulación a N x del tiempo real"; `nvidia-smi`
  tiene que mostrar uso. Con GPU el límite pasa a ser la espera del render:
  Gazebo frena la física hasta que la GPU entrega cada cuadro de sensor
  (en WSL2 por la traducción d3d12), así que cuenta cuántos cuadros por segundo
  se dibujan, no la CPU. Medido con `actual_tfluna` en el caso 15: cámaras a
  10 Hz 0.75x, a 5 Hz 0.90x; sin ventana apenas cambia (+0.05x).
