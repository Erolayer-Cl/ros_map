# Volar una ruta sobre un mapa ya escaneado

La segunda mitad de lo que tiene que hacer el dron: después de mapear una sala
(`/mission/map`), **volver a usar ese mapa** para saber dónde están las paredes
desde el despegue, y volar una ruta marcada con clics en el panel sin chocar.

Decisiones (2026-12-15, con el usuario):
- Ubicarse: **mismo punto de despegue y mismo rumbo** que en el vuelo de
  mapeo (una marca en el piso). No hay relocalización por sensores; hay un
  chequeo de concordancia que aterriza si el mapa no coincide.
- Ruta: **clic en el panel**.
- Pruebas: offline (lazo cerrado) + ROS + Gazebo SITL.

## 1. Cómo se usa

1. Mapear la sala como siempre ("Mapear sala"). Al terminar se guarda
   `mapa_<fecha>` en `~/ros_map_mapas`, ahora también con `_grid.npz`.
   Marcar en el piso dónde despegó el dron y hacia dónde miraba.
2. Otro día: poner el dron **en la marca, mirando igual**, y arrancar.
3. Panel → "Mapa guardado y ruta": elegir el mapa → **Cargar mapa**. El mapa
   aparece enseguida, anclado a donde está el dron. Excepción: un mapa
   guardado en esta misma sesión (sin reiniciar el mapper) se ancla en el
   despegue del mapeo, porque el marco del EKF es el mismo. Así no importa
   que el dron haya aterrizado a 0.5 m de la marca.
4. **Marcar puntos**: cada clic en el plano agrega un punto (arrastrar sigue
   moviendo la vista). "Deshacer" / "Borrar".
5. **Revisar ruta**: valida en tierra (A* tramo por tramo) y dibuja el camino,
   o dice qué punto falla y por qué.
6. **Volar ruta**: despega, gira 360°, confirma que el mapa coincide, recorre
   los puntos, vuelve al despegue y aterriza.

Sin panel:

```sh
ros2 service call /map/load uav_map_msgs/srv/LoadMap "{name: 'mapa_20261215_101500'}"
ros2 service call /mission/route uav_map_msgs/srv/SetRoute \
  "{points: [{x: 4.5, y: 1.0}, {x: 2.0, y: 2.0}], fly: true}"   # x = norte, y = este
```

`config/sala.yaml`: `sala.mapa_previo: <nombre>` lo carga al arrancar (el nodo
tiene que arrancar con el dron en la marca). Offline:

```sh
PYTHONPATH=src/uav_wall_mapping:src/uav_mission:src/uav_sim python3 -m uav_sim.closed_loop \
  --escenario 16_casa_obstaculos --mision ruta --ruta "4.5,1;11.5,0.5;13,-3;2,2" -v
# --mapa-previo DIR/NOMBRE usa uno guardado; --despegue-corrido 0.3,0,3 simula un error de ancla
```

## 2. Investigación: cómo lo resuelven otros

- **nav2** (`nav2_costmap_2d`): una capa estática (el mapa guardado) más una
  capa de obstáculos en vivo que *marca y limpia* con los rayos del sensor; lo
  vivo manda sobre lo guardado en la zona que el sensor ve. Además AMCL
  relocaliza el robot en el mapa con un filtro de partículas.
- Nuestro equivalente: el mapa guardado entra como **evidencia previa** en la
  misma grilla log-odds (no como capa aparte). Los sensores la suman o la
  restan igual que a cualquier dato: una pared que ya no está se vacía, una
  caja nueva aparece. No hace falta otra lógica de fusión ni tocar la evasión.
- Relocalización (AMCL, ICP, scan matching): queda para después. Con "mismo
  despegue y rumbo" el error típico es de centímetros y unos grados; el
  chequeo de concordancia lo mide y aterriza si es grande.

## 3. Diseño

**Guardar** (`export.py`). `save_map_bundle` agrega `<nombre>_grid.npz`
(`prior_map.write_grid`): la grilla sin pérdidas (valores 0-100, `top` =
altura de lo visto, lado de observación de las ocupadas) y el despegue en NED
(`home_ned`). El `.pgm` de nav2 no sirve para recargar: pierde `top` y el
despegue. Un mapa viejo sin `.npz` da un mensaje claro ("versión anterior").

**Cargar y anclar** (`prior_map.py`, `WallMapper.load_prior`). Sólo en tierra.
El mapa se transforma de su despegue al de hoy
(`p_nuevo = despegue_hoy + R(rumbo)·(p_viejo − despegue_entonces)`), se
remuestrea a la grilla viva y se **siembra** sólo en celdas desconocidas
(`OccupancyGrid2D.seed`):

| Celda guardada | log-odds sembrado | Por qué |
|---|---|---|
| ocupada | `prior_occupied_logodds` = 1.5 | se ve desde el inicio; un mueble que se fue se vacía con unos segundos de rayos |
| libre | `prior_free_logodds` = −0.2 | débil: un objeto nuevo aparece con un solo impacto |

Las ocupadas sembradas llevan `hit_count` = 1000 para que `forget_transient`
no las tome por efímeras. Las reglas de esos valores están en
`MapperConfig.problems()`.

**Concordancia** (`PriorReference`). Cada nube aporta hasta 300 impactos.
- `agreement` = fracción de impactos a ≤ 2 celdas de una pared del mapa.
- `estimate_offset` busca por correlación (FFT, ±2.5 m, ±20° de a 1°) cuánto
  está corrido el mapa. La concordancia sola no alcanza: en una sala cuadrada
  un corrimiento de 1.5 m todavía daba 69 % (las paredes paralelas siguen
  cayendo cerca de otra pared).
- `mapper_node` lo publica a 1 Hz en `/map/prior` (`PriorMapStatus`).

**Misión de ruta** (`MissionType.ROUTE`, `/mission/route`).
1. En tierra, `planner.validate_route`: cada punto en celda libre conocida, no
   pegado a un obstáculo, dentro de la geocerca, alcanzable por A* desde el
   anterior, y con menos de `route.max_unknown_fraction` del camino por zona
   sin mapear. Los motivos están en la tabla `ROUTE_REJECTIONS`. El A* corre
   fuera del lock (`prepare_route` → `check_route` → `start_route`).
2. Despega a `route.altitude` (= `sala.altura`, la del mapeo) y gira 360°.
3. Chequeo del ancla: con concordancia < `route.min_agreement` (0.6),
   corrimiento > `route.max_offset` (0.5 m) o giro >
   `route.max_offset_yaw_deg` (5°), o sin datos en `route.check_timeout`
   (15 s), **vuelve y aterriza**: "el mapa no coincide: ¿mismo despegue y rumbo?".
4. Recorre los puntos con el mismo seguimiento que los waypoints (A* + VFH+).
   Al final vuelve y aterriza.

El dron real (`dron.launch.py`) permite `allowed_missions: mapeo,ruta`: la
ruta, a diferencia de los waypoints por defecto, está validada sobre espacio
libre conocido.

**Panel**: `GET /api/maps`, `POST /api/cmd/map_load` y
`/api/cmd/route[_check]` con cuerpo JSON (máximo 20 puntos, números finitos,
nombre sin `/`). `dashboard_node` los traduce a `LoadMap` / `SetRoute` y
dibuja el camino que devuelve la validación.

## 4. Resultados

Lazo cerrado (`src/uav_sim/test/test_route.py`, lidar simulado):

| Prueba | Resultado |
|---|---|
| R1 caso 16 (casa amueblada), 4 puntos entre muebles | DONE, despeje mínimo 0.83 m, "mapa confirmado" |
| R2 mapa de 16, vuelo en 18 (caja movida al camino) | DONE, sin choque, despeje 0.49 m (ver límites) |
| R3 despegue corrido 0.3 m / 3° | vuela la ruta |
| R3 corrido 1.5 m, 1 m, 8°, 15° | aterriza sin volar la ruta, sin choque |
| R3 corrido 0.5 m + 0.5 m | aterriza (concordancia 47 %) |
| Rutas inválidas (pared, fuera de la casa, pegada a una columna) | rechazadas en tierra con el motivo |
| R4 caso 17 mapeado con lidar, volado con la estéreo sola | DONE, no choca con las paredes lisas (el mapa las tiene) |

Con ROS real (`fake_sim.launch.py`, sin Gazebo): `/map/load` → `/mission/route`
con `fly: false` ("ruta válida: 4 puntos, 28.2 m") y `fly: true`: "mapa
confirmado: concordancia 100 %", ruta completa, DONE.

Gazebo + PX4 SITL (`rmap sim`, dron `lidar`, casa 16, Jazzy), en dos
corridas con PX4 y Gazebo reiniciados entre una y otra (EKF nuevo):
1. Mapeo automático: DONE, 86 % del área, mapa guardado con su `_grid.npz`.
2. `sala.mapa_previo` carga el mapa al arrancar: concordancia 99.6 %, corrimiento
   0.0 m / 0.0°. Revisar: "ruta válida: 4 puntos, 28.5 m". Volar: TAKEOFF → SCAN
   → "mapa confirmado: concordancia 100 %" → NAVIGATE/AVOID (bordea muebles) →
   RETURN → LAND → DONE. Sin choques.
3. Despegue corrido a propósito (`PX4_GZ_MODEL_POSE` 0.8 m al este de la marca):
   concordancia 71 % (habría pasado el umbral de 0.6; sola no alcanza),
   corrimiento estimado 0.75 m. La validación en tierra pasó, despegó, y al
   terminar el giro: "el mapa no coincide con la sala (el mapa está corrido
   0.8 m): ¿se despegó en la misma marca y mirando igual?" → aterrizó en el
   despegue, sin recorrer la ruta.
   Pendiente: la misma prueba con la estéreo (`actual_tfluna`).

R4 es lo más útil para el dron de hoy. Con la estéreo, una pared lisa no da
puntos; si el mapa se hizo con un sensor que sí la ve (o con el TF-Luna), la
ruta la respeta.

Robustez: el fuzzer y `qa/nodos/run_inject.py` mandan basura a `/map/load`
(`../../etc/passwd`, nombre vacío en el aire) y a `/mission/route` (NaN, 1000
puntos, coordenadas enormes). Todo se rechaza con un motivo y la misión de
mapeo termina igual.

## 5. Límites conocidos

- **R2: 0.49 m de despeje** (sin mapa previo, 0.59 m). La caja nueva (1.2 m)
  queda en el punto ciego del lidar (−7°) y su esquina de atrás nunca se ve.
  El mapa guardado decía "libre" ahí y el A* corta cerca. La evasión en vivo
  evita el choque. Bajar `prior_free_logodds` a −0.2 no cambió el número.
- **Corrimiento grande ⇒ "sin camino" en tierra.** Con 15° de error, el mapa
  sembrado tapa la puerta y la validación rechaza la ruta antes de despegar
  con "inalcanzable", no con "el mapa no coincide". Es seguro pero confunde:
  si una ruta que antes pasaba ahora da "sin camino", revisar la marca.
- Sin relocalización: si el dron no está en la marca, el chequeo lo detecta
  en el aire (después del giro), no antes.
- Una sola altura por ruta (`route.altitude`); `z` por punto existe en
  `SetRoute` pero no se probó en vuelo.
- Paredes de vidrio y lo que el mapeo no vio: siguen sin estar.

## 6. Para después

- Relocalización por scan matching sobre la grilla (la correlación de
  `estimate_offset` ya da el corrimiento: se podría **corregir** el ancla en
  vez de aterrizar) o con marcadores ArUco con la cámara de abajo.
- Guardar `lisa` en las paredes exportadas (vistas sólo por el telémetro).
- Etapa `ruta` en `rmap hitl` antes de volarla en el dron real.
