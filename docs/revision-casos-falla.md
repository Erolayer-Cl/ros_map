# Revisión: casos de falla con el dron real y legibilidad del código

Revisión de 2026-12 de la lógica pura (`uav_wall_mapping`: `mapper_core`,
`occupancy`, `walls`, `sectors`, `cloud`, `stereo`; `uav_mission`:
`mission_core`, `avoidance`, `planner`, `exploration`) pensando en el hardware
real: estéreo **pasiva** Waveshare IMX219-83 (73° x 50°, 4 m), sin lidar, quizás
un TF-Luna al frente, Jetson Orin NX y Pixhawk 6C.

Cómo se probó (todo sin ROS):

- `qa/sondas_casos_falla.py`: sondas chicas contra `WallMapper` + `VfhAvoider`
  con la configuración de `mapper_imx219_stereo.yaml` (resultados citados abajo
  como "sonda N").
  `PYTHONPATH=src/uav_wall_mapping:src/uav_mission python3 qa/sondas_casos_falla.py`
- Arnés de QA (`qa/harness/run_all.py --casos 9g,9h,9e,2a,7a,8`): lazo cerrado
  con la estéreo simulada (`smooth_dropout`, 30 % de puntos perdidos, 5 cm de ruido).
- Un prototipo descartable (en una copia del repo, NO aplicado) para medir una
  de las recomendaciones (ver caso 1).

## Estado (después de la revisión)

Arreglado (ver `docs/bitacora.md`, entrada 11):

| # | Caso | Qué se hizo | Resultado |
|---|---|---|---|
| 1 | Pared lisa, estéreo sola | Sin TF-Luna (`dron.telemetro: ninguno`) el dron real no vuela solo. | Con TF-Luna, 9h pasa a 1.05 m. |
| 2 | Cámara ciega | Aviso en el log del mapper si el TF-Luna ve algo y la cámara no, durante 3 s. **Sólo aviso**: frenar acercaba al dron (9h: 0.49 m). | Sonda 1c: aviso = True. |
| 5 | Techo bajo | Grilla de la estéreo/RealSense hasta 0.5 m sobre el dron; `sala.techo` opcional. | Sonda 3: 0 celdas fantasma. 9g ya no choca, 9j 41 % → 77 %. |
| 10 | Deriva de posición | `eph` > 1 m: frena y a los 2 s aterriza (`nav.max_position_error`). | `test_hardening`. |
| 13 | TF-Luna rasante | `range.no_hit_free_range` 2.5 m en `mapper_tfluna.yaml`. | — |

El resto de la tabla sigue como está abajo.

## Respuesta corta a "¿y si la pared es plana y lisa? ¿La detecta?"

- **Plana con textura** (ladrillo, madera, afiches, yeso con manchas): sí. La
  estéreo da puntos y `walls.py` la clasifica plana (QA 9e: 3 planas).
- **Lisa** (yeso pintado de un color, melamina blanca, vidrio): **con la estéreo
  sola, no**. No hay puntos, la pared no aparece ni en el mapa ni en la evasión,
  y el dron **choca** (QA 9g: choque, despeje 0.0 m). No es un error del
  código: la estéreo pasiva no puede medir una superficie sin textura. Lo que
  hace hoy el código es no inventar espacio libre ahí (`no_hit_free_range` 0),
  pero tampoco puede frenar ante algo que no ve.
- **Lisa + TF-Luna al frente**: sí. QA 9h pasa sin choque (despeje 1.03 m),
  95 % de cobertura y las 4 paredes salen planas. **El TF-Luna no es opcional
  para volar con la estéreo en interiores.**

## Tabla de casos

Seguro = el dron frena o se queda quieto en vez de chocar.

| # | Caso | Qué pasa hoy (evidencia) | ¿Seguro? | Recomendación | Prioridad |
|---|---|---|---|---|---|
| 1 | **Pared lisa/blanca, estéreo sola** | Sin puntos en ese rumbo. Con campo < 180° una nube vacía cuenta como sana (`mapper_core.integrate`: `needed = 0` si `sensor_fov_deg < 180`), así que el sector queda **visto** y con distancia `inf`. El VFH va derecho y el tope físico sale del alcance del sensor: `limit_for` = 4 − 1.3 = 2.7 m libres → **v_max 1.96 m/s** (sonda 1). La exploración vuelve a la frontera pegada a la pared (desconocida) y el A* la cruza (`plan.unknown_penalty` 0.5). QA 9g: **choque**. | **No** | (a) TF-Luna al frente como requisito para `./sala.sh dron` con `sensor: estereo` (QA 9h pasa). (b) Validación en `sala.py`: estéreo sin `range.topics` = error o al menos `velocidad` ≤ 0.4. (c) Probé "sector visto sólo si tiene puntos" para la estéreo: **evita el choque** en 9g (despeje 1.2 m) pero **paraliza** al dron en salas abiertas (9e no llega, 9f 5 % de cobertura, 9i 46 %). Sirve sólo combinado con el telémetro y con una regla más fina; no lo apliqué. | **Alta** |
| 2 | **Nube vacía publicada** (lente tapada, oscuridad, sobreexposición, pared lisa que llena el cuadro) | Igual que el 1: con campo < 180° nunca se marca "sensor ciego" (`starved`), los sectores del campo quedan vistos y libres (sonda 1: `starved=0`, `fresh=True`). | **No** | Cruce de sensores: si el TF-Luna da eco a < 4 m en un sector y la estéreo no tiene ningún punto ahí durante N nubes, la estéreo está ciega → HOLD. Sin telémetro: contar nubes seguidas con < ~50 puntos útiles y avisar en el panel; en una sala de < 8 m siempre hay algo a < 4 m. | **Alta** |
| 3 | **Espejo** | La estéreo ve la imagen reflejada **detrás** del espejo. Los rayos con impacto tallan libre hasta esos puntos y borran la pared: una celda ya confirmada (log-odds 3.5) pasa a −2.0 en 3.5 s de reflejo; los sectores en vivo dan 3.72 m donde hay una pared a 2 m (sonda 4). El marco del espejo, si tiene textura, puede salvarlo; el centro no. | **No** | No volar en salas con espejos grandes sin tapar. A futuro: zonas prohibidas en `sala.yaml` (rectángulos que el A* trata como ocupados) y que una celda confirmada muchas veces no se vacíe sólo por rayos que la cruzan (hoy `occupied_miss_scale` 0.3 lo hace más lento, no lo impide). | **Alta** |
| 4 | **Vidrio** (ventanas, mamparas) | Se ve a través: lo de atrás da puntos y el vidrio no existe para el mapa (mismo mecanismo que el espejo). El TF-Luna puede pasar el vidrio o rebotar según el ángulo. | **No** | Igual que el espejo: zonas prohibidas o cinta/vinilo con textura en el vidrio. Ya figura como no cubierto en `docs/evasion-entornos-reales.md` §4. | Alta |
| 5 | **Techo bajo** | La grilla 2D va hasta `max_height_above_drone` = 1.0 m sobre el dron. La IMX219 ve el techo desde ~2 m (±25° vertical). Techo a 2.4 m volando a 1.5 m: **578 celdas fantasma**, sector de frente desde el mapa a 1.15 m (sonda 3). Con 2.6 m de techo pasa a 1.5 m pero falla a 1.7 m (o con 15 cm de error de la estéreo a 4 m, o con deriva de altura). El dron frena (memoria del mapa) y la misión no avanza; el plano queda sucio. | Sí, pero la misión falla | Bajar `map.max_height_above_drone` en `mapper_imx219_stereo.yaml` a ~0.5 (cubre el dron, 0.2 m, más margen) o agregar `sala.techo` a `sala.yaml` y validar `altura + max_height_above_drone + 0.15 < techo`. | **Alta** (techos de 2.4–2.6 m son lo normal) |
| 6 | **Pared muy cerca** (< 0.5 m del centro) | La IMX219 a 0.38 m sólo ve ±0.28 m x ±0.18 m, y todo eso cae dentro de `self_filter_box` (x hasta 0.5 m): **los sectores en vivo quedan en `inf`** (sonda 2: 2400 puntos tirados como "propio dron"). Además la estéreo por debajo de `min_range` 0.3 no mide. La memoria del mapa la retiene (0.50 m) y el VFH bloquea con v = 0, pero la emergencia se decide sólo con lo vivo: no huye. Con 0.1 m de celda y sectores de 5° la memoria tiene huecos a < 1.1 m (sector 0 = `inf` a 0.5 m; lo tapan los vecinos por el agrandado). | Sí (frena), sin huida | Ajustar la caja al dron real: la cámara está a 0.12 m, la caja hasta 0.5 m le tapa 0.38 m de visión. Medir y poner `xmax` ≈ la punta de la hélice delantera que la cámara realmente ve (probablemente ninguna). Propuesto: si lo vivo no ve nada a < `emergency_distance` pero la memoria sí, también huir (despacio). | Media |
| 7 | **Poca luz** | Menos puntos (= caso 1/2) y ruido de ganancia: SGBM deja manchas. `stereo_node` tiene `uniquenessRatio`, `speckleWindowSize` y `low_texture`; el mapper descarta puntos aislados y los sectores piden 3 puntos (`sectors.min_points`). Una mancha de ruido sí pasa y produce un obstáculo fantasma → frena o huye. | Sí (frena), salvo cuando la falta de puntos se lee como libre (caso 2) | Exposición fija o con tope de ganancia; iluminar; mostrar puntos/nube en el panel y no despegar si la nube de la sala en tierra tiene pocos puntos. | Media |
| 8 | **Piso o techo reflectante** | Los reflejos en el piso caen por debajo del piso (alturas < `min_height`) y se descartan; los del techo, por encima de la franja. El mapa no sufre. El problema es la **posición**: un flujo óptico sobre un piso brillante o liso no tiene textura (ver caso 10). | Mapa sí; posición no | Alfombra o cinta con textura bajo el recorrido; verificar calidad del flujo antes de volar. | Media |
| 9 | **Puertas angostas** | 1.2 m no pasa (QA 2a: vuelve, despeje 1.23 m, sin choque). 1.5 m pasa en modo angosto (margen 0.1 m). Con la estéreo, un marco blanco liso es invisible (caso 1) y el modo angosto lo pasa con 10 cm de margen. | Sí con marco con textura; no con marco liso | Con estéreo sola, desactivar el modo angosto (`plan.narrow_inflation_radius` 0) o exigir TF-Luna; marcar los marcos con cinta. | Media |
| 10 | **Pérdida de posición** | `_pose_failsafe`: NaN o `xy_valid` falso o > 0.5 s sin pose → referencia fija; a los 2 s aterriza. PX4 además tiene su propio failsafe de offboard. Lo que **no** se detecta es la deriva lenta con `xy_valid` en verdadero (flujo sobre piso liso, VIO perdido): la memoria del mapa queda corrida y el dron puede ir hacia una pared que "está en otro lado". | Pérdida explícita: sí. Deriva: no | Leer `eph`/`evh` de `vehicle_local_position` y los flags del estimador; con `eph` > ~0.5 m, HOLD y aterrizar. Textura en el piso. | Alta |
| 11 | **Sensor que deja de publicar** | > 0.5 s sin sectores: frena (`hold_on_sensor_loss`); 10 s: aterriza. QA 8a–8k: 11/11 pasan sin choque. | Sí | Nada. | — |
| 12 | **Personas moviéndose** | Con la estéreo `no_hit_free_range` = 0 y `forget_after` = 0: lo que una persona ocupó se borra sólo si algo detrás se ve con textura a < 4 m. Quedan fantasmas que tapan caminos (frena, replanifica, puede abandonar el objetivo). QA 7a (lidar, caja que cruza): AVISO, despeje 0.58 m. Alguien que camina **hacia** el dron a 1.4 m/s no se esquiva: la huida es a 0.75 m/s. | Fantasmas: sí. Persona que se acerca: no | Sala vacía durante el vuelo (regla operativa). Evaluar `map.forget_after` 10 en el perfil estéreo (con cuidado: olvida también lo que se vio poco). | Media |
| 13 | **TF-Luna en ángulo rasante, superficie oscura** | `classify_range`: 0, −1, NaN, < 0.2 m → "no sé" (bien); `inf`, ≥ 0.98·max y **65.535** (0xFFFF cm crudo) → "libre hasta 6 m" (sonda 5). Rasante o con 10 % de reflectividad el TF-Luna no tiene eco (alcance de hoja de datos: 2.5 m al 10 %); si el driver publica `max_range` en vez de 0/NaN, eso es "libre". El rayo débil no vacía celdas con impactos de los últimos 2 s y no afecta a los sectores de la evasión más allá de dejar `inf`. Además, un eco a < 0.35 m del sensor cae dentro de `self_filter_box` y se tira. | En general sí; depende del driver | Driver del TF-Luna: publicar NaN si `amp < 100` o `amp == 65535`. Bajar `range.no_hit_free_range` de 6 a ~2.5 m (alcance garantizado al 10 %). Mantener `nav.yaw_mode: travel` (el TF-Luna sólo mira hacia el avance). | Media |
| 14 | **Estéreo no sincronizada al girar** | `stereo_node` exige 5 ms entre izquierda y derecha. A 0.8 rad/s (`nav.max_yaw_rate`) son 1.7 px de error de disparidad: a 2 m (13 px) ≈ 25 cm de error de profundidad. Si el driver de la Jetson pone el stamp al llegar y no al capturar, el chequeo no sirve. | Depende | Verificar en el banco que los stamps de las dos cámaras son de captura (Argus) y difieren < 1 ms. Con la estéreo, bajar `scan.yaw_rate` / `nav.max_yaw_rate` o descartar nubes con giro > 0.3 rad/s. | Media |
| 15 | **Montaje / calibración** | Un signo mal en `cloud.mount_*` espeja el mapa (CLAUDE.md). Una calibración estéreo mala da profundidades con escala errónea. | No | Lo cubren las etapas `banco` y `a_mano` de `./sala.sh hitl`; agregar en `banco` una pared a 1.0 y 2.0 m medidas con cinta. | Media |
| 16 | **Profundidad por red neuronal** (Isaac ROS ESS) | ESS rellena superficies lisas (bueno) pero puede inventar profundidad. El mapper no sabe de confianza. | Depende | Usar el mapa de confianza de ESS y descartar los píxeles de baja confianza antes de publicar la nube. | Baja |

### Los cinco riesgos más importantes

1. **Pared lisa o nube vacía = camino libre** (casos 1 y 2). Con la estéreo
   sola el dron choca (QA 9g). El TF-Luna lo resuelve en la simulación (9h).
2. **Espejos y vidrio** (casos 3 y 4): no sólo no se ven, borran una pared ya
   mapeada.
3. **Techo bajo** (caso 5): con techos normales (2.4 m) a 1.5 m de altura el
   techo entra a la grilla y la misión no avanza.
4. **Deriva de posición sin aviso** (caso 10): el failsafe sólo mira
   `xy_valid`, no la calidad del estimador.
5. **Muy cerca no ve nada en vivo** (caso 6): la caja del propio dron y el
   campo de la cámara dejan ciego todo lo que está a < 0.5 m; frena con la
   memoria, pero no huye.

## Simplificaciones hechas (sin cambiar el comportamiento)

Después de cada una: `./run_tests.sh rapido` (73 + 86 + 11 pruebas, OK) y
`./run_tests.sh robustez` (fuzzer 29/29, nodos con basura en vuelo: PASA DONE).
Además, los casos QA 9g, 9h, 9e, 2a y 7a dan exactamente lo mismo que antes.

- `src/uav_wall_mapping/uav_wall_mapping/cloud.py`: el `0.98` repetido en
  `range_to_xyz` y `classify_range` pasa a ser `NO_ECHO_FRACTION`, con el porqué
  (los drivers devuelven `max_range` cuando no hay eco).
- `src/uav_wall_mapping/uav_wall_mapping/sectors.py`: docstring de
  `sector_index` (el sector 0 está centrado en el rumbo 0, por eso se redondea);
  constantes con nombre `SAME_SURFACE_DEPTH` (0.3 m, impactos de la misma
  superficie) y `MIN_SIN_INCIDENCE` (0.05, tope del acortado de rayos rasantes).
- `src/uav_wall_mapping/uav_wall_mapping/mapper_core.py`: constantes
  `AIRBORNE_HEIGHT` (0.5 m: desde ahí el camino recorrido se da por conocido) y
  `SECTOR_STORE_EXTRA_RANGE` (2 m extra que se guardan de cada fuente porque los
  sectores se recalculan con la pose actual).
- `src/uav_mission/uav_mission/avoidance.py`: función `angle_diffs(angles,
  reference)` (la versión vectorial de `angle_diff`); reemplaza cinco copias de
  `np.abs(np.arctan2(np.sin(a - b), np.cos(a - b)))` en `blocked_mask`,
  `clearance` y el costo del VFH.
- `qa/sondas_casos_falla.py` (nuevo): las sondas de este documento.

## Simplificaciones propuestas (no hechas)

- `mapper_core.WallMapper.integrate` hace seis cosas en ~100 líneas (filtro de
  alcance, sensor ciego, franja de altura, tallado, olvido, fuentes de la
  evasión). Partirla en `_height_band()`, `_update_grid()` y `_store_source()`
  la haría legible; es un cambio de estructura que conviene hacer con QA completo.
- Los valores por defecto están dos veces: en `MapperConfig` y en las
  declaraciones de `mapper_node` (p. ej. `map.no_hit_free_range` 6.0). Que el
  nodo tome los defaults de `MapperConfig()` evita que diverjan.
- `mission_core.py` tiene 1566 líneas (no lo toqué: lo estás editando).
  `_step_navigation` mezcla progreso, fronteras, evasión, frenado y zanahoria;
  separar `_avoidance_limits(now, desired, cruise)` que devuelva
  `(direction, scale, cap, hold)` dejaría el flujo principal en ~30 líneas.
- "Sensor ciego" (`min_cloud_points`), "visto" (`_seen`) y "libre sin eco"
  (`no_hit_free_range`) son tres conceptos que juntos deciden qué es libre.
  Un único `SensorProfile` por fuente (campo, alcance, ¿da eco en lo liso?,
  ¿una nube vacía es sospechosa?) haría explícito lo que hoy se deduce de
  `sensor_fov_deg >= 180`.

## Cambios de lógica propuestos (no hechos)

En orden de prioridad:

1. **Estéreo sin telémetro**: no permitir `./sala.sh dron` con `sensor: estereo`
   sin `range.topics`, o limitar la velocidad a ≤ 0.4 m/s y avisar en el panel.
2. **Cruce estéreo/TF-Luna**: eco del TF-Luna a < 4 m sin puntos de la estéreo
   en ese sector durante N nubes → la estéreo está ciega → HOLD.
3. **Techo**: `map.max_height_above_drone` 0.5 en el perfil estéreo, o
   `sala.techo` validado contra la altura.
4. **Calidad de posición**: failsafe por `eph`/`evh` además de `xy_valid`.
5. **Caja del propio dron** medida en el dron real (hoy le tapa 0.38 m de visión
   a la cámara) y huida también con la memoria cuando lo vivo está ciego de cerca.
6. **TF-Luna**: NaN en el driver con `amp` fuera de rango y
   `range.no_hit_free_range` ≈ 2.5 m.
7. **Zonas prohibidas** en `sala.yaml` para espejos y vidrios.
8. **"Visto sólo con evidencia"** para la estéreo: medido en una copia, evita
   el choque de 9g pero deja al dron quieto en salas abiertas. Retomarlo sólo
   junto con el 2.
