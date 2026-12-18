# Bitácora: qué se hizo y por qué

Registro corto, en orden, para que una persona o una IA que llega al repo sepa
**qué** se cambió y **por qué** sin leer todo el historial de git.

Reglas para mantenerla:
- Una entrada por trabajo terminado (o por fase). Lo más nuevo, abajo.
- Cada entrada: **Qué** (en una o dos líneas), **Por qué** (el problema que
  resolvía o la prueba que falló) y **Dónde** (archivos o docs).
- Si algo se probó y NO funcionó, también va: evita repetir el error.
- Los detalles largos van en `docs/`; acá sólo el resumen y el enlace.

Mapa rápido de los documentos:

| Para saber... | Leer |
|---|---|
| Cómo está armado el código | `docs/arquitectura.md` |
| Por qué la evasión hace lo que hace | `docs/evasion-entornos-reales.md` |
| Qué pasa con datos basura | `docs/hardening.md` |
| Qué sensor sirve | `docs/sensores.md` |
| El plan de pruebas (fases A–F) | `docs/plan-sitl-hitl.md` |
| Cómo correr Gazebo | `docs/gazebo.md` |
| Pruebas con el dron real | `docs/pruebas-fisicas.md` |
| Trampas que no hay que deshacer | `CLAUDE.md` |

---

## 1. Base: mapeo de paredes y evasión

**Qué:** workspace ROS 2 con tres piezas: `uav_wall_mapping` (nube 3D → grilla →
paredes planas/irregulares), `uav_mission` (despegue, evasión VFH+, A*,
exploración y misión de mapeo) y `uav_sim` (simulador sin ROS y escenarios).

**Por qué así:** toda la lógica es Python puro y los nodos ROS sólo traducen
mensajes. Así se prueba todo en segundos sin ROS ni PX4 (`rmap test quick`)
y el mismo código corre en el simulador y en el dron.

**Dónde:** `docs/arquitectura.md`.

## 2. Evasión para entornos reales

**Qué:** se estudiaron planificadores y autopilotos que vuelan de verdad
(`docs/investigacion/`) y se agregó: frenado según la física, cada nube con la
pose de su instante, edad del dato en el frenado, filtros de ruido, failsafes,
rayos "sin eco" como evidencia débil, modo de paso angosto.

**Por qué:** en el simulador perfecto todo andaba; con viento, latencia y ruido
(arnés de QA en `qa/`) había 5 choques en 65 casos. Ahora 0 choques.

**Dónde:** `docs/evasion-entornos-reales.md`, `qa/README.md`.

## 3. Hardening

**Qué:** NaN = "no sé" (nunca libre), todos los nodos protegidos contra
excepciones, configuración validada antes de despegar.

**Por qué:** una excepción en un callback de ROS mata el nodo en pleno vuelo, y
un sensor que manda NaN no puede abrir camino.

**Dónde:** `docs/hardening.md`, `test_hardening.py`.

## 4. Gazebo + panel

**Qué:** PX4 SITL + Gazebo con mundos generados de los escenarios, y un panel
web (`uav_dashboard`) con el mapa y botones.

**Por qué:** probar con el PX4 de verdad (EKF, offboard, tiempos) antes de volar.

**Dónde:** `docs/gazebo.md`.

## 5. Uso simple: `config/sala.yaml` + `rmap`

**Qué:** un solo archivo de configuración y un solo comando
(`rmap sim|falso|dron|parar|revisar`).

**Por qué:** antes había que conocer decenas de parámetros y launch files.

**Dónde:** `docs/plan-sencillo.md`, `uav_mission/sala.py`.

## 6. Hardware real

**Qué:** se documentó el dron del laboratorio: Pixhawk 6C (PX4 1.17, uXRCE-DDS
por TELEM2), Jetson Orin NX (JetPack 6 + Humble), cámara estéreo Waveshare
IMX219-83 al frente, **sin lidar**.

**Por qué importa:** la estéreo pasiva no ve paredes lisas y llega a ~4 m. Por
eso el perfil `mapper_imx219_stereo.yaml` y la recomendación de un telémetro
TF-Luna al frente.

**Dónde:** `CLAUDE.md` (sección Hardware), `docs/sensores.md`, `docs/dron-minimo.md`.

## 7. Plan SITL/HITL — fases A, B, C

**Fase A — paredes en esquinas.** Las paredes se cortan por tipo y se ignoran
las uniones en T. *Por qué:* una L salía como una sola pared irregular.

**Fase B — dron ideal en SITL.** Flujo óptico en vez de GPS y aviso en el panel
de qué fuente de posición usa el EKF. *Por qué:* en interiores no hay GPS; el
panel tiene que avisar si la posición es mala antes de despegar.

**Fase C — dron actual en Gazebo.** Estéreo simulada (`stereo_node`, SGBM con
OpenCV), texturas en las paredes, TF-Luna.
*Resultado:* estéreo sola mapea 14–27 % de la casa (todo lo lejano queda fuera de
4 m); con TF-Luna ~64 %. *Conclusión:* el TF-Luna vale la pena.
*Pendiente:* la vuelta al despegue falla ("sin progreso"), casos 16/17 en
Gazebo, medir la latencia del flujo óptico.

**Dónde:** `docs/plan-sitl-hitl.md`, `docs/gazebo.md` §5.

## 8. WSL2

**Qué:** el usuario agregó DDS por memoria compartida para Gazebo en WSL2; en
la revisión se cambiaron las esperas a un tope en segundos.

**Por qué:** en WSL2 el descubrimiento UDP no anda, y cada `ros2 topic list`
puede tardar 10 s, así que "90 intentos" eran 15 minutos.

## 9. Fase D — pruebas físicas por etapas (en curso)

**Qué:** `rmap hitl <etapa>` para probar el dron real de a poco:
`banco` → `a_mano` → `manual` → `hover` → `obstaculo` → `sala`. Cada etapa
revisa el dron antes (posición, RC, batería, enlace, sensores), limita lo que
la misión puede hacer y graba todo en `~/ros_map_pruebas/<fecha>_<etapa>/`.
`rmap replay <carpeta>` vuelve a pasar la grabación por el mapper.

**Por qué:** el primer vuelo real no puede ser "mapear la sala". Si algo falla
(montaje de la cámara al revés, posición que deriva), tiene que verse en el
banco o con el dron en la mano, no contra una pared. La grabación permite
arreglar el código en la compu y reprobar con los mismos datos.

**Piezas:**
- `uav_mission/hitl.py` (Python puro, con pruebas): la tabla de etapas, qué
  límites le pone cada una a la misión, `evaluate()` que juzga el chequeo
  previo, y el registro de etapas aprobadas.
- `hitl_check_node`: mide 5 s y escribe un JSON. No decide nada: así el criterio
  se prueba sin ROS.
- Misión: `waypoint_hold` (quedarse N s, para `hover`) y `allowed_missions`.
  Fuera de una etapa el dron real **sólo** puede mapear: el botón de waypoints
  (por defecto van a 15 m) en el dron real era un riesgo.
- Panel: botón "Empezar prueba", visible sólo en una etapa.
- `dron.launch.py`: argumentos `etapa`, `repetir`, `perfil`, `simulado`.
- Ensayo en la compu: `STACK=0 scripts/launch_sim_gazebo.sh` + `PX4_SITL=1 rmap hitl`.

**Por qué el chequeo acepta "sin posición" en tierra:** con flujo óptico PX4
recién fusiona al despegar. Si se exigiera posición en tierra, `hover` nunca
arrancaría con el dron real. Si en el aire no aparece, la misión aterriza sola.

**Bugs que encontró el ensayo (arreglados):**
- `mission_node`: cuando rechazaba una orden ("ya está corriendo"), el log
  cambiaba de severidad en el mismo renglón y rclpy lanzaba ValueError. El
  panel mostraba "error interno" en vez del motivo. Ahora `qa/nodos/run_inject.py`
  lo prueba (falla con el código viejo).
- `rmap drone`: guardaba el PID de `tee`, no el de `ros2 launch`, así que
  "cerrar" no le llegaba a la misión. Ahora usa `> >(tee ...)`.
- El parámetro `duration:=5` (entero) era rechazado por ROS: ahora acepta los dos.

## 10. Revisión de casos de falla (subagente)

**Qué:** revisión de qué pasa con el dron real en 16 casos (pared lisa, vidrio,
espejo, techo bajo, poca luz, personas...), con sondas que se corren sin ROS
(`qa/sondas_casos_falla.py`). Se hicieron sólo cambios de legibilidad
(constantes con nombre en `cloud.py`, `sectors.py`, `mapper_core.py`; un helper
`angle_diffs()` en `avoidance.py`), sin cambiar comportamiento (QA igual).

**Respuesta a "¿detecta una pared plana?":** con textura sí (y la clasifica
plana). **Lisa, con la estéreo sola, no: el dron choca** (QA 9g). Con TF-Luna
sí (QA 9h, despeje 1.03 m).

**Riesgos abiertos (no arreglados todavía, necesitan decisión):**
1. Nube vacía o pared lisa = camino libre con la estéreo sola. Propuesta:
   TF-Luna obligatorio con `sensor: estereo` y avisar si la estéreo queda ciega.
2. Espejos y vidrio borran paredes ya mapeadas.
3. Techo bajo (≤ 2.6 m) entra como obstáculo: bajar `max_height_above_drone`.
4. Deriva de posición sin aviso: mirar `eph`/`evh` de PX4.

**Dónde:** `docs/revision-casos-falla.md`, `docs/pruebas-fisicas.md` (sección
"Lo que todavía no está cubierto").

## 11. Arreglos de la revisión: TF-Luna obligatorio, techo, deriva

**Qué:**
1. **TF-Luna obligatorio con la estéreo.** `config/sala.yaml` tiene
   `dron.telemetro: tfluna | ninguno`. Con `estereo` + `ninguno` la misión del
   dron real no despega (`sala.autonomous_flight_problems`, revisado en
   `rmap drone`, en `rmap hitl` para las etapas que vuelan solas y en
   `dron.launch.py`). Perfil nuevo `mapper_tfluna.yaml` (`/tfluna/range`,
   libre sin eco hasta 2.5 m). El chequeo previo exige que el TF-Luna publique.
2. **Aviso de cámara ciega**: si el TF-Luna ve algo a menos de 4 m y la
   cámara no da puntos durante 3 s, el mapper lo avisa en el log
   (`camera_blind`). **Sólo avisa**, no cambia el vuelo.
3. **Techo bajo**: la grilla de la estéreo y de la RealSense mira hasta 0.5 m
   sobre el dron (antes 1.0 m). `sala.techo` (opcional) valida la altura y
   limita `safety.max_altitude` a techo − 0.6 m.
4. **Deriva de posición**: si PX4 estima más de 1 m de error (`eph`), la
   misión frena y a los 2 s aterriza (`nav.max_position_error`). No cuenta
   durante el despegue.

**Por qué:** la revisión de casos de falla (entrada 10).

**Lo que se probó y NO funcionó (no repetir):**
- Tratar la cámara ciega como sensor ciego (que la misión frene): en 9h (sala
  de paredes lisas con TF-Luna) el dron pasó a **0.49 m** de la pared en vez de
  1.05 m. Con 3 s de espera, igual. El TF-Luna ya frena lo de adelante, y la
  regla le sacaba datos a la evasión. Por eso quedó como aviso.
- Techo de la grilla a 0.7 m: vuelve el choque de 9g y 9j cae a 40 %. A 0.5 m
  es mejor en casi todo.

**Resultado (QA):** 65/72 sin falla y **0 choques** (antes 66/72 con el choque
de 9g). 9g ya no choca, 9j sube de 41 % a 77 %, 9h igual (1.05 m). Empeoran
9f (estéreo sola, 41 % → 21 %; ya no puede volar sola) y 9i (87.8 % → 84.6 %,
justo bajo el mínimo de 85 %).

**Sigue sin cubrir:** vidrio y espejos, personas, pared a menos de 0.5 m (frena
pero no se aleja).

**Dónde:** `sala.py`, `mapper_core.py` (`_camera_blind`), `mission_core.py`
(`_position_imprecise`), `mapper_tfluna.yaml`, `docs/pruebas-fisicas.md`,
`docs/revision-casos-falla.md`.

## 12. Todo en SITL (Gazebo) con el dron de hoy: tres errores

**Qué:**
1. **La cámara en marco óptico "miraba" 90° a la derecha**
   (`SensorMount.heading_offset`, `geometry.py`). El mapper daba por visto y
   por libre el costado; la misión, sin ver adelante, iba a 0.1 m/s o giraba
   sin fin. Afectaba a la estéreo y a la RealSense (también en el dron real).
   Por eso la estéreo mapeaba 14–64 % en Gazebo y la cámara del `ideal` (FLU) 84 %.
2. **Dentro del margen de un obstáculo no giraba a buscar salida**
   (`avoidance.py`): a 0.61 m de la caja todo quedaba tapado y el dron se
   quedaba quieto; no volvía al despegue. Ahora gira si hay sectores sin ver.
3. **Progreso**: cuenta acercarse en línea recta O por el camino del A*
   (`mission_core._made_progress`). Sólo la recta: rodear para entrar por la
   puerta parecía no avanzar. Sólo el camino: la U de QA 9e parecía retroceso.
4. `config/sala.yaml`: `simulacion.dron` pasa a `actual_tfluna` (el dron que se
   va a volar). `PROBAR.md`: los pasos para probarlo uno mismo.

**Por qué:** el usuario quiere que todo funcione en SITL (Gazebo, sin Unreal)
antes de volar.

**Lección:** las pruebas offline usan nubes en FLU; nada probaba el marco
óptico. El caso nuevo en `test_mapping.py` lo cubre.

**Resultado:** unitarias + lazo cerrado OK; QA 65/72, 0 choques (igual).
Gazebo casa 15 con `actual_tfluna`: **completo, 83 %**, vuelve y aterriza en el
despegue (antes 14–64 % y aterrizaba lejos).

**Dónde:** `geometry.py`, `avoidance.py`, `mission_core.py`, `planner.py`
(`path_remaining_length`), `PROBAR.md`.

## 13. Revisión del push de optimización (carriles, GPU, 5 Hz) + Ctrl-C sin LAND

**Qué se revisó:** los commits `e29b808` y `b13e5d5` (detalle y mediciones en
[optimizacion-2026-12.md](optimizacion-2026-12.md)): Gazebo en la GPU en WSL2,
cámaras de la estéreo a 5 Hz, `guard.lane()`/`spin_lanes()` en vez de
`MultiThreadedExecutor`, panel sin `vehicle_attitude`, `scripts/stop_sim.sh` que cierra
un `mission_node` colgado. Están bien: pruebas OK y, con ROS 2 real (Jazzy),
los carriles aparecen como nodos (`mission_node_control`, `_plan`,
`mapper_node_pesado`, `_sensores`), los servicios responden y la misión vuela.

**Error encontrado (ya estaba ANTES del push):** con Ctrl-C en vuelo el
`mission_node` no mandaba el LAND: rclpy apaga su contexto al recibir la señal
y `land_on_shutdown()` fallaba con "publisher's context is invalid". El dron
quedaba armado, en manos del failsafe de PX4 (puede ser un RTL).
**Arreglo:** `rclpy.init(..., signal_handler_options=SignalHandlerOptions.NO)` y
Ctrl-C / SIGTERM se convierten en `KeyboardInterrupt`; `spin_lanes` gira con
`spin_once(0.1 s)` para atender la señal enseguida. Probado con ROS real: Ctrl-C
al nodo → el PX4 falso recibe "LAND"; Ctrl-C al launch → LAND enviado y cierre
limpio. El ROS falso de `qa/` no lo puede probar (no tiene contexto).

**Detalles menores:** un carril no recibe los `remappings=` del launch (anotado
en `guard.lane` y CLAUDE.md); espacio en `stereo_node`.

**Dónde:** `mission_node.py` (`main`), `guard.py` (`spin_lanes`, `lane`).

## 14. Ruta sobre un mapa ya escaneado

**Qué:**
1. **Guardar para recargar**: `save_map_bundle` agrega `<nombre>_grid.npz`
   (grilla sin pérdidas, `top`, lado de observación, despegue `home_ned`).
2. **Cargar** (`prior_map.py`, `/map/load`, `sala.mapa_previo`): sólo en
   tierra; el mapa se ancla al despegue de hoy y se siembra en la grilla como
   evidencia previa (ocupado 1.5, libre −0.2), así lo vivo lo corrige.
3. **Concordancia** (`/map/prior`): fracción de impactos junto a una pared del
   mapa + corrimiento estimado por correlación (FFT, ±2.5 m, ±20°).
4. **Misión `ruta`** (`/mission/route`, `SetRoute`): validada en tierra
   (`planner.validate_route`, A* por tramo, motivos en `ROUTE_REJECTIONS`);
   después del giro de 360° aterriza si el mapa no coincide (concordancia
   < 0.6, corrimiento > 0.5 m o > 5°). Reglas en `validate_params`.
5. **Panel**: lista de mapas, "Cargar mapa", clic para marcar puntos,
   "Revisar ruta" (dibuja el camino A*) y "Volar ruta". POST con JSON validado.
6. `rmap`: `mapear` (siempre despega y mapea), `mapas` (lista) y `ruta <mapa>`
   (arranca con el mapa cargado y el dron esperando); no tocan `config/sala.yaml`.
   Dos mapas de prueba en `~/ros_map_mapas` (casa 15 y casa 16, dron lidar, 86 %).
7. Escenario `18_casa_obstaculos_movidos` (16 con una caja en el camino) y su
   mundo Gazebo. Dron real: `allowed_missions: mapeo,ruta`.

**Por qué:** el usuario pidió que, con un mapa escaneado, el dron sepa dónde
está sin chocar y siga una ruta. Ubicación elegida: mismo despegue y rumbo
(sin relocalización); ruta por clics; pruebas offline + ROS + Gazebo.

**Lecciones:**
- La concordancia sola no ve un mapa corrido: en una sala cuadrada, 1.5 m
  daba 69 %. Hizo falta estimar el corrimiento.
- La correlación con una máscara de "cerca de pared" tiene meseta: el rumbo
  salía 5° en vez de 8°. Con pesos por anillo (1, 0.5, 0.25) es exacto.
- Una caja en el punto ciego del lidar deja su esquina "libre" en el mapa:
  R2 pasa a 0.49 m (sin mapa, 0.59). Documentado como límite.
- `/map/load` vacío (descargar) en el aire borraba el mapa: ahora sólo en tierra.

**Resultado:** unitarias 94 + 109 + 13 OK; robustez OK (con basura en los
servicios nuevos); `rmap test` completo: 32 OK (R1–R4 incluidas); QA
65/72, 0 choques (igual que antes); `colcon build` OK en Jazzy. ROS real
(`fake_sim`): ruta completa, DONE. **Gazebo + PX4 SITL** (dron lidar, casa 16,
PX4 reiniciado entre mapeo y vuelo): mapa cargado con 99.6 % de concordancia,
ruta de 4 puntos volada hasta DONE. Con el dron puesto 0.8 m corrido: 71 % de
concordancia (pasaría solo), corrimiento 0.75 m detectado, aterrizó sin volar
la ruta. Falta: la misma prueba con la estéreo.

**Dónde:** `uav_wall_mapping/{prior_map,occupancy,mapper_core,export,mapper_node}.py`,
`uav_mission/{planner,mission_core,mission_node,sala}.py`,
`uav_map_msgs/{msg/PriorMapStatus.msg,srv/LoadMap.srv,srv/SetRoute.srv}`,
`uav_dashboard/{dashboard_core,dashboard_node}.py` + `web/index.html`,
`uav_sim/closed_loop.py`, `qa/nodos/{fakeros,run_inject}.py`, docs/mapa-y-ruta.md.

## 15. Revisión de los cálculos de distancia (estéreo + TF-Luna, mismos sensores)

**Qué:** se revisaron a mano la geometría (cuaterniones, montajes FLU/óptico →
FRD), z = fB/d, el frenado `v·t + v²/2a` y su inversa, el agrandado del VFH,
el corredor de avance y el trazado de rayos en la grilla: están bien. Se
arregló lo que fallaba en la estéreo y en el dron real, sin cambiar sensores:
1. `stereo_node` descarta pares con desfase > 0.25 px/(f·|ω|) (giro de
   `/fmu/out/vehicle_odometry`) y lo avisa en el log (`stereo.max_pair_skew`).
2. `stereo_node` rellena las imágenes a la izquierda antes de SGBM
   (`pad_left`/`crop_left`/`drop_padded_matches`): la franja de 96 columnas
   (≈ 9° a la izquierda) vuelve a dar puntos para z > 1 m.
3. `mapper_imx219_stereo.yaml`: `sensor_timeout` 0.6 (como en Gazebo) y la
   cámara izquierda en y = −0.03.
4. Driver `tfluna_node` (+ `tfluna.py`, puro) para la Jetson, lanzado por
   `dron.launch.py`; `dron.puerto_telemetro` en `sala.yaml`.
5. TF-Luna simulado con σ 3 cm (hoja de datos: ±6 cm).
6. `MapperConfig.px4_obstacle_output`: con salida a PX4, `sector_bins` = 72.

**Por qué:** con 0.8 rad/s y 5 ms de desfase entre cámaras el error es ~1 m a
4 m, y Gazebo no lo muestra. La franja izquierda sin puntos se marcaba como
vista y libre. `mapper_tfluna.yaml` esperaba `/tfluna/range` pero nada lo
publicaba.

**Pendiente (no hecho):** planitud sólo con puntos a < 3 m para la estéreo
(σz a 4 m = 15 cm > `flat_max_rms` 0.10); rumbo real del punto más cercano
por sector (error lateral 0.044·d); medir en el banco si el mapper aguanta
el TF-Luna a 100 Hz.

**Resultado:** unitarias 104 + 110 + 13 OK; robustez OK; `TODOS=1`: 41/42,
falla `18_casa_obstaculos_movidos` (choque, 0.41 m), que falla igual en el
commit anterior sin estos cambios.

**Dónde:** `uav_wall_mapping/{stereo,stereo_node,tfluna,tfluna_node,mapper_core,mapper_node,sectors}.py`,
`config/mapper_imx219_stereo.yaml`, `uav_sim/gazebo/models/x500_{estereo,ideal}/model.sdf`,
`uav_sim/launch/dron.launch.py`, `uav_mission/sala.py`, `config/sala.yaml`,
docs/sensores.md §5.1–5.2.

## 16. Carpetas ordenadas y comando `rmap`

**Qué:** `sala.sh` pasa a llamarse **`rmap`** (Room MAPper) y es el único
comando en la raíz. Los demás scripts (`launch_sim_gazebo`, `launch_fake_sim`,
`stop_sim`, `run_tests`, `setup_workspace`) van a `scripts/`. Comandos nuevos:
`rmap view [mapa] [png|svg]` (abre la imagen del último mapa o de uno),
`rmap open`, `rmap build`, `rmap test [quick|robust|all]`,
`rmap install` (enlace en ~/.local/bin + autocompletado con Tab) y
`rmap help`. Índice de documentos en `docs/README.md`; árbol nuevo en el README.

**Por qué:** el usuario pidió ordenar las carpetas y tener comandos fáciles
para usarlo (por ejemplo ver los mapas) con un nombre corto.

**Decisión:** los documentos de `docs/` NO se movieron a subcarpetas: el código
los cita por ruta en 35 lugares y los enlaces relativos entre ellos se
rompían. Se agregó el índice en su lugar. Todas las menciones a `./sala.sh`,
`run_tests.sh` y los scripts movidos (código, panel, mensajes de `hitl.py`,
docs) se actualizaron a `rmap …` y `scripts/…`.

**Dónde:** `rmap`, `scripts/`, README.md, docs/README.md, CLAUDE.md.

**Actualización (mismo día):** a pedido del usuario, los subcomandos pasan al
inglés (más cortos y habituales en una CLI): `sim`, `map`, `route`, `fake`,
`scenarios`, `stop`, `maps`, `view`, `open`, `drone`, `hitl`, `replay`,
`check`, `build`, `test [quick|robust|all]`, `cert`, `install`, `help`. Los
nombres en español (y `sitl`/`gazebo`) siguen andando como alias ocultos
(`ALIAS` y `TEST_ALIAS` en `rmap`): no salen en la ayuda ni en el
autocompletado. La ayuda, los mensajes, `sala.yaml` y las etapas de `hitl`
quedan en español.

## 17. Modelo de Gazebo del dron del laboratorio (`dron_lab`)

**Qué:** el dron que armamos (quad X de 6 kg, motores de 4 kg de empuje,
hélices de 17", tren de patines, estéreo IMX219-83 al frente) está en Gazebo:
`rmap sim` con `simulacion.dron: lab` o `lab_tfluna` (`SENSOR=lab_tfluna` en
`scripts/launch_sim_gazebo.sh`). El modelo sale de una ficha de medidas
(`src/uav_sim/drones/dron_lab.yaml`) con `python3 -m uav_sim.drone_model`, que
genera el `.sdf`, el airframe de PX4 (4050) y el montaje de sensores del
mapper (`mapper_gazebo_lab.yaml`).

**Por qué:** el usuario quería ver el dron del lab en Gazebo (pasó fotos, la masa
y el empuje). Escrito a mano, la inercia, los parámetros de PX4 y el montaje
del mapper se desincronizan al cambiar una medida; con la ficha, una sola
fuente y `test_drone_model.py` exige que lo generado esté al día.

**Decisiones:** origen del modelo en el piso (PX4 lo hace aparecer en z = 0; con
el base_link ahí arrancaba enterrado) y `EKF2_EV_POS_Z` = altura del
base_link. Airframe con número propio: al cambiar de dron PX4 resetea los
parámetros y no arrastra los del x500 (`parameters.bson`). Ganancias del x500
sin tocar (autoridad parecida). Medidas estimadas de las fotos, marcadas MEDIR.
ROS rechaza una lista de parámetros que mezcla `0` y `0.17`: el generador
escribe siempre decimales (`ros_doubles`). Los datos de `setup.py` se copian
aunque se compile con `--symlink-install`: después de regenerar hay que
correr `rmap build`.

**Resultado:** caso 15 con `lab_tfluna`: 89 % completo en ~210 s, sin choques. La
vuelta al despegue falla como con `x500_estereo`. El tamaño real (radio
~0.67 m) no se probó todavía: `sala.yaml` sigue en 0.45.

**Dónde:** `uav_sim/drone_model.py`, `drones/dron_lab.yaml`,
`gazebo/models/dron_lab/`, `gazebo/airframes/`, `test_drone_model.py`,
`sala.py` (`SIM_FLOW`, perfiles `lab*`), `gazebo.launch.py` (`_flow_sensors`),
`scripts/launch_sim_gazebo.sh`, docs/gazebo.md §5.3.

**Cambio (2026-12-17): el dron del lab pasa a `extras/dron_lab/`.**
- **Qué:** la ficha, el generador, la prueba, el modelo, el airframe y el
  montaje del mapper se mudaron a `extras/dron_lab/`, junto con dos scripts:
  `sim.sh` (corre `rmap sim`/`map` con este dron) y `ver_modelo.sh` (lo
  muestra solo en Gazebo, sin PX4). Salieron del stack los perfiles
  `lab`/`lab_tfluna` (`sala.py`, `gazebo.launch.py`, `setup.py`, `sala.yaml`) y
  `rmap model`. Quedan variables genéricas para un dron de afuera: `EXTRA_DIR`,
  `EXTRA_MODEL`, `EXTRA_AIRFRAME` y `EXTRA_MAPPER` en
  `scripts/launch_sim_gazebo.sh`, y `mapper_extra:=` en `gazebo.launch.py`.
  `sim.sh` usa una copia de `sala.yaml` con `actual_tfluna`, visión y el
  `radio_dron` de la ficha (0.67).
- **Por qué:** pedido del usuario: la simulación de siempre (x500) queda como
  estaba y el dron del lab es aparte.
- **Ojo:** editar `rmap` desde Windows le saca el bit de ejecución
  (`chmod +x rmap`).

**Agregado (2026-12-17): elegir el escenario desde rmap.**
- `rmap scenario <nombre|número>` lo guarda en sala.yaml. Sólo cambia el
  valor; el comentario de la línea queda. Sin argumento dice cuál está elegido.
- `rmap sim <escenario>` lo usa sólo en esa corrida, como ya hacía `rmap map`.
- `rmap scenarios` marca el elegido con ▶.
- Vale el número solo (`16`; `6` = 06_habitacion) porque los nombres son largos.

**Agregado (2026-12-17): el último mapa escaneado queda elegido.**
- En el panel, la lista "Cargar mapa" marca el primero (el más nuevo) con
  "último mapa escaneado" y lo deja elegido. Si se elige otro a mano, se
  respeta al recargar la lista. Después de "Guardar mapa", pasa al recién
  guardado.
- `rmap route` sin nombre (o `last`) usa el último mapa.
- Sin escenario pedido, `rmap route` toma el del nombre del mapa
  (`<escenario>_<fecha>_<hora>`). Así no se vuela el plano de una casa dentro
  de otra.
- `rmap maps` marca el último con ▶.

## 18. Sitios cerrados: la misión no vuela con GPS (`nav.indoor`)

**Qué:** el mapeo y la ruta se van a usar adentro. Con `nav.indoor` (true por
defecto), la misión lee `/fmu/out/estimator_status_flags`:
- **Antes de despegar**, mapeo, ruta y waypoints se rechazan si el EKF usa GPS,
  solo o mezclado. Se acepta visión, flujo óptico o "nada todavía" en tierra
  (el flujo entra al despegar).
- **En vuelo**, quedarse sin visión ni flujo (sólo GPS o a ciegas por
  inercia) cuenta como posición perdida: frena y, pasados
  `nav.pose_loss_land_after`, aterriza. No cuenta en el despegue.

Sin banderas (simulación sin PX4) no se juzga. Gazebo con `posicion: gps`
pone `nav.indoor` en false. El panel marca GPS mezclado como aviso, igual
que la misión (antes lo daba por bueno).

**Por qué:** pedido del usuario: el dron vuela en sitios cerrados. Adentro el
GPS rebota, salta metros y tuerce el plano. Hasta ahora el panel y `hitl`
avisaban, pero la misión despegaba igual.

**Dónde:** `mission_core.py` (`nav.indoor`, `update_position_source`,
`_indoor_start_problem`, `_indoor_position_lost`), `mission_node.py`,
`test_hardening.py` (6 pruebas), `dashboard_core.position_source`,
`gazebo.launch.py`, `qa/nodos/fakeros.py`.

**Cambio (2026-12-17): `sala.cerrado` en sala.yaml.** La regla de sitio
cerrado es una opción del usuario: `sala.cerrado: true` (por defecto) la
activa como `nav.indoor`; con `false` (al aire libre) el GPS se permite.

**Agregado (2026-12-17): "último mapa escaneado" visible en el panel.**
- La sección "Mapa guardado y ruta" muestra siempre el último mapa: nombre,
  fecha legible y conteo de paredes.
- La lista de mapas se refresca cada 10 s. Al terminar un mapeo el mapa se
  guarda solo, sin "Guardar mapa", y antes no aparecía hasta recargar la
  página.
- Mientras la lista está abierta no se refresca, para no cambiar lo que se
  está eligiendo.

**Arreglo (2026-12-17): install/ con copias viejas.**
- **Qué pasó:** `rmap sim` decía "clave desconocida: sala.cerrado", aunque
  `rmap check` daba OK.
- **Causa:** un setuptools 81 instalado con `pip --user` (en ~/.local) tapa
  al de Ubuntu (68). Con él, colcon `--symlink-install` COPIA los paquetes
  Python en vez de enlazarlos, así que `install/` quedaba viejo después de
  cada cambio. `rmap check` lee `src/`; `rmap sim` carga `install/`.
- **Arreglo:** `rmap build` compila con `PYTHONNOUSERSITE=1`. Ahora `install/`
  enlaza a `src/` (egg-link) y los cambios de Python valen sin recompilar.
  Los datos (yaml, html, modelos) se siguen copiando: para ésos sí hay que
  correr `rmap build`.

**Arreglo (2026-12-17): la ventana de Gazebo tumbaba la simulación.**
- **Qué pasó:** a veces en WSLg la ventana no consigue su contexto OpenGL
  con d3d12 ("glx: failed to create drisw screen"). Qt abortaba, y como
  servidor y ventana iban en el mismo `gz sim`, se caía todo: no arrancaban
  ni PX4 ni la misión.
- **Arreglo:** el servidor arranca siempre solo, en la GPU y sin ventana
  (`gz sim -s --headless-rendering`). La ventana va aparte (`gz sim -g`):
  primero con la GPU y, si se cae en los primeros 10 s, se reabre por
  software. Una ventana caída ya no frena la simulación.
- **Medido:** con ventana en la GPU, la misión mapea a 0.86x del tiempo
  real. `report_render` busca el servidor como `gz sim -s`.

**Arreglo (2026-12-17): la ruta no volaba después de mapear en la misma sesión.**
- **Qué pasó:** en Gazebo (caso 18) se mapeó, se cargó ese mapa en el panel
  y se pidió una ruta. El dron despegaba, giraba y aterrizaba: "el mapa no
  coincide: sólo 1 % de lo visto cae sobre una pared del mapa".
- **Causas:**
  1. El dron vuelve del mapeo y aterriza a 0.3-0.6 m de la marca. El mapa se
     anclaba donde estaba el dron, así que quedaba corrido eso.
  2. La ruta volaba a `route.altitude` de mission.yaml (2.5 m), no a la del
     mapeo (1.6 m). `sala.py` y el escenario sólo pasaban la altura al mapeo.
- **Arreglo:**
  - El mapper anota los mapas que guarda (`remember_saved`). Si se carga uno
    de esta misma sesión, con el mismo despegue, el marco del EKF es el mismo:
    se ancla en el despegue del mapeo, no donde quedó el dron.
  - `PriorMapStatus` trae `loaded_n/e`, dónde estaba el dron al cargarlo. La
    misión mide desde ahí si el dron se movió, no desde el ancla.
  - `route.altitude` = `sala.altura` (o la altura del escenario).
- **Dónde:** `mapper_core.load_prior`/`_same_session`, `mapper_node._srv_save`,
  `PriorMapStatus.msg`, `mission_core._prior_ready`, `sala.mission_params`,
  `scenario.mission_overrides`, `launch/_common.with_sala`. Pruebas en
  `test_prior_map.py`, `test_route_mission.py` y `test_sala.py`.
- **Después (mismo día):** tras volar una ruta, el dron aterriza a ~0.5 m de
  donde se cargó el mapa y la ruta siguiente pedía "volver a cargarlo". Un
  mapa ya confirmado en vuelo (misma carga: nombre + ancla) no lo pide más.
  El giro con chequeo de concordancia se sigue haciendo en cada vuelo
  (`mission_core._confirmed_prior`).
- **Y además:** con esa misma carga ya confirmada, la ruta tampoco repite el
  giro de 360° del despegue: sale directo al primer punto. El usuario lo veía
  "re-escanear" en cada vuelo. El primer vuelo con un mapa recién cargado
  sigue girando.

**Arreglo (2026-12-18): paredes mal clasificadas con la estéreo (caso 18, `actual_tfluna`).**
- **Qué pasó:** en el panel el mapa tenía buena cobertura, pero las paredes
  salían casi todas naranjas (irregulares), con trazos que cruzaban los
  rincones y una "pared" entre la mesa baja y la columna fina. Las 4
  corridas guardadas del 17-12 daban 4-8 planas y 9-14 irregulares
  (el caso pide ≥ 6 y ≤ 3).
- **Causas** (reproducidas sin ROS re-extrayendo de `_grid.npz` + `_cloud.ply`):
  1. `flat_max_bow` 0.06 era el del lidar. Paredes rectas con poca
     dispersión fallaban por flecha de ruido (muro sur 4.3 m: rms 0.025,
     flecha 0.078).
  2. Las aristas irregulares consecutivas formaban una sola pared, sin cortar
     en las esquinas: polilíneas de 20-30 m que daban la vuelta a 3 lados.
  3. SGBM deja puntos "voladores" en el borde de un objeto delante de su
     fondo: 3-9 celdas fantasma detrás de la columna fina la unían con la mesa.
- **Arreglo:**
  - Perfiles estéreo: `flat_max_bow` 0.10 y `corner_angle_deg` 40.
  - `walls.corner_pieces`: corta una irregular donde gira más de
    `corner_angle_deg` entre dos tramos ≥ 2 m. Lo reagrupado que queda recto
    y pasa la prueba vuelve a ser plano. Default 50° (con 40° el caso 16
    offline separa el macetero de los escombros y pasa el máximo de
    irregulares).
  - `stereo.drop_depth_edges`: `stereo_node` descarta los píxeles con un
    salto de disparidad > 15 % contra un vecino. `stereo_image_proc` (dron
    real) no lo hace: anotado en `mapper_imx219_stereo.yaml`.
- **Medido** (re-extracción de los 4 mapas guardados): 7-11 planas, y
  perímetro y tabiques planos casi completos. Sigue una irregular de 10 m en
  una corrida (pared norte, flecha real 0.16 m a 4 m de la cámara). La
  "pared" mesa-columna sólo se va con una corrida nueva en Gazebo (falta probarlo).
- **Pruebas:** `rmap test all`: todo OK salvo `18_casa_obstaculos_movidos`
  offline, que choca (0.41 m). El choque YA estaba en el commit f8879e6:
  mismo recorrido con y sin este cambio. Arreglado en la entrada siguiente.
- **Dónde:** `walls.py` (`corner_pieces`, `_split_corners`, `_piece_wall`,
  `_postprocess`), `stereo.py`/`stereo_node.py`, `mapper_core.problems`
  (`CORNER_ANGLE_RANGE`), `mapper_node.WALL_PARAMS`, `mapper_gazebo_stereo.yaml`,
  `mapper_imx219_stereo.yaml`. Pruebas en `test_walls.py` (3),
  `test_stereo.py` (2) y `test_hardening.py`.

**Arreglo (2026-12-18): choque del caso 18 offline (`pass_over_margin` 0.15 -> 0.05).**
- **Qué pasó:** `18_casa_obstaculos_movidos` chocaba (despeje 0.41 m) desde
  que se agregó el caso, con cualquier semilla. El dron, a 1.6 m, rozaba la
  esquina de la caja movida (1.2 m de alto): a 0.07 m en planta y 0.4 m por
  encima de la tapa. En NAVIGATE el setpoint caía sobre esa esquina.
- **Causa:** la caja estaba casi toda "libre" en la grilla. El lidar
  (−7°..+52°) ve sus caras sólo desde lejos, y lo más alto que registra
  (`top`) queda hasta ~0.2 m bajo la tapa real, porque hay ~0.2 m entre dos
  canales a 3 m. Al acercarse, los rayos la cruzan rozando la tapa real. Con
  `pass_over_margin` 0.15 sólo se protegían las celdas que el rayo pasaba
  0.15 m por encima de ese `top` bajo. Las demás se vaciaban: se borraron
  trozos de la cara sur, y la cara este no se vio nunca.
- **Arreglo:** `pass_over_margin` 0.05 (`occupancy.py`, `MapperConfig`,
  `map.pass_over_margin` en `mapper_node`). Un rayo a la altura de lo visto
  sigue vaciando la celda, así que un objeto que se fue no queda de fantasma.
- **Medido:**
  - Caso 18, 5 semillas: con 0.15, 5 choques (0.41-0.43 m); con 0.05,
    0 choques (0.57-0.68 m).
  - Caso 16: sigue DONE (despeje 0.83 -> 0.66 m).
  - `rmap test all`: 42/42 OK. Robustez OK.
  - QA: 65/72, los mismos veredictos y despejes que antes (7a-7d incluidos).
- **Dónde:** `occupancy.py`, `mapper_core.py`, `mapper_node.py`. Prueba
  nueva en `test_mapping.py` (cara vista a 1.05 m, rayos a 1.15 m: con 0.05
  queda, con 0.15 se borra). Docs: CLAUDE.md y
  docs/evasion-entornos-reales.md.

**Nuevo (2026-12-18): `rmap demo` (video del mapeo) e informe del MVP.**
- **Qué:** `rmap demo [escenario] [--gif] [--sensor estereo|estereo_tfluna]`
  graba la simulación offline en MP4 (y GIF): mapa que se arma, paredes por
  tipo, geometría real tenue (las paredes lisas en rosa), dron con su campo de
  visión, camino del A* y una franja con estado, cobertura, paredes y
  despeje. Cierra con 3 s de resumen. Informe para presentar el proyecto:
  `docs/informe-mvp.md`, con los videos en `docs/img/demo/`.
- **Por qué:** el MVP está completo en simulación pero sin vuelo real. Hacía
  falta mostrarlo (laboratorio, profesor) con algo reproducible: la
  simulación es determinista, el mismo comando da el mismo video.
- **Cómo:** `closed_loop.run(on_frame=...)` llama a un observador en cada paso
  con un `SimFrame`. Si falla, se apaga y queda en el log: la corrida da
  idéntico resultado con y sin video (probado, también con la estéreo).
  `demo_video.FrameRenderer` arma la figura de matplotlib una vez y sólo
  cambia los datos. `FfmpegSink` manda los cuadros por un pipe a ffmpeg.
  Sólo para la PC: la Jetson no lo importa.
- **Hallazgo:** con `closed_loop` (sin los puntos perdidos al azar de QA) la
  estéreo sola en `17_sala_pared_lisa` CHOCA contra la pared lisa (despeje
  0.00 m, 80 %). Con TF-Luna, 0.96 m y 95 %. QA 9g, con 30 % de puntos
  perdidos, da 0.54 m. El video lo muestra; es el motivo de
  `sala.autonomous_flight_problems`.
- **Dónde:** `uav_sim/demo_video.py`, `closed_loop.py` (`SimFrame`,
  `_call_frame_hook`), `rmap` (`demo`), `test/test_demo_video.py`,
  `docs/informe-mvp.md`, `docs/README.md`.

**Nuevo (2026-12-18): rama `main`, panel sin token y `rmap panel`.**
- **Qué:** las dos ramas (`claude/ros2-...-taoqhe` y `ccr-88dfc3da-9dyrez`)
  quedan en `main`, que pasa a ser la por defecto. El panel ya no pide token.
  `rmap panel [orden]` manda desde la terminal las mismas órdenes que los
  botones y muestra el estado. Guía corta: `docs/panel.md`.
- **Por qué:** pedido del usuario. El token cambiaba en cada arranque y sólo
  salía en el log: en las pruebas entorpecía más de lo que protegía. Queda
  `X-Panel: 1` (una página ajena no puede mandar órdenes) y, para el vuelo
  real, red propia o `host: 127.0.0.1` + túnel SSH.
- **Cómo:** `panel_cli.py` habla HTTP(S) con el panel como la página (stdlib,
  sin ROS, certificado autofirmado sin verificar); órdenes de
  `dashboard_core.COMMANDS`, las que llevan argumentos en `ORDER_ARGS`.
  Un `panel.token` en un `sala.yaml` viejo sólo avisa (`sala.OBSOLETE_KEYS`).
- **Dónde:** `uav_dashboard/dashboard_core.py`, `dashboard_node.py`,
  `panel_cli.py`, `web/index.html`, `config/dashboard.yaml`,
  `launch/dashboard.launch.py`, `uav_mission/sala.py`, `config/sala.yaml`,
  `rmap` (`panel`), `test_dashboard.py`, `test_sala.py`, `docs/panel.md`.

**Arreglo (2026-12-18): `rmap sim` con Jazzy y detalles del panel.**
- **Qué:** `rmap`, `launch_sim_gazebo.sh` y `launch_fake_sim.sh` buscan el ROS
  instalado (`ROS_DISTRO`, después humble, después jazzy). El botón del mapa
  "Seguir" pasa a "Seguir dron". `rmap panel` ya no muestra "-0.0 m" ni
  "Posición: posición: ...".
- **Por qué:** en Ubuntu 24.04 sólo está Jazzy. `rmap sim` fallaba con
  "ros2: command not found" si no venía de una terminal que lo cargara en
  `.bashrc`. Además había dos botones "Seguir" (vista y reanudar misión).
- **Probado:** `rmap sim` (caso 18, `actual_tfluna`), "Mapear sala" con
  `rmap panel map`: DONE, 86 %, 9 planas / 9 irregulares, vuelve y aterriza.
- **Dónde:** `rmap`, `scripts/launch_sim_gazebo.sh`, `scripts/launch_fake_sim.sh`,
  `uav_dashboard/panel_cli.py`, `web/index.html`.
