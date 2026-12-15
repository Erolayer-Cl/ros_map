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
mensajes. Así se prueba todo en segundos sin ROS ni PX4 (`./run_tests.sh rapido`)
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

## 5. Uso simple: `config/sala.yaml` + `./sala.sh`

**Qué:** un solo archivo de configuración y un solo comando
(`./sala.sh sitl|falso|dron|parar|revisar`).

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

**Qué:** `./sala.sh hitl <etapa>` para probar el dron real de a poco:
`banco` → `a_mano` → `manual` → `hover` → `obstaculo` → `sala`. Cada etapa
revisa el dron antes (posición, RC, batería, enlace, sensores), limita lo que
la misión puede hacer y graba todo en `~/ros_map_pruebas/<fecha>_<etapa>/`.
`./sala.sh repetir <carpeta>` vuelve a pasar la grabación por el mapper.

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
- Ensayo en la compu: `STACK=0 ./launch_sim_gazebo.sh` + `PX4_SITL=1 ./sala.sh hitl`.

**Por qué el chequeo acepta "sin posición" en tierra:** con flujo óptico PX4
recién fusiona al despegar. Si se exigiera posición en tierra, `hover` nunca
arrancaría con el dron real. Si en el aire no aparece, la misión aterriza sola.

**Bugs que encontró el ensayo (arreglados):**
- `mission_node`: cuando rechazaba una orden ("ya está corriendo"), el log
  cambiaba de severidad en el mismo renglón y rclpy lanzaba ValueError. El
  panel mostraba "error interno" en vez del motivo. Ahora `qa/nodos/run_inject.py`
  lo prueba (falla con el código viejo).
- `sala.sh dron`: guardaba el PID de `tee`, no el de `ros2 launch`, así que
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
   `sala.sh dron`, en `sala.sh hitl` para las etapas que vuelan solas y en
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
`MultiThreadedExecutor`, panel sin `vehicle_attitude`, `stop_sim.sh` que cierra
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
6. `sala.sh`: `mapear` (siempre despega y mapea), `mapas` (lista) y `ruta <mapa>`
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
servicios nuevos); `./run_tests.sh` completo: 32 OK (R1–R4 incluidas); QA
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
