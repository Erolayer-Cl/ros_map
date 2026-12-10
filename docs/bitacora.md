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
