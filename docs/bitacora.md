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

**Hecho hasta ahora:**
- Misión: `waypoint_hold` (quedarse N s en cada waypoint, para `hover`) y
  `allowed_missions` (qué misiones permite la etapa: así en `hover` el botón
  "mapear" no hace nada).
