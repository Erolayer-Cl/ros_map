# Plan: arreglar los errores y dejar el sistema sencillo

Objetivo único del sistema: **el dron recorre y escanea una sala (o un lugar
cerrado), dibuja las paredes y se ve el mapa 2D en un panel web por HTTPS.**
Todo lo que no sirva a eso se saca del camino (a `extras/`) o se esconde detrás
de valores por defecto.

Estado de partida (2026-12, rama `ccr-88dfc3da-9dyrez`):

| Medida | Hoy |
|---|---|
| Python | ~11 400 líneas (mapper 3 900, misión 2 900, simulación 1 800, panel 600, QA 2 300) |
| Archivo más grande | `mission_core.py`, 1 500 líneas, 13 estados |
| Parámetros | ~140 (81 de misión, 57 del mapper) en 7 archivos de config |
| Scripts para lanzar | 4 (`launch_fake_sim`, `launch_sim_gazebo`, `launch_sim_unreal`, `stop_sim`) |
| Panel | HTTP sin cifrar, sin token por defecto y con órdenes habilitadas |
| Pruebas | 16 escenarios OK, QA 62/65 sin falla, 0 choques |

---

## 1. Errores a arreglar

Ordenados por cuánto afectan a "recorrer y escanear una sala".

| # | Error | Dónde se vio | Causa | Arreglo propuesto | Cómo se verifica |
|---|---|---|---|---|---|
| E1 | **El mapeo dice "completo" cuando en realidad se rindió.** Termina con "sin fronteras abiertas: el área quedó mapeada" aunque las fronteras que quedaban estaban en la lista negra (inalcanzables). | Caso 16 antes del paso lento: 65 % y "mapeada". | `_next_goal` no distingue "no hay fronteras" de "las que hay fallaron". | Contar las fronteras descartadas; si quedan, terminar con estado **INCOMPLETO** y el motivo ("3 zonas sin poder llegar"), marcarlas en el panel y reintentarlas una vez si el mapa cambió cerca. | Prueba unitaria con una frontera inalcanzable; el panel muestra "incompleto". |
| E2 | **Paredes unidas en una sola.** El perímetro sale como una pared irregular de 44 m; la caja y las cajas apiladas, una sola figura; la columna con el muro en L. | Gazebo, casos 15 y 16. | `walls.py` une celdas conectadas en una polilínea y la clasifica entera. | Cortar cada polilínea en las esquinas (cambio de rumbo > 30°) y donde cambia el tipo, y clasificar cada tramo por separado. Separar obstáculos que se tocan sólo en una esquina. | En el caso 15: 4 paredes del perímetro + 2 del tabique **planas** y los escombros **irregular**; el `esperado:` lo exige. |
| E3 | **Una pared lisa sale irregular** si tiene algo pegado (muro oeste + escombros). | Caso 15/16. | Igual que E2: un solo ajuste para todo el trazo. | Lo arregla E2 (cortar por tramos y ajustar el plano por cara). | Igual que E2. |
| E4 | **Mapa "conocido" fuera de la sala** (zona gris detrás de la pared norte en la captura del caso 16). | Gazebo, caso 16. | Los haces que suben pasan por encima de la pared de 3 m y los rayos "sin eco" tallan espacio afuera. | No tallar más allá del primer impacto del mismo rumbo y **recortar el mapa publicado al área de la misión**. | Celdas conocidas fuera del área = 0 en el caso 16. |
| E5 | **Panel por HTTP, sin token y con órdenes**: cualquiera en la red puede aterrizar el dron. | Config por defecto. | Pensado para la PC de simulación. | HTTPS (ver §3) y, si escucha fuera de `localhost` con órdenes habilitadas, **token obligatorio** (si no, sólo mirar). | Prueba: sin token → 401; `curl -k https://...` responde. |
| E6 | **Con GPS el plano sale todo irregular** (deriva 0.1–0.3 m). | Gazebo con `POSICION=gps`. | Física: el plano es tan bueno como la posición. | En simulación ya se usa visión. Para el dron real: **requisito** de posición en interiores (flujo óptico + telémetro o VIO). El panel avisa si la posición viene de GPS o no hay fuente de interiores. | Aviso visible en el panel. |
| E7 | Mapeo con cámara que da vueltas entre dos fronteras (QA 9c). | QA. | Frontera vista de lejos que nunca se "cierra". | Penalizar fronteras ya visitadas por distancia/tiempo; tope de tiempo por frontera. | QA 9c sin ciclo. |
| — | Límites conocidos que **no** se atacan ahora: puertas de 1.2 m (2a/2f), rastro de una caja que se movió lejos (7b). | QA. | Geometría (15 cm por lado) / evidencia ausente. | Documentar el ancho mínimo de paso (1.4 m) en el README. | — |

---

## 2. Dejarlo sencillo de modificar

La lógica en Python puro y los nodos como adaptadores **se mantienen**: es lo
que permite probar todo sin ROS. Lo que cambia es cuánto hay que leer para
tocar algo.

### 2.1 Un solo archivo de configuración corto

`config/sala.yaml` con lo que de verdad se cambia (~15 valores):

```yaml
sensor: camara          # camara | lidar   (elige montaje, campo de visión y ajustes)
altura_vuelo: 1.5       # m
area: [-2, -6, 16, 6]   # norte_min, este_min, norte_max, este_max (desde el despegue)
velocidad: 0.8          # m/s
radio_dron: 0.45        # m con hélices
margen: 0.35            # m de distancia a las paredes
panel:
  puerto: 8443
  https: true
  token: "cambiar-esto"
montaje_sensor: [0.10, 0.0, -0.05]   # adelante, derecha, abajo (m)
```

El resto de los ~140 parámetros pasa a `defaults.py` (uno por paquete), con
el porqué de cada uno al lado, y se pueden pisar igual que hoy. Los perfiles
por sensor (`lidar`, `camara`) reemplazan a los 5 `mapper_*.yaml`.

### 2.2 Partir el archivo grande

`mission_core.py` (1 500 líneas) en cuatro de menos de 400:

| Archivo | Qué tiene |
|---|---|
| `mission_core.py` | Máquina de estados y órdenes (start, pausa, volver, aterrizar) |
| `navigator.py` | Zanahoria, velocidad, rumbo, seguimiento del camino |
| `safety.py` | Failsafes (pose, sensor, seguimiento), geocerca, alturas, `validate_params` |
| `exploration.py` | Fronteras (ya existe) + elección y lista negra (hoy dentro del core) |

Estados de 13 a 9: `IDLE, DESPEGUE, ESCANEO, EXPLORAR, VOLVER, ATERRIZAR,
FIN, ESPERA, FALLA` (NAVIGATE/AVOID pasan a ser un dato, `esquivando`, y
ABORTED/PREEMPTED se vuelven el motivo de FIN). `walls.py` (800 líneas) se
parte en `segmentation.py` (cortar trazos, E2) y `classify.py`.

### 2.3 Un solo comando

`./sala.sh` reemplaza a los 4 scripts:

```sh
./sala.sh gazebo [escenario]   # Gazebo + PX4 SITL + panel
./sala.sh falso  [escenario]   # sin Gazebo (simulador propio con ROS)
./sala.sh dron                 # en la Jetson, con la Pixhawk
./sala.sh parar
```

### 2.4 Mover lo que no es "escanear una sala"

A `extras/` (sigue funcionando, pero fuera del camino): Unreal/AirSim
(`spawn_unreal`, `launch_sim_unreal.sh`, `airsim/`), la misión por waypoints
(**a confirmar**), los escenarios de pruebas al aire libre, y
`docs/investigacion/`.

### 2.5 Documentación en dos páginas

- `README.md`: instalar, `./sala.sh`, abrir el panel, qué esperar. Una página.
- `docs/como-modificar.md`: "quiero cambiar X → archivo Y, función Z, prueba W"
  (sensor nuevo, otra sala, más margen, otro color del panel, nueva orden...).

Los documentos actuales quedan como referencia.

---

## 3. Panel por HTTPS

- `dashboard_core` recibe `certfile`/`keyfile` y envuelve el socket con `ssl`
  (biblioteca estándar, sin dependencias nuevas).
- `./sala.sh certificado` crea un certificado autofirmado con `openssl` para la
  IP de la Jetson (válido 2 años). El navegador muestra un aviso la primera vez;
  se acepta o se instala el certificado en la notebook.
- Token obligatorio fuera de `localhost` con órdenes habilitadas (E5); la
  página lo pide una vez y lo guarda.
- Si en el laboratorio se quiere un certificado "de verdad" sin aviso: Caddy
  delante del panel (documentado, opcional).
- El mapa sigue siendo el mismo PNG + JSON. Se agrega un botón para descargar
  el plano final (PNG/SVG con cotas, que ya genera `export.py`).

---

## 4. Orden de trabajo

Cada fase termina con: `TODOS=1 ./run_tests.sh` OK, QA no peor que 62/65 con
0 choques, y un vuelo de los casos 15 y 16 en Gazebo (cobertura, paredes,
despeje mínimo anotados en la tabla de §5).

| Fase | Qué | Resultado visible |
|---|---|---|
| 0 | Fijar la línea base: métricas de 15 y 16 (offline y Gazebo) y QA en una tabla. | Se puede comparar cada cambio. |
| 1 | Errores que ve el usuario: E1 (incompleto honesto), E2/E3 (paredes por tramos), E4 (mapa recortado), E5 + HTTPS. | Plano correcto y panel seguro. |
| 2 | `sala.yaml` + `defaults.py` + perfiles por sensor; `./sala.sh`. | Se configura una sala cambiando 3-4 valores. |
| 3 | Partir `mission_core.py` y `walls.py`; bajar a 9 estados. Sin cambiar comportamiento: las métricas de la fase 0 tienen que dar igual. | Archivos de < 400 líneas. |
| 4 | Mover extras, README de una página, `como-modificar.md`. | Lo nuevo se entiende en 10 minutos. |
| 5 | E7 (cámara en ciclo) y aviso de fuente de posición (E6). | Mapeo con cámara confiable. |

Las fases 1 y 2 son las que más se notan; la 3 es la que más facilita
modificar después.

## 5. Tabla de seguimiento

| Fase | Caso 15 Gazebo (cobertura / planas / irreg. / obst. / despeje) | Caso 16 Gazebo | QA | Líneas `mission_core` | Parámetros visibles |
|---|---|---|---|---|---|
| 0 (hoy) | 87 % / 5 / 2 / 2 / – | 89 % / 4 / 7 / 4 / 0.52 m | 62/65, 0 choques | 1 504 | ~140 |
| 1 (parcial: E1, E4, E5, HTTPS) | – | – | 62/65 + 9e/9f nuevos (estéreo) | 1 530 | ~140 |
| 2 (`sala.yaml`, `sala.sh`, Unreal a `extras/`) | falso: 87 %, "mapeo completo" | `./sala.sh gazebo`: 90 % / 4 / 6 / 5, solo de punta a punta | sin cambios | 1 530 | 15 en `sala.yaml` |

## 6. Decisiones del usuario (2026-12)

1. **Sólo "mapear sala"**: los waypoints salen de lo visible (quedan internos para QA).
2. **Unreal/AirSim a `extras/`**; Gazebo es el simulador.
3. **El dron es autónomo**: despega, explora, escanea, vuelve y aterriza solo.
4. **Sensor del dron real: Waveshare IMX219-83 estéreo** → perfil
   `mapper_imx219_stereo.yaml`. Consecuencia: paredes lisas sin datos; la fase 5
   suma "libre sólo si lo confirma un telémetro frontal" (QA 9f: 41 % hoy).
5. **HTTPS autofirmado** (hecho en fase 1): aviso del navegador la primera vez.
