# Plan: qué falta arreglar + SITL (simulación) + HITL (pruebas físicas)

Fecha: 2026-12. Sigue a [plan-sencillo.md](plan-sencillo.md) (fases 1 y 2 hechas).

Idea: dos scripts. El SITL tiene el hardware ideal y se usa para decidir y
probar la lógica. El HITL es el dron real con lo que hay, para las pruebas
físicas.

| | **SITL** (`./sala.sh sitl`) | **HITL** (`./sala.sh hitl <etapa>`) |
|---|---|---|
| Para qué | Probar la **lógica** con el **hardware ideal** (el de [dron-minimo.md](dron-minimo.md)): decidir qué comprar y qué tiene que andar. | **Pruebas físicas con el dron real** y el hardware que hay, por etapas, de la mesa al mapeo completo. |
| PX4 | SITL en la PC | La Pixhawk 6C |
| Este stack | En la PC | En la Jetson |
| Sensores | Gazebo Harmonic | Los reales: IMX219-83, GPS (y lo que se sume) |
| Qué queda | Tabla ideal / actual para decidir la compra | Un registro por prueba (rosbag + logs + chequeos) que se puede **reproducir después en la PC** |

---

## 1. Qué hay que arreglar (lista completa, por prioridad)

| # | Qué | Por qué importa | Fase |
|---|---|---|---|
| E2/E3 | **Paredes unidas en las esquinas**: una sola polilínea para el perímetro y los muebles pegados (las diagonales naranjas del panel). | El plano es el producto final y sale mal clasificado. | A |
| E8 | **La cámara estéreo mapea sólo el 41 %** de una habitación (QA 9f): no puede dar espacio por libre donde no hay puntos. | Es la cámara que hay en el dron. | C |
| E9 | **Piso liso en los mundos de Gazebo**: el flujo óptico necesita textura. Sin esto el SITL "ideal" no tiene posición. | Lo necesita el SITL ideal. | B |
| E6 | **El panel no dice de dónde viene la posición** (GPS, flujo, visión, ninguna). Con GPS adentro el plano sale torcido sin aviso. | El usuario tiene GPS y es lo primero que va a probar. | B |
| E7 | La cámara da vueltas entre dos fronteras (QA 9c). | Mapeo con cámara lento o que no termina. | C |
| F3 | Partir `mission_core.py` (1 530 líneas) y `walls.py`; bajar a 9 estados. | Facilidad para modificar (fase 3 del plan anterior). | D |
| F4 | README de una página + `como-modificar.md`. | Fase 4 del plan anterior. | D |
| — | Límites que **no** se atacan: puertas de 1.2 m, rastro de una caja que se fue lejos (7b). | Se documentan (paso mínimo 1.4 m). | — |

E8 se arregla con el **telémetro frontal** (está en la lista de compras): un rayo
1D que confirma "libre hasta X m" en el rumbo de la cámara. Así la estéreo
puede tallar espacio libre en ese rumbo aunque no tenga puntos. Primero se
prueba en SITL (fase C) y recién después se compra.

---

## 2. SITL: el dron ideal en Gazebo

`./sala.sh sitl` (reemplaza a `./sala.sh gazebo`, que queda como alias).

`config/sala.yaml` gana una clave, `simulacion.dron`, con tres modelos:

| `simulacion.dron` | Frontal | Abajo | Posición | Para qué |
|---|---|---|---|---|
| `ideal` (nuevo, por defecto) | cámara de profundidad 73°/4 m + **telémetro frontal** | flujo óptico + telémetro (como ARK Flow) | **flujo óptico**, sin GPS ni visión | El dron de [dron-minimo.md](dron-minimo.md): si esto mapea bien, la compra vale. |
| `actual` (nuevo) | **dos cámaras** a 60 mm (como la IMX219-83) → `stereo_image_proc` en la PC: **paredes lisas sin puntos**, igual que en el real | — | visión (equivale a VIO con la misma cámara) o `gps` | Ver qué hace hoy el dron con lo que hay. |
| `lidar` (el de hoy) | lidar 3D 360° | — | visión | Referencia y QA rápido. |

Partes:
1. ✅ **Modelo `x500_ideal`** (`src/uav_sim/gazebo/models/`, fase B): `x500` +
   la cámara de profundidad de la OAK-D (sin su RGB de 1080p, que con render por
   software dejaba la nube a 2 Hz) + telémetro abajo (`lidar_sensor_link`, lo
   lee PX4) + TF-Luna al frente. El flujo óptico lo **emula**
   `flow_sensor_sim` desde la pose de Gazebo (el plugin de PX4 necesita OpenCV);
   así tampoco hace falta piso con textura (E9 queda sólo para la estéreo).
   EKF: `EKF2_OF_CTRL=1`, `EKF2_RNG_CTRL=1`, altura por barómetro
   (`EKF2_HGT_REF=0`, como recomienda PX4 con flujo), GPS, visión y brújula
   apagados. Sin brújula el rumbo 0 es el del despegue: el dron aparece mirando
   al norte del escenario. Detalle y resultados: [gazebo.md](gazebo.md) §5.1.
2. ✅ **Modelo `x500_estereo`**: dos `camera` de Gazebo, 73° H, 640x480, 10 Hz,
   separadas 60 mm, con ruido de imagen. Puente gz→ROS de las dos imágenes +
   `camera_info`, y `stereo_node` (OpenCV SGBM; `stereo_image_proc` no estaba
   en este equipo) publica `/stereo/points2`, lo mismo que publicará la Jetson.
   `mapper_gazebo_stereo.yaml` = `mapper_imx219_stereo.yaml` con el montaje del
   modelo. Detalle y resultados: [gazebo.md](gazebo.md) §5.2.
3. ✅ **Paredes con textura** en `gazebo_world.py` (E9): sin textura el
   flujo óptico no mide y la estéreo no encuentra puntos. Ojo: para probar E8 hace
   falta **al menos una pared lisa** a propósito. Escenario nuevo
   `17_sala_pared_lisa`.
4. ✅ **Telémetro frontal → mapper**: el `LW20` frontal publica un `LaserScan`/`Range`;
   el mapper lo usa como un rayo más (impacto o "libre hasta X"). Pure Python en
   `sectors.py`/`occupancy.py`, con prueba unitaria y un caso QA nuevo (9g: estéreo
   + telémetro).
5. `./sala.sh sitl` elige modelo, airframe, perfil del mapper y parámetros del
   EKF según `simulacion.dron`. El panel muestra el modelo y la fuente de posición.

Verificación: los casos 15, 16 y 17 con los tres modelos, en una tabla
(cobertura, planas/irregulares, despeje mínimo, tiempo).
Meta: `ideal` ≥ 85 % en 15 y 16. `actual` documentado tal como dé.

---

## 3. HITL: pruebas físicas con el dron real

`./sala.sh hitl <etapa>` en la Jetson. Es `./sala.sh dron` con tres cosas
más:
1. **Chequeos antes de cada etapa.** Si uno falla, no arranca y dice por qué.
2. **Límites propios de la etapa** (altura, velocidad, geocerca, qué órdenes
   se permiten).
3. **Grabación de todo** en `~/ros_map_pruebas/<fecha>_<etapa>/`.

### 3.1 Etapas

Se avanza a la siguiente sólo si la anterior salió bien. El script recuerda
cuál se aprobó y avisa si se salta alguna.

| Etapa | Hélices | Qué se hace | Qué se mira | El stack puede |
|---|---|---|---|---|
| `banco` | **sacadas** | Dron en la mesa, todo encendido. | Enlace serie (tasa real de pose ≥ 50 Hz y de setpoints ≥ 20 Hz), cámara publicando, Jetson (CPU, temperatura, modo de energía), panel por WiFi, RC (el corte de motores y el paso a manual se ven en PX4). Arma, sube los motores sin hélices y se prueba "Aterrizar YA" / Ctrl-C / cortar el WiFi / apagar la Jetson. | armar sin despegar (prueba de offboard en tierra) |
| `a_mano` | **sacadas** | **Caminar con el dron en la mano** por la sala, a la altura de vuelo, girando despacio. | Que el **mapa se arme bien sin volar**: paredes en su lugar, posición sin deriva al volver al punto de partida (error de cierre), cobertura. Es la prueba más barata de cámara + posición + mapeo. | sólo mirar (misión apagada) |
| `manual` | puestas | Vuelo **manual con el RC**, en un lugar amplio. El stack mapea y propone evasión, pero no manda nada. | Lo mismo que `a_mano` con vibraciones y hélices: nube con ruido, auto-impactos, deriva en vuelo. | sólo mirar |
| `hover` | puestas | Despegue en offboard a **1 m**, quieto 20 s, aterriza. Geocerca de 2 m. | Que offboard tome y suelte bien y que el RC lo pise siempre. | despegar, quedarse, aterrizar |
| `obstaculo` | puestas | Ir 4 m hacia adelante con una caja grande en el medio, a 0.5 m/s. | Frenado y desvío reales; despeje mínimo. | ir a un punto |
| `sala` | puestas | `Mapear sala` completo, con área y velocidad bajas y el RC en la mano. | El resultado final: plano, cobertura, tiempo. | todo |

### 3.2 Chequeos automáticos (antes de cada etapa)

- Los tópicos de PX4 llegan, a qué tasa, y que el reloj de la Pixhawk y el de
  la Jetson están sincronizados.
- **Fuente de posición** (E6): si es GPS adentro, o no hay posición válida, no
  arranca nada que vuele. Lo dice en la consola y en el panel.
- La nube de la cámara llega, con cuántos puntos y con qué edad. Si apunta a
  una pared conocida, la distancia tiene que ser razonable (montaje bien medido).
- RC presente (vuelo) y batería sobre el mínimo de la etapa.
- `config/sala.yaml` válido; radio del dron y montaje de la cámara cargados.
- Espacio en disco para la grabación.

### 3.3 Grabación y repetición en la PC

Cada prueba guarda un **rosbag** de lo que entra al stack (nube, pose, estado
de PX4) y de lo que sale (setpoints, sectores, mapa), más los logs, el
resultado de los chequeos, el `sala.yaml` usado y el log de PX4 (`.ulg`,
descargado al terminar si se puede).

En la PC, `./sala.sh repetir <carpeta>` pasa el rosbag por el mapper y muestra
el mapa en el panel. Así se ajustan parámetros con datos reales **sin volver a
volar**, y se puede hacer una prueba nueva de QA con lo que pasó.

### 3.4 Opcional: SIH (simulación dentro de la Pixhawk)

Si se quiere probar la misión completa con la Pixhawk y la Jetson reales antes
de poner hélices, PX4 tiene SIH: la física corre dentro de la placa, y la 6C lo
soporta ([SIH en la placa](https://docs.px4.io/main/en/sim_sih/hardware)). El
HITL clásico de PX4 sólo está documentado con Gazebo Classic, que está
discontinuado ([HITL](https://docs.px4.io/main/en/simulation/hitl)). SIH
quedaría como etapa `sih`, entre `banco` y `manual`, con un sensor sintético.
Sólo si hace falta.

### 3.5 Lo que no se puede probar acá

En esta máquina no hay Pixhawk ni Jetson. Las etapas se prueban con PX4 SITL y
el ROS falso de `qa/nodos` haciendo de dron (chequeos, límites, grabación,
repetición). **La primera corrida con el dron la hacés vos** siguiendo
`docs/pruebas-fisicas.md`, que es la lista de pasos para imprimir.

---

## 4. Orden de trabajo

| Fase | Qué | Resultado visible |
|---|---|---|
| A ✅ | E2/E3: paredes cortadas en las esquinas y por tipo. Hecho: Gazebo caso 16 = 7 planas / 5 irregulares / 8 obstáculos, sin diagonales que crucen la sala. Queda: la mitad este del tabique y el muro en L a veces salen irregulares. | Panel sin diagonales; el `esperado:` del caso 15 exige perímetro plano. |
| B ✅ | SITL `ideal`: modelo, flujo óptico emulado (sin necesidad de piso con textura), aviso de fuente de posición (E6), `./sala.sh sitl`. Hecho: con flujo óptico 15 → completo 84 % (5/5/2), 16 → 85 %, 1 zona sin llegar (2/8/5). Vuela y cubre; las paredes salen irregulares por la deriva (~1 %): para el plano hace falta VIO o flujo + VIO ([gazebo.md](gazebo.md) §5.1). | `./sala.sh sitl` con el dron recomendado mapea 15 y 16. |
| C (en curso) | SITL `actual` (estéreo real en Gazebo) + escenario 17 con pared lisa + telémetro frontal (E8) + E7. Hecho, sin Gazebo: paredes lisas (`lisa: true`), TF-Luna en el mapper y en la simulación, escenario 17, QA 9g/9h/9i: **estéreo sola choca contra la pared lisa; con TF-Luna pasa** (despeje 1.03 m) y cubre la sala grande. E7: las fronteras largas se parten en tramos de 3 m (el mapeo cortaba con 30 % "completo"). Gazebo: `x500_estereo` + `stereo_node` (SGBM) + texturas hechos; caso 15: `actual` 14–27 % (no avanza: todo a más de 4 m), `actual_tfluna` ~64 % (tiempo máximo), [gazebo.md](gazebo.md) §5.2; la vuelta al despegue falla en los dos. Falta: 16 y 17 en Gazebo y la latencia del flujo (`EKF2_OF_DELAY`). | Tabla ideal vs actual vs actual+telémetro: decide la compra. |
| D ✅ (en la compu) | HITL: `./sala.sh hitl <etapa>` con chequeo previo (`hitl_check_node`), límites por etapa (`uav_mission/hitl.py`), grabación y registro de aprobadas; `./sala.sh repetir`; [pruebas-fisicas.md](pruebas-fisicas.md). Ensayado contra PX4 SITL (`STACK=0` + `PX4_SITL=1`): `hover` despega, 20 s quieto, aterriza, graba y se repite. `banco` hace la prueba de armado a mano con la radio (no hay "offboard en tierra" automático). **Falta: la primera corrida con la Pixhawk y la Jetson (la hacés vos).** | Cada etapa se corre con un comando y deja una carpeta que se puede repetir en la PC. |
| E | Partir archivos grandes, README de una página (F3, F4). | Sin cambio de comportamiento: las tablas de B/C dan igual. |
| F | Etapa `sih` opcional (§3.4), si hace falta. | Misión completa con la placa real sin hélices. |

Cada fase: `TODOS=1 ./run_tests.sh` OK, QA no peor que hoy (62/65 + 9e; 9f es
el que tiene que mejorar en C), y una corrida de Gazebo anotada.

Lo que **no** se puede probar acá (no hay Pixhawk ni Jetson en esta máquina):
la fase D se entrega con pruebas sobre el ROS falso de `qa/nodos` y un PX4 SITL
haciendo de Pixhawk. **La primera corrida con la placa la tenés que hacer vos**
siguiendo [pruebas-fisicas.md](pruebas-fisicas.md).

## 5. Decisiones del usuario (2026-12)

1. **SITL por defecto: `ideal`**, con todo lo sugerido (flujo óptico + telémetro
   abajo, cámara frontal, TF-Luna al frente). El SITL es la especificación de
   lo que hay que comprar.
2. **Telémetro frontal: TF-Luna** (0.2-8 m, 2° de haz, 100 Hz). Va a la Jetson
   por USB-serie y lo lee el mapper.
3. **Sólo hay lugares chicos** para las pruebas físicas. Las etapas se ajustan:
   - `manual`: sólo despegue, quieto y aterrizaje a mano, a 0.5-1 m de altura,
     con protectores de hélice.
   - `hover`: 0.8 m de altura y geocerca de 1 m alrededor del despegue.
   - `obstaculo`: 2 m a 0.3 m/s, con la caja a 1.5 m.
   - `sala`: velocidad 0.4 m/s.
   - El chequeo exige que el área de `sala.yaml` deje ≥ 1 m libre alrededor del
     despegue y avisa si hay pasos de menos de 1.4 m (el mínimo con un dron
     de 0.45 m de radio).
   - La etapa `a_mano` toma más peso: es donde más se aprende sin riesgo.
