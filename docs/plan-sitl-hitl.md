# Plan: qué falta arreglar + SITL (hardware ideal) + HITL (hardware real)

Fecha: 2026-12. Sigue a [plan-sencillo.md](plan-sencillo.md) (fases 1 y 2 hechas).

Fuentes de PX4: [HITL](https://docs.px4.io/main/en/simulation/hitl), [simulación en hardware](https://docs.px4.io/main/en/simulation/hardware), [SIH en la placa](https://docs.px4.io/main/en/sim_sih/hardware).

Idea: dos pruebas antes de volar, cada una con un propósito.

| | **SITL** (`./sala.sh sitl`) | **HITL** (`./sala.sh hitl`) |
|---|---|---|
| Para qué | Probar la **lógica** con el **hardware ideal**, el recomendado en [dron-minimo.md](dron-minimo.md): decidir qué comprar y qué tiene que andar. | Probar el **hardware que hay**: la Pixhawk 6C, el cable serie, la Jetson, el WiFi del panel, el RC. Todo menos volar de verdad. |
| Dónde corre PX4 | En la PC (PX4 SITL) | **En la Pixhawk 6C**, en modo SIH: la física la calcula la misma placa |
| Dónde corre este stack | En la PC | **En la Jetson**, igual que en vuelo |
| Mundo y sensores | Gazebo Harmonic | Mundo del escenario (sintético, o Gazebo en la PC copiando la pose de la Pixhawk) |
| Posición | Flujo óptico simulado (ideal) o visión | La de SIH (simulada en la placa) |
| Reloj | Simulado | Real |
| Hélices | — | **SIEMPRE SACADAS** |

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
1. **Modelo `x500_ideal`** (`src/uav_sim/gazebo/models/`): `x500_depth` de PX4 +
   `optical_flow` + `LW20` abajo (igual que `x500_flow` de PX4) + un `LW20` al
   frente. Airframe con `EKF2_OF_CTRL=1`, `EKF2_RNG_CTRL=1`, `EKF2_HGT_REF=2`
   (telémetro), GPS y visión apagados.
2. **Modelo `x500_estereo`**: dos `camera` de Gazebo, 73° H, 640x480, 15 Hz,
   separadas 60 mm, con ruido de imagen. Puente gz→ROS de las dos imágenes +
   `camera_info`, y `stereo_image_proc` publica `/stereo/points2`, que es lo
   mismo que publicará la Jetson. Así **el perfil `mapper_imx219_stereo.yaml` se
   prueba sin cambios**, con el mismo cálculo de profundidad que en el dron.
3. **Piso y paredes con textura** en `gazebo_world.py` (E9): sin textura el
   flujo óptico no mide y la estéreo no encuentra puntos. Ojo: para probar E8 hace
   falta **al menos una pared lisa** a propósito. Escenario nuevo
   `17_sala_pared_lisa`.
4. **Telémetro frontal → mapper**: el `LW20` frontal publica un `LaserScan`/`Range`;
   el mapper lo usa como un rayo más (impacto o "libre hasta X"). Pure Python en
   `sectors.py`/`occupancy.py`, con prueba unitaria y un caso QA nuevo (9g: estéreo
   + telémetro).
5. `./sala.sh sitl` elige modelo, airframe, perfil del mapper y parámetros del
   EKF según `simulacion.dron`. El panel muestra el modelo y la fuente de posición.

Verificación: los casos 15, 16 y 17 con los tres modelos, en una tabla
(cobertura, planas/irregulares, despeje mínimo, tiempo).
Meta: `ideal` ≥ 85 % en 15 y 16. `actual` documentado tal como dé.

---

## 3. HITL: la Pixhawk y la Jetson de verdad

PX4 sólo documenta HITL clásico (`SYS_HITL=1`) con **Gazebo Classic**, que ya
no se mantiene. La alternativa oficial es **SIH** (*Simulation-In-Hardware*):
la física del dron corre **dentro de la Pixhawk** y reemplaza a los sensores
reales. La Pixhawk 6C está en la lista de placas soportadas (`px4_fmu-v6c_default`
trae SIH). El resto es idéntico al vuelo: TELEM2 → Jetson por serie,
MicroXRCEAgent, este stack, el panel por WiFi.

```
  Pixhawk 6C (SIH: física + sensores simulados, PX4 real)
      │ TELEM2, 921600 baudios (el cable de verdad)
  Jetson Orin NX: MicroXRCEAgent + mapper + misión + panel HTTPS
      │ nube de puntos simulada desde la pose real de la Pixhawk
  sensor sintético (en la Jetson)  o  Gazebo en la PC copiando la pose (nivel 2)
      │ WiFi
  notebook/celular: https://<jetson>:8443/
```

Dos niveles:

| Nivel | Sensor | Qué prueba además | Costo |
|---|---|---|---|
| **1 (primero)** | `fake_px4_world` en modo "sólo sensor": toma la pose **real** de PX4 (`/fmu/out/...`) y genera la nube del escenario YAML con las características de la cámara (73°, 4 m, ruido, huecos). Corre en la Jetson. Nada en la PC salvo el navegador. | Enlace serie, latencias reales, CPU de la Jetson, failsafes de PX4 reales (RC, offboard perdido), panel por WiFi. | Bajo: reusa `world.py`. |
| 2 | Gazebo en la PC con el modelo `x500_estereo`, **teletransportado a la pose de la Pixhawk** (`/world/<w>/set_pose`, 50 Hz). Las dos imágenes viajan a la Jetson y ahí corre el cálculo de profundidad real (Isaac ROS ESS / `stereo_image_proc`). | **El cálculo de profundidad en la GPU de la Jetson**: carga, latencia y temperatura. | Alto: ~9 MB/s de imágenes (cable Ethernet recomendado; WiFi justo). |

Partes:
1. `fake_px4_world --solo-sensor` (o un nodo nuevo `synthetic_sensor`): sin PX4
   falso, sólo nube. Perfil `estereo` con huecos al azar y paredes lisas sin
   puntos (marcadas en el escenario).
2. `./sala.sh hitl` en la Jetson. Hace lo mismo que `./sala.sh dron` y además:
   - verifica que la Pixhawk esté en SIH (pregunta por MAVLink en el USB, o
     avisa en grande si no lo puede verificar: **un HITL con la Pixhawk en modo
     normal arma los motores de verdad**);
   - levanta el sensor sintético del escenario de `simulacion.escenario`;
   - el panel muestra "HITL" en rojo.
3. `./sala.sh pixhawk sih|normal` (con `pymavlink` por USB): pone o saca el
   modo SIH (`SYS_AUTOSTART=1100` `rc_quad_x_sih.hil` + reinicio) y guarda una copia
   de los parámetros antes de tocarlos (`~/ros_map_logs/params_<fecha>.params`).
   Alternativa sin script: QGroundControl (los pasos van en
   `docs/hitl.md`).
4. Checklist en `docs/hitl.md`: hélices sacadas, batería o USB, RC encendido
   (probar el corte de motores y el paso a manual **con el RC real**), timeouts de
   offboard, ver en el panel que la pose avanza y que la nube sigue al dron.

Qué tiene que salir del HITL antes del primer vuelo:
- tasa real de `/fmu/out/vehicle_local_position_v1` y de los setpoints por el
  serie a 921600 (el panel la muestra; meta ≥ 50 Hz pose, 20 Hz setpoints);
- CPU/temperatura de la Jetson durante un mapeo completo;
- que Ctrl-C, "Aterrizar YA", perder el WiFi y apagar la Jetson terminen en
  aterrizaje (en SIH se ve en el panel y en QGroundControl);
- que el RC real puede tomar el control en cualquier momento.

---

## 4. Orden de trabajo

| Fase | Qué | Resultado visible |
|---|---|---|
| A | E2/E3: paredes cortadas en las esquinas y por tipo. | Panel sin diagonales; el `esperado:` del caso 15 exige perímetro plano. |
| B | SITL `ideal`: modelo, airframe, flujo óptico, piso con textura (E9), aviso de fuente de posición (E6), `./sala.sh sitl`. | `./sala.sh sitl` con el dron recomendado mapea 15 y 16. |
| C | SITL `actual` (estéreo real en Gazebo) + escenario 17 con pared lisa + telémetro frontal (E8) + E7. | Tabla ideal vs actual vs actual+telémetro: decide la compra. |
| D | HITL nivel 1: sensor sintético, `./sala.sh hitl`, `./sala.sh pixhawk`, `docs/hitl.md`. | La Pixhawk real "vuela" una misión entera desde la Jetson con el RC en la mano. |
| E | Partir archivos grandes, README de una página (F3, F4). | Sin cambio de comportamiento: las tablas de B/C dan igual. |
| F | HITL nivel 2 (Gazebo espejo + profundidad en la GPU), cuando la cámara esté conectada a la Jetson. | Carga real de la Jetson con la cámara. |

Cada fase: `TODOS=1 ./run_tests.sh` OK, QA no peor que hoy (62/65 + 9e; 9f es
el que tiene que mejorar en C), y una corrida de Gazebo anotada.

Lo que **no** se puede probar acá (no hay Pixhawk ni Jetson en esta máquina):
la fase D se entrega con pruebas sobre el ROS falso de `qa/nodos` y un PX4 SITL
haciendo de Pixhawk. **La primera corrida con la placa la tenés que hacer vos**
siguiendo `docs/hitl.md`.

## 5. Decisiones abiertas

1. ¿El SITL por defecto es `ideal` (lo recomendado) o `actual` (lo que hay)?
   Propuesta: `ideal` en `sala.sh sitl`, y `actual` con una línea en `sala.yaml`.
2. ¿Cuál telémetro frontal? Propuesta: TF-Luna (8 m, serie/I2C, barato) a la
   Jetson por USB-serie, no a la Pixhawk: así lo lee el mapper directo.
3. HITL nivel 2: ¿la PC y la Jetson pueden ir por cable Ethernet en el banco?
