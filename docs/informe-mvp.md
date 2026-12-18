# Informe del MVP: dron que mapea una habitación y la recorre

*Laboratorio VNT · diciembre de 2026 · estado al commit de esta rama*

## Resumen

El MVP es un dron que **entra a una habitación sin conocerla, la explora solo,
dibuja un plano con las paredes clasificadas y vuelve a aterrizar donde despegó**.
Con ese plano guardado, puede después **recorrer una ruta** marcada con clics
sobre el mapa. No usa GPS ni piloto: decide todo a bordo.

**Estado:**
- **En simulación está completo**: offline, con ROS 2 y con Gazebo + el
  autopiloto PX4 real (SITL), y pasa todas sus pruebas.
- **Todavía no voló en el dron físico.** La siguiente etapa es la prueba en
  banco (`rmap hitl banco`).

Los videos de este informe salen de la simulación y se pueden reproducir con un
comando (§6).

![Mapeo de una habitación con lidar](img/demo/06_habitacion_lidar.gif)

*Habitación de 20 x 14 m con puerta, columna y caja. La grilla gris es lo que
el dron va viendo. Las líneas azules son las paredes que reconoce como planas y
lo magenta, los obstáculos sueltos. La línea punteada es la geometría real, para
comparar. 10x de velocidad ([MP4](img/demo/06_habitacion_lidar.mp4)).*

---

## 1. Propósito

Mapear un interior (sala, galpón, casa) es útil para inspección, inventario o
rescate. Hoy se hace a mano con un dron pilotado o con un escáner a pie. El
objetivo es que el dron lo haga **solo y sin chocar**, y entregue:

- un **plano 2D** con las paredes medidas y clasificadas en:
  - **planas**: muros terminados;
  - **irregulares**: escombros, estanterías, paredes curvas o dentadas;
  - **obstáculos**: columnas, muebles, cajas;
- archivos para usar después:
  - PNG y SVG con cotas;
  - PGM/YAML (formato del mapa de navegación de ROS, nav2);
  - JSON;
  - nube 3D (PLY);
- un mapa reutilizable: sobre él se marca una ruta y el dron la vuela,
  esquivando lo que haya cambiado (objetos nuevos o movidos).

Toma como base la arquitectura del repo del laboratorio
[`UAV_ros2-beta`](https://github.com/Laboratorio-VNT/UAV_ros2-beta): ROS 2,
PX4 por uXRCE-DDS sin MAVROS y la lógica en Python probada sin ROS. Ese repo
esquivaba con 5 sensores de distancia fijos. Este lo extiende a una **nube 3D
con mapa, planificador y clasificación de paredes**.

## 2. Hardware

| Pieza | Modelo | Rol |
|---|---|---|
| Controladora de vuelo | Pixhawk 6C, PX4 v1.17 | Estabiliza y ejecuta los puntos que le manda la Jetson (modo offboard). |
| Computadora a bordo | Jetson Orin NX, JetPack 6, ROS 2 Humble | Corre todo este software. |
| Enlace | UART Jetson ↔ TELEM2, uXRCE-DDS a 921600 baudios | Los tópicos de PX4 aparecen como tópicos de ROS 2. |
| Cámara frontal | Waveshare IMX219-83 (estéreo pasiva, 73°, base 60 mm) | Profundidad hasta ~4 m, calculada en la Jetson. |
| Telémetro frontal (recomendado) | TF-Luna (0.2–8 m, 1 rayo) | Ve paredes lisas, que la estéreo no ve (§5). |
| Posición en interiores (falta) | Flujo óptico + telémetro hacia abajo (ARK Flow / H-Flow) | Reemplaza al GPS, que adentro no sirve. |

El software también acepta un **lidar 3D** (Livox Mid-360) o una **cámara de
profundidad activa** (RealSense): cada sensor tiene su perfil en `config/`.
Detalle en [sensores.md](sensores.md) y [dron-minimo.md](dron-minimo.md).

## 3. Cómo funciona

```mermaid
flowchart LR
    S["Sensor 3D<br/>(estéreo / lidar)"] --> M
    T["TF-Luna"] --> M
    P["PX4<br/>posición y actitud"] --> M
    subgraph Jetson["Jetson Orin NX (ROS 2)"]
        M["mapper_node<br/>grilla + vóxeles + paredes"]
        Mi["mission_node<br/>exploración + A* + VFH+"]
        D["panel web<br/>(HTTPS 8443)"]
        M -- "mapa, sectores de obstáculos" --> Mi
        M --> D
        Mi --> D
    end
    Mi -- "puntos de trayectoria<br/>(20 Hz)" --> PX["Pixhawk 6C<br/>PX4 v1.17"]
    P -.- PX
```

Dos nodos hacen el trabajo, y toda su lógica es Python puro (sin ROS). Por eso
se puede probar completa en segundos, sin simulador gráfico.

1. **Mapeo (`mapper_node`).**
   - Cada nube de puntos se lleva al marco del mundo con la pose del dron **en
     el instante de la captura**, no la de llegada (a 1 m/s, 100 ms de latencia
     corren el mapa 10 cm).
   - Se integra en una grilla 2D de ocupación (log-odds) y en un mapa 3D de
     vóxeles.
   - Cada 2 s se extraen las paredes: se esqueletiza la grilla, se parte en
     tramos y a cada tramo se le ajusta un plano con sus puntos 3D. Según la
     dispersión **por cara** y la curvatura se clasifica como plano o
     irregular, y lo cerrado y chico queda como obstáculo.
2. **Misión (`mission_node`)**, una máquina de estados a 20 Hz:
   - **Despegue y giro de 360°.**
   - **Exploración por fronteras**: va al borde más cercano entre lo conocido y
     lo desconocido, con un **A\*** sobre la grilla para llegar.
   - **Evasión reactiva VFH+** sobre 72 sectores de 5°, con frenado físico
     (la distancia de frenado depende de la velocidad y de la edad del dato).
   - Cuando no quedan fronteras útiles o llega al 98 % de cobertura: guarda el
     plano, vuelve al despegue y aterriza.
3. **Seguridad.** Varias situaciones frenan o aterrizan el dron:
   - un dato inválido (NaN cuenta como "no sé", nunca como "libre");
   - un sensor tapado o un mapa viejo;
   - una posición imprecisa o perdida (más de 1 m de error);
   - en interiores, un EKF que usa GPS.

   Ningún punto llega a PX4 sin validarse. Una configuración inválida impide
   despegar.

Más detalle: [arquitectura.md](arquitectura.md) y
[evasion-entornos-reales.md](evasion-entornos-reales.md).

## 4. Resultados (simulación)

### 4.1 Mapeo con lidar

| Escenario | Resultado | Cobertura | Paredes (planas / irregulares / obstáculos) | Despeje mínimo | Tiempo |
|---|---|---|---|---|---|
| 06 habitación 20 x 14 m | terminó, sin choque | 86 % | 5 / 0 / 2 | 0.84 m | 36 s |
| 16 casa 18 x 12 m amueblada | terminó, sin choque | 83 % | 8 / 3 / 9 | 0.66 m | 58 s |

![Casa amueblada](img/demo/16_casa_muebles_lidar.gif)

*Casa con mesas, estante, columnas, cajas, escombros, un muro en L y una pared
curva ([MP4](img/demo/16_casa_muebles_lidar.mp4)).*

En **Gazebo + PX4 SITL** (física, EKF y autopiloto reales):

| Casa | Sensor | Cobertura | Paredes planas | Despeje mínimo |
|---|---|---|---|---|
| Vacía (caso 15) | lidar | 87 % | 5 | – |
| Vacía (caso 15) | cámara de profundidad | 83 % | 3 | – |
| Amueblada (caso 16) | lidar | 89 % (terminó) | – | 0.52 m |

Detalle en [gazebo.md](gazebo.md).

### 4.2 La cámara estéreo y las paredes lisas

Una cámara estéreo pasiva calcula la distancia buscando la misma textura en las
dos imágenes. **Una pared lisa (yeso pintado de un color) no le da ningún
punto.** El caso 17 es una sala de 9 x 7 m con dos paredes lisas (en rosa en el
video).

| Sensor | Resultado | Cobertura | Despeje mínimo |
|---|---|---|---|
| Estéreo IMX219 sola | **choca contra la pared lisa** | 80 % | 0.00 m |
| Estéreo IMX219 + TF-Luna | terminó, sin choque | 95 % | 0.96 m |

| Estéreo sola | Estéreo + TF-Luna |
|---|---|
| ![](img/demo/17_pared_lisa_estereo.gif) | ![](img/demo/17_pared_lisa_estereo_tfluna.gif) |

Con la estéreo sola, el dron no ve la pared del norte y la atraviesa. Con el
TF-Luna (un láser de un rayo, ~US$ 20) la pared aparece y el mapeo termina
bien. Por eso **el software no deja despegar el dron real con la estéreo sin
telémetro**.

### 4.3 Pruebas automáticas

| Conjunto | Qué prueba | Estado |
|---|---|---|
| `rmap test quick` | Unitarias de mapeo, paredes, misión, evasión y panel | OK |
| `rmap test robust` | Fuzzer + los 3 nodos recibiendo basura en vuelo (sobre un ROS falso) | OK |
| `rmap test all` | 18 escenarios de vuelo completo con su resultado esperado | 42/42 OK |
| QA adversarial (`qa/`) | 72 casos: ruido, viento, latencia, sensor tapado, objetos que se mueven, puertas angostas | 65/72 sin falla, **0 choques** |

Los 7 casos de QA que fallan son límites conocidos, no regresiones:
- puertas de 1.2 m con un dron de 0.9 m;
- la estéreo sola en salas grandes, donde la cobertura es baja;
- el rastro de un objeto que se movió lejos del camino.

## 5. Limitaciones conocidas

- **No voló en el dron real.** Todo lo de arriba es simulado. La física de
  Gazebo y PX4 SITL es la real, pero el sensor y la posición son ideales o con
  ruido modelado.
- **Posición en interiores.** Falta el sensor de flujo óptico. Con GPS
  simulado, el EKF deriva 0.1–0.3 m y las paredes salen gruesas e
  irregulares.
- **Estéreo:**
  - alcance de 4 m;
  - no ve paredes lisas (§4.2), así que necesita el TF-Luna;
  - con estéreo + TF-Luna en la casa de Gazebo se llega a ~64 %, contra 87 %
    con lidar;
  - el regreso al despegue a veces termina "sin progreso".
- **No cubierto:** vidrio, cables finos, evasión vertical (pasar por encima o
  por debajo), batería, predicción de objetos que se mueven.

## 6. Cómo usarlo

Todo se maneja con un comando, `rmap`, y un archivo, `config/sala.yaml`
(área, altura, velocidad, tamaño del dron, sensor).

```sh
./rmap install            # una vez: deja `rmap` en el PATH
rmap demo 6 --gif         # video del mapeo en ~/ros_map_mapas/demos/ (sin ROS, ~15 s)
rmap sim                  # Gazebo + PX4 SITL: despega, mapea, vuelve y aterriza solo
rmap maps / rmap view     # mapas guardados y su imagen
rmap route                # volar una ruta sobre el último mapa (clics en el panel)
rmap drone                # en la Jetson del dron real
rmap hitl banco           # prueba física por etapas: banco, a_mano, manual, hover, obstaculo, sala
rmap test                 # pruebas
```

Mientras vuela, el **panel web** (`https://<ip>:8443/`) muestra el mapa en
vivo, las paredes, el estado y los botones de la misión.

Los videos de este informe se regeneran así:

```sh
rmap demo 06_habitacion --gif
rmap demo 16 --gif
rmap demo 17 --sensor estereo --gif
rmap demo 17 --sensor estereo_tfluna --gif
```

## 7. Próximos pasos

1. **Prueba en banco** (`rmap hitl banco`, sin hélices): tópicos de PX4,
   nube de la estéreo y pose en el panel.
2. **Montar y calibrar** la estéreo, el **TF-Luna** y el **flujo óptico**.
3. Vuelo **manual** mirando el mapa en el panel (que la posición no derive).
4. **Mapeo autónomo** en una sala chica con radio control en la mano
   ([pruebas-fisicas.md](pruebas-fisicas.md)).
5. Comparar el plano medido con una cinta métrica y filmar el vuelo.
