# Optimización de CPU y velocidad de la simulación (2026-12)

Bitácora de avance; se actualiza en cada paso. Rama `ccr-88dfc3da-9dyrez`.

## Estado

| Paso | Estado |
|---|---|
| 1. Gazebo renderiza en la GPU (WSL2, d3d12) | ✅ hecho y medido |
| 2. Cámaras de la estéreo a 5 Hz | ✅ hecho y medido |
| 3. Ejecutor de rclpy más barato ("carriles") | ✅ hecho, probado en Gazebo |
| 4. Panel sin `vehicle_attitude` | ✅ hecho |
| 5. `./sala.sh parar` cierra un `mission_node` colgado | ✅ hecho |
| 6. Mapper: perfilar con nubes reales y optimizar | 🔧 en curso |

## Resultado del paso 3 (vuelo completo en Gazebo, casa 15, estéreo + TF-Luna)

Mapeo completo 87 %, guardó el mapa, volvió y aterrizó (`DONE`). Sim a 0.88x.

| Nodo | CPU antes | CPU ahora |
|---|---|---|
| misión | 79 % | **26 %** |
| panel | 75 % | **6 %** |
| mapper | 87 % | 102 % (ver abajo) |

El mapper no bajó porque ahora es cálculo de verdad: la sim va más rápido (más
nubes por segundo) y cada nube del estéreo tiene ~17 000 puntos. Es el
siguiente objetivo.

Pruebas: `TODOS=1 ./run_tests.sh` OK (unitarias, fuzzer 29/29, nodos con
basura en vuelo, 17 escenarios).

**Para hacer a mano:** quedó vivo un `mission_node` de un vuelo anterior (el
`./sala.sh sitl` de las 15:30 sigue en su terminal). Cerrarlo con Ctrl-C en esa
terminal o `./sala.sh parar` (ahora también lo cierra).

## Lo medido

**Velocidad de la simulación** (`actual_tfluna`, casa 15; la da `stereo_node` cada 10 s):

| Cambio | Sim / tiempo real |
|---|---|
| Original (Gazebo dibujando en la CPU) | 0.60x |
| Gazebo en la GPU | 0.75x |
| + cámaras a 5 Hz (el estéreo sólo usa 5 nubes/s) | **0.90x** |
| Sin ventana de Gazebo | +0.05x (no vale la pena) |

El límite ahora es la espera del render: Gazebo frena la física hasta que la
GPU entrega cada cuadro de sensor, no la CPU.

**Costo del ejecutor de rclpy** (nodo vacío, `/clock` + un tópico a 250 Hz):

| Ejecutor | CPU |
|---|---|
| `MultiThreadedExecutor` (el que usaban los 3 nodos) | 85 % de un núcleo |
| `SingleThreadedExecutor` | 5 % |
| Dos `SingleThreadedExecutor`, cada uno en su hilo | 9 % |

En Gazebo cada nodo (mapper, misión, panel) usaba ~80 % de un núcleo; la mayor
parte era esto, no cálculo. En la Jetson pesa más (núcleos más lentos y PX4
manda `vehicle_attitude` a ~250 Hz).

**Perfil del cálculo** (QA 9k, 177 s de vuelo simulado = 27 s de CPU):
extracción de paredes 27 %, integración de nubes 23 %, misión entera
(A*, VFH, distancias) 8 %. Optimizar las distancias no se notaría.

## Descartado

- Girar más rápido (`nav.max_yaw_rate` 1.2): la estéreo choca en QA 9g y 9i
  tarda 36 s más. Queda en 0.8.

## Paso 3: carriles

Cada grupo de callbacks pasa a ser un "carril": un nodo auxiliar con su propio
`SingleThreadedExecutor` en un hilo (`guard.lane()` + `guard.spin_lanes()`).
Mantiene la separación de antes (el lazo de 20 Hz nunca espera al A*; los
sensores no esperan a la extracción de paredes) con ~1/9 del costo.

- Misión: carriles `control` (lazo 20 Hz) y `plan` (A*); entradas y servicios
  en el principal.
- Mapper: carriles `pesado` (paredes, mapa, guardar) y `sensores`; PX4 y
  sectores en el principal.
- Panel: todo en uno; deja de escuchar `vehicle_attitude` (el rumbo sale de
  `heading` de `vehicle_local_position`, 50 Hz).

## Próximo

Pruebas (`TODOS=1 ./run_tests.sh`, robustez con el ROS falso, QA) y un vuelo
en Gazebo midiendo la CPU de cada nodo antes y después.
