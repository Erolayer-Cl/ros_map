# El dron del laboratorio en Gazebo (extra)

El dron que armamos en el lab no es un x500. Es un quad X de **6 kg**, con
motores de **4 kg de empuje** cada uno y hélices de 17". Tiene brazos de tubo
cuadrado de aluminio y un tren de patas con dos patines. La Jetson
(reComputer) va arriba y la estéreo IMX219-83 cuelga al frente.

**Es un extra aparte.** La simulación de siempre (`rmap sim`, con el x500 de
`sala.yaml`) no lo usa ni lo conoce. Todo lo de este dron está en esta
carpeta. El stack sólo ofrece variables genéricas (`EXTRA_*` en
`scripts/launch_sim_gazebo.sh`) para cargar un modelo de afuera.

## Uso

Desde la raíz del repo (WSL/Ubuntu):

```sh
extras/dron_lab/ver_modelo.sh            # mirarlo solo, apoyado en un piso (sin PX4 ni ROS)
extras/dron_lab/sim.sh                   # volarlo: igual que `rmap sim`
extras/dron_lab/sim.sh map 16_casa_obstaculos   # igual que `rmap map <escenario>`
rmap stop                                # (o ./rmap stop) cortar la simulación
```

`ver_modelo.sh` controles: rueda = zoom, arrastrar = girar, Shift + arrastrar
= mover. Sin PX4 los motores no giran: sirve para ver la forma, no el vuelo.

`sim.sh` usa tu `config/sala.yaml` (escenario, ventana, panel, arranque
automático), pero en una **copia** cambia tres cosas, y tu archivo no se toca:

| En la copia | Por qué |
|---|---|
| `simulacion.dron: actual_tfluna` | lleva la misma estéreo IMX219-83 + TF-Luna que el dron de hoy: los sensores de Gazebo y el perfil del mapper son esos |
| `simulacion.posicion: vision` | el flujo óptico emulado está atado al `x500_ideal` |
| `seguridad.radio_dron` ≈ 0.67 | sale de la ficha (brazo + media hélice). Con el 0.45 del x500, la evasión lo dejaría pasar con las hélices en la pared |

## Cambiar una medida

El modelo NO se escribe a mano: sale de la ficha `dron_lab.yaml`.

```sh
# editar extras/dron_lab/dron_lab.yaml (los valores marcados MEDIR), y después:
python3 extras/dron_lab/drone_model.py --resumen   # masa, centro de masa, inercia, empuje
python3 extras/dron_lab/drone_model.py             # regenera modelo, airframe y montaje
python3 -m unittest discover -s extras/dron_lab -p 'test_*.py'
extras/dron_lab/ver_modelo.sh                      # ver cómo quedó
```

No hace falta `rmap build`: `sim.sh` y `ver_modelo.sh` leen de esta carpeta.
`sim.sh` no arranca si lo generado quedó viejo respecto de la ficha.

| Archivo (generado, no editar) | Qué sale de la ficha |
|---|---|
| `models/dron_lab/model.sdf` | piezas (dibujo + choque), **inercia sumando pieza por pieza** (Steiner), motores (`motorConstant` = empuje máx / ω máx²), sensores de PX4 (IMU, baro, brújula, GPS), estéreo, TF-Luna y telémetro abajo |
| `airframes/4050_gz_dron_lab` | airframe de PX4: posición de los motores (`CA_ROTOR*`), ω mín/máx, `MPC_THR_HOVER`, posición de los sensores para el EKF (`EKF2_EV/RNG/OF_POS_*`, `EKF2_MIN_RNG`) |
| `mapper_gazebo_lab.yaml` | montaje (FRD) de la cámara izquierda y del TF-Luna para el mapper (va al final, pisa al perfil de la estéreo) |

Así la inercia, PX4 y el mapper no pueden quedar con medidas distintas.
`test_drone_model.py` falla si algo quedó viejo.

## Detalles

- **Origen del modelo en el piso** (patines apoyados): PX4 lo hace aparecer en
  z = 0. Con el `base_link` en el piso, un modelo de 6 kg arrancaba enterrado
  0.4 m. La pose que usa PX4 como visión es la del origen; por eso
  `EKF2_EV_POS_Z` es la altura del `base_link`.
- **Airframe con número propio (4050)**: al cambiar de dron PX4 resetea sus
  parámetros y no arrastra los del x500. `sim.sh` lo copia a la build de PX4
  en cada corrida (un `make` de PX4 lo borra).
- Usa los mismos nombres de sensores y tópicos que `x500_estereo`, así que el
  puente, `stereo_node` y PX4 no cambian.
- **Estimado de las fotos, marcado MEDIR en la ficha:**
  - radio de los motores (0.45 m);
  - alto del tren (0.40 m);
  - dónde van la batería y los sensores;
  - ω máx (700 rad/s);
  - constantes de tiempo del motor.

  Con estos números: centro de masa a 1 cm del centro, Ixx/Iyy/Izz ≈
  0.22/0.22/0.29 kg·m², empuje/peso 2.67 y vuelo estacionario al 55 %.
- Las ganancias de PX4 son las del x500. La autoridad de rolido por unidad de
  mando es parecida (≈ 54 contra 69 rad/s²), así que vuela sin afinar.
- Con radio 0.67, las puertas de menos de ~2 m quedan justas.

## Resultado

2026-12-16: caso 15, estéreo + TF-Luna, posición por visión, sin ventana,
todavía con `radio_dron` 0.45.
- Despegue a 1.6 m en ~6 s.
- Mapeo **completo al 89 %** en ~210 s: 6 paredes planas, 5 irregulares y 3
  obstáculos.
- La vuelta al despegue termina en "sin progreso" y aterriza en el lugar,
  igual que con `x500_estereo`.

Falta repetirlo con el radio real: `sim.sh` ya lo pone.
