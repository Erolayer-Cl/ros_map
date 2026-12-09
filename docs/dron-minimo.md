# Lo mínimo que necesita el dron para mapear una sala

Lo que ya tenés: Pixhawk 6C (PX4 v1.17), Jetson Orin NX, cámara estéreo
Waveshare IMX219-83 y GPS.

## Lo importante primero: el GPS no sirve adentro

Bajo techo el GPS no tiene señal o salta varios metros. Y aun al aire libre
deriva 0.1-0.3 m: en la simulación, con GPS, las paredes salían gruesas y todas
"irregulares". Para mapear una sala el dron necesita **otra forma de saber
dónde está**. Sin eso no puede volar solo adentro: PX4 no entra en modo
offboard sin posición, y si la posición deriva, el mapa sale torcido.

El GPS sirve para lo de afuera (vuelta a casa, geocerca), no para esto.

## Lista

| # | Qué | ¿Lo tenés? | Por qué |
|---|---|---|---|
| 1 | Dron armado: frame, motores, ESC, hélices, batería, módulo de energía (PM) | supongo que sí | El módulo de energía le da a PX4 el voltaje de la batería: sin eso no hay aviso de batería baja. |
| 2 | Pixhawk 6C con PX4 v1.17 | ✅ | Controla el vuelo; recibe las órdenes de la Jetson. |
| 3 | Jetson Orin NX + placa base + **regulador propio desde la batería** | ✅ (Jetson) | Corre todo este programa. El regulador tiene que dar la tensión de la placa base con margen: si la Jetson se reinicia en vuelo, el dron queda sin piloto (PX4 aterriza solo al perder offboard). |
| 4 | Cable serie Jetson ↔ TELEM2 de la Pixhawk (TX/RX/GND cruzados) | falta (es un cable) | Así hablan ROS 2 y PX4 (uXRCE-DDS, 921600 baudios). La 6C no tiene Ethernet. |
| 5 | Cámara estéreo IMX219-83 al frente, **calibrada** | ✅ (falta calibrar) | Da las distancias a paredes y obstáculos. Hay que calibrarla una vez con un tablero de ajedrez impreso (`camera_calibration`, modo estéreo); sin calibración la profundidad sale mal. |
| 6 | **Posición en interiores: sensor de flujo óptico con telémetro, mirando abajo** (ARK Flow, Holybro H-Flow o MTF-01) | ❌ **falta** | Reemplaza al GPS adentro. Se enchufa a la Pixhawk (CAN o serie) y PX4 lo usa directo; no depende de la Jetson. Necesita un piso con algo de textura y luz. |
| 7 | **Radio control** (transmisor + receptor) con interruptor de modo y de corte | ❌ si no lo tenés | Obligatorio para probar: si algo sale mal, pasás a manual o cortás motores. En la simulación está desactivado; en el dron real no. |
| 8 | WiFi en la Jetson (tarjeta M.2 o adaptador USB) | ? | Para ver el mapa en el panel (`https://<ip-de-la-jetson>:8443/`) desde la notebook o el celular. |
| 9 | Protectores de hélice | recomendado | Adentro, un roce con la pared no termina en caída. |

## Muy recomendado (no imprescindible)

| Qué | Por qué |
|---|---|
| Telémetro láser frontal chico (TF-Luna, TFmini-S, VL53L1X) | La estéreo no ve paredes lisas (blancas, sin textura): ahí no da ningún punto. El telémetro confirma "adelante hay pared a X m" o "está libre". En la prueba simulada, sin él la cámara mapea sólo el 41 % de la habitación. **El programa todavía no lo usa**: es la fase 5 del plan (docs/plan-sencillo.md). |
| Iluminación pareja en la sala | La estéreo y el flujo óptico dependen de la luz. |

## En lugar del flujo óptico (alternativa sin comprar nada)

Odometría visual (VIO) con la misma IMX219-83 y su IMU, por ejemplo Isaac ROS
Visual SLAM en la Orin NX. No requiere hardware nuevo, pero:
- necesita que las dos cámaras saquen la foto al mismo tiempo (no está
  documentado para esta placa: hay que comprobarlo);
- carga más a la Jetson, que ya calcula la profundidad;
- si la VIO se pierde (pared lisa, giro rápido), el dron se queda sin
  posición. El flujo óptico es más simple y PX4 lo integra solo.

Recomendación: flujo óptico primero (ítem 6); la VIO, más adelante.

## Programas en la Jetson

- JetPack 6 + ROS 2 Humble (por apt) + MicroXRCEAgent.
- Driver de la cámara CSI + cálculo de profundidad que publique la nube en
  `/stereo/points2` (p. ej. `isaac_ros_argus_camera` + `stereo_image_proc`, o
  Isaac ROS ESS). Esto **todavía no está armado** en este repo: depende de cómo
  quede conectada la cámara. El perfil `mapper_imx219_stereo.yaml` ya espera
  esa nube.
- Este repo: `colcon build --symlink-install`, editar `config/sala.yaml`
  (`dron.sensor: estereo`, `dron.puerto_px4`, `seguridad.radio_dron` medido) y
  `./sala.sh dron`.

## Orden sugerido para la primera prueba real

1. En el banco, con hélices sacadas: `./sala.sh dron`, ver que llegan los
   tópicos de PX4 y que el panel muestra la nube y la pose.
2. Volar en manual (RC) y mirar en el panel que el mapa se arma bien y que
   la posición no deriva.
3. Recién entonces "Mapear sala" en una sala chica, con el RC en la mano.
