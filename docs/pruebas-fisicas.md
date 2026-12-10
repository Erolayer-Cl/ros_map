# Pruebas físicas por etapas (fase D)

Para imprimir y llevar al lugar de prueba. Una etapa por vez, en orden. No se
pasa a la siguiente hasta que la anterior salió bien.

```sh
./sala.sh hitl              # lista de etapas (✅ = aprobada)
./sala.sh hitl banco        # corre una etapa
./sala.sh repetir ~/ros_map_pruebas/20261210_153000_a_mano   # mirar una grabación en la compu
```

## Por qué así

Si el primer vuelo es "mapear la sala" y el mapa sale mal, no se sabe si fue el
montaje de la cámara, la posición, la evasión o el código. Cada etapa agrega
**una sola** cosa nueva, empezando por las que no pueden lastimar a nadie (sin
hélices). Y todo queda grabado: si algo sale mal, se arregla en la compu con
`./sala.sh repetir` y los mismos datos, sin volver a volar.

## Qué hace `./sala.sh hitl <etapa>`

1. Revisa `config/sala.yaml`.
2. Si te salteaste una etapa anterior, te pide el motivo (queda guardado).
3. Pregunta por las hélices: puestas o sacadas, según la etapa.
4. Arranca el agente uXRCE-DDS y espera a la Pixhawk.
5. **Chequeo previo** (5 s, no tocar el dron). Mide:
   - posición de PX4 (≥ 30 Hz);
   - fuente de posición del EKF;
   - radio;
   - batería (≥ 50 %);
   - nube del sensor (≥ 3 Hz, con ≤ 0.6 s de retraso);
   - temperatura de la Jetson;
   - disco libre.

   Si algo marca ❌, no arranca nada.
6. Graba un rosbag con las entradas y salidas, y lanza mapper + misión + panel
   con los límites de la etapa.
7. Ctrl-C al terminar: la misión aterriza y la grabación se cierra.
8. Pregunta si se cumplió lo esperado. Si respondés que sí, queda aprobada; si
   no, te pide qué pasó.

Cada prueba queda en `~/ros_map_pruebas/<fecha>_<etapa>/`:

| Archivo | Qué es |
|---|---|
| `sala.yaml` | la configuración usada |
| `version.txt` | el commit del código |
| `chequeo.json` / `chequeo.txt` | el chequeo previo |
| `grabacion/` | el rosbag |
| `ros.log`, `agent.log` | los logs |
| `que_paso.txt` | lo que escribiste si salió mal |

## Antes de cada día de pruebas

- [ ] Baterías del dron cargadas (y una de repuesto).
- [ ] Radio cargada. Probar que el interruptor de modo pasa a **Position** y que el
      de **Kill** corta los motores (sin hélices).
- [ ] Jetson en modo máximo: `sudo nvpmodel -m 0 && sudo jetson_clocks`.
- [ ] Driver de la cámara y cálculo de profundidad corriendo (publican la nube
      de `cloud.topics` del perfil del mapper).
- [ ] `./sala.sh revisar` sin errores. `seguridad.radio_dron` medido.
- [ ] Lugar: sin personas en la zona de vuelo, red o pared de respaldo, extintor.
- [ ] Laptop con el panel abierto (`https://<ip-jetson>:8443/`).

## Etapas

### 1. `banco`: en la mesa, SIN hélices

Prueba: enlace con PX4, sensores, panel y grabación.

- [ ] El panel muestra posición, batería y la nube del sensor.
- [ ] Mover la mano frente a la cámara: aparece un obstáculo en el panel.
- [ ] Con la radio se arma y desarma, y el panel lo muestra.
- [ ] Pared a **1.0 m y a 2.0 m** medidas con cinta: el panel las pone a ±10 cm
      (si no: calibración de la estéreo o `cloud.mount_*`).
- [ ] Tapar la cámara con la mano: el panel tiene que dejar de mostrar obstáculos
      nuevos. Hoy **no avisa** que la cámara está ciega (ver abajo, "Lo que todavía
      no está cubierto").
- [ ] `./sala.sh repetir <carpeta>` en la compu muestra lo mismo.

### 2. `a_mano`: SIN hélices, caminando con el dron

Prueba: ¿el mapa sale bien? Caminar por la sala con el dron a ~1.5 m de altura,
la cámara hacia adelante, y girar despacio en cada esquina.

- [ ] El rastro del panel sigue el camino (sin saltos, deriva < 0.3 m).
- [ ] Las paredes salen donde están y derechas.
- Si salen espejadas o giradas: está mal `cloud.mount_*` del perfil del mapper.
- Acercarse a una **pared lisa** (blanca, sin dibujos) y mirar el panel. Con la
  estéreo sola **no aparece**, y si no aparece **no hay que volar solo** en esa
  sala sin el TF-Luna: el dron no la ve y choca (QA 9g; con TF-Luna, QA 9h, pasa).

### 3. `manual`: CON hélices, vuela el piloto

La misión **no** se lanza: el dron sólo obedece a la radio. Volar en
**Position**.

- [ ] Sin tocar los sticks, el dron se queda quieto (deriva < 0.3 m).
- [ ] El mapa en vuelo es tan bueno como en `a_mano`.
- Si deriva: la posición (flujo óptico / visión) no sirve todavía. No seguir.

### 4. `hover`: despega solo, 20 s quieto, aterriza

Límites: 1 m de altura (techo 1.8 m), geocerca de ±2 m y 0.3 m/s. Sólo se
permite la misión por waypoints: "Mapear sala" no hace nada.

Botón **Empezar prueba** en el panel.

- [ ] Despega, se queda en ±0.3 m durante 20 s y aterriza donde despegó.
- [ ] Al pasar la radio a Position, el piloto recupera el control al instante.

### 5. `obstaculo`: frena ante una caja

Poner una caja (≥ 0.5 m de lado) a ~3 m adelante del despegue. El dron va 4 m
hacia adelante a 0.5 m/s. Geocerca: 6 m adelante, 2.5 m a los costados.

Botón **Empezar prueba** en el panel.

- [ ] Frena antes de la caja y la rodea, o se queda quieto.
- [ ] Nunca se acerca a menos de 0.5 m.

### 6. `sala`: mapeo completo

Velocidad máxima 0.5 m/s, 5 minutos como mucho. Sólo se permite "Mapear sala".

- [ ] Explora sin acercarse a las paredes más de lo configurado.
- [ ] Vuelve al despegue, aterriza, y el plano guardado se parece a la sala.

## Si algo sale mal en el aire

1. **Radio a Position**: PX4 deja de obedecer a la Jetson y queda en manos del
   piloto. Esto siempre funciona; la misión no puede impedirlo.
2. Panel → **Aterrizar YA**.
3. Ctrl-C en la terminal: la misión manda aterrizar antes de cerrarse.
4. **Kill** en la radio: último recurso, el dron cae.

Después: anotar qué pasó (el script lo pregunta) y mirar la grabación con
`./sala.sh repetir`.

## Lo que todavía no está cubierto (revisión de casos de falla)

Detalle en [revision-casos-falla.md](revision-casos-falla.md). Antes de volar solo:

- **Paredes lisas, vidrio y espejos**: con la estéreo sola no se ven. El
  TF-Luna resuelve las lisas; vidrio y espejos hay que taparlos o marcarlos con
  cinta. Un espejo además *borra* paredes ya mapeadas.
- **Techo bajo** (≤ 2.6 m): el techo entra a la grilla como obstáculo y la
  misión no avanza. Volar a 1.2 m o menos hasta que se corrija.
- **Deriva de posición**: si el flujo óptico deriva sin perder la validez, el
  dron no se entera. Mirar el rastro en `a_mano` y `manual`.
- **Personas**: la sala vacía durante el vuelo.

## Ensayar en la compu (sin dron)

Se puede ensayar todo el procedimiento contra PX4 SITL + Gazebo:

```sh
# terminal 1: simulador sin nuestro stack
STACK=0 SENSOR=lidar ./launch_sim_gazebo.sh
# terminal 2: la etapa, igual que en el dron (en SITL no hay radio: sólo avisa)
PX4_SITL=1 ./sala.sh hitl hover
```

En el ensayo, el sensor y el perfil del mapper son los de `simulacion.dron`
(`sala.yaml`), no los de `dron.sensor`.
