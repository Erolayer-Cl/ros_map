# Arnés de QA adversarial

70 casos que estresan la evasión con condiciones de entorno real que los
escenarios de `src/uav_sim/scenarios/` no cubren: postes y cables finos (con
patrón de lidar no repetitivo), puertas angostas, ruido, polvo, puntos
perdidos, latencia de la nube, dron con más inercia, viento y ráfagas,
obstáculos que se mueven, cortes y "ceguera" del sensor, cámara de
profundidad de 87°, y combinaciones ("día real"). Corre sin ROS, sobre
`uav_sim.closed_loop`, extendiendo el mundo simulado sin tocar el código del
repo.

```sh
python3 qa/harness/run_all.py                    # los 70 casos (~5 min con varios núcleos)
python3 qa/harness/run_all.py --casos 2,7b,9c    # grupo, id o prefijo
python3 qa/harness/run_all.py --listar
python3 qa/harness/run_case.py --caso 1d_cable_fase -v --traza /tmp/1d.csv
python3 qa/harness/run_all.py --repo /otra/copia/del/repo   # comparar versiones
```

Veredictos: PASA, AVISO (terminó sin choque pero con despeje < 0.6 m, lento o
con el mapa impreciso) y FALLA (choque al radio real del dron, objetivo no
alcanzado, trabado o fantasmas en el mapa). Resultados en `qa/resultados/`.

Estado al último commit: 65/70 sin falla; el único choque es 9g (a propósito, ver abajo). Fallan, como límites
conocidos: puertas de 1.2 m (2a, 2f; 15 cm por lado con un dron de 0.9 m), el
rastro de una caja que se detuvo y se fue lejos del camino (7b). La cámara
configurada como lidar (9d) pasa desde el paso lento entre obstáculos.

Estéreo IMX219-83 y TF-Luna (fase C, 70 casos, 65/70 sin falla):
- 9e esquiva bien pero clasifica mal las paredes (ruido de 5 cm).
- 9f FALLA, límite del hardware: con 4 m de alcance y `no_hit_free_range` 0 el
  medio de una sala de 20 x 14 m nunca queda "libre": 41 %.
- 9g FALLA a propósito: en `17_sala_pared_lisa` las dos paredes lisas no dan
  puntos (`smooth_dropout` 1.0) y el dron **choca** contra una.
- 9h (estéreo + TF-Luna al frente, mismo escenario): PASA, despeje 1.03 m.
- 9i (9f + TF-Luna): cubre la sala (antes 31 %), lento (194 s).
El telémetro confirma espacio libre (sin eco = libre hasta 6 m, evidencia
débil) y ve las paredes lisas: es la compra que recomienda la fase C.

## Robustez (`qa/fuzz`, `qa/nodos`)

- `qa/fuzz/fuzz_core.py`: 29 entradas basura contra la lógica pura (NaN, nubes
  malformadas, reloj hacia atrás, sectores vacíos...). Sale con 1 si alguna falla.
- `qa/nodos/fakeros.py`: ROS 2 en memoria para correr `mapper_node`,
  `mission_node` y `fake_px4_world` sin ROS instalado. `run_nodes.py` vuela una
  misión; `run_inject.py <escenario> <s> <basura/s>` además inyecta mensajes
  rotos en vuelo y pasa si termina DONE sin choque ni setpoints no finitos.
- `./run_tests.sh robustez` corre los dos. Ver docs/hardening.md.
