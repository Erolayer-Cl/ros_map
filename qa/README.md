# Arnés de QA adversarial

65 casos que estresan la evasión con condiciones de entorno real que los
escenarios de `src/uav_sim/scenarios/` no cubren: postes y cables finos (con
patrón de lidar no repetitivo), puertas angostas, ruido, polvo, puntos
perdidos, latencia de la nube, dron con más inercia, viento y ráfagas,
obstáculos que se mueven, cortes y "ceguera" del sensor, cámara de
profundidad de 87°, y combinaciones ("día real"). Corre sin ROS, sobre
`uav_sim.closed_loop`, extendiendo el mundo simulado sin tocar el código del
repo.

```sh
python3 qa/harness/run_all.py                    # los 65 casos (~5 min con varios núcleos)
python3 qa/harness/run_all.py --casos 2,7b,9c    # grupo, id o prefijo
python3 qa/harness/run_all.py --listar
python3 qa/harness/run_case.py --caso 1d_cable_fase -v --traza /tmp/1d.csv
python3 qa/harness/run_all.py --repo /otra/copia/del/repo   # comparar versiones
```

Veredictos: PASA, AVISO (terminó sin choque pero con despeje < 0.6 m, lento o
con el mapa impreciso) y FALLA (choque al radio real del dron, objetivo no
alcanzado, trabado o fantasmas en el mapa). Resultados en `qa/resultados/`.

Estado al último commit: 62/65 sin falla, 0 choques. Fallan, como límites
conocidos: puertas de 1.2 m (2a, 2f; 15 cm por lado con un dron de 0.9 m), el
rastro de una caja que se detuvo y se fue lejos del camino (7b). La cámara
configurada como lidar (9d) pasa desde el paso lento entre obstáculos.

Estéreo IMX219-83 (9e, 9f; 67 casos en total, 63/67): 9e esquiva bien pero
clasifica mal las paredes (ruido de 5 cm). 9f FALLA: con
`no_hit_free_range` 0 cubre 41 %. Con 2 m llega a la cobertura en 262 s y con
3 m en 183 s, pero eso no es seguro: una pared lisa, que la estéreo no ve,
quedaría tallada como libre. Arreglo previsto: dar por libre sólo lo que
confirme un telémetro frontal (fase 5 de docs/plan-sencillo.md).

## Robustez (`qa/fuzz`, `qa/nodos`)

- `qa/fuzz/fuzz_core.py`: 29 entradas basura contra la lógica pura (NaN, nubes
  malformadas, reloj hacia atrás, sectores vacíos...). Sale con 1 si alguna falla.
- `qa/nodos/fakeros.py`: ROS 2 en memoria para correr `mapper_node`,
  `mission_node` y `fake_px4_world` sin ROS instalado. `run_nodes.py` vuela una
  misión; `run_inject.py <escenario> <s> <basura/s>` además inyecta mensajes
  rotos en vuelo y pasa si termina DONE sin choque ni setpoints no finitos.
- `./run_tests.sh robustez` corre los dos. Ver docs/hardening.md.
