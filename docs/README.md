# Documentación: por dónde empezar

Los comandos están en `rmap help`. Esto es qué leer según lo que quieras hacer.

**Para presentar el proyecto** (propósito, cómo funciona, resultados con
videos, limitaciones y próximos pasos): [informe-mvp.md](informe-mvp.md).
Los videos se generan con `rmap demo <escenario> --gif` (simulación offline,
sin ROS; necesita matplotlib y ffmpeg).

## Usar el sistema

| Quiero… | Leer |
|---|---|
| Simular un mapeo en Gazebo | [gazebo.md](gazebo.md) |
| Usar el panel (puerto, web, órdenes desde la terminal) | [panel.md](panel.md) |
| Volar una ruta sobre un mapa ya guardado | [mapa-y-ruta.md](mapa-y-ruta.md) |
| Preparar la Jetson y la Pixhawk 6C | [jetson-px4-1.17.md](jetson-px4-1.17.md) |
| Probar el dron real por etapas (banco → sala) | [pruebas-fisicas.md](pruebas-fisicas.md) |
| Elegir o conectar sensores (estéreo, TF-Luna, lidar…) | [sensores.md](sensores.md) |
| Saber lo mínimo que tiene que llevar el dron | [dron-minimo.md](dron-minimo.md) |

## Entender cómo funciona

| Tema | Leer |
|---|---|
| Nodos, tópicos, marcos y algoritmos | [arquitectura.md](arquitectura.md) |
| Evasión en entornos reales (frenado, latencia, sectores) | [evasion-entornos-reales.md](evasion-entornos-reales.md) |
| Entradas basura y configuración inválida | [hardening.md](hardening.md) |
| Casos de falla con el dron real | [revision-casos-falla.md](revision-casos-falla.md) |
| Uso de CPU y velocidad de la simulación | [optimizacion-2026-12.md](optimizacion-2026-12.md) |

## Historial

| Qué | Leer |
|---|---|
| Qué se hizo y por qué, en orden (leer antes de cambiar algo) | [bitacora.md](bitacora.md) |
| Planes de trabajo ya ejecutados | [plan-sencillo.md](plan-sencillo.md), [plan-sitl-hitl.md](plan-sitl-hitl.md) |
| Investigación de evasión (planificadores, autopilotos, brechas) | [investigacion/](investigacion/) |
