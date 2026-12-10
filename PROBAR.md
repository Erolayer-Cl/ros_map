# Probar en Gazebo (SITL)

El dron de hoy (cámara estéreo IMX219-83 + TF-Luna) en una casa simulada.
Despega solo, mapea, vuelve y aterriza.

## 1. Instalar (una vez)

Ubuntu 22.04 + ROS 2 Humble. Gazebo Harmonic, PX4 y el agente: ver
[docs/gazebo.md](docs/gazebo.md) §1 (son 6 comandos). Después:

```bash
./setup_workspace.sh                      # clona PX4 v1.17 y el agente uXRCE-DDS
sudo apt install python3-opencv           # la estéreo simulada
colcon build --symlink-install
```

## 2. Volar

```bash
./sala.sh sitl
```

Abrí el panel en el navegador: **https://localhost:8443/** (la 1.a vez:
"Avanzado" → "Continuar"; el token sale en la consola).

Tiene que pasar, en ~10 min:
despega → gira 360° → recorre la casa → vuelve a la cruz roja → aterriza (`DONE`).
En el mapa: paredes azules (planas), naranjas (irregulares), magenta (obstáculos).

Cortar: **Ctrl-C** (aterriza primero) o `./sala.sh parar`.

## 3. Cambiar algo (todo en `config/sala.yaml`)

| Qué | Clave | Valores |
|---|---|---|
| Casa | `simulacion.escenario` | `15_casa_cerrada` (vacía), `16_casa_obstaculos` (amueblada), `17_sala_pared_lisa` |
| Dron | `simulacion.dron` | `actual_tfluna` (el de hoy), `actual` (sin TF-Luna), `ideal` (cámara de profundidad), `lidar` |
| Sin ventana de Gazebo | `simulacion.ventana` | `false` (más rápido) |
| Esperar la orden | `simulacion.arranque_automatico` | `false` → botón "Mapear sala" |

## Si algo falla

- Logs: `/tmp/ros_map_gazebo/` (`ros.log` = misión y mapper, `px4.log`).
- Revisar la config sin volar: `./sala.sh revisar`.
- Va lento: en la consola tiene que salir "🎮 Gazebo renderiza en la GPU";
  `ros.log` dice "simulación a N x del tiempo real" (tiene que ser ~1.0).
  Con "⚠️ SOFTWARE" o < 1: `simulacion.ventana: false` y docs/gazebo.md §7.
- Más detalle: [docs/gazebo.md](docs/gazebo.md) (§7 problemas comunes).

Unreal no hace falta (quedó aparte en `extras/unreal/`).
