# Panel: desde la web y desde la terminal

El panel muestra el mapa en vivo y tiene los botones de la misión (mapear,
pausar, volver, aterrizar). Se abre solo con `rmap sim`, `rmap map`,
`rmap route`, `rmap fake`, `rmap drone` y `rmap hitl`. **No pide token ni
clave.**

## 1. Dónde está (puerto)

| Desde | Dirección |
|---|---|
| La misma compu (o Windows, si el stack corre en WSL) | **https://localhost:8443/** |
| Otra compu o el celular, en la misma red | **https://\<ip\>:8443/** |

- `rmap` imprime las dos al arrancar (`🖥️  Panel: ...`). La IP de la compu
  del dron: `hostname -I` (la primera).
- **Primera vez:** el navegador avisa porque el certificado es autofirmado.
  "Avanzado" → "Continuar" (o "Aceptar el riesgo"). La conexión va cifrada igual.
- **Cambiar el puerto o sacar el HTTPS:** en `config/sala.yaml`

  ```yaml
  panel:
    puerto: 8443     # otro número si el 8443 está ocupado
    https: true      # false = http://... (sin aviso del navegador, sin cifrar)
  ```

- ¿No abre? Revisar que el stack esté corriendo (`rmap panel` lo dice), que
  sea `https://` (no `http://`) y, desde otra compu, que estén en la misma red.

## 2. Desde la web

Abrir la dirección y usar los botones:

| Botón | Orden | Qué hace |
|---|---|---|
| Mapear sala | `map` | despega, explora el área y guarda el plano |
| Pausar / Seguir | `pause` / `resume` | se queda quieto en el aire / continúa |
| Volver a casa | `cancel` | vuelve al despegue y aterriza |
| **Aterrizar YA** | `abort` | aterriza donde está |
| Guardar mapa / Borrar mapa | `map_save` / `map_reset` | |
| Cargar mapa, Revisar ruta, Volar ruta | `map_load`, `route_check`, `route` | ver [mapa-y-ruta.md](mapa-y-ruta.md) |
| Empezar prueba | `start` | sólo en las etapas de `rmap hitl` |

## 3. Desde la terminal (con el repo): `rmap panel`

Mismas órdenes que los botones. Usa el puerto y el https de `sala.yaml`.

```sh
rmap panel                 # dirección + estado: misión, % mapeado, paredes, altura
rmap panel map             # = "Mapear sala"
rmap panel pause           # = "Pausar"       (rmap panel resume: seguir)
rmap panel cancel          # = "Volver a casa"
rmap panel abort           # = "Aterrizar YA"
rmap panel map_save        # guarda el mapa
rmap panel map_load casa   # carga el mapa guardado "casa" (nombres: rmap maps)
rmap panel route 2,0 2,3   # revisa y vuela una ruta (norte,este en m)
rmap panel orders          # la lista completa
```

Contesta `✅ ...` o `❌ ...` (y sale con código ≠ 0 si falla, para usarlo en
scripts). Para el panel de **otra compu** (p. ej. el dron desde la notebook):

```sh
PANEL_HOST=192.168.1.50 rmap panel           # estado del dron
PANEL_HOST=192.168.1.50 rmap panel abort
```

## 4. Desde la terminal sin el repo (curl)

Cualquier compu con `curl` (`-k` acepta el certificado autofirmado):

```sh
curl -k https://192.168.1.50:8443/api/state                              # estado (JSON)
curl -k -X POST -H 'X-Panel: 1' https://192.168.1.50:8443/api/cmd/map    # Mapear sala
curl -k -X POST -H 'X-Panel: 1' https://192.168.1.50:8443/api/cmd/abort  # Aterrizar YA
curl -k -X POST -H 'X-Panel: 1' -d '{"name": "casa"}' https://192.168.1.50:8443/api/cmd/map_load
```

La cabecera `X-Panel: 1` es obligatoria en las órdenes: impide que una página
web cualquiera las mande desde tu navegador. Sin ella responde 403.

## 5. Seguridad (sin token)

El token se quitó porque entorpecía las pruebas. Consecuencia: **cualquiera en
la misma red puede mandar órdenes al dron**. Para el vuelo real:

- usar una red propia del lab (o el hotspot de la Jetson), no una WiFi pública;
- o dejar el panel sólo en la Jetson y entrar por un túnel SSH:
  `ros2 launch uav_dashboard dashboard.launch.py` con `host: 127.0.0.1`
  (`src/uav_dashboard/config/dashboard.yaml`) y en la notebook
  `ssh -L 8443:localhost:8443 <usuario>@<ip-jetson>` → https://localhost:8443/;
- para sólo mirar: `allow_commands: false` en ese mismo archivo.

Un `sala.yaml` viejo con `panel: token: ...` sigue andando: `rmap check`
avisa que la línea ya no se usa.
