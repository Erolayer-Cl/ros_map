"""Estéreo pasiva -> nube de puntos (Python puro + numpy).

Lo usa `stereo_node` con la disparidad de OpenCV (SGBM) para la Waveshare
IMX219-83 (base 60 mm) en Gazebo y en la Jetson. Es lo mismo que hace
`stereo_image_proc`: la nube sale en el marco ÓPTICO de la cámara izquierda
(x derecha, y abajo, z adelante), que es lo que espera
`config/mapper_imx219_stereo.yaml`.

Profundidad: z = f·B/d. Con f ≈ 430 px y B = 0.06 m, 1 px de disparidad a 4 m
son ~0.6 m de error; por eso se corta en `max_depth` (4 m).
"""
import math

import numpy as np

# px de disparidad que se aceptan como error por el desfase entre las dos
# cámaras (≈ la precisión subpíxel de SGBM): más que esto ya es peor que el
# propio ruido del emparejamiento.
MAX_SKEW_ERROR_PX = 0.25
# rad/s de giro por debajo de los cuales el desfase no importa (dron quieto).
MIN_YAW_RATE = 1e-3
# Salto relativo de disparidad entre píxeles vecinos que ya es un borde de
# profundidad (un objeto delante de su fondo). Una pared vista de costado
# cambia < 5 % de un píxel al siguiente; el borde de una columna a 1.3 m
# contra una pared a 4 m, ~70 %.
MAX_DISPARITY_JUMP = 0.15


def max_pair_skew(focal_px, yaw_rate, tolerance, max_error_px=MAX_SKEW_ERROR_PX):
    """Desfase máximo (s) entre la imagen izquierda y la derecha de un par.

    Si las cámaras no disparan juntas y el dron gira a ω, la derecha ve la
    escena corrida f·ω·Δt píxeles: eso entra directo en la disparidad. Con
    0.8 rad/s y 5 ms son 1.7 px, ~1 m de error a 4 m (d = 6.5 px). Por eso el
    desfase tolerado baja con el giro; quieto vale `tolerance`. Gazebo no lo
    muestra (los dos stamps son iguales); la IMX219-83 no trae sincronía por
    hardware garantizada.
    """
    rate = abs(float(yaw_rate)) if yaw_rate is not None else 0.0
    if not math.isfinite(rate) or focal_px <= 0.0:
        return float(tolerance)
    if rate < MIN_YAW_RATE:
        return float(tolerance)
    return min(float(tolerance), float(max_error_px) / (float(focal_px) * rate))


def pad_left(gray, columns):
    """Agrega `columns` columnas a la izquierda repitiendo el borde.

    SGBM no calcula las primeras `numDisparities` columnas de la izquierda
    (con 96 de 640 el campo útil quedaba en −27°…+36° en vez de ±36.5°, y el
    mapper marcaba esa franja como vista y libre). Con el relleno la búsqueda
    llega a esas columnas: un punto lejano (disparidad chica) sí aparece en la
    derecha y se recupera. El relleno no tiene textura: `low_texture` lo
    descarta.
    """
    n = max(0, int(columns))
    img = np.asarray(gray)
    if n == 0 or img.ndim != 2:
        return img
    return np.pad(img, ((0, 0), (n, 0)), mode='edge')


def crop_left(image, columns):
    """Saca las `columns` columnas que agregó `pad_left`."""
    n = max(0, int(columns))
    return np.asarray(image)[:, n:] if n else np.asarray(image)


def drop_padded_matches(disparity):
    """NaN donde la correspondencia cae dentro del relleno (u − d < 0).

    Ese píxel de la derecha no existe: es el borde repetido. Un objeto cerca
    del borde izquierdo (disparidad grande) no lo ve la cámara derecha, y lo
    que SGBM encuentre ahí es inventado. Va después de `crop_left`.
    """
    d = np.array(disparity, dtype=np.float32, copy=True)
    if d.ndim != 2:
        return d
    cols = np.arange(d.shape[1], dtype=np.float32)[None, :]
    with np.errstate(invalid='ignore'):
        d[cols - d < 0.0] = np.nan
    return d


def drop_depth_edges(disparity, max_jump=MAX_DISPARITY_JUMP):
    """NaN en los píxeles pegados a un borde de profundidad.

    El bloque de SGBM mezcla el objeto y su fondo en el borde y da una
    disparidad intermedia: puntos "voladores" en el aire, detrás del objeto.
    En el caso 18 dejaban celdas ocupadas 0.4-0.8 m detrás de una columna
    fina que la unían con una mesa: salía una "pared" que no existe. Se
    descarta todo píxel cuya disparidad difiere de algún vecino (3x3) en más
    de `max_jump` (relativo). Un vecino NaN no cuenta (no se sabe).
    """
    d = np.array(disparity, dtype=np.float32, copy=True)
    if d.ndim != 2 or d.size == 0:
        return d
    h, w = d.shape
    padded = np.pad(d, 1, mode='constant', constant_values=np.nan)
    edge = np.zeros(d.shape, dtype=bool)
    with np.errstate(invalid='ignore', divide='ignore'):
        for dr in (-1, 0, 1):
            for dc in (-1, 0, 1):
                if dr == 0 and dc == 0:
                    continue
                nb = padded[1 + dr:1 + dr + h, 1 + dc:1 + dc + w]
                jump = np.abs(d - nb) / np.maximum(np.abs(d), np.abs(nb))
                edge |= jump > max_jump        # NaN da False: no cuenta
    d[edge] = np.nan
    return d


def focal_from_fov(width, hfov_rad):
    """Distancia focal en píxeles de una cámara pinhole ideal (Gazebo)."""
    return float(width) / (2.0 * math.tan(float(hfov_rad) / 2.0))


def sgbm_settings(width, focal_px, baseline_m, min_depth):
    """(num_disparities, block_size) para ver desde `min_depth`.

    OpenCV pide num_disparities múltiplo de 16; el bloque crece un poco con la
    resolución para no ver ruido en superficies con poca textura.
    """
    needed = focal_px * baseline_m / max(float(min_depth), 0.05)
    num = int(math.ceil(needed / 16.0)) * 16
    num = max(16, min(num, 16 * max(1, int(width) // 64)))
    block = 5 if width <= 480 else 7
    return num, block


def disparity_to_points(disparity, fx, cx, cy, baseline, min_depth=0.3, max_depth=4.0,
                        step=2, fy=None, min_disparity=0.5):
    """Disparidad (H, W) en píxeles -> puntos (N, 3) en el marco óptico.

    Disparidad <= `min_disparity`, NaN o fuera de [min_depth, max_depth] no
    da punto: NaN o un hueco es "no sé" (una pared lisa no tiene puntos y NO
    es espacio libre). `step` submuestrea filas y columnas.
    """
    d = np.asarray(disparity, dtype=np.float32)
    if d.ndim != 2 or d.size == 0 or not (fx > 0 and baseline > 0):
        return np.zeros((0, 3))
    fy = fx if fy is None else fy
    step = max(1, int(step))
    rows = np.arange(0, d.shape[0], step)
    cols = np.arange(0, d.shape[1], step)
    sub = d[np.ix_(rows, cols)]
    with np.errstate(divide='ignore', invalid='ignore'):
        z = (fx * baseline) / sub
    valid = np.isfinite(z) & (sub > min_disparity) & (z >= min_depth) & (z <= max_depth)
    if not np.any(valid):
        return np.zeros((0, 3))
    v, u = np.nonzero(valid)
    zz = z[valid].astype(np.float64)
    x = (cols[u] - cx) * zz / fx
    y = (rows[v] - cy) * zz / fy
    return np.column_stack((x, y, zz))


def _box_mean(img, block):
    """Promedio en una ventana de `block` x `block` (bordes recortados)."""
    k = max(1, int(block))
    h, w = img.shape
    c = np.cumsum(np.cumsum(np.pad(img, ((1, 0), (1, 0))), axis=0), axis=1)
    r = k // 2
    y0 = np.clip(np.arange(h) - r, 0, h)
    y1 = np.clip(np.arange(h) + r + 1, 0, h)
    x0 = np.clip(np.arange(w) - r, 0, w)
    x1 = np.clip(np.arange(w) + r + 1, 0, w)
    total = c[y1][:, x1] - c[y0][:, x1] - c[y1][:, x0] + c[y0][:, x0]
    return total / ((y1 - y0)[:, None] * (x1 - x0)[None, :])


def low_texture(gray, block=7, threshold=4.0):
    """Máscara (H, W) de píxeles sin textura suficiente para la disparidad.

    Promedio de |gradiente horizontal| en una ventana de `block` x `block`
    (como el textureThreshold de StereoBM, que SGBM no tiene). En el cielo, un
    piso liso o una pared lisa SGBM igual inventa coincidencias sueltas: esos
    píxeles se descartan y quedan como "no sé", nunca como obstáculo ni libre.

    Además se descarta todo píxel con algún vecino (en la misma ventana) sin
    textura: en el borde entre una pared y el cielo liso SGBM inventaba una
    franja de disparidad enorme (puntos a 0.5 m del dron, en Gazebo) y el dron
    no avanzaba nunca.
    """
    g = np.asarray(gray, dtype=np.float32)
    if g.ndim != 2 or g.shape[0] < 2 or g.shape[1] < 2:
        return np.ones(g.shape, dtype=bool)
    grad = np.zeros_like(g)
    grad[:, 1:] = np.abs(np.diff(g, axis=1))
    low = _box_mean(grad, block) < threshold
    return _box_mean(low.astype(np.float32), block) > 0.0


def image_to_gray(data, width, height, encoding, step=None):
    """Bytes de un sensor_msgs/Image -> (H, W) uint8. None si no se entiende."""
    enc = str(encoding).lower()
    channels = {'mono8': 1, '8uc1': 1, 'rgb8': 3, 'bgr8': 3, 'rgba8': 4, 'bgra8': 4}.get(enc)
    if channels is None or width <= 0 or height <= 0:
        return None
    step = int(step) if step else int(width) * channels
    buf = np.frombuffer(bytes(data), dtype=np.uint8)
    if buf.size < step * height or step < width * channels:
        return None
    img = buf[:step * height].reshape(height, step)[:, :width * channels]
    if channels == 1:
        return img.copy()
    img = img.reshape(height, width, channels).astype(np.float32)
    if enc.startswith('rgb'):
        r, g, b = img[..., 0], img[..., 1], img[..., 2]
    else:
        b, g, r = img[..., 0], img[..., 1], img[..., 2]
    return np.clip(0.299 * r + 0.587 * g + 0.114 * b, 0, 255).astype(np.uint8)
