#!/bin/bash
# El dron del laboratorio en Gazebo, con el mismo stack que `rmap sim`.
#
#   extras/dron_lab/sim.sh                 # como `rmap sim` (casa de sala.yaml)
#   extras/dron_lab/sim.sh map 16_casa_obstaculos   # como `rmap map <escenario>`
#
# Es un extra: el stack no conoce este dron. Este script toma tu
# config/sala.yaml, cambia en una copia sólo lo que este dron necesita y le
# pasa a `rmap` el modelo, el airframe y el montaje de sensores por variables
# (EXTRA_*, ver scripts/launch_sim_gazebo.sh). Tu sala.yaml no se toca.
#
# Lo que cambia en la copia, y por qué:
# - simulacion.dron: actual_tfluna: este dron lleva la misma estéreo IMX219-83 +
#   TF-Luna que el de hoy; los sensores de Gazebo y el mapper son esos.
# - simulacion.posicion: vision: el flujo emulado está atado al x500_ideal.
# - seguridad.radio_dron: el de la ficha (brazo + media hélice, ~0.67 m). Con
#   el 0.45 del x500 la evasión lo dejaría pasar con las hélices en la pared.
set -eo pipefail

HERE=$(cd "$(dirname "$(readlink -f "${BASH_SOURCE[0]}")")" && pwd)   # extras/dron_lab
ROOT=$(cd "$HERE/../.." && pwd)                                       # raíz del repo
SPEC="$HERE/dron_lab.yaml"
SALA_USUARIO="${SALA:-$ROOT/config/sala.yaml}"
MODO="${1:-sim}"
case "$MODO" in
  sim|map) ;;
  *) echo "❌ Uso: extras/dron_lab/sim.sh [sim|map [escenario]]"; exit 1 ;;
esac

# Lo generado tiene que estar al día con la ficha (si no, el modelo y el
# airframe no coinciden con lo que se midió).
python3 "$HERE/drone_model.py" --check >/dev/null \
  || { echo "❌ El modelo está viejo: python3 extras/dron_lab/drone_model.py"; exit 1; }

# Radio = del centro a la punta de la hélice, sacado de la misma ficha.
RADIO=$(python3 - "$SPEC" <<'PY'
import sys
import yaml
spec = yaml.safe_load(open(sys.argv[1], encoding='utf-8'))
print(round(spec['motores']['radio'] + spec['helices']['diametro'] / 2.0, 2))
PY
)
AIRFRAME=$(python3 -c "import sys,yaml; print(yaml.safe_load(open(sys.argv[1]))['airframe'])" "$SPEC")

COPIA=$(mktemp /tmp/sala_dron_lab_XXXXXX.yaml)
sed -e 's|^  dron: .*|  dron: actual_tfluna|' \
    -e 's|^  posicion: .*|  posicion: vision|' \
    -e "s|^  radio_dron: .*|  radio_dron: $RADIO|" "$SALA_USUARIO" > "$COPIA"
for clave in "dron: actual_tfluna" "posicion: vision" "radio_dron: $RADIO"; do
  grep -q "^  $clave" "$COPIA" || { echo "❌ No encontré '${clave%%:*}:' en $SALA_USUARIO"; exit 1; }
done

echo "🚁 Dron del laboratorio (airframe $AIRFRAME, radio $RADIO m) — sala.yaml: $SALA_USUARIO"
export SALA="$COPIA"
export EXTRA_DIR="$HERE"
export EXTRA_MODEL=dron_lab
export EXTRA_AIRFRAME="$AIRFRAME"
export EXTRA_MAPPER="$HERE/mapper_gazebo_lab.yaml"
shift || true
exec bash "$ROOT/rmap" "$MODO" "$@"
