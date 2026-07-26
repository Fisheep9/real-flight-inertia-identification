#!/usr/bin/env bash
set -euo pipefail

if [[ $# -ne 1 ]]; then
  echo "Usage: $0 /absolute/or/relative/path/to/flight.bag" >&2
  exit 2
fi

ROOT=$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)
INPUT_BAG=$(realpath "$1")
BINARY="$ROOT/catkin_ws/devel/lib/geom_inertia_estimator/geom_inertia_estimator"

if [[ ! -x "$BINARY" ]]; then
  echo "Estimator is not built; building it now."
  "$ROOT/build.sh"
fi

exec "$ROOT/catkin_ws/src/GeomInertiaEstimator/identify_real_flight.sh" "$INPUT_BAG"
