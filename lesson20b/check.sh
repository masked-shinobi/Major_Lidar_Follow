#!/bin/bash
# Audit saved artifacts without entering the controller evaluation loop.
set -eo pipefail
cd "$(dirname "$0")/.."
source "${LESSON20B_WS:-$HOME/major_robot_ws}/env.sh"
export PYTHONPATH="$PWD:$PWD/lesson20b:$PWD/lesson20a1:$PWD/lesson20a:$PWD/lesson19f:$PWD/lesson19e:$PWD/lesson19d/follow_sim:$PWD/lesson19d/follow_sim/nodes:${PYTHONPATH:-}"
export MPLCONFIGDIR=/tmp/lesson20b-mpl OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 MKL_NUM_THREADS=1 PYTEST_DISABLE_PLUGIN_AUTOLOAD=1
py="$FOLLOW_WS/py312/bin/python"
case "${1:-}" in
  history) exec "$py" -B lesson20b/historical_contact.py ;;
  replay) exec "$py" -B lesson20b/replay_smoke.py ;;
  tests) exec "$py" -P -m pytest -p no:cacheprovider -q lesson20b/test_routes.py ;;
  smoke|core) exec "$py" -B lesson20b/audit_routes.py "$1" ;;
  *) echo 'usage: bash lesson20b/check.sh {tests|history|replay|smoke|core}' >&2; exit 2 ;;
esac
