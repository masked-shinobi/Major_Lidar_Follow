#!/bin/bash
set -eo pipefail
cd "$(dirname "$0")/.."
case "${1:-}" in
  verify) exec sha256sum --quiet -c lesson20b/history.sha256;;
esac
source "${LESSON20B_WS:-$HOME/major_robot_ws}/env.sh"
set -u
export PYTHONPATH="$PWD:$PWD/lesson20b:$PWD/lesson20a1:$PWD/lesson20a:$PWD/lesson19f:$PWD/lesson19e:$PWD/lesson19d/follow_sim:$PWD/lesson19d/follow_sim/nodes:${PYTHONPATH:-}"
export MPLCONFIGDIR=/tmp/lesson20b-mpl ROS_DOMAIN_ID=95 ROS_LOCALHOST_ONLY=1 ROS_LOG_DIR=/tmp/lesson20b-ros
export OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 MKL_NUM_THREADS=1 PYTEST_DISABLE_PLUGIN_AUTOLOAD=1
py="$FOLLOW_WS/py312/bin/python"
case "${1:-}" in
  tests) exec "$py" -P -m pytest -p pytest_checkpoint21 -p no:cacheprovider -q "$FOLLOW_WS/src/follow_sim/tests" lesson19f/test_audit.py lesson20a/test_candidate.py lesson20a1/test_refinement.py lesson20b/test_lesson20b.py;;
  regression) exec bash lesson20a/run.sh regression;;
  *) exec flock -n lesson20b/.lock "$py" -u lesson20b/benchmark.py "$@";;
esac
