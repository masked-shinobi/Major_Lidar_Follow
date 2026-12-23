#!/bin/bash
set -eo pipefail
cd "$(dirname "$0")/.."
source ~/major_robot_ws/env.sh
export PYTHONPATH="$PWD:$PWD/lesson20a1:$PWD/lesson20a:$PWD/lesson19f:$PWD/lesson19e:$PWD/lesson19d/follow_sim:$PWD/lesson19d/follow_sim/nodes:$PYTHONPATH"
export MPLCONFIGDIR=/tmp/mpl20a1 ROS_DOMAIN_ID=94 ROS_LOCALHOST_ONLY=1 ROS_LOG_DIR=/tmp/ros20a1
export OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 MKL_NUM_THREADS=1 PYTEST_DISABLE_PLUGIN_AUTOLOAD=1
py="$FOLLOW_WS/py312/bin/python"
case "$1" in
 verify) sha256sum --quiet -c lesson20a1/lesson20a.sha256
         bash lesson20a/run.sh verify
         wc -l lesson20a1/lesson20a.sha256 lesson20a/{history,hidden,archive}.sha256;;
 feasibility) exec flock -n lesson20a1/.lock "$py" -u "lesson20a1/$1.py" "${@:2}";;
 audit|legacy|compatibility|gates|target_analysis|continuations) exec "$py" -u "lesson20a1/$1.py" "${@:2}";;
 replay|smoke|ir|gazebo|seeds|plan) exec flock -n lesson20a1/.lock "$py" -u lesson20a1/study21.py "$@";;
 tests) exec "$py" -P -m pytest -p pytest_checkpoint21 -p no:cacheprovider -q "$FOLLOW_WS/src/follow_sim/tests" lesson19f/test_audit.py lesson20a/test_candidate.py lesson20a1/test_refinement.py;;
 *) exit 2;;
esac
