#!/bin/bash
set -e
cd "$(dirname "$0")/.."
source ~/major_robot_ws/env.sh
export PYTHONPATH="$PWD/lesson19f:$PWD/lesson19e:$PWD/lesson19d/follow_sim:$PWD/lesson19d/follow_sim/nodes:$PYTHONPATH"
export MPLCONFIGDIR=/tmp/mpl20a ROS_DOMAIN_ID=92 ROS_LOCALHOST_ONLY=1 ROS_LOG_DIR=/tmp/ros20a OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 MKL_NUM_THREADS=1

export PYTEST_DISABLE_PLUGIN_AUTOLOAD=1
py="$FOLLOW_WS/py312/bin/python"
case "$1" in
 verify) sha256sum --quiet -c lesson20a/history.sha256 lesson20a/hidden.sha256
 manifest="$PWD/lesson20a/archive.sha256"
 (cd "$FOLLOW_WS/archive" && sha256sum --quiet -c "$manifest");;
 tests) "$py" -P -m pytest -p no:cacheprovider -q "$FOLLOW_WS/src/follow_sim/tests" lesson19f/test_audit.py lesson20a/test_candidate.py;;
 regression) "$py" -m pytest -p no:cacheprovider -q tests --ignore=tests/test_generalization_safety_analysis.py --ignore=tests/test_hybrid_residual.py;;
 audit|design|legacy|checks|compatibility) exec "$py" -u "lesson20a/$1.py";;
 replay|pilot|smoke|ir|gazebo|gazebo-plan|seeds|challenge) exec flock -n lesson20a/.lock "$py" -u lesson20a/study.py "$1";;
 *) exit 2;;
esac
