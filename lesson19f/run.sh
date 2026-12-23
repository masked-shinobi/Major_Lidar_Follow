#!/bin/bash
set -e
cd "$(dirname "$0")/.."
source ~/major_robot_ws/env.sh
export PYTHONPATH="$PWD/lesson19e:$PWD/lesson19d/follow_sim:$PWD/lesson19d/follow_sim/nodes:$PYTHONPATH"
export MPLCONFIGDIR=/tmp/mpl19f ROS_DOMAIN_ID=91 ROS_LOCALHOST_ONLY=1
export ROS_LOG_DIR=$(mktemp -d)
export OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 MKL_NUM_THREADS=1
case "$1" in
 replay|audit|contact_probe|replay_analysis) exec "$FOLLOW_WS/py312/bin/python" -u "lesson19f/$1.py" "${@:2}";;
 smoke|full) exec flock -n "lesson19f/.evaluation.lock" "$FOLLOW_WS/py312/bin/python" -u lesson19f/evaluate.py "$1";;
 *) exit 2;;
esac
