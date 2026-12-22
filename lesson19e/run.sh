#!/bin/bash
set -e
source ~/major_robot_ws/env.sh
here=$(cd "$(dirname "$0")" && pwd)
export PYTHONPATH="$FOLLOW_WS/archive:$here/../lesson19d/follow_sim:$here/../lesson19d/follow_sim/nodes:$PYTHONPATH"
export MPLCONFIGDIR=/tmp/mple ROS_DOMAIN_ID=89 ROS_LOCALHOST_ONLY=1
export ROS_LOG_DIR=$(mktemp -d)
if [[ "$1" == test || "$1" == live-test ]]; then
  if [[ "$1" == live-test ]]; then export CHECK_GAZEBO=1; fi
  export PYTEST_DISABLE_PLUGIN_AUTOLOAD=1
  cd "$here"
  exec "$FOLLOW_WS/py312/bin/python" -m pytest -q -p no:cacheprovider "$here/test_transfer.py"
fi
exec "$FOLLOW_WS/py312/bin/python" -u "$here/main.py" "$@"
