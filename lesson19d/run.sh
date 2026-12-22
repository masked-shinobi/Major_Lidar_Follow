#!/bin/bash
set -e
here=$(cd "$(dirname "$0")" && pwd)
cd "${WS:-$HOME/major_robot_ws}"
source env.sh
for arg in "$@"; do
  if [[ "$arg" == gui:=false ]]; then
    exec python3 "$here/console.py" "$@"
  fi
done
exec ros2 launch follow_sim demo.launch.py "$@"
