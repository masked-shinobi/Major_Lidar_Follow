#!/bin/bash
set -e
here=$(cd "$(dirname "$0")" && pwd)
bash "$here/build.sh"
cd "${WS:-$HOME/major_robot_ws}"
source env.sh
if [[ $# == 0 || "$1" == all ]]; then
    python3 "$here/check_layouts.py"
    PYTEST_DISABLE_PLUGIN_AUTOLOAD=1 py312/bin/python -m pytest -q -s src/follow_sim/tests
    for file in src/follow_sim/worlds/*.sdf; do SDF_PATH="$PWD/src/follow_sim/models" gz sdf -k "$file"; done
fi
if [[ "$1" == all ]]; then
    python3 "$here/smoke.py" empty classical_v4
    python3 "$here/smoke.py" occlusion hybrid_v5
    python3 "$here/smoke.py" moving hybrid_v4
elif [[ $# -gt 0 ]]; then
    python3 "$here/smoke.py" "$@"
fi
