#!/bin/bash
set -e
unset PYTHONPATH
ws=${WS:-$HOME/major_robot_ws}
mkdir -p "$ws"
env="$ws/py312"
if [ ! -x "$env/bin/pip" ]; then
  python3 -m venv --without-pip "$env"
  curl -fsSL https://bootstrap.pypa.io/get-pip.py -o "$ws/get-pip.py"
  "$env/bin/python" "$ws/get-pip.py"
fi
"$env/bin/pip" install torch==2.15.0+cpu --index-url https://download.pytorch.org/whl/cpu
"$env/bin/pip" install -r "$(dirname "$0")/requirements.txt"
PYTHONPATH= "$env/bin/pip" check
