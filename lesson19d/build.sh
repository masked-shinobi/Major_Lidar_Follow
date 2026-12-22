#!/bin/bash
set -e
source /opt/ros/jazzy/setup.bash
here=$(cd "$(dirname "$0")" && pwd)
root=$(dirname "$here")
ws=${WS:-$HOME/major_robot_ws}
mkdir -p "$ws/src" "$ws/archive/apps/interactive_robot_sim"
cd "$ws"
cp -R --preserve=timestamps "$here/follow_sim" src/
cp -R "$root/src" archive/
cp "$root"/apps/interactive_robot_sim/*.py archive/apps/interactive_robot_sim/
manifest=results/metrics/target_occlusion_multiseed_49e900b49b3d/model_manifest.json
(cd "$root" && cp --parents "$manifest" simulations/2d/worlds/*.yaml models/hybrid_residual_20261219_201427_d44b5d48/{config.json,Hybrid/step_080000.zip} models/lesson18/production_79a4f98456/5100010{1,2,3}/step_080000/model.zip "$ws/archive/")
cat > env.sh <<'ENV'
source /opt/ros/jazzy/setup.bash
export FOLLOW_WS=$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)
export PYTHONPATH="$FOLLOW_WS/archive:$PYTHONPATH"
export GZ_PARTITION=${GZ_PARTITION:-lesson19d_$USER}
export ROS_DOMAIN_ID=${ROS_DOMAIN_ID:-78}
export MPLBACKEND=Agg PYTHONDONTWRITEBYTECODE=1
export GZ_GUI_PLUGIN_PATH="$FOLLOW_WS/install/follow_sim/lib:${GZ_GUI_PLUGIN_PATH:-}"
export GZ_SIM_RESOURCE_PATH="$FOLLOW_WS/install/follow_sim/share/follow_sim/models:${GZ_SIM_RESOURCE_PATH:-}"
ENV
source env.sh
# Normalize the Windows path separators in the Linux copy only.
py312/bin/python - "$ws/archive/$manifest" <<'PYTHON'
from pathlib import Path, PureWindowsPath
import json,sys
p = Path(sys.argv[1])
records = json.loads(p.read_text())
for row in records.values():
    row["path"] = PureWindowsPath(row["path"]).as_posix()
p.write_text(json.dumps(records,indent=2))
PYTHON
py312/bin/python src/follow_sim/generate.py
sed -e '/<!-- World control -->/,/<!-- World statistics -->/d' -e '/<!-- Insert simple shapes -->/,$d' \
    -e 's|<width>1000|<width>1220|' -e 's|<height>845|<height>798|' \
    -e 's|<camera_pose>.*</camera_pose>|<camera_pose>5 0.5 7.7 0 1.04 1.570796</camera_pose>|' \
    /opt/ros/jazzy/opt/gz_sim_vendor/share/gz/gz-sim8/gui/gui.config > src/follow_sim/config/arena.config
cat >> src/follow_sim/config/arena.config <<'GUI'
<plugin filename="DrivePanel" name="Target drive">
  <gz-gui>
    <property key="state" type="string">docked</property>
    <property key="width" type="double">440</property>
    <property key="showTitleBar" type="bool">false</property>
  </gz-gui>
</plugin>
GUI
colcon build --base-paths src --packages-select follow_sim
echo 'source "$FOLLOW_WS/install/local_setup.bash"' >> env.sh
