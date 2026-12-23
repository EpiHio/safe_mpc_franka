#!/usr/bin/env bash
# Launch only RViz for the running FR3 move_group.
set -eu
unset GTK_PATH GIO_MODULE_DIR GDK_PIXBUF_MODULE_FILE GDK_PIXBUF_MODULEDIR LOCPATH
export QT_QPA_PLATFORMTHEME=qt5ct
share=$(ros2 pkg prefix --share franka_fr3_moveit_config)
python3 - "$share" <<'PY'
import subprocess
import sys
import tempfile
import xml.etree.ElementTree as ET
from pathlib import Path
import yaml

share = Path(sys.argv[1])
params = {}
for name in ('robot_description', 'robot_description_semantic'):
    result = subprocess.check_output(
        ['ros2', 'param', 'get', '/move_group', name, '--hide-type'],
        text=True, timeout=12)
    root = ET.fromstring(result)
    if root.tag != 'robot':
        sys.exit(f'Invalid /move_group parameter: {name}')
    params[name] = result
if root.find("./group[@name='right_fr3_arm']") is not None:
    share = Path(subprocess.check_output(["ros2", "pkg", "prefix", "--share", "mr1000_franka_fr3_moveit_config"], text=True).strip())
elif root.find("./group[@name='fr3_arm']") is None:
    sys.exit('Expected the single-arm fr3_arm group in /move_group')
params['robot_description_kinematics'] = yaml.safe_load(
    (share / 'config/kinematics.yaml').read_text())
with tempfile.TemporaryDirectory(prefix='fr3-rviz-') as folder:
    config = Path(folder) / 'preview.rviz'
    config.write_text((share / 'rviz/moveit.rviz').read_text()
                      .replace('Planning Group: fr3_manipulator', 'Planning Group: fr3_arm')
                      .replace("Planning Group: dual_arm", "Planning Group: right_fr3_arm")
                      .replace('Loop Animation: false', 'Loop Animation: true'))
    model = Path(folder) / 'model.yaml'
    model.write_text(yaml.safe_dump({'/**': {'ros__parameters': params}}, width=1000000))
    sys.exit(subprocess.call(['rviz2', '-d', str(config), '--ros-args',
                              '--params-file', str(model)]))
PY
