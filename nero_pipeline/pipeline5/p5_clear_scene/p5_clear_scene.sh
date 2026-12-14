#!/bin/bash
# PIPELINE 5: clear MoveIt's planning scene without restarting the pipeline (the table is kept). Run on the JETSON, no plan running.
#   bash p5_clear_scene.sh           clear and confirm        bash p5_clear_scene.sh --show     only show
export PATH="$(echo "$PATH" | tr ':' '\n' | grep -vE 'miniconda3/(bin|envs/[^/]+/bin)$|anaconda3/(bin|envs/[^/]+/bin)$' | paste -sd:)"
unset CONDA_PREFIX CONDA_DEFAULT_ENV PYTHONPATH
source /opt/ros/humble/setup.bash 2>/dev/null; source "$HOME/agx_arm_ws/install/setup.bash" 2>/dev/null
exec /usr/bin/python3 -u "$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)/p5_clear_scene.py" "$@"
