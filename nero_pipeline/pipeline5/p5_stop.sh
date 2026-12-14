#!/bin/bash
# PIPELINE 5 instant STOP (p5-stop-v1): run this in its OWN terminal and leave it open for the whole session.
#   SPACE / ENTER = STOP (RViz stays usable)    h = HARD FREEZE (old STOP)    r = reopen control    q = quit
export PATH="$(echo "$PATH" | tr ':' '\n' | grep -vE 'miniconda3/(bin|envs/[^/]+/bin)$|anaconda3/(bin|envs/[^/]+/bin)$' | paste -sd:)"
unset CONDA_PREFIX CONDA_DEFAULT_ENV PYTHONPATH
source /opt/ros/humble/setup.bash 2>/dev/null; source "$HOME/agx_arm_ws/install/setup.bash" 2>/dev/null
exec /usr/bin/python3 -u "$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)/p5_stop.py" "$@"
