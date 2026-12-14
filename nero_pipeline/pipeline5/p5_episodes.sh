#!/bin/bash
# PIPELINE 5 episodes (p5-episodes-v2): the same pick-and-place N times, each round planned AND executed, every round recorded.
#   bash p5_episodes.sh "eggplant" "the middle of the basket"  [-n 10]      (like p5_go.sh, N times)      bash p5_episodes.sh -h  (all options)
# Needs: the pipeline running (start_pipeline5_fast.sh), p5_stop.sh running in its own terminal, the laptop server.
export PATH="$(echo "$PATH" | tr ':' '\n' | grep -vE 'miniconda3/(bin|envs/[^/]+/bin)$|anaconda3/(bin|envs/[^/]+/bin)$' | paste -sd:)"
unset CONDA_PREFIX CONDA_DEFAULT_ENV PYTHONPATH
source /opt/ros/humble/setup.bash 2>/dev/null; source "$HOME/agx_arm_ws/install/setup.bash" 2>/dev/null
exec /usr/bin/python3 -u "$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)/p5_episodes.py" "$@"
