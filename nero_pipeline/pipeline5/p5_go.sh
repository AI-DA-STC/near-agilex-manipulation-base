#!/bin/bash
# PIPELINE 5 - look, plan and EXECUTE in one go (no typing): as soon as a plan exists, the arm runs it. Hand on STOP.
#   bash ~/nero_pipeline_launch/pipeline5/p5_go.sh "eggplant" "the middle of the basket"
P5_GO_VERSION="p5-go-v2"   # v2: P5_FAST_PREP (round 6's quick pre-check) |
echo "PIPELINE 5 GO - the arm moves right after planning: hand on STOP"
export PATH="$(echo "$PATH" | tr ':' '\n' | grep -vE 'miniconda3/(bin|envs/[^/]+/bin)$|anaconda3/(bin|envs/[^/]+/bin)$' | paste -sd:)"
command -v conda >/dev/null 2>&1 || { [ -x "$HOME/miniconda3/condabin/conda" ] && export PATH="$PATH:$HOME/miniconda3/condabin"; }
export CONDA_SHLVL=0
unset CONDA_PREFIX CONDA_DEFAULT_ENV CONDA_PROMPT_MODIFIER $(env | sed -n "s/^\(CONDA_PREFIX_[0-9]*\)=.*/\1/p")
D="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
source /opt/ros/humble/setup.bash 2>/dev/null; source "$HOME/agx_arm_ws/install/setup.bash" 2>/dev/null
if [ -z "${1:-}" ]; then echo 'usage: p5_go.sh "<what to pick>" ["<where to place>"]'; exit 2; fi
if [ "${P5_FAST_PREP:-0}" = 1 ]; then   # PIPELINE 5 speed 7 (p5-go-v2): round 6's quick pre-check, as in p5_plan.sh
    export P5_PREP_FILE="/tmp/p5_prep_$$.json"; rm -f "$P5_PREP_FILE"; trap 'rm -f "${P5_PREP_FILE:-}"' EXIT
    prc=0; /usr/bin/python3 "$D/p5_prep.py" --task "$1" --target "${2:-plate}" --out "$P5_PREP_FILE" --start_hint "bash $D/start_pipeline5.sh" || prc=$?
    if [ "$prc" = 1 ]; then rm -f "$P5_PREP_FILE"; exit 1; fi
    if [ "$prc" != 0 ] || [ ! -s "$P5_PREP_FILE" ]; then
        echo "(quick pre-check not available - the full pre-check runs)"; rm -f "$P5_PREP_FILE"; unset P5_PREP_FILE
        bash "$D/p5_precheck.sh" || exit 1
    else
        rm -f "$HOME/p3_runs/p5_grasp_latest.json" "$HOME/p3_runs/p5_plan_latest.bin" "$HOME/p3_runs/p5_plan_latest.json"
        rm -f /tmp/p5_view/view.png
        /usr/bin/python3 "$D/p5_tidy.py" > /dev/null
    fi
else
bash "$D/p5_precheck.sh" || exit 1
fi
export P5_WRIST="${P5_WRIST:-on}" P4_WRIST="${P5_WRIST:-on}" P3_SHOW_PICTURE="${P3_SHOW_PICTURE:-0}" P5_PLAN_EXIT=1
/usr/bin/python3 "$D/core/p3_go.py" --plan --task "$1" --target "${2:-plate}" --run_script "$D/p5_run.sh" || { echo "NOT EXECUTED"; exit 1; }
[ -f "$HOME/p3_runs/p5_plan_latest.bin" ] || { echo "NOT EXECUTED (no plan saved)"; exit 1; }
bash "$D/p5_execute.sh"
