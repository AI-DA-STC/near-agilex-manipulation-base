#!/usr/bin/env bash
# PIPELINE 5 fast plan (p5-fast-plan-v1): p5_plan.sh with every speed switch on. Use after start_pipeline5_fast.sh.
#   bash p5_fast_plan.sh "eggplant" "the middle of the basket"        then (hand on STOP)  bash p5_execute.sh
# Any setting can be overridden in front of the command, e.g. P5_MTC_MAX_SOLUTIONS=10 bash p5_fast_plan.sh ...
export P5_EARLY_WRIST="${P5_EARLY_WRIST:-1}"            # wrist boxes alongside pose_transform
export P5_ONE_CLIENT="${P5_ONE_CLIENT:-1}"              # one service client instead of `ros2 service call` per step
export P5_BG_PICTURE="${P5_BG_PICTURE:-1}"              # picture + fingertip check while MTC plans (plan kept only if it passes)
export P2_GRASP_FALLBACKS="${P2_GRASP_FALLBACKS:-9}"    # round 13: attempt 1 tries G1, then the next 9 grasps ...
export P2_PLACE_YAW_RANGE_DEG="${P2_PLACE_YAW_RANGE_DEG:-60}"   # ... release yaw +-60 deg when the place check gives none (speed 7: = its range) ...
export P5_MTC_MAX_SOLUTIONS="${P5_MTC_MAX_SOLUTIONS:-10}"      # round 13: ... and stops after 10 solutions ...
export P5_MTC_RETRY="${P5_MTC_RETRY:-1}"                # ... and if that finds nothing: once more with the full search
export P5_MTC_RETRY_MAX="${P5_MTC_RETRY_MAX:-20}"     # round 13: ... the retry (only if attempt 1 finds nothing): 20 solutions
export P5_QUICK_START="${P5_QUICK_START:-1}"            # speed 5: start-pose check by the one client (the script only when it must move)
export P5_FAST_PREP="${P5_FAST_PREP:-1}"                # speed 6: pre-check + prompts in one Python process, ROS loaded once
export P5_PLACE_MATCH="${P5_PLACE_MATCH:-1}"            # speed 7: MTC releases at the yaws the place check checked
export P5_PATH_CHECK="${P5_PATH_CHECK:-1}"              # round 8: MoveIt's pre-segment check made while planning (no stop half way)
export P5_JI_MAX_STEP="${P5_JI_MAX_STEP:-0.05}"         # round 8: joint interpolation collision-checked every 0.05 rad (MTC: 0.1)
export P5_STACK="${P5_STACK:-1}"                        # round 9: object put down level, centred on the target, faces lined up
export P5_JOINT_REPLAN="${P5_JOINT_REPLAN:-1}"          # round 10: a joint turning > 3 rad -> another solution / plan again
export P5_ZONE_ALLOW="${P5_ZONE_ALLOW:-1}"              # round 11: camera boxes ON the object / landing spot may be touched
export P5_BLOCK_REPORT="${P5_BLOCK_REPORT:-1}"          # round 11: a failed plan names what blocked it
export P5_START_RETRY="${P5_START_RETRY:-1}"            # round 10: a lost start-pose answer -> check, try once more
export PYTHONFAULTHANDLER="${PYTHONFAULTHANDLER:-1}"    # round 10: a crashing Python process prints where it was
exec bash "$(cd "$(dirname "$0")" && pwd)/p5_plan.sh" "$@"
