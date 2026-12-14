#!/bin/bash
# PIPELINE 5 speed 2 (p5-run-v3): P5_ONE_CLIENT=1 -> the checked calls go through ONE running client (p5_call_client.py, started right here,
# so its start-up and the service discovery happen during the start-pose move) instead of `ros2 service call` each time. Same lines, same checks.
P5_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
P5_CLIENT_PID=""
if [ "${P5_ONE_CLIENT:-0}" = 1 ]; then
    coproc P5_CLIENT { exec /usr/bin/python3 -u "${P5_CALL_CLIENT:-$P5_DIR/p5_call_client.py}"; }
    P5_CLIENT_KEEP_PID="$P5_CLIENT_PID"
    trap 'p5_rc=$?; kill "$P5_CLIENT_KEEP_PID" 2>/dev/null || true; exit $p5_rc' EXIT   # the client never outlives this script; its exit code is kept
    echo "--- one service client started (P5_ONE_CLIENT=1)"
fi
p5_client_alive() { [ -n "${P5_CLIENT_PID:-}" ] && kill -0 "$P5_CLIENT_PID" 2>/dev/null && [ -n "${P5_CLIENT[1]:-}" ]; }
p5_call() {   # prints the same lines as `ros2 service call "$1" std_srvs/srv/Trigger`; 0 = answered, 2 = client gone before anything, 3 = no answer
    local line got=0 rc=0
    trap '' PIPE; printf '%s\n' "$1" >&"${P5_CLIENT[1]}" 2>/dev/null || rc=1; trap - PIPE   # a dead client cannot kill the run
    [ "$rc" = 0 ] || return 2
    while true; do
        rc=0; IFS= read -r -t "${P5_CALL_READ_S:-400}" line <&"${P5_CLIENT[0]}" || rc=$?
        if [ "$rc" != 0 ]; then
            if [ "$rc" -le 128 ] && [ "$got" = 0 ]; then return 2; fi   # closed before it printed anything: the request never left
            return 3
        fi
        [ "$line" = "__P5_CALL_DONE__" ] && return 0
        got=1; printf '%s\n' "$line"
    done
}
call_checked() {
    local p5c=1
    if p5_client_alive; then
        local tmp prc=0; tmp=$(mktemp /tmp/p5_call_XXXXXX.txt)
        p5_call "$1" > "$tmp" || prc=$?
        if [ "$prc" != 2 ]; then
            p5c=0
            [ "$prc" = 0 ] || echo "std_srvs.srv.Trigger_Response(success=False, message='p5_call: the one client gave no complete answer for $1')" >> "$tmp"
            out=$(cat "$tmp")
        fi
        rm -f "$tmp"
    fi
    if [ "$p5c" = 1 ]; then out=$(ros2 service call "$1" std_srvs/srv/Trigger 2>&1); fi
    echo "$out"; if echo "$out" | grep -q "success=False"; then echo "!!! $1 FAILED - stopping so the previous detection is not reused"; exit 1; fi
}
# PIPELINE 3 (GraspMolmo + Contact-GraspNet). A copy of run_pick_and_place.sh (pipeline 1): the same steps and services, with step 1 = GraspMolmo
# instead of Grounded-SAM-2. Needs start_pipeline3.sh running. The step lines are written so p3_go.py can time each step.
#   run_pick_and_place3.sh            plan + execute exactly like pipeline 1 (MTC_EXECUTE from your environment)
#   run_pick_and_place3.sh plan       plan only          run_pick_and_place3.sh execute   plan and execute (MTC_EXECUTE=y)
#   ... plan --last / execute --last  re-plan with the grasps and place spot ALREADY in pose_transform (no new GraspMolmo / Contact-GraspNet):
#                                     a cheap retry after "no IK found" (MoveIt's IK search is random, the next try often works)
#
# Runs the full perception chain, then immediately runs task planning -
# combined into one script specifically to avoid the "topic published
# before the next node subscribed" timing gap that happens when these are
# run as separate manual commands with any delay between them.
#
# Requires start_pipeline.sh to already be running (all nodes up).
#
# Usage:
#   chmod +x run_pick_and_place.sh
#   ./run_pick_and_place.sh

set -e
P3_RUN_VERSION="p3-run-v8"
P5_RUN_VERSION="p5-run-v8"   # v8: P5_START_RETRY, P5_JOINT_REPLAN retry |   # v7: the retry plans the old place (P5_STACK=0) |   # v6: P5_FAST_PREP - ROS not loaded a second time |   # v5: P5_QUICK_START (start-pose check by the one client) |   # v4: place + early wrist through the one client, P5_BG_PICTURE, P5_MTC_RETRY |   # v3: P5_ONE_CLIENT=1 (one service client) |   # v2: P5_EARLY_WRIST=1 starts the wrist boxes right after /p5/place, in the background |   # PIPELINE 5: Contact-GraspNet replaced by /p5/grasps; own core/ and wrist step (copy of p4-run-v1)
echo "p5_run $P5_RUN_VERSION"
echo "run_pick_and_place3 $P3_RUN_VERSION"
case "${1:-}" in
    plan) unset MTC_EXECUTE ;;
    execute) export MTC_EXECUTE=y ;;
    "") ;;
    *) echo "usage: run_pick_and_place3.sh [plan|execute] [--last]"; exit 2 ;;
esac
LAST=0
case "${2:-}" in
    --last) LAST=1 ;;
    "") ;;
    *) echo "usage: run_pick_and_place3.sh [plan|execute] [--last]"; exit 2 ;;
esac

echo "=== 0: moving the arm to the start pose (${START_POSE:-initial}) ==="
P5_AT_START=""
if [ "${P5_QUICK_START:-0}" = 1 ] && p5_client_alive; then   # PIPELINE 5 speed 5 (p5-run-v5): ask the running client instead of starting the script
    P5_AT_TMP=$(mktemp /tmp/p5_call_XXXXXX.txt)
    p5_call "@at_start" > "$P5_AT_TMP" || true
    P5_AT_LINE=$(grep -m1 "^at_start " "$P5_AT_TMP" || true); rm -f "$P5_AT_TMP"
    P5_AT_START=$(echo "$P5_AT_LINE" | cut -d' ' -f2)
fi
if [ "$P5_AT_START" = yes ]; then
    echo "Already at ${START_POSE:-initial} - no movement needed. (checked by the one client: ${P5_AT_LINE#at_start yes })"
else
    [ -n "$P5_AT_START" ] && echo "(start-pose check: ${P5_AT_LINE} -> move_to_pose_90deg.py decides and moves, as before)"
if ! /usr/bin/python3 "$HOME/nero_pipeline_launch/scripts/move_to_pose_90deg.py"; then
    [ "${P5_START_RETRY:-0}" = 1 ] || { echo "start-pose move failed"; exit 1; }
    # PIPELINE 5 round 10: on 7 Dec the controller moved the arm but its answer was lost ("Failed to send goal response") - look, try once more
    echo "(start-pose move reported a failure - its answer may have been lost; trying once more in 2 s: it does nothing if the arm is there)"
    sleep 2
    /usr/bin/python3 "$HOME/nero_pipeline_launch/scripts/move_to_pose_90deg.py" || { echo "start-pose move failed"; exit 1; }
fi
fi

if [ "${P5_FAST_PREP:-0}" = 1 ] && [ "${ROS_DISTRO:-}" = humble ] && case ":${AMENT_PREFIX_PATH:-}:" in *agx_arm_ws/install*) true ;; *) false ;; esac; then
    :   # PIPELINE 5 speed 6: ROS and the workspace are already loaded (p5_plan.sh did it); loading them again took 1.4 s
else
source /opt/ros/humble/setup.bash
source "$HOME/agx_arm_ws/install/setup.bash"
fi

if [ "$LAST" = 1 ]; then
echo "=== reusing the latest perception: the grasps and the place spot already in pose_transform (no new GraspMolmo / Contact-GraspNet). The objects must not have moved. ==="
else
echo "# 1/4  GraspMolmo: grasp point and object region (about 25 s)"
call_checked /graspmolmo/segment

echo ""
echo "# 2/4  pipeline 5 grasp step: grasps from GraspMolmo's point and the top camera (GraspMolmo answers the place question meanwhile)"
call_checked /p5/grasps

echo ""
echo "# 3/4  place point and obstacles (into MoveIt's planning scene), then the plate point in 3D"
# v7: a time limit, so a GraspMolmo node that died can never make the run wait forever
rc=0; prc=2
if p5_client_alive; then   # PIPELINE 5 speed 3 (p5-run-v4): through the one client, with the same time limit
    P5_PLACE_TMP=$(mktemp /tmp/p5_call_XXXXXX.txt); prc=0
    p5_call "/graspmolmo/place|${P3_PLACE_TIMEOUT_S:-120}" > "$P5_PLACE_TMP" || prc=$?
    out=$(cat "$P5_PLACE_TMP"); rm -f "$P5_PLACE_TMP"
    if [ "$prc" = 3 ] || echo "$out" | grep -q "p5_call_client: no answer from"; then rc=124; fi
fi
if [ "$prc" = 2 ]; then out=$(timeout "${P3_PLACE_TIMEOUT_S:-120}" ros2 service call /graspmolmo/place std_srvs/srv/Trigger 2>&1) || rc=$?; fi
echo "$out"
if [ "$rc" = 124 ]; then
    echo "!!! /graspmolmo/place did not answer within ${P3_PLACE_TIMEOUT_S:-120} s - the GraspMolmo node has probably stopped. Its log: ~/nero_pipeline_logs/<latest p3_...>/graspmolmo.log"
    exit 1
fi
if echo "$out" | grep -q "success=False"; then echo "!!! /graspmolmo/place FAILED - stopping so the previous detection is not reused"; exit 1; fi
# PIPELINE 5: the place point moved to where the gripper fits (SAM2 container), top-camera boxes rebuilt around it -> /p5/mask_target
call_checked /p5/place
# PIPELINE 5 speed (p5-run-v2): P5_EARLY_WRIST=1 starts the wrist boxes NOW (their last input, the place region, exists from here on), in the
# background alongside the target pose and pose_transform; they are collected and checked below, where they used to run.
P5_WRIST_BG=""
if [ "${P5_EARLY_WRIST:-0}" = 1 ] && [ "${P4_WRIST:-on}" != off ]; then
    P5_WRIST_OUT=$(mktemp /tmp/p5_wrist_early_XXXXXX.txt)
    if p5_client_alive && p5_call "@start /p5/wrist_obstacles" > /dev/null; then   # speed 3: sent through the one client, collected below
        P5_WRIST_BG=client
    else
        ros2 service call /p5/wrist_obstacles std_srvs/srv/Trigger > "$P5_WRIST_OUT" 2>&1 &
        P5_WRIST_BG=$!
    fi
    echo "--- wrist camera boxes started in the background (P5_EARLY_WRIST=1)"
fi
call_checked /target_pose/extract

echo ""
echo "=== 2/3: transforming both poses into base_link ==="
call_checked /pose_transform/transform_all

# PIPELINE 4: the wrist camera's 3D obstacle boxes (the arm is at its start pose and still), so MoveIt plans with BOTH cameras
echo ""
if [ "${P4_WRIST:-on}" != off ]; then
echo "=== 2b/3: wrist camera obstacles: 3D boxes at their real height, into MoveIt ==="
if [ -n "${P5_WRIST_BG:-}" ]; then
    P5_WRIST_RC=0
    if [ "$P5_WRIST_BG" = client ]; then
        p5_call "@wait /p5/wrist_obstacles" > "$P5_WRIST_OUT" || P5_WRIST_RC=$?
    else
        wait "$P5_WRIST_BG" || P5_WRIST_RC=$?
    fi
    out=$(cat "$P5_WRIST_OUT"); rm -f "$P5_WRIST_OUT"; echo "$out"
    if [ "$P5_WRIST_RC" != 0 ] || echo "$out" | grep -q "success=False" || ! echo "$out" | grep -q "success=True"; then
        echo "!!! /p5/wrist_obstacles FAILED (started early, P5_EARLY_WRIST=1) - stopping so the previous detection is not reused"; exit 1
    fi
else
call_checked /p5/wrist_obstacles
fi
else
echo "=== 2b/3: P4_WRIST=off: wrist obstacle boxes removed (top camera only) ==="
call_checked /p5/clear_wrist_obstacles
fi
fi

echo ""
echo "=== 3/3: what MoveIt received: the grasp and the place spot (picture opens) ==="
P5_PIC_BG=""
if [ "${P5_BG_PICTURE:-0}" = 1 ] && [ "${MTC_EXECUTE:-}" != y ]; then   # PIPELINE 5 speed 3: plan only - drawn while MTC plans, checked after
    P5_PIC_OUT=$(mktemp /tmp/p5_picture_XXXXXX.txt)
    /usr/bin/python3 "$HOME/nero_pipeline_launch/pipeline5/core/p3_picture.py" > "$P5_PIC_OUT" 2>&1 &
    P5_PIC_BG=$!
    echo "--- picture and fingertip check run while MTC plans (P5_BG_PICTURE=1); the plan is only kept if the check passes"
    PIC_RC=0
else
set +e
/usr/bin/python3 "$HOME/nero_pipeline_launch/pipeline5/core/p3_picture.py"
PIC_RC=$?
set -e
fi
if [ "$PIC_RC" = 3 ]; then
    echo "STOP: a fingertip of a grasp MoveIt may use would come too close to the table (see the FINGERS line above). Nothing was planned."
    echo "      Pipeline 5: read the /p5/grasps lines above (its own clearance) and the FINGERS line; P5_TIP_CLEARANCE sets a fixed clearance."
    exit 1
elif [ "$PIC_RC" != 0 ]; then
    echo "(the picture could not be made - the run continues)"
fi

echo ""
# v6: pipeline 3's own MTC (a copy of pipeline 2's): the release yaw follows the grasp and the SMOOTHEST solution is executed, so the wrist
# no longer turns ~180 deg. It tries the relay's grasps in order (the picture's G1 first; the others only if G1 cannot be planned).
# P3_MTC=pipeline1 uses pipeline 1's MTC instead.
export P2_GRASP_FALLBACKS="${P2_GRASP_FALLBACKS:-9}"
if [ "${P3_MTC:-p3}" = pipeline1 ]; then MTC_NAME="pipeline 1's MTC"; else MTC_NAME="pipeline 3's MTC: release yaw follows the grasp, smoothest solution"; fi
echo "=== MoveIt Task Constructor: plan$([ "${MTC_EXECUTE:-}" = y ] && echo " AND EXECUTE") ($MTC_NAME) ==="
# known harmless MoveIt/OMPL noise ('carrot' attach messages, planner defaults) is hidden; P3_LOG_FILTER=0 shows everything
if [ "${P3_LOG_FILTER:-1}" = 0 ]; then LOG_FILTER=(cat); else LOG_FILTER=(/usr/bin/python3 "$HOME/nero_pipeline_launch/pipeline5/core/p3_logfilter.py"); fi
if [ "${P3_MTC:-p3}" = pipeline1 ]; then
    ros2 launch nero_mtc_task mtc_pick_and_place.launch.py arm_type:=nero effector_type:=agx_gripper tcp_offset:="[0.037, 0, -0.0235, -1.5708, 0, -1.5708]" 2>&1 | "${LOG_FILTER[@]}"
else
    P5_MTC_LOG=$(mktemp /tmp/p5_mtc_XXXXXX.txt)
    ros2 launch "$HOME/nero_pipeline_launch/pipeline5/core/p3_mtc.launch.py" arm_type:=nero effector_type:=agx_gripper tcp_offset:="[0.037, 0, -0.0235, -1.5708, 0, -1.5708]" 2>&1 | tee "$P5_MTC_LOG" | "${LOG_FILTER[@]}"
    P5_RETRY_WHY=""
    if ! grep -q "Found [0-9]* solution" "$P5_MTC_LOG"; then P5_RETRY_WHY=noplan
    elif [ "${P5_JOINT_REPLAN:-0}" = 1 ] && grep -q "P5_REPLAN:" "$P5_MTC_LOG"; then P5_RETRY_WHY=joints; fi    # PIPELINE 5 round 10
    if [ "${P5_MTC_RETRY:-0}" = 1 ] && [ -n "$P5_RETRY_WHY" ]; then   # PIPELINE 5 speed 3: nothing planned, nothing moved
        if [ "$P5_RETRY_WHY" = joints ]; then
            echo "--- every solution turns a joint too far: planning ONCE more with more solutions (P5_JOINT_REPLAN=1)"
            P5_RETRY_STACK="${P5_STACK:-0}"
        else
            echo "--- MTC found no plan: trying ONCE more with ${P5_MTC_RETRY_MAX:-10} solutions and the old place (P5_MTC_RETRY=1)"   # round 13 wording
            [ "${P5_STACK:-0}" = 1 ] && echo "    (the retry uses the old place: P5_STACK=0 for it)"
            P5_RETRY_STACK=0
        fi
        P5_STACK="$P5_RETRY_STACK" P2_GRASP_FALLBACKS=9 P2_PLACE_YAW_RANGE_DEG=60 P5_MTC_MAX_SOLUTIONS="${P5_MTC_RETRY_MAX:-10}" \
            ros2 launch "$HOME/nero_pipeline_launch/pipeline5/core/p3_mtc.launch.py" arm_type:=nero effector_type:=agx_gripper tcp_offset:="[0.037, 0, -0.0235, -1.5708, 0, -1.5708]" 2>&1 | "${LOG_FILTER[@]}"
    fi
    rm -f "$P5_MTC_LOG"
fi
# PIPELINE 5 speed 3: the picture's fingertip check (started before MTC with P5_BG_PICTURE=1) decides whether the plan is kept
if [ -n "${P5_PIC_BG:-}" ]; then
    PIC_RC=0; wait "$P5_PIC_BG" || PIC_RC=$?
    cat "$P5_PIC_OUT"; rm -f "$P5_PIC_OUT"
    if [ "$PIC_RC" = 3 ]; then
        for f in "$HOME/p3_runs/p5_plan_latest.bin" "$HOME/p3_runs/p5_plan_latest.json"; do [ -f "$f" ] && mv -f "$f" "$f.refused"; done
        echo "STOP: a fingertip of a grasp MoveIt may use would come too close to the table (see the FINGERS line above)."
        echo "      The plan was NOT kept - p5_execute.sh has nothing to run. Pipeline 5: P5_TIP_CLEARANCE sets a fixed clearance."
        exit 1
    elif [ "$PIC_RC" != 0 ]; then
        echo "(the picture could not be made - the run continues)"
    fi
fi
