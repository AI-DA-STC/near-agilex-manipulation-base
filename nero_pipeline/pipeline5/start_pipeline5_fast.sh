#!/usr/bin/env bash
# PIPELINE 5 fast start (p5-fast-start-v1): GraspMolmo + SAM2 on the laptop GPU (P5_REMOTE=1) and the fast wrist boxes (P5_FAST_WRIST=1).
# The same as:  P5_REMOTE=1 P5_FAST_WRIST=1 bash start_pipeline5.sh   (any of them can still be set to 0 in front of this command)
export P5_REMOTE="${P5_REMOTE:-1}" P5_FAST_WRIST="${P5_FAST_WRIST:-1}" P5_FAST_GRASP="${P5_FAST_GRASP:-1}" P5_GRASP_WORKER="${P5_GRASP_WORKER:-1}"   # speed 4: + the fast grasp check, speed 5: in its own process
# speed 7: the place check hands MTC checked release yaws and stacks ON raised tops; wrist points the top camera sees through are dropped,
#          a frozen wrist camera is refused, the last wrist points are kept for diagnosis
export P5_PLACE_MATCH="${P5_PLACE_MATCH:-1}" P5_PLACE_ON_TOP="${P5_PLACE_ON_TOP:-1}" P5_WRIST_CARVE="${P5_WRIST_CARVE:-1}" P5_WRIST_MAX_AGE_S="${P5_WRIST_MAX_AGE_S:-3}" P5_WRIST_DUMP="${P5_WRIST_DUMP:-1}"
export P5_STACK="${P5_STACK:-1}"                        # round 9: object put down level, centred on the target, faces lined up
export PYTHONFAULTHANDLER="${PYTHONFAULTHANDLER:-1}"    # round 10: a crashing Python node prints where it was
export P5_LOOK_AT_START="${P5_LOOK_AT_START:-1}"        # the picture window opens at start (placeholder until the first plan)
export P5_WINDOWS="${P5_WINDOWS:-1}"                    # every pipeline window to its place (bash p5_windows.sh save)
export P5_SUPPORT="${P5_SUPPORT:-1}"                    # round 12: an object on a brick / foam is grasped as the object
export P5_GRIPPER_FILTER="${P5_GRIPPER_FILTER:-1}"   # round 16: the wrist camera's own gripper is not an obstacle
exec bash "$(cd "$(dirname "$0")" && pwd)/start_pipeline5.sh" "$@"
