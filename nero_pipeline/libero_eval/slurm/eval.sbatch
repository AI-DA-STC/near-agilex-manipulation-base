#!/bin/bash
# pipeline 5 on LIBERO: one GPU = one GraspMolmo worker + one SAM2 worker (pipeline 5's own worker scripts, env p5models)
# + NSIM LIBERO sim processes (env libero, EGL) that share them through a node-local spool.
#
#   RUN=eval_zeroshot_v1 SUITE=libero_object TASKS=0-9 EPISODES=0-99 NSIM=16 \
#     sbatch --job-name=p5libero-eval-object --gres=gpu:1 --cpus-per-task=40 --mem=160G slurm/eval.sbatch
#
# env: RUN (run name, -> runs/$RUN), SUITE, TASKS, EPISODES, NSIM (sim processes), DEV=1 (improvement-round seeds), CFG (JSON agent overrides),
#      NOVIDEO=1, BUDGET (hard step cap, default 600)
#SBATCH --output=/home/krishna/Workspace/near-agilex-manipulation-base/nero_pipeline/libero_eval/runs/slurm-%x-%j.out
#SBATCH --time=2-00:00:00
#SBATCH --ntasks=1
set -u
HERE=/home/krishna/Workspace/near-agilex-manipulation-base/nero_pipeline/libero_eval
P5=$HERE/../pipeline5
RUN_DIR=$HERE/runs/${RUN:?RUN not set}
NSIM=${NSIM:-8}
SPOOL=/tmp/p5libero_${SLURM_JOB_ID:-$$}
mkdir -p "$RUN_DIR/logs" "$SPOOL/gm" "$SPOOL/sam" "$SPOOL/img"
source ~/miniforge3/etc/profile.d/conda.sh
echo "[$(date +%T)] job ${SLURM_JOB_ID:-local} on $(hostname): suite ${SUITE} tasks ${TASKS} episodes ${EPISODES}, $NSIM sim processes, GPU ${CUDA_VISIBLE_DEVICES:-?}"
nvidia-smi --query-gpu=index,name,memory.used --format=csv,noheader

# ---- pipeline 5's model workers (loaded once)
conda activate p5models
export HF_HUB_OFFLINE=1 TRANSFORMERS_OFFLINE=1
python "$P5/core/p3_graspmolmo_worker.py" --spool "$SPOOL/gm" --parent_pid $$ --dtype bf16 > "$RUN_DIR/logs/graspmolmo_${SLURM_JOB_ID:-$$}.log" 2>&1 &
python "$P5/p5_sam2_worker.py" --spool "$SPOOL/sam" --parent_pid $$ --model large --repo ~/models/sam2 > "$RUN_DIR/logs/sam2_${SLURM_JOB_ID:-$$}.log" 2>&1 &
conda deactivate
for w in gm sam; do
  for i in $(seq 1 600); do [ -f "$SPOOL/$w/ready.json" ] && break; sleep 1; done
  [ -f "$SPOOL/$w/ready.json" ] || { echo "worker $w not ready"; cat "$RUN_DIR"/logs/*_${SLURM_JOB_ID:-$$}.log; exit 1; }
  echo "[$(date +%T)] $w ready: $(cat $SPOOL/$w/ready.json)"
done

# ---- the sim processes
conda activate libero
export MUJOCO_GL=egl PYOPENGL_PLATFORM=egl OMP_NUM_THREADS=1 MKL_NUM_THREADS=1
EXTRA=""
CFG_JSON="${CFG:-}"; [ -z "$CFG_JSON" ] && CFG_JSON="{}"
[ "${DEV:-0}" = "1" ] && EXTRA="$EXTRA --dev"
[ "${NOVIDEO:-0}" = "1" ] && EXTRA="$EXTRA --no-video"
PIDS=""
for k in $(seq 0 $((NSIM - 1))); do
  python "$HERE/run_eval.py" --run-dir "$RUN_DIR" --spool "$SPOOL" --suite "$SUITE" --tasks "$TASKS" --episodes "$EPISODES" \
    --shard "$k/$NSIM" --budget "${BUDGET:-600}" --cfg "$CFG_JSON" $EXTRA > "$RUN_DIR/logs/${SUITE}_${SLURM_JOB_ID:-$$}_s$k.log" 2>&1 &
  PIDS="$PIDS $!"
done
wait $PIDS
echo "[$(date +%T)] sims done"
touch "$SPOOL/gm/quit" "$SPOOL/sam/quit"
sleep 2
rm -rf "$SPOOL"
grep -h "SUCCESS\|fail" "$RUN_DIR"/logs/${SUITE}_${SLURM_JOB_ID:-$$}_s*.log | wc -l
