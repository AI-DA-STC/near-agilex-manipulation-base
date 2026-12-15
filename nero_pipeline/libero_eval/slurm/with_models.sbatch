#!/bin/bash
# start pipeline 5's GraspMolmo + SAM2 workers on this job's GPU, then run $CMD (env libero, EGL) with $SPOOL set.
#   CMD='python dev/point_bench.py $SPOOL libero_object 0-9 0-3 runs/pb/obj.json' sbatch --job-name=p5libero-pointbench --gres=gpu:1 --cpus-per-task=8 slurm/with_models.sbatch
#SBATCH --output=/home/krishna/Workspace/near-agilex-manipulation-base/nero_pipeline/libero_eval/runs/slurm-%x-%j.out
#SBATCH --time=06:00:00
#SBATCH --ntasks=1
set -u
HERE=/home/krishna/Workspace/near-agilex-manipulation-base/nero_pipeline/libero_eval
P5=$HERE/../pipeline5
export SPOOL=/tmp/p5libero_${SLURM_JOB_ID:-$$}
mkdir -p "$SPOOL/gm" "$SPOOL/sam" "$SPOOL/img" "$HERE/runs/logs"
source ~/miniforge3/etc/profile.d/conda.sh
conda activate p5models
export HF_HUB_OFFLINE=1 TRANSFORMERS_OFFLINE=1
python "$P5/core/p3_graspmolmo_worker.py" --spool "$SPOOL/gm" --parent_pid $$ --dtype bf16 > "$HERE/runs/logs/gm_${SLURM_JOB_ID:-$$}.log" 2>&1 &
python "$P5/p5_sam2_worker.py" --spool "$SPOOL/sam" --parent_pid $$ --model large --repo ~/models/sam2 > "$HERE/runs/logs/sam2_${SLURM_JOB_ID:-$$}.log" 2>&1 &
conda deactivate
for w in gm sam; do
  for i in $(seq 1 600); do [ -f "$SPOOL/$w/ready.json" ] && break; sleep 1; done
  [ -f "$SPOOL/$w/ready.json" ] || { echo "worker $w not ready"; exit 1; }
done
echo "[$(date +%T)] models ready"
conda activate libero
export MUJOCO_GL=egl PYOPENGL_PLATFORM=egl OMP_NUM_THREADS=1
cd "$HERE"
eval "$CMD"
touch "$SPOOL/gm/quit" "$SPOOL/sam/quit"; sleep 2; rm -rf "$SPOOL"
