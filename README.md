# MoSAIC-DUO

**Modular Stages for Adaptive Interpretable manipulation Control with Dual-camera Unified Observation**

MoSAIC-DUO is a language-driven pick-and-place system for the **AgileX Nero** 7-DoF arm. You type what to pick and where to put it:

```bash
bash p5_fast_go.sh "eggplant" "middle of the basket"
```

It finds the object with a vision-language model, cuts it out with a segmenter, computes a grasp and a place pose from depth
and a measured gripper model, plans the whole motion with MoveIt Task Constructor, and executes it. Every stage writes a picture
and a report, so when something fails you can see exactly where and why.

- **No training needed.** The models are used as they are; grasps and places are computed geometrically.
- **Interpretable.** Each stage gives a reason for every decision, including every rejected grasp.
- **One plan per task.** A grasp is only accepted if a matching place, transit and retreat also exist.

> **Safety first.** The arm has **no physical emergency stop**. The only stop is pressing **SPACE** in the `p5_stop` terminal.
> Always plan without executing first, look at the plan in RViz, and keep a hand on STOP while the arm moves.

---

## Contents

1. [How it works](#how-it-works)
2. [Hardware](#hardware)
3. [Repository layout](#repository-layout)
4. [Setup: Jetson (robot computer)](#setup-jetson-robot-computer)
5. [Setup: laptop (GPU server, optional but recommended)](#setup-laptop-gpu-server-optional-but-recommended)
6. [Calibration](#calibration)
7. [Screen layout (RViz and windows)](#screen-layout-rviz-and-windows)
8. [First run, step by step](#first-run-step-by-step)
9. [Everyday use](#everyday-use)
10. [Running benchmark episodes](#running-benchmark-episodes)
11. [Where outputs go](#where-outputs-go)
12. [Configuration flags](#configuration-flags)
13. [Troubleshooting](#troubleshooting)
14. [Tests](#tests)
15. [Limitations](#limitations)
16. [Future work](#future-work)
17. [Credits](#credits)

---

## How it works

```mermaid
flowchart TD
    IN[/"Your command<br/>object phrase + target phrase"/] --> GM
    CAM[/"Top camera<br/>colour image + depth image"/] --> GM

    GM["<b>1. GraspMolmo</b><br/>in: colour image + both phrases<br/>out: pick pixel, place pixel"]
    GM -->|pick pixel| SEG
    GM -->|place pixel| PL

    SEG["<b>2. SAM2 + support peel</b><br/>in: colour image + pick pixel + depth<br/>out: object mask (brick/foam under it removed)"]
    SEG -->|object mask| GR

    GR["<b>3. Grasp search</b><br/>in: object mask + depth + calibration + gripper model<br/>out: 3 grasp poses G1-G3 (position, jaw angle, tilt, opening)"]
    GR -->|grasp poses + opening| PL
    GR -->|object points| OB

    PL["<b>4. Place search</b><br/>in: place pixel + depth + container mask + grasp opening<br/>out: place point + allowed release yaws (+ target faces)"]

    OB["<b>5. Collision scene</b><br/>in: top depth image + object points<br/>out: table box, obstacle boxes, object body"]

    GR -->|grasps| MTC
    PL -->|place point| MTC
    OB -->|boxes + object| MTC
    JS[/"Arm joint state"/] --> MTC

    MTC["<b>6. MTC planning</b><br/>in: grasps, place point, collision scene, joint state<br/>out: up to 10 complete pick-and-place solutions"]
    MTC -->|solutions| CH

    CH["<b>7. Choose + retime + path check</b><br/>in: solutions<br/>out: one timed trajectory MoveIt will not stop"]
    CH -->|trajectory| ARM

    ARM["<b>8. Execute on the Nero</b><br/>in: trajectory<br/>out: the object at the target"]
    STOP[/"p5_stop: SPACE"/] -.stops.-> ARM
    LAP[("Laptop GPU (optional)<br/>runs GraspMolmo + SAM2")] -.-> GM
    LAP -.-> SEG
```

One plan takes **35–60 s** and goes through these stages:

| # | Stage | What happens | Code |
| --- | --- | --- | --- |
| 1 | Start pose | The arm moves out of the cameras' view of the table | `scripts/` (start pose) |
| 2 | GraspMolmo | The top colour image and your object phrase go in; one pixel comes out: where to grasp. A second question gives the place pixel | `core/p3_graspmolmo_node.py` |
| 3 | SAM2 | Prompted with that pixel, SAM2 cuts out the object. If the object stands on a brick or foam, that support is removed from the mask | `p5_grasp_node.py`, `p5_support.py` |
| 4 | Grasp search | Object points from depth; a search over jaw angle, offset, tilt (0–20°), height and shift; every candidate is collision-checked with a measured gripper model along the full 8 cm approach and scored; the best 3 go to MoveIt | `p5_grasp_core.py`, `p5_gripper.py` |
| 5 | Place search | SAM2 outlines the container; the place point moves (at most 8 cm) to the nearest spot where the open gripper fits | `p5_place_core.py` |
| 6 | Obstacles | The top camera's depth becomes collision boxes for MoveIt; the object becomes its own body (`carrot`) | `core/p3_obstacles.py`, `p5_scene_objects.py` |
| 7 | Planning | One MoveIt Task Constructor task: approach, grasp, lift, transit, place, release, retreat, over all grasps and orientations at once | `core/p3_mtc.py` |
| 8 | Check + execute | The smoothest solution is retimed (≤ 0.5 rad/s), every waypoint is re-checked densely, then it runs | `p5_path_check.py`, `p5_exec_plan.py` |

**Design idea in one sentence:** the learned models answer *which object and roughly where*; everything metric (grasp pose,
place pose, collision geometry, motion) is computed explicitly, so every number can be checked.

<details>
<summary><b>More detail: the grasp cost</b></summary>

Each collision-free candidate gets a cost; the three cheapest distinct grasps are sent to MoveIt with one common opening.

```
J = 1.0 * width/0.10            (narrow grasps first)
  + 0.5 * |offset from GraspMolmo's point| / 20 mm
  + 0.4 * |tilt| / 20°           (4.0 for box-like objects: prefer straight down)
  + 0.5 * max(0, 1 - clearance/20 mm)
  + 0.3 * (1 - pad overlap / 70 mm)
  + 0.3 * raise / 10 mm  +  0.3 * |shift| / 10 mm   (1.0 for box-like objects)
  + 0.5 * max(0, (reach - 0.45 m) / 0.10 m)
  + 1.0 * (angle to the nearest face, up to 15°) / 15°   (box-like objects only)
```

An object is **box-like** when its outline fills at least 88% of its smallest enclosing rectangle seen from above (a cube is
about 0.95, an eggplant about 0.78). Box-like objects are grasped in their middle with the jaws square to the faces, and placed
level on the target (useful for stacking). Everything else is grasped around GraspMolmo's point.

</details>

<details>
<summary><b>More detail: the motion</b></summary>

| Stage | Type | Parameters |
| --- | --- | --- |
| Move to pregrasp | Joint interpolation (straight in joint space); planner only as fallback | — |
| Pregrasp poses | IK, alternatives | each grasp × 2 orientations (as given, and rolled 180°); 8 cm back along the approach |
| Approach | Straight line | 7.8–8.0 cm, full length or no plan |
| Close, attach object | Gripper | — |
| Lift | Straight line | 5–10 cm up |
| Transit | Joint interpolation; planner only as fallback | — |
| Place poses | IK, sampled | hover 6 cm above; release yaw ±60° around the grasp's (box-like: object level, 4 yaws ±3°) |
| Place descend | Straight line | up to 6 cm |
| Open, detach | Gripper | fingertips 1 cm above the floor; nothing is dropped from height |
| Retreat | Straight line | 2–15 cm |

Attempt 1 asks for 10 solutions over the best grasp plus up to 9 fallbacks; if none, one retry asks for 20 with the simpler
place. The chosen solution is the one whose largest single-joint movement is smallest.

The fallback planner is MoveIt's planning pipeline asked for Pilz PTP; if Pilz is not loaded in `move_group`, MoveIt uses OMPL
instead (a sampling planner, so its paths vary between runs). It only runs when the direct joint interpolation is blocked.

</details>

---

## Hardware

| Item | Used here | Notes |
| --- | --- | --- |
| Arm | AgileX Nero, 7-DoF, parallel gripper (opening 0–100 mm) | Connected over a USB-CAN adapter (`can_piper`, 1 Mbit/s) |
| Top camera | Orbbec RGB-D (`orbbec_camera` driver), fixed, looking straight down, **89.6 cm above the table** | Eye-to-hand calibrated |
| Wrist camera | Intel RealSense D405 on the gripper (`realsense2_camera`) | Eye-in-hand calibrated; its obstacle boxes are off by default |
| Robot computer | NVIDIA Jetson, Ubuntu 22.04, user `near-nero` | Runs everything except (optionally) the two models |
| GPU laptop (optional) | RTX 5090, Ubuntu, conda | Runs GraspMolmo and SAM2; connected to the Jetson by Ethernet cable |
| Network | Laptop `10.10.0.1`, Jetson `10.10.0.2` (direct cable) | Wi-Fi address as a second option |

Workspace: objects must be **0.30–0.50 m from the arm's base** on the table; the arm cannot reach much beyond 0.53 m.

---

## Repository layout

```
nero_pipeline/
├── pipeline5/                  ← MoSAIC-DUO itself (this README describes it)
│   ├── start_pipeline5.sh      start everything (arm, cameras, models, nodes, RViz)
│   ├── start_pipeline5_fast.sh same, with the recommended defaults  ← use this one
│   ├── p5_fast_go.sh           plan + execute one task               ← everyday command
│   ├── p5_fast_plan.sh         plan only (look at it in RViz first)
│   ├── p5_execute.sh           execute the last saved plan
│   ├── p5_replan.sh            plan again with the same look
│   ├── p5_stop.sh              the software STOP (SPACE)
│   ├── p5_health.sh            is everything running?
│   ├── p5_episodes.sh          repeated trials with automatic logging
│   ├── p5_grasp_node.py        ROS node: SAM2 + grasp search + place search + pictures
│   ├── p5_grasp_core.py        the grasp search (no ROS, tested offline)
│   ├── p5_place_core.py        the place search (no ROS, tested offline)
│   ├── p5_gripper.py           the measured gripper model
│   ├── p5_support.py           removes a brick/foam under the object from the mask
│   ├── p5_fuse_node.py         fused point cloud; optional wrist obstacle boxes
│   ├── p5_path_check.py        dense re-check of every planned waypoint
│   ├── p5_zones.py             contacts the plan is allowed to make (at the pick and landing spot)
│   ├── core/                   planner, GraspMolmo node, obstacles, table, pictures (shared with earlier pipelines)
│   ├── remote/                 Jetson side of the laptop GPU link
│   ├── tests/                  offline tests (no robot, no ROS, no GPU)
│   ├── layout/                 RViz layout (see Screen layout)
│   └── docs/                   detailed notes
├── scripts/                    arm launch, start pose, table box (used by every pipeline)
├── packages/                   ROS 2 packages: target_pose_ros, pose_transform_ros (build in ~/agx_arm_ws)
└── laptop_server/              (if present) the laptop GPU server
```

---

## Setup: Jetson (robot computer)

Do these once. Every command runs **on the Jetson** unless it says otherwise.

### 1. System software

- Ubuntu 22.04 with **ROS 2 Humble** (`/opt/ros/humble`).
- **MoveIt 2** (2.5.x) and **MoveIt Task Constructor** (0.1.3) from the ROS apt repository:

  ```bash
  sudo apt install ros-humble-moveit ros-humble-moveit-task-constructor-core ros-humble-moveit-task-constructor-capabilities
  ```

- Miniconda (for GraspMolmo and SAM2 when they run on the Jetson).

### 2. ROS workspace (`~/agx_arm_ws`)

The pipeline sources `~/agx_arm_ws/install/setup.bash`. It must contain these packages:

| Package | What for | Source |
| --- | --- | --- |
| `agx_arm_ros` (+ `agx_arm_moveit`) | Nero driver, MoveIt config | github.com/agilexrobotics/agx_arm_ros |
| `orbbec_camera` | Top camera | github.com/orbbec/OrbbecSDK_ROS2 |
| `realsense2_camera` | Wrist camera | github.com/IntelRealSense/realsense-ros |
| `easy_handeye2` | Publishes the camera calibrations | github.com/marcoesposito1988/easy_handeye2 |
| `target_pose_ros`, `pose_transform_ros` | Place target pose; camera-frame poses into `base_link` via the calibration | this project: `nero_pipeline/packages/` |
| `charuco_detector` | ChArUco board detection for calibration | github.com/errrr0501/charuco_detector_ROS2 (patched for this OpenCV) |

```bash
cp -r ~/near-agilex-manipulation-base/nero_pipeline/packages/target_pose_ros ~/near-agilex-manipulation-base/nero_pipeline/packages/pose_transform_ros ~/agx_arm_ws/src/
cd ~/agx_arm_ws && rosdep install --from-paths src --ignore-src -r -y
colcon build --symlink-install && source install/setup.bash
ros2 pkg prefix target_pose_ros pose_transform_ros orbbec_camera realsense2_camera easy_handeye2   # each must print a path
```

Also install the AgileX Python SDK (`pyAgxArm`) as described in its README; the arm driver needs it.

### 3. This repository

```bash
git clone -b mosaic-duo https://github.com/AI-DA-STC/near-agilex-manipulation-base.git ~/near-agilex-manipulation-base
ln -s ~/near-agilex-manipulation-base/nero_pipeline ~/nero_pipeline_launch     # the scripts expect this path
```

> If `~/nero_pipeline_launch` already exists, rename it first (`mv ~/nero_pipeline_launch ~/nero_pipeline_launch_old`).

### 4. The models on the Jetson (fallback)

These run only if the laptop server is not reachable, but set them up so the pipeline never gets stuck:

- **GraspMolmo** in a conda env called `graspmolmo` (github.com/abhaybd/GraspMolmo, follow its install steps).
- **SAM2** in a conda env called `grounded_sam2`, from Grounded-SAM-2 placed at
  `~/near-agilex-manipulation-base/external/Grounded-SAM-2` (or set `P5_SAM2_REPO` to its folder). Download the SAM 2.1
  checkpoints into its `checkpoints/` folder: the default is `sam2.1_hiera_large.pt`; `P5_SAM2_MODEL=base_plus|small|tiny`
  selects `sam2.1_hiera_base_plus.pt`, `sam2.1_hiera_small.pt` or `sam2.1_hiera_tiny.pt` instead.
- The laptop server pins GraspMolmo to Hugging Face snapshot `9aa184d6`; use the same snapshot on the Jetson for identical answers.

```bash
conda env list     # must show graspmolmo and grounded_sam2
```

### 5. CAN adapter

`start_pipeline5.sh` checks the CAN link `can_piper` (1 Mbit/s) and brings it up itself if one adapter is plugged in
(it may ask for your sudo password), using `can_activate.sh` from `~/agx_arm_ws/src/agx_arm_ros/scripts`. With two adapters
it prints the exact command to run. A different interface name: `P5_CAN=<name>` in front of the start command.

### 6. Check the install

```bash
bash ~/nero_pipeline_launch/pipeline5/tests/run_tests.sh     # must end with: PIPELINE 5 OFFLINE TESTS: ALL OK
```

---

## Setup: laptop (GPU server, optional but recommended)

With GraspMolmo and SAM2 on the laptop's GPU, the GraspMolmo questions drop from about 30 s to 4 s and a whole plan takes 35–60 s.
The server code is in `nero_pipeline/laptop_server/`.

1. **Cable.** Connect the laptop and the Jetson with Ethernet; laptop `10.10.0.1/24`, Jetson `10.10.0.2/24`.
   From the Jetson: `ping 10.10.0.1`. (Wi-Fi works as a second address but has 3–69 ms jitter.)
2. **Environment (laptop).** Ubuntu 22.04, NVIDIA driver 580, a GPU with about 15 GB free (GraspMolmo needs that much; stop
   any other model server first):

   ```bash
   conda create -y -n p5_gpu python=3.11 && conda activate p5_gpu
   python -m pip install torch==2.7.1 --index-url https://download.pytorch.org/whl/cu128
   python -m pip install transformers==4.52.4 accelerate==1.7.0 numpy==1.26.4 pillow==10.2.0 fastapi uvicorn "tensorflow-cpu>=2.17,<2.19"
   python -m pip install "git+https://github.com/facebookresearch/sam2.git"
   python -c "from huggingface_hub import snapshot_download; snapshot_download('allenai/GraspMolmo')"   # about 30 GB
   ```

   GraspMolmo's model code imports TensorFlow, hence `tensorflow-cpu`. The pipeline was tested with snapshot `9aa184d6`.
3. **SAM2 checkpoint (laptop).** Copy it from the Jetson:

   ```bash
   mkdir -p ~/p5_server/checkpoints
   scp near-nero@10.10.0.2:~/near-agilex-manipulation-base/external/Grounded-SAM-2/checkpoints/sam2.1_hiera_large.pt ~/p5_server/checkpoints/
   ```

4. **Test and start the server (laptop).**

   ```bash
   cp -r ~/near-agilex-manipulation-base/nero_pipeline/laptop_server ~/p5_server/p5_remote_step2 && cd ~/p5_server/p5_remote_step2
   python tests/offline_test.py           # must end with ALL OK (no GPU needed)
   bash p5_remote/start_server.sh         # loads both models (about a minute), then: listening on http://0.0.0.0:8765
   ```

   If the firewall is on: `sudo ufw allow from 10.10.0.2 to any port 8765 proto tcp`.
5. **Check from the Jetson:** `curl -s http://10.10.0.1:8765/health` must answer `"ok": true`.

The server keeps both models loaded and answers `/health`, `/point` (GraspMolmo) and `/segment` (SAM2). If it is off or
unreachable, the Jetson's own models are used automatically (slower, same results); `P5_REMOTE_NO_FALLBACK=1` makes it fail instead.

---

## Calibration

Both cameras are calibrated with `easy_handeye2`; the results are read from:

| Camera | File | Type |
| --- | --- | --- |
| Top camera | `~/.ros2/easy_handeye2/calibrations/nero_eye_to_hand_calib.calib` | eye-to-hand |
| Wrist camera | `~/.ros2/easy_handeye2/calibrations/nero_wrist_calib.calib` | eye-in-hand |

**How they were made** (redo whenever a camera moves; on ROS 2 Humble the arm is moved by hand between samples, using
RViz's MotionPlanning panel, because easy_handeye2's automatic sampling needs Iron or newer):

- **Wrist camera (eye-in-hand):** a ChArUco board fixed flat on the table, detected by `charuco_detector`; the arm moves the
  camera through 10–20 varied poses; easy_handeye2 solves camera → gripper flange.
- **Top camera (eye-to-hand, "eye_on_base"):** a single ArUco marker mounted rigidly on the gripper, detected by `aruco_opencv`;
  the arm moves the marker through 10–20 varied poses in view; easy_handeye2 solves camera → `base_link`.

Tips: glue the printed board or marker onto something stiff, measure the printed square size with a ruler and enter that exact
value, spread the poses over different distances and angles, and avoid glare.

**Per-machine settings files** (not in git; create them on each new machine):

| File | What | How to set it |
| --- | --- | --- |
| `~/.p3_table_z` | Table top height in `base_link`, metres. The robot stands on a 12.7 mm plate, so the table is below zero | `python3 ~/nero_pipeline_launch/pipeline5/core/p3_calib_check.py --set-table-z -0.0127` |
| `~/.p5_offsets.yaml` | Small camera offsets, e.g. `wrist_offset_z: -0.014` | Created from `~/.p4_offsets.yaml` by `install_pipeline5.sh` if that exists; otherwise offsets are 0 |
| `~/.p5_gripper.yaml` | Optional gripper size overrides (lower-case keys, metres), e.g. `pad_h: 0.065` | Only if your gripper differs from `p5_gripper.py` |
| `~/.config/p5_windows.json` | Window positions | See [Screen layout](#screen-layout-rviz-and-windows) |

**Check the calibration** against the table plane (prints the height error; `--fix-height` or `--fix` corrects the file,
with a backup first):

```bash
python3 ~/nero_pipeline_launch/pipeline5/core/p3_calib_check.py
```
**Redo the calibration whenever a camera is moved**: every position the pipeline computes depends on it.

---

## Screen layout (RViz and windows)

The layout is **not** automatic on a new computer: RViz uses whatever layout file its package ships with. Do these steps once
to get the same screen as the original setup: the main RViz with the robot, plan preview and camera panels, a second RViz with
the fused point cloud and grasp boxes, and the picture window in the top-right corner.

**1. Main RViz layout.** MoveIt's launch file reads the layout from the `agx_arm_moveit` package, so replace that file with ours
(the original is kept as a backup):

```bash
M="$(ros2 pkg prefix agx_arm_moveit)/share/agx_arm_moveit/config/moveit.rviz"
cp "$M" "$M.agilex_original"
cp ~/nero_pipeline_launch/pipeline5/layout/p5_main.rviz "$M"
grep -c 'Move Group Namespace: ""' "$M"       # must print 1 (the launch file edits this line)
```

If the workspace was not built with `--symlink-install`, also copy it to the source file
(`~/agx_arm_ws/src/agx_arm_ros/src/agx_arm_moveit/config/moveit.rviz`) so a rebuild does not undo it.
To go back: `cp "$M.agilex_original" "$M"`.

**2. Second RViz (point cloud + grasps).** Nothing to do: `start_pipeline5.sh` opens it with `pipeline5/p5_clouds.rviz`.
`P5_CLOUD_RVIZ=0` in front of the start command turns it off.

**3. Window positions.** `p5_windows.py` moves each window to its saved place every time it opens. It needs an X11 session
(choose **"Ubuntu on Xorg"** on the login screen; check with `echo $XDG_SESSION_TYPE`, which must print `x11`) and `wmctrl`:

```bash
sudo apt install -y wmctrl
```

Then arrange the windows by hand once (start the pipeline, run one plan so the picture window opens, drag everything where
you want it) and save their positions:

```bash
bash ~/nero_pipeline_launch/pipeline5/p5_windows.sh save
```

From then on every start puts them back there. With nothing saved, only the picture window is placed (top right, 640 × 520).

**4. Panels inside RViz.** If a panel is missing (for example the camera image), add it in RViz (*Panels → Add New Panel* or
*Add → By topic → `/topcam/color/image_raw` → Image*), arrange it, then *File → Save Config As* over the same `moveit.rviz`
from step 1.

---

## First run, step by step

Open four terminals on the Jetson.

**Terminal 1: start everything.**

```bash
bash ~/nero_pipeline_launch/pipeline5/start_pipeline5_fast.sh
```

Wait for `READY`. RViz opens with the robot (in your layout, if you did [Screen layout](#screen-layout-rviz-and-windows)), and a picture window appears at the top right.
To try without the real arm first: `REAL_ARM=0 bash ~/nero_pipeline_launch/pipeline5/start_pipeline5_fast.sh`.

**Terminal 2: the STOP.**

```bash
bash ~/nero_pipeline_launch/pipeline5/p5_stop.sh
```

Keep this terminal visible: pressing **SPACE** in it stops the arm.

**Terminal 3: health check.**

```bash
bash ~/nero_pipeline_launch/pipeline5/p5_health.sh       # must end with: HEALTH OK
```

**Terminal 3: plan only.** Put one object on the table, 0.30–0.50 m from the base, and a container.

```bash
bash ~/nero_pipeline_launch/pipeline5/p5_fast_plan.sh "eggplant" "middle of the basket"
```

Look at the three pictures (GraspMolmo's point; SAM2's mask and the place point; the grasps) and at the planned motion in RViz.

**Terminal 3: execute, hand on STOP.**

```bash
bash ~/nero_pipeline_launch/pipeline5/p5_execute.sh
```

`p5_execute.sh` refuses to run if the arm moved since planning, the plan is over 15 minutes old, or it comes from an older look.

---

## Everyday use

| I want to… | Command |
| --- | --- |
| Start the system | `bash ~/nero_pipeline_launch/pipeline5/start_pipeline5_fast.sh` |
| Plan and execute in one go | `bash ~/nero_pipeline_launch/pipeline5/p5_fast_go.sh "<object>" "<target>"` |
| Plan only | `bash ~/nero_pipeline_launch/pipeline5/p5_fast_plan.sh "<object>" "<target>"` |
| Execute the saved plan | `bash ~/nero_pipeline_launch/pipeline5/p5_execute.sh` |
| Plan again, same camera look | `bash ~/nero_pipeline_launch/pipeline5/p5_replan.sh` (`P5_GO=1` in front to execute) |
| Check everything is up | `bash ~/nero_pipeline_launch/pipeline5/p5_health.sh` |
| Stop the arm | SPACE in the `p5_stop` terminal |
| Stop everything | Ctrl+C in terminal 1 |

Good prompts are short and concrete: `"green cube"`, `"the eggplant"`, `"middle of the basket"`, `"on top of the red block"`.

---

## Running benchmark episodes

```bash
bash ~/nero_pipeline_launch/pipeline5/p5_episodes.sh "eggplant" "middle of the basket" -n 10
```

For each trial: a health check, one full plan-and-execute, the result and its cause, then it waits for you to reset the scene
(**Enter** = next trial, **q** = stop). Always stop it with **q** or **Ctrl+C**; closing its window leaves it running in the background.

Summary over all runs (success rate and causes):

```bash
python3 ~/nero_pipeline_launch/pipeline5/p5_episodes.py --report            # add --since 20261217 for recent runs only
```

---

## Where outputs go

| What | Where |
| --- | --- |
| Episode runs | `~/p5_episodes/<date_time>/` (`episodes.csv`, `summary.txt`, `logs/epNN.txt`, `epNN/` with every picture and report) |
| Full log of each plan | `~/p3_runs/go_logs/run_<time>_plan.txt` |
| Latest reports | `~/p3_runs/p5_grasp_latest.json`, `p5_place_latest.json`, `p5_plan_latest.json` |
| Every look, for offline replay | `~/p3_runs/p5_snaps/` (replay with `p5_replay.py`) |
| ROS node logs | `~/nero_pipeline_logs/p5_<time>/` |

---

## Configuration flags

Put a flag in front of a command to change it for one run, e.g. `P4_WRIST=on bash p5_fast_go.sh …`.
Flags marked *restart* are read when the nodes start: set them in front of `start_pipeline5_fast.sh`.

| Flag | Default | Effect |
| --- | --- | --- |
| `REAL_ARM` | 1 | 0 = simulated arm (*restart*) |
| `P5_REMOTE` | 1 | Models on the laptop GPU, Jetson fallback (*restart*) |
| `P4_WRIST` | off | Wrist-camera obstacle boxes |
| `P5_STACK` | 1 | Middle grasp + level place for box-like objects |
| `P5_CENTRE` | auto | `always` / `never`: force the middle grasp on or off (*restart*) |
| `P5_SUPPORT` | 1 | Remove a brick/foam under the object (*restart*) |
| `P5_GRIPPER_FILTER` | 1 | Remove the gripper's own points from the wrist camera (*restart*) |
| `P2_GRASP_FALLBACKS` | 9 | Extra grasps tried after the best one |
| `P5_MTC_MAX_SOLUTIONS` / `P5_MTC_RETRY_MAX` | 10 / 20 | Solutions in attempt 1 / in the retry |
| `P2_PLACE_YAW_RANGE_DEG` | 60 | How far the release yaw may differ from the grasp's |
| `P5_HEALTH_WAIT` | 10 | Seconds the health check keeps looking |

More switches (grasp search limits, SAM2 model size, pictures) are listed in `pipeline5/docs/NOTES_DETAILED.txt`.

---

## Troubleshooting

| Symptom | Cause | Fix |
| --- | --- | --- |
| `HEALTH FAIL … missing` for the same item every time | That process is not running | Look at terminal 1 for its error; restart the pipeline |
| `no message within the wait` for a camera | Camera unplugged or its driver crashed | Replug, restart the pipeline |
| `REMOTE WARNING: no laptop server answers` | Laptop server off or cable down | Start the server; `ping 10.10.0.1`. It still works, slower |
| `PLANNING FAILED … Collision between 'linkN' and 'p5_wrist_NN'` | Wrist obstacle boxes are on and one is a phantom | Leave `P4_WRIST` off (the default) |
| `approach … min_fraction not met` | Something blocks the straight 8 cm approach | Move neighbouring objects apart; check the grasp picture |
| `object … mm wide > the gripper` | Object too wide for 100 mm | Not graspable top-down |
| Place point (purple +) jumps to a basket wall | Container floor estimated too low | Known limitation; a flatter, larger target helps |
| `NOT EXECUTED: … plan refused` | MoveIt would stop the arm mid-motion | Replan; check RViz for a box in the way |
| An installer or command says an episodes run is still open | A closed window left it running | `pkill -9 -f p5_episodes.py` |
| `rcl_shutdown already called` traceback at the end | Harmless shutdown message | Nothing to do |
| CAN errors at start | Adapter not up | Run the `can_activate.sh` command the start script prints |

When asking for help, send: the run's log (`~/p3_runs/go_logs/…`), the three pictures, and `p5_health.sh` output.

---

## Tests

```bash
bash ~/nero_pipeline_launch/pipeline5/tests/run_tests.sh
```

Offline tests for the grasp search, place search, gripper model, scene objects and more. They need no robot, no ROS and no GPU.
Run them after every change; they must end with `ALL OK`.

---

## Limitations

- Top-down grasps only (tilt up to 20°); no side or rim grasps, so large bowls are refused (width + 20 mm must fit 100 mm).
- The grasp is an exact pose and the place uses a fixed set of yaws; there are no task-space regions (pose tolerances) yet.
- The approach is a full 8 cm straight line; tight clutter can block it.
- The place point assumes a flat landing area and never drops from a height.
- Collision boxes come from one top-camera frame; anything the top camera cannot see is unknown to MoveIt.
- GraspMolmo from the top view can pick the wrong one of two look-alike objects.
- The geometry (gripper, reach, camera placement) is specific to this Nero setup; another arm or camera layout needs re-tuning.
- Software stop only.

---

## Future work

Ideas for extending MoSAIC-DUO, grouped by area. Each one starts from a limitation above or from what the episode logs show.
The modular design means most of them touch only one stage.

### Grasping

- **Task-space regions (TSRs).** Describe a grasp as a pose plus allowed ranges of position and rotation, and let MTC sample
  inside them instead of trying a few exact poses. This adds slack exactly where clutter blocks the current grasps.
- **Side and rim grasps.** New candidate families (approach from the side, pinch a bowl's or basket's wall), scored by the same
  cost function, so large and tall objects become graspable.
- **Grasp check after closing.** Read the gripper width after it closes: fully closed means a miss. Then re-look and retry
  automatically instead of carrying on with an empty hand. "Missed the object" was the most common failure.
- **Learned scoring on top of geometry.** Keep the geometric search for safety, but rank its candidates with a small model
  trained on this robot's own successes and failures (the episode logs already record both).
- **Object-specific strategies.** Different grasp preferences per object class (soft produce, cans, boxes), chosen from the prompt.

### Perception

- **Look with the wrist camera before grasping.** A second, close-up view to confirm the right object and refine the grasp.
  The wrist view picked the right object 18 of 20 times in simulation, against 10 of 20 from the top view.
- **Two-view fusion done right.** Combine both cameras into one obstacle map, with the gripper filtered out, so MoveIt
  sees what the top camera cannot.
- **Disambiguating look-alikes.** Ask GraspMolmo again with a contrastive prompt, or use colour and text cues, when two
  candidates are close (for example two soup cans).
- **Fine-tuning GraspMolmo** on top-down tabletop images from this setup.
- **Floor estimate for containers.** Measure the place floor around GraspMolmo's point instead of across the whole container,
  so the place point stops drifting to basket walls.

### Placing

- **Container-aware placing.** Model walls and depth, so low or tall containers get a safe release pose.
- **Orientation goals.** Place an object in a requested orientation ("upright", "label facing the camera").
- **Stacking towers.** Several objects in sequence, each placed on the previous one, re-looking after every place.

### Motion

- **Smooth trajectories.** Blend the straight segments (approach, lift, descend, retreat) into one continuous, polynomial or
  spline trajectory, without stopping at each stage boundary.
- **Adaptive approach length.** A shorter straight approach when space is tight, with the same full-or-nothing rule.
- **Faster planning.** Cache IK for common poses, plan pick and place in parallel, and keep the planner process alive between plans.

### Tasks beyond one pick-and-place

- **Multi-step instructions.** A language planner splits "put all the vegetables in the basket" into a sequence of pick-and-place
  calls, re-looking between steps.
- **Other skills as new stages.** Push, pour, open a drawer, hand over: each as its own stage, reusing the same perception and
  collision model.
- **Human-aware operation.** Pause when a hand enters the workspace (the wrist and top cameras already see it).

### Portability and evaluation

- **One configuration file** for the robot, gripper and cameras, so another arm (for example a Franka) or camera layout needs no
  code changes.
- **Simulation benchmarks.** LIBERO with the camera calibrated to match the benchmark's viewpoints, and SIMPLER, to compare with
  VLA policies on equal terms.
- **Ablations.** Measure what each stage adds: SAM2 vs GraspMolmo's region, geometric vs learned grasps, with vs without the
  path check.
- **A fixed real-world test set** of objects and scenes, run after every change, so results are comparable over time.
- **Calibration accuracy.** Measure both cameras' residual error (for example a marker at known positions) and report it;
  it bounds every position the pipeline computes.

### Engineering and safety

- **Hardware emergency stop**, required before any unattended use.
- **One-command install** (a script or Docker image) for the Jetson and the laptop.
- **Continuous integration** running the offline tests on every push.
- **A web interface** to type a task, watch the pictures and the plan, and press STOP from a browser.

---

## Credits

- [GraspMolmo](https://github.com/abhaybd/GraspMolmo): language-conditioned grasp pointing
- [SAM 2](https://github.com/facebookresearch/sam2) via [Grounded-SAM-2](https://github.com/IDEA-Research/Grounded-SAM-2): segmentation
- [MoveIt 2](https://moveit.ai) and [MoveIt Task Constructor](https://github.com/moveit/moveit_task_constructor): planning
- [AgileX](https://github.com/agilexrobotics/agx_arm_ros): the Nero arm and its ROS 2 driver
- [easy_handeye2](https://github.com/marcoesposito1988/easy_handeye2): hand-eye calibration
