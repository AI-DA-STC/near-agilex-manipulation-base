# LIBERO evaluation of pipeline 5 - adapter v1 (superseded)

This folder evaluates pipeline 5 (`../pipeline5`, imported unchanged) on LIBERO-Object and LIBERO-Spatial.

**Status: v1 is superseded.** v1 runs pipeline 5's perception and grasp/place cores on LIBERO's Panda, but replaces MoveIt + MTC
with Cartesian waypoints through LIBERO's OSC controller, so it is NOT the real pipeline. The next version puts the AgileX Nero
into LIBERO and runs pipeline 5's ROS 2 nodes, MoveIt and MTC unchanged through a LIBERO <-> ROS bridge.

| File | What |
|---|---|
| `sim_cameras.py` | top camera at the real rig's calibration (eye-on-base .calib + Orbbec intrinsics), wrist camera; ray-cast calibration check |
| `p5_libero.py` | v1 adapter: GraspMolmo/SAM2 workers, `p5_grasp_core`, `p5_place_core`, OSC execution (superseded) |
| `run_eval.py` | episode runner: resumable per-episode JSON, one success video per task, every failure's video + look picture |
| `aggregate.py` | success tables per task |
| `slurm/eval.sbatch`, `slurm/with_models.sbatch` | one GPU = GraspMolmo + SAM2 workers (env `p5models`) shared by N sim processes (env `libero`) |
| `dev/` | probes, oracle-perception test, GraspMolmo pointing benchmark |
