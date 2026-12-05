# CLAUDE.md

## What this is

Code for "Simultaneous Contact Location and Object Pose Estimation Using
Proprioception and Tactile Feedback" (Sipos & Fazeli, IROS 2022). Two
complementary particle filters, no learned models:

- **CPFGrasp** (`scripts/cpfgrasp.py`): contact particle filter on a grasped
  object with known pose. Particles are surface points of the object model; the
  measurement model solves, per particle, a small QP (cvxpy) fitting a
  friction-cone force at that point to the measured wrench (weighted by the
  calibrated noise `Sigma_m`), then low-variance resampling.
- **SCOPE** (`scripts/scope.py`): two arms each hold an object (poker on arm_2,
  wrench on arm_1). An object-pose particle filter (in-hand rotation about the
  EE y axis + x/z translation) runs a CPF per pose particle for both objects and
  scores pose pairs with contact-consistency, force-alignment and penetration
  (SDF) losses.

`models/*.pkl` are pickled SDFs, SDF gradients and voxel-grid messages
(`rviz_voxelgrid_visuals_msgs/VoxelgridStamped`) for the hex key, wrench and
poker; they are geometry, not network weights. `scripts/binvox2sdf.py` made them
(needs `sdf_tools`, not needed to run).

## Data

The paper's rosbags (Franka states, gripper joint states, NetFT wrench, tf) were
on a Google Drive folder (`data/readme.md`); that folder now returns HTTP 404.
`config/*.yaml` point at `../data/trial_data/trial_1.bag` / `../data/manual_cpf_8.bag`.

## Running upstream (needs a bag)

```
cd scripts
python3 scope.py ../config/scope.yaml <seed>      # results -> ../out/... (dir must exist)
python3 cpfgrasp.py ../config/cpfgrasp.yaml <seed>
```
Both call `start_ros()`, which needs a ROS 1 master and blocks until every
publisher has a subscriber (i.e. an RViz instance). `experiment.py` imports
`FrankaArm` from a non-existent module `manual_cpf_data` (the class is in
`franka_arm.py`); `docker/shims/manual_cpf_data.py` fixes this. Note
`CPFExperiment` passes `contact_idx` as the `uses_netft` argument of `FrankaArm`.

## Dependencies

ROS 1 Noetic (rospy, tf, rosbag, msgs), `arc_utilities` (UM-ARM-Lab, only for
`reliable_tf`), `rviz_voxelgrid_visuals_msgs` (to unpickle the `*_vg.pkl`),
`mmint_utils` (yaml cfg helpers), cvxpy, scipy >= 1.4 (`Rotation.as_matrix`), tqdm.

## Docker (replication)

```
docker build --progress=plain -t osrr/mmintlab__scope:demo .
docker run --rm --name osrr_scope osrr/mmintlab__scope:demo
```
Base `ros:noetic-ros-base-focal`; catkin-builds `rviz_voxelgrid_visuals_msgs`
into `/opt/ws/install`; `arc_utilities` python sources on `PYTHONPATH`.
Default command runs `docker/synthetic_demo.py`: because the bags are gone, it
generates wrenches from known ground-truth contacts on the bundled models and
runs (A) upstream CPFGrasp functions on the hex key and (B) upstream
`scope.main()` with a fake two-arm trial (ROS publishing stubbed out), then
prints contact-location and in-hand pose errors and `[demo] RESULT: PASS|FAIL`.
Env vars: `CPF_TRIALS`, `SCOPE_TRIALS`, `SCOPE_STEPS` (N_os), `CPF_STEPS_SCOPE`
(N_cs), `SEED`. CPU only.

Gotchas found during replication: focal scipy 1.3 lacks `Rotation.as_matrix`
(image uses scipy 1.8.1); cvxpy (1.1/1.2) rejects the singular-PSD CPF QP
(`Q = Beta^T S Beta`, 8x8 rank<=6) as non-DCP unless its PSD tolerance is
relaxed (`cvxpy.expressions.constants.constant.EIGVAL_TOL`, done in the demo);
the CPF measurement model is consistent with the object-frame contact wrench
`F = Adj_c->obj [f_c; 0]` (force into the surface).
