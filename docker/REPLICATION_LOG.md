---
venue: IROS
year: 2022
repo: MMintLab__scope
url: https://github.com/MMintLab/scope
commit: 54db866
paper: Simultaneous Contact Location and Object Pose Estimation Using Proprioception and Tactile Feedback
languages: Python
ros: ROS 1 Noetic
upstream_docker: none
replication_files: CLAUDE.md, Dockerfile, docker/synthetic_demo.py, docker/shims/manual_cpf_data.py
base_image: ros:noetic-ros-base-focal
gpu_required: "no"
data: synthetic (wrenches generated from ground-truth contacts on the bundled object SDF models; paper rosbags on Google Drive are gone, HTTP 404)
demo: upstream CPFGrasp (hex key, 5 trials) and upstream scope.main() (poker + wrench, 3 trials) on synthetic contacts; prints contact-location and in-hand pose errors vs ground truth
run_command: docker build --progress=plain -t osrr/mmintlab__scope:demo . && docker run --rm --name osrr_scope osrr/mmintlab__scope:demo
result: partial
result_detail: "Synthetic data only (bags gone). CPFGrasp hex key 5 trials: contact error 4.98 +- 1.26 mm (weighted mean; ML particle 3.73 +- 2.30 mm) vs paper 4.36 +- 0.8 mm. SCOPE 3 trials, reduced N_os=5/N_cs=10: E_agg 7.15 -> 5.26, wrench rot 25.6 -> 5.4 deg, poker 0.64 cm but 1/3 rot diverged (80 deg). Paper params, 2 trials: E_agg 5.38 -> 3.79 (paper 3.20). [demo] RESULT: PASS"
fixes: build rviz_voxelgrid_visuals_msgs (catkin) so models/*_vg.pkl unpickle; arc_utilities python src on PYTHONPATH (+tf2_geometry_msgs, ros_numpy); shim for missing module manual_cpf_data (FrankaArm is in franka_arm.py); upgrade pip (focal pip 20 cannot parse newer pyproject.toml); scipy 1.8.1 (focal 1.3 lacks Rotation.as_matrix); pin cvxpy 1.2.1 + osqp 0.6.2 / scs 3.2.0 / ecos 2.0.10; relax cvxpy EIGVAL_TOL (singular PSD QP rejected as non-DCP); stub ROS publishing/start_ros (blocks waiting for RViz)
image_size: 2.86 GB
build_minutes: 8
work_minutes: 110
date: "2026-12-05"
---

## Summary

SCOPE estimates the contact location and the in-hand poses of two grasped
objects that are brought into contact, using only the robots' wrench
estimates. It is two particle filters (CPFGrasp for contact location; SCOPE
over object poses), with a small cvxpy QP per contact particle. There is no
learned model: `models/*.pkl` are SDFs, SDF gradients and voxel grids of the
objects, not network weights. The repository ships no data. The rosbags were
on a Google Drive folder that now returns HTTP 404. So I wrote a
ROS Noetic Docker image and a headless synthetic demo. The demo generates
wrench measurements from known ground-truth contacts on the bundled object
models, runs the upstream filter code on them, and reports errors against the
paper. The upstream algorithm code is used unchanged. Only the ROS/RViz
publishing and the bag-loading `Experiment` are replaced by stubs or fake
objects.

The contact-location error (CPFGrasp) is close to the paper: 4.98 ± 1.26 mm on
synthetic data against 4.36 ± 0.8 mm on real data. SCOPE reduces the
aggregate pose error in every configuration I ran. With the paper's own
iteration counts (2 trials) the final E_agg was 3.79, against 3.20 in the
paper. Results for individual objects vary. One of the 3 reduced-budget
trials ended with the poker's rotation badly wrong.

## Repository

- `scripts/cpfgrasp.py`: CPFGrasp, a contact particle filter for one grasped object (hex key) with a known pose.
- `scripts/scope.py`: SCOPE, joint filtering over object poses for the poker (arm_2, NetFT sensor) and the wrench (arm_1, Franka external wrench estimate). It has contact-consistency, force-alignment and SDF-penetration losses, and saves `.npy` results.
- `scripts/experiment.py`, `scripts/franka_arm.py`: load the rosbags (Franka states, gripper, NetFT, tf) and calibrate Sigma_m.
- `scripts/binvox2sdf.py`: made the object SDF pickles (needs sdf_tools; not needed to run).
- `config/scope.yaml`, `config/cpfgrasp.yaml`: parameters plus bag paths (`../data/trial_data/trial_1.bag`, `../data/manual_cpf_8.bag`).
- Python only, with ROS 1 imports (rospy, tf, rosbag, msgs), plus `arc_utilities` (UM-ARM-Lab), `mmint_utils` and cvxpy. There is no README for running the code and no requirements file.

## Steps

1. Inspection showed no learned components, so nothing needed training. `data/` contains only a readme pointing to Google Drive. `gdown` reports 404 for that folder, as do `curl` and `embeddedfolderview`. The project website has no other data link, and the repo has no issues. So the real-data experiments cannot be reproduced.
2. Paper results, taken from the arXiv PDF 2206.01245:
   - CPFGrasp: 4.36 ± 0.8 mm over 5 hex-key trials.
   - SCOPE, Table III with all losses: poker 1.03 cm / 4.94°, wrench 1.16 cm / 6.44°, E_agg 3.20 over 10 trials.
   - Parameters: N_clp=20, N_opp=10, N_cs=30, N_os=10.
3. Dockerfile based on `ros:noetic-ros-base-focal`.
   - The first pip install failed with `toml.decoder.TomlDecodeError: Not a homogeneous array`, because focal's pip 20.0 cannot parse newer pyproject files. Fixed by upgrading pip to 23.3.2 first.
   - `import scope` failed with `No module named 'tf2_geometry_msgs'`, coming from `arc_utilities.reliable_tf`. Fixed by installing `ros-noetic-tf2-geometry-msgs` and `ros-noetic-ros-numpy`, and putting the `arc_utilities` src on PYTHONPATH.
   - Unpickling `models/*_vg.pkl` failed with `No module named 'rviz_voxelgrid_visuals_msgs'`. The pickles are ROS `VoxelgridStamped` messages. Fixed by catkin-building `UM-ARM-Lab/rviz_voxelgrid_visuals@7710b06` (messages package only) into `/opt/ws/install`.
   - `experiment.py` imports `FrankaArm` from `manual_cpf_data`, which is not in the repo. Added `docker/shims/manual_cpf_data.py`, which re-exports it from `franka_arm.py`.
   - `AttributeError: 'Rotation' object has no attribute 'as_matrix'`: focal's scipy 1.3.3 is too old. Installed scipy 1.8.1 and numpy 1.22.4.
   - pip pulled in osqp 1.1.3, whose new API does not work with cvxpy 1.2.1. Pinned osqp 0.6.2.post5, scs 3.2.0 and ecos 2.0.10.
4. cvxpy then raised `DCPError: Problem does not follow DCP rules ... QuadForm(...)`. The CPF QP matrix Q = Betaᵀ Σ⁻¹ Beta is 8×8 with rank ≤ 6. It is PSD but singular, and cvxpy's absolute PSD tolerance of 1e-10 rejects it. cvxpy 1.1.18 behaves the same way. The failure rate depends on the Σ⁻¹ scale: 36/40 random cases at 0.05 N noise, 0/40 at 1 N. The demo therefore sets `cvxpy.expressions.constants.constant.EIGVAL_TOL = 1e-4`, without touching upstream files.
5. Both upstream `main()`s call `start_ros()`, which needs a ROS master and loops until every publisher has a subscriber, i.e. an RViz instance. `cpfgrasp.apply_cpf_measurement_model` also always publishes a point cloud with `rospy.Time.now()`. The demo replaces `start_ros`, `tfw`, `pubs` and `create_point_cloud_intensity` with no-ops. Everything else is upstream code.
6. Synthetic data in `docker/synthetic_demo.py`:
   - Part A: a random ground-truth surface point on the hex key and a random positive friction-cone force (|f| = 5 N) give the object-frame wrench F = Beta·α, plus Gaussian noise (0.2 N, 0.02 N·m), with Σ_m set to match.
   - My first sign choice (F = −Beta·α) was wrong. The upstream QP gave the ground-truth point the worst loss and errors were 35 mm. A brute-force loss scan confirmed the convention: zero loss at ground truth for F = +Beta·α. After the fix the loss ranks the ground truth first.
   - Upstream `init_clp_pts` / `step_cpf` then run with the `config/cpfgrasp.yaml` parameters (N_clp=40, N_cs=10, N_f=8).
   - Part B: the ground-truth in-hand poses of the wrench and the poker are sampled with upstream `get_opps`, the same prior the filter uses. The poker tip is placed on a tool surface point at least 4 cm from the gripper, pushing along the tool normal.
   - Equal and opposite world wrenches [f; c×f] go into fake `arm_1`/`arm_2` objects, and upstream `scope.main()` runs. The demo reads the saved `p_opps`/`p_r_opps`/`t_r_opps` and computes in-hand translation and rotation errors of the mean particle, plus E_agg (eq. 12, radii of gyration 5.25 and 5 cm).
7. Default run: SCOPE uses reduced iterations (N_os=5, N_cs=10, about 90 s per trial, about 4.7 min in total). I also ran the paper's iteration counts (N_os=10, N_cs=30, about 8 min per trial) for 2 trials.

## Result

Default `docker run` (seed 0, deterministic; OSQP "Polishing not needed" lines omitted):

```
[cpfgrasp] hex key model: 4456 surface points; N_clp=40, N_cs=10, N_f=8
[cpfgrasp] trial 0: |F|=5.00 N, init mean dist 36.9 mm -> final: ML particle 7.03 mm, weighted-mean 6.13 mm, mean particle dist 10.13 mm
[cpfgrasp] trial 1: |F|=5.00 N, init mean dist 29.2 mm -> final: ML particle 0.87 mm, weighted-mean 3.89 mm, mean particle dist 8.70 mm
[cpfgrasp] trial 2: |F|=5.00 N, init mean dist 50.0 mm -> final: ML particle 5.54 mm, weighted-mean 4.65 mm, mean particle dist 7.77 mm
[cpfgrasp] trial 3: |F|=5.00 N, init mean dist 35.5 mm -> final: ML particle 1.73 mm, weighted-mean 3.49 mm, mean particle dist 7.97 mm
[cpfgrasp] trial 4: |F|=5.00 N, init mean dist 31.9 mm -> final: ML particle 3.46 mm, weighted-mean 6.73 mm, mean particle dist 9.42 mm
[cpfgrasp] 5 trials: ML-particle error 3.73 +- 2.30 mm, weighted-mean error 4.98 +- 1.26 mm (paper, real data: 4.36 +- 0.8 mm)
[scope] poker 18162 / wrench 11196 surface points; N_clp=20, N_opp=10, N_cs=10, N_os=5
[scope] trial 0: 91 s, results in /tmp/scope_out/t0
[scope]   poker  init 0.96 cm / 5.7 deg -> final 0.92 cm / 0.4 deg
[scope]   wrench init 3.14 cm / 5.9 deg -> final 0.85 cm / 7.2 deg
[scope] trial 1: 90 s, results in /tmp/scope_out/t1
[scope]   poker  init 0.16 cm / 18.2 deg -> final 0.37 cm / 5.8 deg
[scope]   wrench init 0.64 cm / 36.1 deg -> final 1.39 cm / 7.1 deg
[scope] trial 2: 90 s, results in /tmp/scope_out/t2
[scope]   poker  init 0.76 cm / 54.1 deg -> final 0.64 cm / 79.9 deg
[scope]   wrench init 1.95 cm / 34.8 deg -> final 2.33 cm / 1.9 deg
[scope] poker  final: 0.64 +- 0.23 cm, 28.7 +- 36.3 deg
[scope] wrench final: 1.52 +- 0.61 cm, 5.4 +- 2.5 deg
[scope] paper (real data, Table III all losses): poker 1.03 cm / 4.94 deg, wrench 1.16 cm / 6.44 deg
[scope] E_agg (eq. 12): init 7.15 -> final 5.26 (paper final 3.20)
[demo] RESULT: PASS
real 4m38s
```

Paper iteration counts (`-e CPF_TRIALS=0 -e SCOPE_TRIALS=2 -e SCOPE_STEPS=10 -e CPF_STEPS_SCOPE=30`, 15.8 min):

```
[scope] trial 0: poker 0.96 cm / 5.7 deg -> 0.99 cm / 3.6 deg; wrench 3.14 cm / 5.9 deg -> 0.71 cm / 13.6 deg
[scope] trial 1: poker 0.16 cm / 18.2 deg -> 0.93 cm / 17.6 deg; wrench 0.64 cm / 36.1 deg -> 1.77 cm / 0.6 deg
[scope] poker final: 0.96 +- 0.03 cm, 10.6 +- 7.0 deg ; wrench final: 1.24 +- 0.53 cm, 7.1 +- 6.5 deg
[scope] E_agg (eq. 12): init 5.38 -> final 3.79 (paper final 3.20)
```

| Metric | Paper (real data) | This replication (synthetic) |
|---|---|---|
| CPFGrasp contact error, hex key | 4.36 ± 0.8 mm (5 trials) | 4.98 ± 1.26 mm weighted mean / 3.73 ± 2.30 mm ML particle (5 trials) |
| SCOPE poker trans / rot | 1.03 cm / 4.94° | 0.96 cm / 10.6° (2 trials, paper params); 0.64 cm / 28.7° (3 trials, reduced) |
| SCOPE wrench trans / rot | 1.16 cm / 6.44° | 1.24 cm / 7.1° (paper params); 1.52 cm / 5.4° (reduced) |
| E_agg | 3.20 | 3.79 (paper params); 5.26 (reduced; initial 7.15) |

PASS criterion: median CPFGrasp error below 1 cm, and SCOPE's final mean E_agg lower than its initial value.

## How to reproduce

```
git clone -b osrr-replication https://github.com/OpenSourceRoboticsRepos/MMintLab__scope.git
cd MMintLab__scope
docker build --progress=plain -t osrr/mmintlab__scope:demo .
docker run --rm --name osrr_scope osrr/mmintlab__scope:demo
# paper iteration counts (slow, ~8 min/trial):
docker run --rm --name osrr_scope -e CPF_TRIALS=0 -e SCOPE_TRIALS=2 -e SCOPE_STEPS=10 -e CPF_STEPS_SCOPE=30 osrr/mmintlab__scope:demo
```
Build logs: `/data/ecervera/replication_scratch/MMintLab__scope/build*.log`. Run logs: `run_final.log`, `run_paperparams.log` in the same directory.

## Limitations / notes

- **Not the paper's data.** The rosbags (Franka state, NetFT and gripper streams) are gone, so the bag loading and Σ_m calibration path (`experiment.py`, `franka_arm.py`) was never exercised. The synthetic wrenches are noise-free apart from Gaussian noise. There are no impedance-controller or calibration errors, and the measurement model matches the generator exactly. Numbers are therefore indicative, not a reproduction of the paper's tables.
- The synthetic ground-truth poses come from the same prior as the filter's initial particles, and the poker-tool geometry is placed by construction. That can produce some interpenetration, which the upstream penetration threshold (pen_gt = 144) tolerates.
- SCOPE has high variance with few trials. With the reduced budget, 1 of 3 poker rotations diverged to 80°. With paper parameters, the poker rotation error was 3.6° and 17.6°, against the paper's 4.94° mean.
- The default demo uses a reduced SCOPE budget (N_os=5, N_cs=10) to stay around 5 minutes. The paper uses N_os=10, N_cs=30.
- Harness-only workarounds that the upstream code would also need on a modern stack: the relaxed cvxpy PSD tolerance, and no-op ROS publishing. Upstream `main()`s will not run headless: they block until RViz subscribes. `CPFExperiment` passes `contact_idx` as `FrankaArm`'s `uses_netft` argument, and `FrankaArm.load_EE_F_ext` references the misspelled `self.E_F_ext_time`. These would probably break real-bag runs; they were not exercised.
- CPU only; no GPU needed. The QPs take about 3 ms each.
