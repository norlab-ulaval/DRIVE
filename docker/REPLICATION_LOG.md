---
venue: ICRA
year: 2024
repo: norlab-ulaval__DRIVE
url: https://github.com/norlab-ulaval/DRIVE
commit: a5a5e15
paper: "DRIVE: Data-driven Robot Input Vector Exploration"
languages: Python (ROS 2 package drive_ros, ament_cmake + rclpy; Python core src/DRIVE)
ros: ROS 2 Humble
upstream_docker: "Dockerfile works (.devcontainer/Dockerfile target prod, used by docker-compose.yml; builds unmodified)"
replication_files: docker/Dockerfile.demo, docker/run_demo.bash, docker/fetch_datasets.sh, docker/fastdds.xml, docker/demo/run_sim_demo.bash, docker/demo/drive_operator.py, docker/eval/evaluate_paper_models.py
base_image: osrr/norlab-ulaval__drive:upstream (from ros:humble via .devcontainer/Dockerfile)
gpu_required: "no"
data: downloaded the six DRIVE paper dataframes from the Norlab wiki (Husky tile/snow, HD2 tile/snow, Warthog gravel/ice; 38 MB) + point-mass simulator for the protocol
demo: "Part A: authors' slip-based BLR (DRIVE-article tag) trained on half of each paper dataset, 2-s prediction error of naive / powertrain / slip-BLR models and convergence vs training time; Part B: current DRIVE ROS 2 protocol (sim_demo.launch.py) driven by a scripted operator: geofence, 15 random 6-s steps, back-to-geofence, dataset + figures"
run_command: "docker build --target prod --build-arg ROS_DISTRO=humble --build-arg RMW_IMPLEMENTATION=rmw_fastrtps_cpp --build-arg USERNAME=drive -f .devcontainer/Dockerfile -t osrr/norlab-ulaval__drive:upstream . && docker build -f docker/Dockerfile.demo -t osrr/norlab-ulaval__drive:demo . && docker run --rm --cpus=3 -e ROS_DOMAIN_ID=436 --name osrr_drive osrr/norlab-ulaval__drive:demo"
result: success
result_detail: "upstream image builds unmodified; sim protocol ran 15/15 steps (1 back-to-geofence, figures written); on the 6 paper datasets slip BLR beats naive on 6/6, all-data medians naive/powertrain/slip 0.227/0.141/0.124 m and 0.598/0.308/0.141 rad (naive->powertrain -38%/-49% vs paper -34%/-38%); convergence 12-18 s on the Fig. 7 datasets (paper <= 46 s); Table I baselines not published"
fixes: "FastDDS profile with domainIDGain=100 (ROS_DOMAIN_ID 436 > 232); dataset links need https (http refused); paper model code taken from tag DRIVE-article; scripted operator replaces Foxglove/joystick (teleop at exactly 10 Hz, geofence drawn as an open circle)"
image_size: 2.35 GB (upstream 2.18 GB)
build_minutes: 8
work_minutes: 80
date: "2026-12-09"
---

## Summary

DRIVE is a protocol that drives a skid-steer UGV automatically to collect training data for its motion model. The
current default branch is a 2025-2026 rewrite: a ROS-independent Python core, a small ROS 2 Humble package with a
point-mass simulator, and a Docker setup (`.devcontainer/Dockerfile` + `docker-compose.yml`). The upstream image
builds unmodified. The headless replication has two parts:

- **Part A, paper results:** the authors' slip-based Bayesian linear regression (BLR) code from the `DRIVE-article`
  tag is trained offline on the six published paper datasets. The 2-s prediction errors are compared with the naive
  and powertrain-aware models, and convergence is measured against training driving time (paper Fig. 6 and 7).
- **Part B, protocol:** the current ROS 2 protocol runs end to end on the bundled simulator. A scripted operator
  replaces the Foxglove panel and the joystick.

Both parts pass. They reproduce the paper's qualitative findings, and the naive-to-powertrain error decrease is close
to the paper's figures. The paper's Table I (DRIVE against linear- and angular-focused data gathering) cannot be
reproduced: the datasets for those baselines are not published, and the acceleration-BLR baseline of Fig. 6 is not in
the repository.

## Repository

- HEAD a5a5e15 (2026-11-20, "simulation demo does not start" fix, shallow clone). Python core `src/DRIVE`
  (state machine `drive.py`, command sampling, CSV recorder, overview plots). ROS 2 package `ros/` (`drive_ros_bridge.py`,
  `point_mass_sim.py`, `p_controller.py`, `keyboard_teleop.py`, launch files for sim_demo / warthog / husky / castor).
  `scripts/` contains ad-hoc analysis scripts with hard-coded local paths.
- Tag `DRIVE-article` (commit 1468010) holds the paper code. It is a ROS 2 node that needs `norlab_controllers_msgs`,
  plus `model_training/` with the powertrain trainer, the slip-BLR trainer and the ideal diff-drive model, and small
  calibration pickles.
- Datasets: the README links to the Norlab wiki page "DRIVE-datasets". That page has six presigned S3 links to pandas
  pickles (399-633 two-second windows each, 1458 columns: commands, wheel speeds, ICP poses, IDD/powertrain body
  velocities, slip "disturption" velocities, steady and transitory masks).
- No neural networks: all models are classical (ideal diff-drive, bounded first-order powertrain, BLR).

## Steps

1. Read the README, docs/ (Installation, Drive, Robot, Architecture), `.devcontainer/Dockerfile`,
   `docker-compose.yml`, `entrypoint.bash` and the CI workflow. The automatic triage said "no Docker files", but
   `.devcontainer/Dockerfile` (stages dev/prod) is the upstream container that `docker compose build` uses.
2. Upstream image: `docker build --target prod --build-arg ROS_DISTRO=humble ... -f .devcontainer/Dockerfile`
   (the `.env.template` example values). It built without errors in about 7 min: rosdep installs twist_mux, pip
   installs pandas 2.3 / numpy 2.2 / shapely 2.1, and colcon builds `drive_ros`.
3. Looked at the companion repo RobInLabUJI/ROS2Rep `drive/`. Its Dockerfile clones DRIVE plus
   `norlab_controllers_ros` into `osrf/ros:humble-desktop-full` and runs colcon build. Its README says "Execution not
   tested due to the lack of a simulation setup or bag files". At today's HEAD, DRIVE no longer depends on
   `norlab_controllers_msgs`, and it ships a simulator.
4. Datasets: the wiki links use `http://norlab.s3.valeria.science/...`. Port 80 is refused
   (`connect ... failed: Connection refused`) and the same URLs work over https. `docker/fetch_datasets.sh`
   downloads all six (38 MB) at image build time. The links expire in 2215.
5. Paper code: cloned the tag `DRIVE-article` into the image (`/home/ws/drive_article`, on PYTHONPATH). Wrote
   `docker/eval/evaluate_paper_models.py`, which calls the authors' `SlipBLRTrainer` / `FullBodySlipBayesianLinearRegression`
   unmodified (uninformative prior, steady-state windows, basis functions as in the paper) and follows Sec. IV:
   - It splits each dataset in halves (training / evaluation).
   - It integrates the 40 x 20 Hz body velocities from the initial ICP pose of each evaluation window and computes
     the translational and rotational multi-step RMSE of Eq. (8).
   - Models: naive = manufacturer r, b from the article configs on the commanded wheel speeds; powertrain = the
     dataframe's `idd_vel_*`; slip BLR = powertrain minus the predicted slip.
   - Convergence: BLR trained on the first n 6-s calibration steps. It reports both a "within 5 % of the full model"
     rule and the paper's rule (error gradient below 0.01 per second of driving).
6. Simulation demo: `ros2 launch drive_ros sim_demo.launch.py` starts twist_mux, drive_ros_bridge, point_mass_sim and
   p_controller. Upstream, the operator uses Foxglove buttons (services `drive/next_state` ...) and a deadman topic.
   `docker/demo/drive_operator.py` does the same headless. Problems found:
   - `setup.bash: AMENT_TRACE_SETUP_FILES: unbound variable`: removed `set -u`.
   - All nodes died with `RTPS Error: Calculated port number is too high. Probably the domainId is over 232`
     (ROS_DOMAIN_ID=436). Fix: `docker/fastdds.xml` with `domainIDGain=100`, loaded through
     `FASTRTPS_DEFAULT_PROFILES_FILE`.
   - The state names on `drive/viz/current_state` are `waiting_state`, `geofence_creation_state`, and so on (not
     documented).
   - First full run: the robot flipped between `running_state` and `back_to_geofence_state` every 0.1 s, and the
     "drive to centre" finished in 2 s. Cause: `point_mass_sim` integrates one 0.1-s step per received `cmd_vel`
     message, and the operator was publishing teleop much faster than 10 Hz, so the robot went around the circle
     more than once. The geofence polygon then crossed itself, `Polygon.contains()` was never true, and p_controller
     reported "goal reached" at the centroid each cycle. Fix: the operator publishes at exactly 10 Hz and draws 97 %
     of a 6 m-radius circle. The upstream simulator and the protocol have the same weakness with a joystick that
     publishes faster than 10 Hz, or with a geofence that crosses itself: `Geofence` uses the raw points, and the
     concave hull is computed only for logging.
7. Built `docker/Dockerfile.demo` on the upstream image. The entry point `docker/run_demo.bash` runs Part A then
   Part B (arguments `eval` / `sim` run one part). The final run used the baked image with no mounts: both parts
   PASS in about 3.5 min with `--cpus=3`.

## Result

Part A (excerpt):
```
=== husky_snow: 603 windows of 2 s (301 train / 302 eval), r=0.165 b=0.55
  naive                   0.389             1.276
  powertrain              0.207             0.332
  slip_blr                0.128             0.137
  converged (paper criterion: |d error / d time| < 0.01 per s) after 12 s of training driving
=== hd2_tile: ... naive 0.098/0.198  powertrain 0.078/0.166  slip_blr 0.090/0.139   (converged 18 s)
=== hd2_snow: ... naive 0.125/0.156  powertrain 0.089/0.113  slip_blr 0.094/0.133   (converged 24 s)
=== husky_tile: ... naive 0.087/0.376  powertrain 0.069/0.266  slip_blr 0.056/0.048 (converged 6 s)
=== warthog_gravel: 360 windows of 2 s (180 train / 180 eval), r=0.3 b=1.08
  naive                   1.192             1.427
  powertrain              0.770             1.043
  slip_blr                0.339             0.162
  converged (paper criterion ...) after 18 s of training driving
=== warthog_ice: ... naive 0.677/1.467  powertrain 0.633/1.198  slip_blr 0.355/0.280 (converged 60 s)
=== All datasets (medians over all evaluation windows)
  naive       trans 0.227 m  rot 0.598 rad
  powertrain  trans 0.141 m  rot 0.308 rad
  slip_blr    trans 0.124 m  rot 0.141 rad
  naive -> powertrain: trans +38% decrease, rot +49% decrease (paper: 34% / 38%)
  powertrain -> slip BLR: trans +12% decrease, rot +54% decrease
  slip BLR beats naive in both translation and rotation on 6/6 datasets
[demo] Part A (eval) RESULT: PASS
```
Comparison with the paper:
- Naive to powertrain: -38 % translation and -49 % rotation, against -34 % / -38 % in the paper.
- Warthog gravel: the slip BLR gives the largest gain (rotation 1.04 to 0.16 rad), as in the paper.
- HD2 tile: slip BLR is similar to powertrain in translation, as the paper notes.
- Warthog ice: the highest errors.
- Convergence on the three Fig. 7 datasets (Husky snow, HD2 tile, Warthog gravel): 12, 18 and 18 s with the paper's
  gradient rule, consistent with "converged after at most 46 s". Warthog ice needs 60 s (not in Fig. 7).
- The slip-BLR gain over acceleration BLR (-6 % / -22 % in the paper) cannot be checked, because there is no
  acceleration-BLR code.

Part B (excerpt):
```
[demo] DRIVE state: waiting_state -> geofence_creation_state
[demo] drawing a geofence circle of radius 6.0 m
[demo] DRIVE state: geofence_creation_state -> ready_state
[demo] DRIVE state: ready_state -> running_state
[demo] 11 / 15 steps completed (73%)
[drive_ros_bridge]: INFO: Going back to center at timestamp 1796829818240554690
[p_controller]: Goal reached
[drive_ros_bridge]: INFO: Goal reached, resuming drive
[demo] 15 / 15 steps completed (100%)
[drive_ros_bridge]: INFO: Target number of steps reached, stopping drive
[demo] states visited: waiting_state -> geofence_creation_state -> ready_state -> running_state -> back_to_geofence_state -> running_state -> ready_state
[demo]   geofence.csv: 71 rows  positions.csv: 1518 rows  state_transitions.csv: 6 rows  steps.csv: 16 rows
[demo] figures: ['overview_steps_1-10.png', 'overview_steps_11-15.png', 'sampled_input_space.png']
[demo] completed steps: 15; v in [-0.85, 0.92] m/s, w in [-0.97, 0.77] rad/s
[demo] Part B (sim) RESULT: PASS
[demo] RESULT: PASS
```

## How to reproduce

```
git clone -b osrr-replication https://github.com/OpenSourceRoboticsRepos/norlab-ulaval__DRIVE.git
cd norlab-ulaval__DRIVE
docker build --target prod --build-arg ROS_DISTRO=humble --build-arg RMW_IMPLEMENTATION=rmw_fastrtps_cpp \
  --build-arg USERNAME=drive -f .devcontainer/Dockerfile -t osrr/norlab-ulaval__drive:upstream .
docker build -f docker/Dockerfile.demo -t osrr/norlab-ulaval__drive:demo .   # downloads the 38 MB paper datasets
docker run --rm --cpus=3 -e ROS_DOMAIN_ID=436 --name osrr_drive osrr/norlab-ulaval__drive:demo        # both parts
docker run --rm --cpus=3 --name osrr_drive osrr/norlab-ulaval__drive:demo eval                         # Part A only
docker run --rm --cpus=3 -e ROS_DOMAIN_ID=436 --name osrr_drive osrr/norlab-ulaval__drive:demo sim    # Part B only
```
To keep the simulated dataset and figures, add `-v <out>:/home/ws/drive_datasets`.

## Limitations / notes

- Not reproducible:
  - Table I (DRIVE against linear-focused and angular-focused data gathering): only the DRIVE datasets are published.
  - The acceleration-BLR baseline of Fig. 6: no code.
  - Real-robot experiments (Husky, HD2, Warthog with ICP localization).
- The evaluation script is mine, not the authors'. The repository has no evaluation script for the paper figures,
  and `scripts/prediction.py` on HEAD points at unpublished new-format datasets. Mean slip predictions are integrated
  deterministically (no sigma points), and the naive model uses the r, b values from the article config files (for
  the HD2, those of "marmotte"). Absolute values are therefore not directly comparable with the plot-only values of
  Fig. 6.
- The paper's original ROS node (tag `DRIVE-article`, depends on `norlab_controllers_msgs`) was not built. Part B uses
  the current rewrite. Its protocol (geofence, uniform sampling in wheel-speed space, 6-s steps, deadman, back to
  geofence) matches the paper's description.
- Upstream fragilities found: `point_mass_sim` integrates per received message, not per unit of time. The geofence
  is built from the raw teleop points, so a path that crosses itself gives a polygon that contains nothing and the
  protocol loops between running and back_to_geofence. The state names are not documented. The wiki dataset links
  use http, which the server now refuses.
- CPU only; no GPU needed.

## Comparison with Reproducibility of Robotics Research Papers With ROS 2 (2027)

- **Still the same:**
  - Builds on ROS 2 Humble only (V).
  - Documentation is a mix of internal docs/ (Installation, Architecture, modules) and the external wiki for the
    datasets.
  - The paper's code is still the old node on a tag, and its README still points to `norlab_controllers_msgs`.
- **What changed / new problems:**
  - The default branch was rewritten.
  - The `norlab_controllers_msgs` dependency is gone from HEAD, so the "replace it with `norlab_controllers_ros`" fix
    is no longer needed.
  - There is now an upstream Dockerfile (`.devcontainer/Dockerfile`, used by docker-compose and a CI build) that
    builds without errors, which would raise the C score (builds the image without errors).
  - New problems:
    - The wiki's http dataset links are refused (https works).
    - FastDDS fails with ROS_DOMAIN_ID > 232 (environment issue, not DRIVE's).
    - The undocumented details above (state names, 10 Hz command assumption, self-intersecting geofence).
- **Execution now works:**
  - The repo ships a point-mass simulator and `sim_demo.launch.py`.
  - With a scripted operator in place of Foxglove, the full protocol ran headless: 15/15 steps, a back-to-geofence
    episode, and a CSV dataset with overview figures.
  - The paper's slip-BLR training and evaluation also run on the published datasets with the authors' code.
  - Executing it still needs an interactive Foxglove/VS Code workflow, or reading the code to script the services,
    so the E score would improve but remains limited by documentation.
