# CLAUDE.md

## What this is

mVIL-Fusion (Wang et al., RAL 2023, DOI 10.1109/LRA.2022.3226074): monocular visual-inertial-LiDAR
SLAM. A VINS-Mono style sliding-window VIO is tightly coupled with LiDAR constraints
(LiDAR-to-LiDAR GICP between frames, LiDAR depth for visual features, a local LiDAR mapping
"pseudo sensor" (LPS)), plus a global mapping back end (ikd-tree map, Scan Context loop
closure, GTSAM iSAM2 pose graph). Sensors in the authors' data: MYNT EYE D120 (mono image + IMU)
and a LeiShen C16 16-beam spinning LiDAR. ROS 1 (catkin), C++.

## Packages (catkin workspace, all in this repo)

- `camera_model/` - camodocal camera models (from VINS-Mono).
- `feature_tracker_/` - KLT feature tracker on `image_topic`; also projects the LiDAR cloud
  (`/vils_estimator/lidar_cloud`) onto the image to give features depth. Publishes `/feature_tracker_/feature`.
- `lidar_compensator/` - assigns ring and per-point relative time (in `intensity`) to the raw
  cloud (`lidar_topic` param, default launch `/lslidar_point_cloud`), publishes `/full_cloud`.
- `vils_estimator/` - the estimator (`estimator.cpp`, `lidar_frontend.cpp`, `lidar_backend.cpp`):
  IMU preintegration, visual factors, LiDAR GICP constraints (`fast_gicp`), deskewing, LPS.
  Writes `<vils_folder>/Frontend.txt` (t x y z qx qy qz qw of the IMU body) and `ex_results.txt`.
  `src/lidar_functions/fast_gicp-master.zip` must be unzipped and built to
  `src/lidar_functions/fast_gicp/build/libfast_gicp.a` (linked by path, not a catkin package).
- `lidar_mapping/` (catkin name `vils_mapping`) - `feature` (LOAM edge/plane extraction),
  `local` (A-LOAM style local mapping -> `/aft_mapped_to_init`, used back as LPS),
  `global_ikdtree` / `global_octree` (global map + Scan Context + GTSAM -> `/laser_localizer`).
  `#define FOR_GLOBAL` in `src/localMapping.cpp` selects full SLAM vs odometry only.
- `config/` - `mynteye_leishen_{indoor,outdoor}.yaml` (topics, camera, extrinsics, noise);
  `gt_rli`/`gt_tli` are the LiDAR<-IMU extrinsic actually used (`USE_ES` is not defined).

## Build (native)

Ubuntu 18.04 + ROS Melodic (README targets 16.04 with gcc-7). Needs Ceres, PCL, OpenCV, GTSAM 4.0,
OpenMP. Unzip/build fast_gicp first, then `catkin_make -j1` (memory heavy).

## Run

    roslaunch vils_estimator mynteye_leishen_indoor.launch   # opens RViz
    rosbag play 3indoor.bag                                   # authors' bags: Baidu Pan only

## Docker (replication)

- `Dockerfile` - `ros:melodic-perception-bionic`, refreshed ROS apt key, GTSAM 4.0.3 from source
  (system Eigen), fast_gicp built from the bundled zip, `catkin_make` of all packages, non-root `demo` user.
- `docker/run_demo.sh` (default CMD) - generates a synthetic sequence with `docker/synth_bag.py`
  (textured room ray-cast at 20 Hz, 16-beam LiDAR at 10 Hz with per-column timing, 200 Hz IMU,
  exact ground truth), runs `docker/mvil_headless.launch` (all upstream nodes, no RViz) with
  `docker/synthetic.yaml`, plays the bag, records outputs and runs `docker/evaluate.py`
  (rigidly aligned ATE of body/LiDAR/local-map/global-map trajectories) -> `[demo] RESULT: PASS|FAIL`.
- Env vars: `DEMO_OUT`, `DEMO_DURATION` (s), `DEMO_RATE` (bag rate), `DEMO_BAG`/`DEMO_GT`.

    docker build -t osrr/stan994265__mvil-fusion:demo .
    docker run --rm osrr/stan994265__mvil-fusion:demo
