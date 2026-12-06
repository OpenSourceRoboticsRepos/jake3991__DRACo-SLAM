# CLAUDE.md

This file provides guidance to Claude Code (claude.ai/code) when working with code in this repository.

## Overview

DRACo-SLAM (IROS 2022): distributed multi-robot pose-graph SLAM for underwater robots with imaging
sonar (Oculus M750d) + DVL + IMU. Each robot runs its own copy of the system; robots exchange data
only over a simulated low-bandwidth "acoustic" channel (`/common/*` ROS topics). Inter-robot loop
closures are found without any initial relative pose: robots broadcast compact scan-context
descriptors ("ring keys"), request the point clouds of promising matches, register them
(global search + ICP), reject outliers with PCM, and add the resulting factors and the partner's
trajectory to their own iSAM2 graph. Real recorded data, simulated comms.

ROS 1 Noetic, Python 3, a single catkin package `draco_slam/` (pure Python + 6 messages). It
subclasses the single-robot system from https://github.com/jake3991/sonar-SLAM (package
`bruce_slam`, which also provides the pybind11 C++ modules `pcl` (libpointmatcher ICP, PCL filters)
and `cfar`, and all config files except `multi_robot.yaml`).

## Architecture

```
draco_slam/
├── launch/slam.launch          three robots (includes rov_{one,two,three}.launch) + rviz (arg rviz)
├── launch/rov_*.launch         per-robot group ns: dead_reckoning_node, feature_extraction_node,
│                               multi_robot_slam_node; loads bruce_slam/config/{dead_reckoning,feature,slam}.yaml
│                               + draco_slam/config/multi_robot.yaml; static tf world -> rov_X_map
├── config/multi_robot.yaml     PCM, resend thresholds, ablation switches (study/*), mrr/* registration,
│                               sc/* scan context, plcs/* partner loop-closure search (documented in draco_slam/README.md)
├── msg/                        RingKey, DataRequest, KeyframeImage, LoopClosure, PoseHistory, Dummy
├── scripts/*_node.py           thin entry points
└── src/draco_slam/
    ├── dead_reckoning.py       DeadReckoningNodeMultiRobot (bruce_slam DeadReckoningNode, namespaced topics)
    ├── feature_extraction.py   FeatureExtractionMultiRobot (CFAR on OculusPing / OculusPingUncompressed)
    ├── multi_robot_slam.py     MultiRobotSLAM(SLAMNode): SLAM_callback (keyframes, SSM/NSSM), ring_key_callback,
    │                           request/keyframe callbacks, global_registration_callback (job queue + PCM),
    │                           loop_closure_callback, state_update_callback, merge_trajectory, update_factor_graph
    ├── multi_robot_registration.py  scan context, descriptor KD-tree, global registration (scipy shgo/DE + ICP)
    ├── multi_robot_objects.py  ICPResultInterRobot
    └── utils/topics.py         sensor topics (relative, so they resolve inside /rov_X) and /common/* comm topics
```

Robot IDs: `rov_one|rov_two|rov_three` -> vin 1/2/3 (hard-coded in `init_multi_robot`). Inter-robot
symbols are encoded in `to_symbol(key, vin)`.

## Build / run (native)

Catkin workspace with: this repo, sonar-SLAM (`bruce`, `bruce_msgs`, `bruce_slam`), Argonaut message
packages (`sonar_oculus`, `rti_dvl`, `bar30_depth`, `kvh_gyro`), libnabo, libpointmatcher (sonar-SLAM
pins `d478ef2`). Build with `catkin build` (not catkin_make). Python deps: gtsam, shapely, scikit-learn,
scipy, ros_numpy, opencv, tqdm.

```bash
source catkin_ws/devel/setup.bash
roslaunch draco_slam slam.launch          # rviz:=false for headless
rosbag play --clock sample_data_three_robot.bag
```

There are no tests.

## Docker (replication)

Added for the OSRR replication (untracked, not upstream): `Dockerfile` (ROS Noetic, builds the whole
workspace with pinned upstream commits) and `docker/`:

- `docker/fetch_sample_data.sh [dir]`: downloads the authors' 3.0 GB sample bag from Google Drive.
- `docker/run_demo.sh` (default CMD): roscore on a private port, `slam.launch rviz:=false`,
  `demo_monitor.py`, `rosbag play --clock`, then prints a summary and `[demo] RESULT: PASS|FAIL`
  (PASS = every robot built >= 10 SLAM keyframes, >= 1 inter-robot loop closure was published and
  at least one robot added inter-robot factors to its graph). Outputs in `$OUT` (default `/data/out`):
  `summary.json`, `loop_closures.csv`, `rov_*_slam_traj.csv`, `draco_maps.png`, node logs.
- `docker/demo_monitor.py`: headless listener for SLAM outputs and `/common/*` channel usage (bytes).

```bash
docker build --progress=plain -t osrr/jake3991__draco-slam:demo .
mkdir -p data && docker run --rm -v $PWD/data:/data osrr/jake3991__draco-slam:demo \
    /catkin_ws/src/DRACo-SLAM/docker/fetch_sample_data.sh /data
docker run --rm --name osrr_draco -e ROS_MASTER_URI=http://localhost:11358 -v $PWD/data:/data \
    osrr/jake3991__draco-slam:demo
```

Sample bag gotcha: its sonar topic `/rov_X/sonar_oculus_node/ping` is labelled `sonar_oculus/OculusPing`
but carries an uncompressed `sensor_msgs/Image` (md5 4339b833... = today's `OculusPingUncompressed`),
so keep `compressed_images: False` (bruce_slam `feature.yaml` default). The bag also contains one
`/rov_X/shutdown` message per robot near the end, which freezes that robot's SLAM node (intended).

Env knobs: `PLAY_RATE`, `START_SEC`, `MAX_SEC`, `GRACE`, `OUT`, `LAUNCH_ARGS`.

<!-- osrr-prebuilt-image -->
- Prebuilt image (instead of building): the fork's GitHub Actions workflow (`.github/workflows/osrr-docker.yml`)
  builds this Dockerfile on every push to `osrr-replication` and publishes it as a public package (linux/amd64):
  `docker pull ghcr.io/opensourceroboticsrepos/jake3991__draco-slam:demo`
  `docker tag ghcr.io/opensourceroboticsrepos/jake3991__draco-slam:demo osrr/jake3991__draco-slam:demo`
  then use the same `docker run` command as above. The demo itself still runs locally (data/GPU as noted above).
