# social_nav

Social navigation experiments for a TurtleBot 4 in Gazebo. The robot drives around a simulated depot with walking actors, using Nav2 for navigation. A LiDAR detector (DR-SPAAM) and a camera detector (YOLOv8) find the people around it, a tracker follows them with persistent IDs, and a Nav2 costmap layer keeps the robot at a social distance from them.

## Requirements

- Ubuntu 24.04
- ROS 2 Jazzy
- Gazebo Harmonic
- TurtleBot 4 Simulator & Nav2
- YOLO and DR-SPAAM

`setup.sh` clones these packages for you:

- [actor_pose_plugin](https://github.com/ahmetraufoktay/actor_pose_plugin): publishes the actor poses from Gazebo
- [human_state_msgs](https://github.com/ahmetraufoktay/human_state_msgs): `HumanState` and `HumanStateArray` messages

## Setup

```bash
mkdir -p ~/social_ws/src && cd ~/social_ws/src
git clone https://github.com/ahmetraufoktay/social_nav.git
cd social_nav

source /opt/ros/jazzy/setup.bash
./setup.sh
```

`setup.sh` does the one-time work:

1. Clones the missing source packages into `src/`
2. Installs the ROS dependencies with `rosdep` (it asks for sudo)
3. Creates `.venv` and installs the packages from `requirements.txt` (ultralytics, torch, the `dr_spaam` library, ...)
4. Downloads the DR-SPAAM weights into `weights/dr_spaam/`

It is safe to run again; finished steps are skipped. It doesn't build or launch anything.

One setting has to be changed by hand:

- `config/slam_lifelong.yaml`: set `map_file_name` to the absolute path of `maps/depot` on your machine (no file extension). It is used by the default `lifelong` mode.

Then build:

```bash
cd ~/social_ws
colcon build --symlink-install
source install/setup.bash
```

## Running

```bash
ros2 launch social_nav simulation.launch.py
```

You don't need to activate the venv. The launch file starts the YOLO and DR-SPAAM nodes with `.venv/bin/python3`, so they find torch and ultralytics on their own. The venv path is written into the install directory at build time. If you move or recreate the venv, rebuild.

Launch arguments:

| Argument          | Default                    | Description                                                      |
|-------------------|----------------------------|------------------------------------------------------------------|
| `mode`            | `lifelong`                 | `amcl` (fixed map), `mapping` (SLAM from scratch), `lifelong` (slam_toolbox lifelong) |
| `human_detection` | `true`                     | Start the people pipeline                                        |
| `human_source`    | `detector`                 | `detector` (YOLO + DR-SPAAM + tracker) or `actors` (true Gazebo poses, for experiments) |
| `actor_range`     | `0.0`                      | With `human_source:=actors`: only people within this many metres of the robot (0 = all) |
| `nav2`            | `true`                     | Start Nav2                                                       |
| `rviz`            | `true`                     | Start RViz                                                       |
| `auto_undock`     | `true`                     | Undock the robot 20 s after start                                |
| `world`           | `depot`                    | Gazebo world in `worlds/`                                        |
| `map`             | `maps/depot_map.yaml`      | Map for `amcl` mode; pass `maps/depot.yaml` as shown below       |
| `params_file`     | `config/nav2_params.yaml`  | Nav2 parameters                                                  |
| `slam_params`     | `config/slam_lifelong.yaml`| slam_toolbox parameters for `lifelong` mode                      |
| `python`          | `.venv/bin/python3`        | Interpreter for the torch-based nodes                            |

Examples:

```bash
# Localise on the saved map, without people detection
ros2 launch social_nav simulation.launch.py mode:=amcl human_detection:=false \
  map:=$HOME/social_ws/src/social_nav/maps/depot.yaml

# Test the social layer with perfect perception
ros2 launch social_nav simulation.launch.py human_source:=actors
```

## Nodes

| Node                     | Language | Input                                                        | Output                                       |
|--------------------------|----------|--------------------------------------------------------------|----------------------------------------------|
| `yolo_node`              | Python   | `/oakd/rgb/preview/image_raw`                                | `/yolo_detections`, `/yolo_detections/image` |
| `dr_spaam_node`          | Python   | `/scan`                                                      | `/dr_spaam_detections_scored` (≥ 0.3, with scores), `/dr_spaam_detections` (≥ 0.9), `/dr_spaam_rviz` |
| `people_tracker`         | C++      | `/yolo_detections`, `/dr_spaam_detections_scored`, `/scan`, `/oakd/rgb/preview/depth`, `/oakd/rgb/preview/camera_info` | `/human_detector/poses` |
| `human_state_visualizer` | C++      | `/human_detector/poses`                                      | `/human_detector/markers`                    |
| `actor_humans`           | C++      | `/actors/poses`, `/sim_ground_truth_pose`                    | `/human_detector/poses`                      |
| `proxemics_checker`      | C++      | `/actors/poses`, `/sim_ground_truth_pose`                    | `proxemics_violations.csv`                   |

`actor_humans` replaces YOLO, DR-SPAAM and `people_tracker` when `human_source:=actors`.

`proxemics_checker` is not started by the launch file. Run it separately:

```bash
ros2 run social_nav proxemics_checker
```

## People tracking

`people_tracker` keeps one track per person and answers two questions separately: where the person is, and whether it is a person at all. The tracking logic (`src/perception/tracker.cc`) does not depend on ROS. The node (`src/perception/people_tracker_node.cc`) turns the detections into measurements in the `odom` frame and answers the tracker's questions about the camera and the LiDAR.

- **Position:** LiDAR and camera detections update the same constant-velocity Kalman tracks independently, so a person does not have to be seen by both. Detections are matched with the Hungarian algorithm after a Mahalanobis gate. A detection that arrives late is carried forward to the track's time.
- **Association:** DR-SPAAM detections are matched in two stages, as in ByteTrack. Detections with a score of at least `lidar_high_thresh` are matched first and may start new tracks. Lower scores (down to 0.3) are only matched to the tracks that are left, so a partly hidden person keeps their track without low scores creating new ones.
- **Is it a person?** Each track has a log-odds score with three parts:
  - camera: a YOLO detection raises it, being in the camera's view without one lowers it. Outside the view it does not change.
  - motion: set when the raw LiDAR positions of the last 1.5 s show a straight walk at walking speed, larger than the measurement noise. It stays set when the person stops.
  - LiDAR: the DR-SPAAM score, averaged over time. On its own it cannot confirm a track.
- **Lifecycle:** an unconfirmed track is dropped 0.5 s after its last detection. For a confirmed track the raw scan is checked. If the beams pass behind the track, the person has left and the track is dropped after 0.4 s. If something in front blocks the beams, the track is kept for up to 3 s.

Only confirmed tracks are published, as a `HumanStateArray` in the `odom` frame with persistent IDs. A person stays confirmed after leaving the camera's view as long as the LiDAR keeps detecting them.

Parameters (`people_tracker`):

| Parameter           | Default  | Description                                                   |
|---------------------|----------|---------------------------------------------------------------|
| `fixed_frame`       | `odom`   | Frame of the tracks                                           |
| `kf_q`              | `1.0`    | Process noise of the Kalman filter (the launch file sets 0.3) |
| `kf_r`              | `0.0225` | LiDAR measurement variance [m²]                               |
| `gate_chi2`         | `9.21`   | Mahalanobis gate (99 % in 2D)                                 |
| `lidar_high_thresh` | `0.85`   | DR-SPAAM score needed to start a track                        |
| `lidar_score_tau`   | `1.3`    | Time constant of the averaged DR-SPAAM score [s]              |
| `max_age_candidate` | `0.5`    | Unconfirmed track without detections [s]                      |
| `max_age_empty`     | `0.4`    | Confirmed track whose place looks empty [s]                   |
| `max_age_occluded`  | `3.0`    | Confirmed track hidden behind something [s]                   |
| `max_age`           | `0.8`    | Confirmed track otherwise [s]                                 |
| `v_min`             | `0.3`    | Minimum speed for a heading [m/s]                             |
| `fov_max_range_`    | `8.0`    | Range of the camera view used for camera evidence [m]         |

Known limits:

- Someone who has never moved and never been in the camera's view is not published. The LiDAR alone cannot tell them from furniture; the obstacle layer still sees them as an obstacle.
- A static object can still be confirmed by mistake if its detections drift as if it walked. It is dropped once the camera looks at it.
- Two runs on the same data can give slightly different tracks. Camera detections are picked up by a timer, so the order of camera and LiDAR updates depends on timing.

## Social costmap layer

`social_costmap_layer::SocialLayer` is a Nav2 costmap plugin that reads `/human_detector/poses`. It adds an asymmetric Gaussian cost around each person, larger in the walking direction. It can also add cost where people have recently walked (`history_max_cost`, `history_decay`). It is enabled in both the local and the global costmap; its parameters are under `social_layer` in `config/nav2_params.yaml`.

## Notes

- The simulated LiDAR is set to 1440 points per scan at 5.5 Hz in `urdf/sensors/rplidar.urdf.xacro`.
- To run a single node by hand with the venv:
  ```bash
  ros2 run --prefix ~/social_ws/src/social_nav/.venv/bin/python3 social_nav yolo_node
  ```
- ROS Jazzy's `cv_bridge` needs numpy 1.x, so `requirements.txt` pins `numpy<2`.

## Layout

```
config/     Nav2, slam_toolbox and RViz config
include/    C++ headers, same structure as src/
launch/     simulation, robot spawn and robot description launch files
maps/       depot map (pgm + slam_toolbox posegraph)
models/     Gazebo models (depot, actor)
plugins/    costmap plugin description
social_nav/ Python nodes
src/        C++ code: perception/ (people tracker), costmap/ (social layer),
            tools/ (visualizer, ground-truth and proxemics nodes)
urdf/       TurtleBot 4 and LiDAR description
weights/    YOLOv8n weights; DR-SPAAM weights in weights/dr_spaam (downloaded by setup.sh)
worlds/     Gazebo worlds
```

## Authors

- [Ahmet Rauf OKTAY](https://github.com/ahmetraufoktay/)
- [Fatih Eren SÖZEN](https://github.com/fatiheren26)

## Credits

The LiDAR person detector is DR-SPAAM by Dan Jia, Alexander Hermans and Bastian Leibe. `dr_spaam_node` uses their `dr_spaam` library ([VisualComputingInstitute/2D_lidar_person_detection](https://github.com/VisualComputingInstitute/2D_lidar_person_detection), GPLv3) and its pretrained weights. Its scan callback is adapted from the ROS 2 port by [TeamSOBITS](https://github.com/TeamSOBITS/2d_lidar_person_detection).

> D. Jia, A. Hermans, B. Leibe. *DR-SPAAM: A Spatial-Attention and Auto-regressive Model for Person Detection in 2D Range Data.* IROS 2020.
