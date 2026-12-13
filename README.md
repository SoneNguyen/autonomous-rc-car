# Autonomous RC car · Indoor lane circuit

A simulated RC SUV follows a 40.85 m route in Gazebo. Two OpenCV classifiers
read the road shape and center line from the front camera. ROS 2 uses
waypoints and odometry for steering. Gazebo shows the camera predictions
and live sensor readings alongside the 3D view.

[Build](#build) · [Run](#run) · [Circuit](#indoor-lane-circuit) · [ROS nodes](#ros-nodes) · [Training and checks](#training-and-checks)

## Run

From the repository root after the [first build](#build), choose one command.

```bash
python3 tools/run_obstacle_course.py              # Gazebo with live sensors
python3 tools/run_obstacle_course.py --headless   # Simulation and logs only
```

![Gazebo with the live front camera, LiDAR and route telemetry](assets/previews/lane-circuit-sensors.png)

Press **V** or click the FPS panel to hide or reopen the sensor panel.
The front camera shows the predicted road shape and lane marking. The
LiDAR plot looks forward from the SUV, with points up to 8 m away.
Below it are the nearest front return, route progress, IMU yaw rate,
driving mode and contact status. A dash means the reading is unavailable.

The simulation ends when the car finishes. Press **Ctrl+C** to stop early.
Use `--wall-timeout-s 600` on a slower host.

The runner sources ROS and the workspace automatically. It generates
`lane_circuit`, the only active map, using the included meshes. No asset
downloads or scenario arguments are needed.

**Gazebo controls** · Hold **Q / E** to orbit, scroll to zoom, or drag for a
free camera. **F** returns behind the SUV and **R** shows the whole circuit.
The top-left panel shows 3D view FPS, speed in m/s and real-time factor
(RTF). At 1.00 RTF one simulated second takes one wall-clock second.

<details>
<summary>GPU and frame rate on WSL2</summary>

With WSLg, Mesa D3D12 and a GPU reported by `nvidia-smi`, the launcher
[selects the NVIDIA adapter](https://github.com/microsoft/wslg/wiki/GPU-selection-in-WSLg)
for both the sensor server and the 3D window. This also applies with
`--headless`. Check the actual renderer during a run with
`grep GL_RENDERER ~/.gz/rendering/ogre2.log`. On the test laptop it reads
`D3D12 (NVIDIA RTX A2000 Laptop GPU)`.

Set `RC_GPU=NVIDIA` to select by name if `nvidia-smi` is unavailable, or
`RC_GPU=system` to keep your existing graphics settings. Without WSLg or
a detected GPU the launcher keeps the system settings. With no display
the headless run uses EGL.

The D3D12 view renders at up to 1280 pixels wide and scales to fit large
windows. Use `RC_RENDER_WIDTH=0` for native resolution or set a smaller
width for more speed. The HUD and vehicle sensors keep their own resolution.
Gazebo defaults to `vblank_mode=0` on this path and respects an existing setting.

</details>

## Build

Use **Ubuntu 24.04, ROS 2 Jazzy and Gazebo Harmonic**. On WSL2 keep the
checkout in the Linux filesystem. The Gazebo window needs a desktop or WSLg.

<details>
<summary>First-time installation on Ubuntu 24.04</summary>

Enable the ROS apt repository following the
[ROS 2 Jazzy Ubuntu instructions](https://docs.ros.org/en/jazzy/Installation/Ubuntu-Install-Debs.html).
Then install the project dependencies.

```bash
sudo apt update
sudo apt install -y git build-essential ros-jazzy-ros-base \
  ros-jazzy-ros-gz-sim ros-jazzy-ros-gz-bridge ros-jazzy-ackermann-msgs \
  ros-jazzy-cv-bridge ros-jazzy-tf2-ros ros-jazzy-vision-msgs \
  qtbase5-dev qtdeclarative5-dev libqt5svg5 \
  python3-colcon-common-extensions python3-rosdep python3-opencv \
  python3-numpy python3-pytest python3-yaml python3-jsonschema
test -f /etc/ros/rosdep/sources.list.d/20-default.list || sudo rosdep init
rosdep update --rosdistro jazzy
```

For a new checkout, run `git clone https://github.com/SoneNguyen/autonomous-rc-car.git ~/src/gz-ws`
and enter it with `cd ~/src/gz-ws`.

</details>

Run these commands from the repository root.

```bash
source /opt/ros/jazzy/setup.bash
rosdep install --from-paths ros2_ws/src --ignore-src -r -y
colcon --log-base ros2_ws/log build --symlink-install \
  --base-paths ros2_ws/src --build-base ros2_ws/build --install-base ros2_ws/install
python3 tools/train_lane_model.py
```

Train once per checkout. If upgrading from the centerline route, rerun
`python3 tools/train_lane_model.py` for the new right-lane camera viewpoint.
Rebuild after ROS package changes. If switching from the old map, move
any existing `ros2_ws/build`, `ros2_ws/install` and `ros2_ws/log` directories
aside before building to clear stale symlinks.

## Indoor lane circuit

![Gazebo view of the complete indoor lane circuit](assets/previews/lane-circuit-gazebo.png)

The 15.9 × 9.6 m circuit has two crossroads, five T-junctions, a three-exit
roundabout, four crossings and three parking areas. The [demo route](assets/previews/lane-circuit.png)
starts in the right lane, takes the north exit of the roundabout and
finishes on the central avenue. Each lane is 0.60 m wide. The waypoints
follow the middle of the right lane, 0.30 m to the right of the divider
in the direction of travel. The controller computes steering from the rear axle and
measures progress at the chassis center. Signals stay green. The layout draws on the
[Bosch Future Mobility Challenge track](https://github.com/ECC-BFMC/Documentation/blob/master/source/racetrack/Track.svg)
and its [road marking specifications](https://documentation.boschfuturemobility.com/data/racetrack/roadmarkings.html).

<details>
<summary>Vehicle, map files and rendering performance</summary>

![RC SUV turning left into the right lane at the junction](assets/previews/lane-circuit-suv.png)

- Edit [waypoints and speed](ros2_ws/src/car_bringup/config/obstacle_course/development/scenarios/lane_circuit.yaml)
  and [road geometry](tools/lane_circuit.py) together. The generator fills
  the [world template](simulation/worlds/lane_circuit.sdf) and writes the
  complete world and road materials under `artifacts/obstacle-course/worlds/`.
- The SUV uses a simplified [Innerscene CC0 mesh](https://www.innerscene.com/tools/library/3d-parts/generic-compact-suv-9f157ee5)
  with 12 mesh primitives and 41,054 triangles. It attaches to `base_link`.
  Static landscaping and the SUV exterior are excluded from LiDAR and collision
  checks. The road uses separate asphalt and paint materials.
- Physics runs at 200 Hz. The 640 × 480 camera targets 15 Hz. The sensor
  panel samples the latest 320 × 240 JPEG and sensor messages every 80 ms.
  Hiding the panel releases its subscriptions. JPEG encoding stops when the
  last preview subscriber disconnects.

</details>

## ROS nodes

The [launch file](ros2_ws/src/car_bringup/launch/obstacle_course.launch.py)
starts Gazebo, the ROS bridge and the following processing chain. Each
evidence node publishes timestamped JSON on `/decision/evidence/<component>`.

| Node | Input and role |
| --- | --- |
| `obstacle_course_bridge` | Bridges sensor topics and `/clock` into ROS. Forwards the final velocity command to Gazebo. |
| `obstacle_course_sensor_tf` | Publishes fixed sensor transforms relative to `base_link`. |
| `camera_evidence_node` | Classifies shape and paint from `/camera/image_raw` and publishes a labeled JPEG on `/decision/preview/camera`. |
| `lidar_evidence_node` | Measures clearance in five sectors from `/scan`. |
| `imu_evidence_node` | Reports yaw rate and lateral acceleration from `/imu/data` for turn speed limits. |
| `odometry_evidence_node` | Combines `/vehicle/ground_truth_pose` and `/odom` to estimate progress, speed and stopping distance. |
| `contact_evidence_node` | Filters ground contact from `/contacts`. Other collisions latch a stop. |
| `obstacle_course_decision` | Checks evidence and publishes `/decision/state`, `/decision/event` and `/decision/planner_intent`. |
| `planner_intent_adapter` | Computes target speed and steering from intent, waypoints and pose. |
| `controller_request_adapter` | Bounds the target drive and publishes an Ackermann request on `/ackermann_cmd`. |
| `vehicle_controller_node` | Checks freshness and vehicle limits. Sole publisher of `/model/gazebo_truck/cmd_vel`. |
| `circuit_sensors` | Reads the labeled JPEG, `/decision/evidence/*` and `/decision/state` in the Gazebo GUI. |
| `obstacle_course_run_logger` | Records sensor evidence, decisions and events as JSON Lines for later review. |

## Training and checks

Two random forests train on 2,400 synthetic views and evaluate on 600 separate
views. The model uses white paint positions and gaps in a 160 × 50 crop.
It predicts `straight`, `left` or `right` and `solid` or `dashed`. Both outputs
become `unknown` when too little paint is visible. Weights live under
`artifacts/obstacle-course/lane-model/`.

```bash
source /opt/ros/jazzy/setup.bash
source ros2_ws/install/setup.bash
python3 tools/validate_obstacle_course_config.py --all
python3 -m pytest tools/tests ros2_ws/src/car_decision/test -q
```

To evaluate a drive, run `python3 tools/score_lane_run.py <path-to-report.json>`
with the report path printed by the runner. The scorer reports mean, 95th percentile
and maximum lateral error from the right-lane path. For camera evaluation,
it checks the road shape 0.75 m ahead and the divider to the left of that
point. It excludes unmarked sections from paint accuracy.
At intersections, several exits may be visible and the classifier has no
junction class. Completing the route tests waypoint tracking independently
of classification accuracy.

The old maps, documentation, builds and run history stay in the local
`archive/` folder, which Git ignores. For the last committed obstacle course,
use `git worktree add --detach ../gz-ws-legacy d6e3789` in a full clone.
