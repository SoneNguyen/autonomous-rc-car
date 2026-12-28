# Autonomous RC Car (BFMC Auto Path Planning & Crosswalk Detection)

Autonomous RC car simulation built on ROS 2 Jazzy and Gazebo Harmonic, using the teacher's BFMC track (`simulation/worlds/bfmc_track.obj`) by default and supporting procedurally generated random tracks.

## Features

* **Map Scanning & Auto Waypoint Detection (`tools/map_path_planner.py`)**: Scans the track `.obj` markings mesh, extracts drivable lane corridors and centerlines, bridges intersections with Ackermann-drivable Hermite curves, and auto-detects crosswalk zones.
* **Auto Final Destination Generation**: Automatically chooses a reachable final destination on the scanned road network (prioritizing routes that traverse a crosswalk) and renders a visual-only green target marker in Gazebo.
* **Live White Crosswalk Detection (`car_decision/crosswalk_detector.py`)**: Uses inverse perspective mapping (bird's-eye view) on `/camera/image_raw` to detect white zebra crossing stripes, overlays a detection box in `/decision/preview/camera`, and triggers a `CAUTION` yield pause + cautious crossing in `DecisionEngine`.
* **Teacher's Map, Random Start Point & Random Map (`tools/random_track_generator.py`)**:
  * Teacher's map (`--map-mode teacher`, default) with default or random start point (`--random-start`).
  * Procedural random map (`--random-map` / `--map-mode random`) with lanes and white crosswalks scanned by the exact same pipeline.

## Quick Start

### 1. Build the ROS 2 Workspace & Train Lane Classifiers
```bash
source /opt/ros/jazzy/setup.bash
colcon --log-base ros2_ws/log build --symlink-install \
  --base-paths ros2_ws/src --build-base ros2_ws/build --install-base ros2_ws/install
python3 tools/train_lane_model.py
```

### 2. Run Autonomous Simulation
* **Teacher's map + auto path planning + auto final destination + crosswalk detection**:
  ```bash
  python3 tools/run_obstacle_course.py
  ```
* **Teacher's map + random start point + auto final destination**:
  ```bash
  python3 tools/run_obstacle_course.py --random-start --seed 101
  ```
* **Random map + random start point + auto final destination**:
  ```bash
  python3 tools/run_obstacle_course.py --random-map --random-start --seed 33
  ```
* Or directly via `ros2 launch`:
  ```bash
  ros2 launch car_bringup obstacle_course.launch.py auto_plan:=true map_mode:=teacher random_start:=true seed:=101
  ```

### 3. Inspect Standalone Map Scan / Plan Preview
```bash
python3 tools/map_path_planner.py --obj simulation/worlds/bfmc_track.obj --random-start --seed 101 --preview artifacts/obstacle-course/worlds/planned_route.png
```
