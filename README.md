# RC vehicle obstacle-course demo

This repository contains a Gazebo RC truck, a multi-sensor obstacle-avoidance
demo, a live read-only dashboard, and fixed-seed scenario tools. The supported
runtime is Ubuntu 24.04 with ROS 2 Jazzy and Gazebo Harmonic (Sim 8), on native
Ubuntu or under WSL2.

- [Install, build, and run](docs/quickstart.md)
- [Technical implementation and verification report](docs/implementation.md)

## How the ROS 2 nodes work together

Gazebo simulates the truck, obstacles and sensors. `obstacle_course_bridge`
brings sensor readings and simulation time (`/clock`) into ROS 2 and carries
the final velocity command back to Gazebo. The node names below match the
[obstacle-course launch file](ros2_ws/src/car_bringup/launch/obstacle_course.launch.py).

### From sensor readings to evidence

Each sensor node publishes a timestamped JSON record in a ROS `std_msgs/msg/String`
on `/decision/evidence/<component>`, for example `/decision/evidence/lidar`.
The record includes the age and validity of the reading so the decision node
can distinguish a clear path from a sensor that has stopped reporting.

| Node | ROS input | What it reports |
| --- | --- | --- |
| `lidar_evidence_node` | `/scan` | Filters laser returns and measures clearance in five sectors. It also reports whether the route corridor is occupied and how close the nearest return is. |
| `camera_evidence_node` | `/camera/image_raw` | Uses HSV color ranges to identify red barriers, orange posts and blue gates. It also publishes a JPEG preview for the dashboard. |
| `imu_evidence_node` | `/imu/data` | Reports yaw rate and lateral and longitudinal acceleration. The decision node uses lateral acceleration to limit speed in turns. |
| `odometry_evidence_node` | `/vehicle/ground_truth_pose`, `/odom` | Combines Gazebo’s truck pose with speed from wheel odometry to report route progress and estimate stopping distance. |
| `contact_evidence_node` | `/contacts` | Identifies collision pairs and excludes ground contact. A non-ground collision causes the decision node to latch `STOP`. |

### From evidence to motion

In autonomous mode, a blue gate illustrates how the nodes share a decision.
The camera can identify the gate, but LiDAR determines whether the opening is
clear. An obstacle inside the opening takes priority over the gate classification.

| Node | Role in the autonomous command path |
| --- | --- |
| `obstacle_course_decision` | Combines the five evidence streams to choose a behavior such as `FOLLOW_ROUTE`, `CAUTION`, `AVOID_LEFT` or `STOP`. Publishes the current state on `/decision/state`, transitions and their causes on `/decision/event`, and the requested maneuver on `/decision/planner_intent`. |
| `planner_intent_adapter` | Uses the requested maneuver, route waypoints and odometry to calculate target speed and steering on `/decision/target_drive`. |
| `controller_request_adapter` | Bounds the target speed and steering and publishes an `AckermannDriveStamped` request on `/ackermann_cmd`. |
| `vehicle_controller_node` | Runs the `safe_drive_controller` executable. It checks sensor and command freshness, applies vehicle limits and is the sole ROS publisher of the final `Twist` on `/model/gazebo_truck/cmd_vel`. |

In manual mode, `manual_twist_adapter` converts speed and yaw rate from
`/manual/cmd_vel_intent` into an Ackermann request on `/ackermann_cmd`.
Both modes use the same vehicle controller.

### Scenario and monitoring nodes

- `obstacle_course_sensor_tf` publishes the fixed positions and orientations of the LiDAR, camera and IMU relative to `base_link`.
- `obstacle_course_set_pose_bridge` exposes Gazebo’s entity-pose service. `vehicle_visual_overlay` uses it to keep the pickup mesh aligned with the simulated truck, and `fault_gate_node` uses it to move the staged S5 barrier onto the road. The fault node also reports the start and end of configured S6 sensor dropouts on `/scenario/fault_event`.
- `obstacle_course_run_logger` writes evidence, decisions, planner intents and fault events as JSON Lines under `artifacts/obstacle-course/runs/`. The optional `obstacle_course_dashboard` shows live evidence, camera frames and decision history at `http://localhost:8765/`.
