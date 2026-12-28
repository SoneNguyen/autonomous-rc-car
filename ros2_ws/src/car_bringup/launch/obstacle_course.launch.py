"""Launch the indoor RC lane circuit."""

from __future__ import annotations

import json
import os
from pathlib import Path
import subprocess
import sys
import uuid

from ament_index_python.packages import get_package_prefix, get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    ExecuteProcess,
    LogInfo,
    OpaqueFunction,
    RegisterEventHandler,
    SetEnvironmentVariable,
    Shutdown,
    TimerAction,
)
from launch.event_handlers import OnProcessStart
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
import yaml

from car_bringup.rendering import server_environment, wslg_render_environment
from car_bringup.runtime import harmonic_version


def _repository_root(package_share: Path) -> Path:
    source_file = Path(__file__).resolve()
    candidates = (Path.cwd(), source_file.parent, *source_file.parents, package_share, *package_share.parents)
    for candidate in candidates:
        if (candidate / "simulation/worlds/lane_circuit.sdf").is_file():
            return candidate
    raise RuntimeError("repository root not found; keep the checkout on the WSL Linux filesystem")


def _launch_obstacle_course_setup(context, *_args, **_kwargs):
    control = LaunchConfiguration("control").perform(context).strip().lower()
    scenario_id = LaunchConfiguration("scenario").perform(context).strip()
    supplied_scenario_config = LaunchConfiguration("scenario_config").perform(context).strip()
    supplied_decision_config = LaunchConfiguration("decision_config").perform(context).strip()
    run_purpose = LaunchConfiguration("run_purpose").perform(context).strip().lower()
    headless = LaunchConfiguration("headless").perform(context).strip().lower()
    supplied_world = LaunchConfiguration("world_path").perform(context).strip()
    supplied_run_id = LaunchConfiguration("run_id").perform(context).strip()
    supplied_seed = LaunchConfiguration("seed").perform(context).strip()
    supplied_output = LaunchConfiguration("run_output_dir").perform(context).strip()
    input_manifest = LaunchConfiguration("input_manifest").perform(context).strip()
    configured_root = LaunchConfiguration("frozen_inputs_root_sha256").perform(context).strip()
    auto_plan = LaunchConfiguration("auto_plan").perform(context).strip().lower()
    map_mode = LaunchConfiguration("map_mode").perform(context).strip().lower()
    random_start = LaunchConfiguration("random_start").perform(context).strip().lower()
    if control not in {"manual", "autonomous"}:
        raise RuntimeError("control must be manual or autonomous")
    if run_purpose != "development":
        raise RuntimeError("The lane circuit requires run_purpose:=development")
    if headless not in {"true", "false"}:
        raise RuntimeError("headless must be true or false")
    if auto_plan not in {"true", "false"}:
        raise RuntimeError("auto_plan must be true or false")
    if map_mode not in {"teacher", "random"}:
        raise RuntimeError("map_mode must be teacher or random")
    if random_start not in {"true", "false"}:
        raise RuntimeError("random_start must be true or false")
    if scenario_id != "lane_circuit":
        raise RuntimeError("Only lane_circuit is active. Previous maps are in archive/.")

    package_share = Path(get_package_share_directory("car_bringup"))
    repo = _repository_root(package_share)
    config_root = repo / "ros2_ws/src/car_bringup/config/obstacle_course/development"
    scenario_path = config_root / "scenarios/lane_circuit.yaml"
    decision_config_path = config_root / "decision.yaml"
    if supplied_scenario_config and (repo / supplied_scenario_config).resolve() != scenario_path:
        raise RuntimeError("Only the active lane_circuit.yaml can be launched")
    if supplied_decision_config and (repo / supplied_decision_config).resolve() != decision_config_path:
        raise RuntimeError("Use the lane circuit development decision.yaml")
    scenario = yaml.safe_load(scenario_path.read_text(encoding="utf-8"))
    model_dir = repo / "artifacts/obstacle-course/lane-model"
    if not all((model_dir / f"{name}.xml.gz").is_file() for name in ("shape", "marking")):
        raise RuntimeError("Train the lane classifiers first with python3 tools/train_lane_model.py")

    rc = yaml.safe_load(
        (repo / "ros2_ws/src/car_bringup/config/rc_vehicle.yaml").read_text(encoding="utf-8")
    )["presets"]["rc_car"]
    run_id = supplied_run_id or str(uuid.uuid4())
    try:
        uuid.UUID(run_id)
    except ValueError as exc:
        raise RuntimeError("run_id must be a UUID") from exc
    simulation_seed = int(supplied_seed) if supplied_seed else int(scenario["seed"])
    if simulation_seed < 0:
        raise RuntimeError("seed must be nonnegative")
    frozen_root = configured_root
    if input_manifest:
        manifest_path = Path(input_manifest).expanduser().resolve()
        if not manifest_path.is_file():
            raise RuntimeError(f"frozen input manifest is missing: {manifest_path}")
        subprocess.run([
            sys.executable, str(repo / "tools/verify_obstacle_course_inputs.py"),
            "--manifest", str(manifest_path),
        ], cwd=repo, check=True)
        manifest = json.loads(manifest_path.read_text(encoding="utf-8"))
        if frozen_root and frozen_root != manifest.get("root_sha256"):
            raise RuntimeError("configured frozen root does not match the input manifest")
        frozen_root = str(manifest["root_sha256"])
    world_path = repo / "artifacts/obstacle-course/worlds/lane_circuit.sdf"
    if supplied_world and Path(supplied_world).expanduser().resolve() != world_path:
        raise RuntimeError("Only the generated lane circuit world is supported")
    use_auto_plan = auto_plan == "true" or map_mode == "random" or random_start == "true"
    planned_scenario_path = repo / "artifacts/obstacle-course/config/planned_lane_circuit.yaml"
    plan_summary_path = repo / "artifacts/obstacle-course/worlds/planned_route.json"
    plan_preview_path = repo / "artifacts/obstacle-course/worlds/planned_route.png"
    gen_cmd = [
        sys.executable, str(repo / "tools/generate_obstacle_course_world.py"),
        "--scenario-config", str(scenario_path), "--output", str(world_path),
        "--run-purpose", run_purpose,
        "--map-mode", map_mode,
        "--seed", str(simulation_seed),
    ]
    if use_auto_plan:
        gen_cmd.extend([
            "--auto-plan",
            "--planned-scenario-output", str(planned_scenario_path),
            "--plan-summary-output", str(plan_summary_path),
            "--plan-preview-output", str(plan_preview_path),
        ])
    if random_start == "true":
        gen_cmd.append("--random-start")
    subprocess.run(gen_cmd, cwd=repo, check=True)
    if not world_path.is_file():
        raise RuntimeError(f"generated world is missing: {world_path}")
    active_scenario_path = planned_scenario_path if use_auto_plan else scenario_path

    profile_output = repo / "artifacts/obstacle-course/config" / f"{scenario_id}.json"
    subprocess.run([
        sys.executable, str(repo / "tools/build_obstacle_course_profile.py"),
        "--scenario-config", str(active_scenario_path), "--profile",
        str(repo / "ros2_ws/src/car_bringup/config/obstacle_course/rc_vehicle_reference.yaml"),
        "--decision-config", str(decision_config_path),
        "--output", str(profile_output), "--run-purpose", run_purpose,
    ], cwd=repo, check=True)
    subprocess.run([
        sys.executable, str(repo / "tools/validate_obstacle_course_config.py"), "--all",
    ], cwd=repo, check=True)
    resource_roots = [repo / "simulation/models"]
    inherited = os.environ.get("GZ_SIM_RESOURCE_PATH", "")
    resource_path = os.pathsep.join(
        [*(str(path) for path in resource_roots), inherited]
        if inherited else [*(str(path) for path in resource_roots)]
    )
    sdf_path = os.pathsep.join(
        [*(str(path) for path in resource_roots), os.environ.get("SDF_PATH", "")]
    ).rstrip(os.pathsep)
    sdf_environment = os.environ.copy()
    sdf_environment["GZ_SIM_RESOURCE_PATH"] = resource_path
    sdf_environment["SDF_PATH"] = sdf_path
    subprocess.run(["gz", "sdf", "-k", str(world_path)], cwd=repo, env=sdf_environment, check=True)
    gz_common = ["gz", "sim", "--force-version", harmonic_version(), "-v", "3"]
    gz_args = [*gz_common, "-r", "--seed", str(simulation_seed)]
    gpu_env = wslg_render_environment()
    gui_actions = []
    if gpu_env:
        # Even without a window, use WSLg GLX for GPU camera and lidar.
        # OGRE's headless EGL path falls back to software on WSLg.
        gz_args.append("-s")
        gui_actions.append(LogInfo(msg=f"WSLg adapter: {gpu_env['MESA_D3D12_DEFAULT_ADAPTER_NAME']}"))
    elif headless == "true":
        gz_args.extend(["-s", "--headless-rendering"])
    if headless != "true":
        config = os.environ.get("RC_GUI_CONFIG") or str(package_share / "gui/circuit.config")
        gui_args = ["--gui-config", config]
        plugins = str(Path(get_package_prefix("car_bringup")) / "lib/car_bringup")
        for key in ("GZ_GUI_PLUGIN_PATH", "GZ_SIM_GUI_PLUGIN_PATH"):
            gui_actions.append(SetEnvironmentVariable(
                key, os.pathsep.join(filter(None, (plugins, os.environ.get(key))))))
        if gpu_env:
            # Concurrent D3D12 initialization in forked processes can cause
            # Qt to lose its GLX context. Start a separate client after OGRE.
            window = ExecuteProcess(
                cmd=[*gz_common, "-g", *gui_args], additional_env=gpu_env,
                cwd=str(repo), output="screen", emulate_tty=True,
                on_exit=Shutdown(reason="Gazebo window closed"),
            )
            gui_actions.append(TimerAction(period=3.0, actions=[window]))
        else:
            gz_args.extend(gui_args)
    gz_args.append(str(world_path))
    gazebo = ExecuteProcess(
        cmd=gz_args, additional_env=server_environment(gpu_env),
        cwd=str(repo), output="screen", emulate_tty=True,
        on_exit=Shutdown(reason="Gazebo server stopped"),
    )

    config_share = Path(get_package_share_directory("car_bringup")) / "config/obstacle_course"
    bridge_path = config_share / "bridge.yaml"
    if not bridge_path.is_file():
        bridge_path = repo / "ros2_ws/src/car_bringup/config/obstacle_course/bridge.yaml"
    if not bridge_path.is_file():
        raise RuntimeError(f"Obstacle-course bridge file is missing: {bridge_path}")
    bridge = Node(
        package="ros_gz_bridge", executable="parameter_bridge", name="obstacle_course_bridge",
        parameters=[{"config_file": str(bridge_path), "use_sim_time": True}],
        prefix="setsid", output="screen",
    )
    run_output_dir = Path(supplied_output).expanduser().resolve() if supplied_output else (
        repo / "artifacts/obstacle-course/runs" / run_id
    )
    runs_root = (repo / "artifacts/obstacle-course/runs").resolve()
    if not run_output_dir.is_relative_to(runs_root):
        raise RuntimeError("run_output_dir must be inside artifacts/obstacle-course/runs")
    if control == "manual":
        command_nodes = [Node(
            package="car_decision", executable="manual_twist_adapter", name="manual_twist_adapter",
            parameters=[{
                "use_sim_time": True,
                "wheelbase_m": float(rc["geometry"]["wheelbase_m"]["value"]),
                "max_speed_mps": float(rc["steering"]["max_speed_mps"]["value"]),
                "max_steering_angle_rad": float(rc["steering"]["effective_center_wheel_limit_rad"]["value"]),
                "max_yaw_rate_radps": float(rc["steering"]["max_yaw_rate_radps"]["value"]),
            }], prefix="setsid", output="screen",
        )]
    else:
        decision_config = decision_config_path
        trigger_matrix = repo / "ros2_ws/src/car_bringup/config/obstacle_course/trigger_matrix.yaml"
        geometry_config = repo / "ros2_ws/src/car_bringup/config/obstacle_course/vehicle_geometry.yaml"
        decision_node = Node(
            package="car_decision", executable="decision_node", name="obstacle_course_decision",
            parameters=[{
                "use_sim_time": True,
                "scenario_path": str(active_scenario_path),
                "decision_path": str(decision_config),
                "profile_path": str(profile_output),
                "sensor_profile_path": str(repo / "ros2_ws/src/car_bringup/config/rc_vehicle.yaml"),
                "trigger_matrix_path": str(trigger_matrix),
                "run_id": run_id,
                "run_purpose": run_purpose,
                "frozen_inputs_root_sha256": frozen_root,
            }], prefix="setsid", output="screen",
        )
        planner = Node(
            package="car_decision", executable="planner_intent_adapter", name="planner_intent_adapter",
            parameters=[{
                "use_sim_time": True,
                "scenario_path": str(active_scenario_path),
                "profile_path": str(profile_output),
                "vehicle_geometry_path": str(geometry_config),
                "decision_path": str(decision_config),
            }], prefix="setsid", output="screen",
        )
        request_adapter = Node(
            package="car_decision", executable="controller_request_adapter", name="controller_request_adapter",
            parameters=[{
                "use_sim_time": True,
                "max_speed_mps": float(rc["steering"]["max_speed_mps"]["value"]),
                "max_steering_angle_rad": float(rc["steering"]["effective_center_wheel_limit_rad"]["value"]),
            }], prefix="setsid", output="screen",
        )
        command_nodes = [decision_node, planner, request_adapter]
    controller = Node(
        package="car_autonomy_nodes", executable="safe_drive_controller", name="vehicle_controller_node",
        parameters=[{
            "use_sim_time": True,
            "mode": "rc_navigation",
            "wheelbase_m": float(rc["geometry"]["wheelbase_m"]["value"]),
            "max_steering_angle_rad": float(rc["steering"]["effective_center_wheel_limit_rad"]["value"]),
            "rc_max_speed_mps": float(rc["steering"]["max_speed_mps"]["value"]),
            "rc_max_yaw_rate_radps": float(rc["steering"]["max_yaw_rate_radps"]["value"]),
        }], prefix="setsid", output="screen",
    )
    evidence_parameters = {
        "use_sim_time": True,
        "scenario_id": scenario_id,
        "scenario_path": str(active_scenario_path),
        "decision_path": str(decision_config_path),
        "profile_path": str(profile_output),
        "sensor_profile_path": str(repo / "ros2_ws/src/car_bringup/config/rc_vehicle.yaml"),
        "run_id": run_id,
        "run_purpose": run_purpose,
        "frozen_inputs_root_sha256": frozen_root,
    }
    sensor_tf = Node(
        package="car_navigation", executable="sensor_tf_node", name="obstacle_course_sensor_tf",
        parameters=[{"use_sim_time": True, "profile_path": str(repo / "ros2_ws/src/car_bringup/config/rc_vehicle.yaml")}],
        prefix="setsid", output="screen",
    )
    camera_parameters = {**evidence_parameters, "lane_model_dir": str(model_dir)}
    evidence_nodes = [
        Node(package="car_decision", executable="lidar_evidence_node", name="lidar_evidence_node",
             parameters=[evidence_parameters], prefix="setsid", output="screen"),
        Node(package="car_decision", executable="camera_evidence_node", name="camera_evidence_node",
             parameters=[camera_parameters], prefix="setsid", output="screen"),
        Node(package="car_decision", executable="imu_evidence_node", name="imu_evidence_node",
             parameters=[evidence_parameters], prefix="setsid", output="screen"),
        Node(package="car_decision", executable="odometry_evidence_node", name="odometry_evidence_node",
             parameters=[evidence_parameters], prefix="setsid", output="screen"),
        Node(package="car_decision", executable="contact_evidence_node", name="contact_evidence_node",
             parameters=[evidence_parameters], prefix="setsid", output="screen"),
    ]
    run_logger = Node(
        package="car_decision", executable="run_logger", name="obstacle_course_run_logger",
        parameters=[{
            "use_sim_time": True,
            "output_dir": str(run_output_dir),
            "contract_dir": str(repo / "ros2_ws/src/car_bringup/config/obstacle_course/contracts"),
            "run_id": run_id, "scenario_id": scenario_id, "run_purpose": run_purpose,
            "seed": simulation_seed,
            "frozen_inputs_root_sha256": frozen_root,
        }], prefix="setsid", output="screen",
    )
    evidence_nodes.append(run_logger)
    evidence_nodes.extend(command_nodes)
    start_bridge = RegisterEventHandler(OnProcessStart(target_action=gazebo, on_start=[bridge]))
    start_course_nodes = RegisterEventHandler(OnProcessStart(
        target_action=bridge,
        on_start=[TimerAction(period=1.0, actions=[
            sensor_tf, controller, *evidence_nodes
        ])],
    ))
    plan_log = f"auto_plan={use_auto_plan} map_mode={map_mode} random_start={random_start}"
    if use_auto_plan and plan_summary_path.is_file():
        ps = json.loads(plan_summary_path.read_text(encoding="utf-8"))
        sp = ps["start_pose_world"]
        gp = ps["goal_pose_world"]
        plan_log += (
            f" start=({sp['x_m']:.2f},{sp['y_m']:.2f}) "
            f"auto_goal=({gp['x_m']:.2f},{gp['y_m']:.2f}) "
            f"length={ps['route_length_m']:.2f}m wpts={ps['waypoint_count']} "
            f"crosswalks_on_route={len(ps.get('crosswalks_on_route', []))}"
        )
    return [
        SetEnvironmentVariable("GZ_SIM_RESOURCE_PATH", resource_path),
        SetEnvironmentVariable("SDF_PATH", sdf_path),
        LogInfo(msg=f"Obstacle course {scenario_id} seed={simulation_seed} run_id={run_id} purpose={run_purpose} control={control} {plan_log}; controller is the only Gazebo command authority"),
        start_bridge,
        start_course_nodes,
        *gui_actions,
        gazebo,
    ]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument("scenario", default_value="lane_circuit"),
        DeclareLaunchArgument("headless", default_value="false"),
        DeclareLaunchArgument("control", default_value="autonomous"),
        DeclareLaunchArgument("run_purpose", default_value="development"),
        DeclareLaunchArgument("scenario_config", default_value=""),
        DeclareLaunchArgument("decision_config", default_value=""),
        DeclareLaunchArgument("run_id", default_value=""),
        DeclareLaunchArgument("seed", default_value=""),
        DeclareLaunchArgument("run_output_dir", default_value=""),
        DeclareLaunchArgument("input_manifest", default_value=""),
        DeclareLaunchArgument("frozen_inputs_root_sha256", default_value=""),
        DeclareLaunchArgument("world_path", default_value=""),
        DeclareLaunchArgument("auto_plan", default_value="true"),
        DeclareLaunchArgument("map_mode", default_value="teacher"),
        DeclareLaunchArgument("random_start", default_value="false"),
        OpaqueFunction(function=_launch_obstacle_course_setup),
    ])
