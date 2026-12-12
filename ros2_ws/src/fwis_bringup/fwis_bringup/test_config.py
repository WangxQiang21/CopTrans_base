"""Parse the single public test entry point without starting ROS."""

import argparse
from dataclasses import replace
import json
import math
import os
from pathlib import Path
import sys

import yaml

from fwis_bringup.cts_cases import cargo_reference, case_poses, dock_assignment, load_cases
from fwis_bringup.experiment_log import read_config, replay_config, retest_route
from ranger_mini_gz.scenario_catalog import FACTORY_SCENE, TRANSPORT_MAPS, active_layout, single_sites
from ranger_mini_gz.scene_generator import load_scene
from ranger_mini_gz.scene_geometry import local_pose
from ranger_mini_gz.transport_task import load_transport_task
from ranger_mini_gz.v41_scene import V41_SCENARIOS


REAL_UNAVAILABLE = (
    "ERROR: real mode is reserved but not implemented.\n"
    "No hardware driver, CAN interface or motion command was started.\n"
    "Use --mode sim for current testing."
)


def cargo_footprint_parameters(size, offset):
    return dict(length_m=float(size[0]), width_m=float(size[1]),
                offset_x_m=float(offset[0]), offset_y_m=float(offset[1]))


def planner_limits(overrides, *, formation):
    """Convert the planner parameters to the native request and envelope limits."""
    vehicle = overrides.get("vehicle", {})
    motion = overrides["timing_limits"] if formation else overrides["quality"]["limits"]
    spin_speed = motion.get("yaw_rate_max" if formation else "omega_max", .4)
    spin_accel = motion.get("yaw_accel_max" if formation else "alpha_max", .45)
    spin_jerk = motion.get("yaw_jerk_max" if formation else "angular_jerk_max", 3. if formation else 1.)
    return dict(
        radius=motion.get("r_min_ackermann", .9) if formation else vehicle.get("r_min_ack", .9),
        speed=motion.get("v_max", .16), acceleration=motion.get("a_max", .22),
        jerk=motion.get("jerk_max", 2. if formation else .8),
        lateral_acceleration=motion.get("lateral_accel_max" if formation else "lateral_a_max",
                                        .6 if formation else 2.),
        spin_speed=spin_speed, spin_acceleration=spin_accel, spin_jerk=spin_jerk,
        yaw_rate=spin_speed if formation else motion.get("translation_omega_max", .4),
        yaw_acceleration=spin_accel if formation else motion.get("translation_alpha_max", .45),
        yaw_jerk=spin_jerk if formation else motion.get("translation_angular_jerk_max", 1.),
        wheelbase=vehicle.get("wheelbase", .494), track=vehicle.get("track", .364),
        wheel_speed=motion.get("wheel_speed_max", 1. if formation else 3.),
        steer_angle=motion.get("steer_angle_max", math.pi / 2),
        steer_rate=motion.get("steer_rate_max", .8),
        steer_acceleration=motion.get("steer_accel_max", 1.5),
        min_motion_duration=motion.get("min_mode_dwell_s", .30),
        prepare_time=(motion if formation else vehicle).get("mode_switch_duration", .70),
        cargo_center_speed=motion.get("cargo_center_speed", 0.),
        high_steer_angle=motion.get("high_steer_angle", math.radians(20)),
        high_steer_speed=motion.get("high_steer_speed", 0.),
    )


def positive_seconds(raw):
    try:
        value = float(raw)
    except ValueError as error:
        raise argparse.ArgumentTypeError("timeout must be a positive number of seconds") from error
    if not math.isfinite(value) or value <= 0:
        raise argparse.ArgumentTypeError("timeout must be a positive number of seconds")
    return value


def identifier(entries, name):
    if name in entries:
        return name, entries[name]
    for key, value in entries.items():
        if value == name:
            return key, value
    raise ValueError(f"unavailable backend {name!r}; choose from {', '.join(entries)}")


def parse_arguments(argv, scenarios, registry, experiments):
    defaults = registry["defaults"]
    parser = argparse.ArgumentParser(
        prog="bash test", allow_abbrev=False,
        description="Run CopTrans in Gazebo and RViz2. Multi-vehicle runs wait for RViz endpoints by default.",
        epilog="For an automatic formation run, use bash test --task multi --experiment full_route")
    parser.add_argument("--mode", choices=("sim", "real"), default="sim")
    parser.add_argument("--task", choices=("single", "multi"), default="single")
    parser.add_argument("--scenario", choices=scenarios)
    parser.add_argument("--scene-variant",
                        help="Select a named layout of the scenario for a new experiment")
    parser.add_argument("--transport-task", help="Select a task from transport_tasks.yaml")
    parser.add_argument("--planner-backend", help="Planner alias or ROS 2 backend ID")
    parser.add_argument("--method", choices=("aos", "hybrid_astar_a"),
                        help="Single vehicle only: AOS Planner (default) or Hybrid A*")
    parser.add_argument("--controller-backend", default="auto", help="auto, pid, nonlinear_feedback")
    parser.add_argument("--transport-control", type=str.lower, choices=("baseline", "sec", "sccc"),
                        help="B0 baseline, B1 SEC, or SCCC with cross-coupled feedback")
    parser.add_argument("--sccc-kv", type=float, help="SCCC velocity coupling gain, from 0 to 0.2")
    parser.add_argument("--tracker-implementation", choices=("python", "cpp"),
                        default=defaults.get("tracking_implementation", "python"))
    parser.add_argument("--architecture-profile", choices=("baseline", "optimized"),
                        default=defaults.get("architecture_profile", "baseline"))
    parser.add_argument("--speed-profile", choices=tuple(registry["speed_profiles"]),
                        default=defaults["speed_profile"])
    parser.add_argument("--without-planning-playback", action="store_true",
                        help="Omit the formation playback node in the optimized experiment")
    parser.add_argument("--multi-native-frontier", action=argparse.BooleanOptionalAction)
    parser.add_argument("--multi-convex-corridor", action=argparse.BooleanOptionalAction)
    parser.add_argument("--multi-reachable-clock", action=argparse.BooleanOptionalAction)
    parser.add_argument("--interactive", action="store_true",
                        help="Choose the formation start and goal in RViz before running the closed loop")
    parser.add_argument("--manual", "--workbench", dest="workbench", action="store_true",
                        help="Place vehicle starts and task endpoints manually in RViz")
    parser.add_argument("--case", help="Run a frozen CTS long-route case by ID")
    parser.add_argument("--assembly-fixture", type=Path, help="Run assembly to a frozen staging position and stop")
    parser.add_argument("--stage", "--v41-stage", dest="v41_stage", choices=("full", "assembly", "transport"),
                        help="Run the V4.1 two-stage task, assembly alone or transport from the mounted start")
    parser.add_argument("--dock-assignment", default="auto",
                        help="auto or one dock number per vehicle in task order, such as 1,3,2")
    parser.add_argument("--assembly-strategy", choices=("full", "lazy", "hungarian", "spatial_st"),
                        help="Choose full, static Hungarian, or on-demand dock assignment")
    parser.add_argument("--headless", action="store_true", help="No Gazebo or RViz GUI, fixed runs only")
    parser.add_argument("--formation", choices=(registry["formation"]["name"],), help="multi only")
    parser.add_argument("--experiment", choices=tuple(experiments),
                        help="Run a fixed route automatically unless --interactive is also set")
    parser.add_argument("--record", choices=("on", "off"), default="off",
                        help="Capture an extra topic bag. Compact local experiment logs are always saved.")
    parser.add_argument("--replay-hz", type=positive_seconds, default=10.,
                        help="Archive measured motion at this rate, up to 25 Hz (default 10)")
    history = parser.add_mutually_exclusive_group()
    history.add_argument("--replay", metavar="EXPERIMENT_ID", help="Re-run a local experiment with its archived settings")
    history.add_argument("--retest", metavar="EXPERIMENT_ID", help="Use archived map and selected poses with the currently selected planner and limits")
    parser.add_argument("--timeout", type=positive_seconds, help="Override the experiment wall timeout")
    parser.add_argument("--no-build", action="store_true", help="Use the existing Colcon install")
    parser.add_argument("--dry-run", action="store_true", help="Print the resolved configuration and exit")
    query = parser.add_mutually_exclusive_group()
    query.add_argument("--list-scenarios", action="store_true")
    query.add_argument("--list-backends", action="store_true")
    if any(arg.split("=", 1)[0] in ("--gui", "--rviz") for arg in argv):
        parser.error("Gazebo GUI and RViz2 GUI are always enabled; --gui and --rviz are unavailable")
    args = parser.parse_args(argv)
    if args.replay_hz > 25.:
        parser.error("--replay-hz cannot exceed the 25 Hz measured-state timer")
    if args.workbench:
        if args.case or args.experiment or args.replay or args.retest or args.v41_stage:
            parser.error("The workbench starts a new interactive route")
        args.interactive = True
    if args.mode == "real":
        parser.exit(2, REAL_UNAVAILABLE + "\n")
    try:
        args.dock_assignment = dock_assignment(args.dock_assignment)
    except ValueError as error:
        parser.error(str(error))
    if args.case and (args.task != "multi" or args.interactive or args.replay or args.retest
                      or args.experiment not in (None, "full_route")):
        parser.error("--case requires a new fixed --task multi run")
    if args.case:
        args.experiment = "full_route"
    if args.assembly_fixture:
        if (args.task != "multi" or args.case or args.interactive or args.replay or args.retest or args.dock_assignment
                or args.experiment not in (None, "full_route")):
            parser.error("--assembly-fixture requires a new fixed multi run with automatic dock assignment")
        args.experiment = "full_route"
    if args.assembly_strategy == "hungarian" and args.dock_assignment:
        parser.error("Hungarian assignment requires automatic dock assignment")
    if args.replay and args.scene_variant is not None:
        parser.error("--replay uses the recorded scene layout; --scene-variant is only for new runs")
    if args.transport_task and (args.task != "multi" or args.case or args.replay or args.retest
                                or getattr(args, "assembly_fixture", None)):
        parser.error("--transport-task requires a new multi-vehicle experiment")
    if args.retest and (args.interactive or args.experiment is not None or any(
            arg.split("=", 1)[0] in ("--scenario", "--scene-variant") for arg in argv)):
        parser.error("--retest already specifies the map and both selected poses")
    if args.scenario in V41_SCENARIOS or args.transport_task in V41_SCENARIOS:
        if not args.workbench and (args.interactive or args.experiment not in (None, "full_route")):
            parser.error("V4.1 experiments use the frozen start and goal")
        args.experiment = "full_route"
    if args.experiment is None:
        if args.task == "multi" and not (args.replay or args.retest):
            args.interactive = True
        args.experiment = defaults["experiment"]
    if args.task == "single" and args.formation:
        parser.error("--formation applies only to --task multi")
    if args.without_planning_playback and (
            args.task != "multi" or args.architecture_profile != "optimized"):
        parser.error("--without-planning-playback requires multi and --architecture-profile optimized")
    if args.task != "multi" and any(flag is not None for flag in (
            args.multi_native_frontier, args.multi_convex_corridor, args.multi_reachable_clock)):
        parser.error("multi planner options require --task multi")
    if args.interactive and ((args.task != "multi" and not args.workbench) or args.architecture_profile != "optimized"
                             or args.without_planning_playback):
        parser.error("Interactive runs require multi, the optimized architecture and planning playback. "
                     "For an automatic run, specify --experiment full_route without --interactive.")
    if args.interactive and args.headless:
        parser.error("--headless requires a fixed experiment or CTS case")
    if args.method and (args.task != "single" or args.replay):
        parser.error("--method selects the planner for a new single-vehicle run or --retest")
    planners = registry["planners"][args.task]
    if args.task == "single" and not args.replay:
        # Old replay configs resolve their archived ROS backend separately.
        planners = {"hybrid_joint": planners["hybrid_joint"]}
    planner_default = defaults["planners"][args.task]
    if args.architecture_profile == "baseline":
        planner_default = defaults.get("baseline_planners", {}).get(args.task, planner_default)
    try:
        alias, backend = identifier(planners, args.planner_backend or planner_default)
        controller, algorithm = identifier(
            registry["controllers"], defaults["controller"] if args.controller_backend == "auto"
            else args.controller_backend)
    except ValueError as error:
        parser.error(f"task={args.task}: {error}")
    if not args.replay and args.transport_control in ("sec", "sccc") and (
            args.task != "multi" or alias != "hybrid_joint" or algorithm != "nonlinear"):
        parser.error("SEC and SCCC require native nonlinear formation transport in simulation")
    if args.sccc_kv is not None and (args.transport_control != "sccc" or not 0. <= args.sccc_kv <= .2):
        parser.error("--sccc-kv requires --transport-control sccc and a gain in [0, 0.2]")
    if alias == "hybrid_joint" and (args.tracker_implementation != "cpp" or args.without_planning_playback
                                   or any(flag is not None for flag in (
                                       args.multi_native_frontier, args.multi_convex_corridor,
                                       args.multi_reachable_clock))):
        parser.error("hybrid_joint uses the native tracker and its own joint solver configuration")
    if args.workbench and (alias != planner_default or alias != "hybrid_joint"):
        parser.error("The workbench uses the current default C++ joint planner")
    if args.workbench and (controller != defaults["controller"] or args.speed_profile != defaults["speed_profile"]):
        parser.error("The workbench uses the current default controller and speed profile")
    return args, alias, backend, controller, algorithm


def resolve(argv, config_directory, scenario_directory, output, *, include_qualification=False):
    registry = read_config(config_directory / "test_defaults.yaml")
    experiments = read_config(config_directory / "experiments.yaml")
    singles = single_sites(scenario_directory)
    scenarios = (*singles, *TRANSPORT_MAPS)
    if not scenarios:
        raise ValueError("the scene registry contains no scenario files")
    args, alias, backend, controller, algorithm = parse_arguments(argv, scenarios, registry, experiments)
    if args.list_scenarios:
        print("\n".join(scenarios))
        return
    if args.list_backends:
        for task, planners in registry["planners"].items():
            print(f"{task} planners")
            if task == "single":
                print("  aos -> AOS Planner (default)")
                print("  hybrid_astar_a -> Hybrid A*")
                continue
            for name, backend_id in planners.items():
                print(f"  {name} -> {backend_id}")
        print("controllers (both tasks)")
        print(f'  auto -> {registry["defaults"]["controller"]}')
        for name in registry["controllers"]:
            print(f"  {name}")
        return

    if args.replay:
        root = Path(os.environ["COPTRANS_RUN_ROOT"])
        try:
            config = replay_config(root, args.replay)
        except (OSError, ValueError) as error:
            raise SystemExit(f"Replay: {error}") from None
        name, variant = config["scenario"], config.get("scene_variant", "default")
        if not active_layout(name, variant, config["task"], scenario_directory):
            raise SystemExit(f"Historical map {name!r}/{variant} is no longer available for simulator runs")
        config["no_build"] = args.no_build
        legacy_control = config.get("transport_control")
        if legacy_control in ("sync", "sync_ccc"):
            config["transport_control"] = {"sync": "sec", "sync_ccc": "sccc"}[legacy_control]
        if args.transport_control is not None:
            if args.transport_control != "baseline" and (
                    config["task"] != "multi" or config["planner_backend"] != "formation_hybrid_joint_cpp"
                    or config["controller_algorithm"] != "nonlinear"):
                raise SystemExit("SEC and SCCC require an archived native nonlinear formation experiment")
            config["transport_control"] = args.transport_control
            config["sccc_kv"] = args.sccc_kv or 0.
        if args.assembly_strategy is not None:
            if not config.get("assembly"):
                raise SystemExit("--assembly-strategy requires a CTS assembly layout")
            config["assembly_strategy"] = args.assembly_strategy
        if args.headless and config.get("interactive"):
            raise SystemExit("An interactive replay requires Gazebo and RViz")
        config.update(gazebo_gui=not args.headless, rviz_gui=not args.headless)
        if args.timeout is not None:
            config["timeout_s"] = args.timeout
        write_config(output, config, args.dry_run)
        return

    route = {}
    if args.retest:
        try:
            route = retest_route(Path(os.environ["COPTRANS_RUN_ROOT"]), args.retest)
        except (OSError, ValueError, KeyError) as error:
            raise SystemExit(f"Historical route: {error}") from None
        args.scenario, args.scene_variant, args.experiment = route["scenario"], route["scene_variant"], "full_route"
    selected_case = None
    if args.case:
        cases = load_cases(config_directory)
        if args.case not in cases:
            raise SystemExit(f"Unknown CTS case {args.case!r}; choose from {', '.join(cases)}")
        selected_case = cases[args.case]
        if (args.scenario not in (None, selected_case["scenario"]) or
                args.scene_variant not in (None, "auto", selected_case["scene_variant"])):
            raise SystemExit("A CTS case requires its frozen map")
        args.scenario, args.scene_variant = selected_case["scenario"], selected_case["scene_variant"]
    if args.assembly_fixture:
        staging = read_config(args.assembly_fixture)
        if (staging["scenario"] not in scenarios
                or args.scenario not in (None, staging["scenario"])
                or args.scene_variant not in (None, "auto", staging["scene_variant"])):
            raise SystemExit("An assembly fixture requires its recorded map")
        poses = [staging["reference"], *staging["vehicle_starts"]]
        if len(poses) < 3 or any(len(pose) != 3 or not all(map(math.isfinite, pose)) for pose in poses):
            raise SystemExit("An assembly fixture requires one cargo reference and finite vehicle poses")
        args.scenario, args.scene_variant = staging["scenario"], staging["scene_variant"]
        route = dict(assembly_only=True, cts_case=staging["case"], required_map_sha256=staging["map_sha256"],
                     assembly_starts=staging["vehicle_starts"], start=staging["reference"],
                     goal=staging["reference"], waypoints=[])
    simulation = scenario_directory.parent
    paths = (simulation, simulation.parent / "fwis_common", simulation.parent / "fwis_backends")
    transport = None
    if args.task == "multi":
        args.scenario = args.scenario or (args.transport_task if args.transport_task in V41_SCENARIOS
                                          else FACTORY_SCENE)
        if args.scenario not in TRANSPORT_MAPS:
            raise SystemExit(f"{args.scenario} 只允许单车测试。")
        default_task = args.scenario if args.scenario in V41_SCENARIOS else "cts_wedge"
        if args.transport_task not in (None, default_task):
            raise SystemExit(f"此地图的运输任务为 {default_task}。")
        transport = load_transport_task(default_task, paths)
        if args.assembly_fixture and len(staging["vehicle_starts"]) != len(transport.vehicle_ids):
            raise SystemExit("The assembly fixture must provide one start per configured vehicle")
        if args.dock_assignment is not None and len(args.dock_assignment) != len(transport.vehicle_ids):
            raise SystemExit("Dock assignment must provide one mount per configured vehicle")
    else:
        args.scenario = args.scenario or next(iter(singles))
    scene_task = "single" if args.task == "single" else "formation"
    frozen = args.scenario in V41_SCENARIOS
    if args.v41_stage is not None and args.task != "multi":
        raise SystemExit("阶段选项适用于协同运输。")
    variant = args.scene_variant
    if variant in (None, "auto"):
        variant = transport.map_variant if transport is not None else "default"
    if not active_layout(args.scenario, variant, args.task, scenario_directory):
        raise SystemExit(f"{args.scenario}/{variant} 在当前 {args.task} 测试集中不可用。")
    resolved_scene = load_scene(args.scenario, variant, paths=paths, transport=transport)
    if transport is not None:
        transport = resolved_scene.transport_task
        if selected_case and "allow_reverse" in selected_case:
            transport = replace(transport, allow_reverse=selected_case["allow_reverse"])
    task = resolved_scene.experiments[scene_task]
    start = task["start"]
    experiment = experiments[args.experiment]
    if experiment.get("use_scene_goal"):
        goal, waypoints = task["goal"], task.get("waypoints", [])
    else:
        dx, dy, dyaw = experiment["goal_offset"]
        x, y, _ = local_pose(start, (dx, dy))
        goal, waypoints = [x, y, start[2] + dyaw], []
    if args.workbench:
        waypoints = []
    assembly = (scene_task == "formation" and alias == "hybrid_joint" and
                (args.workbench or bool(resolved_scene.assembly_starts)))
    if (args.case or args.dock_assignment) and not assembly:
        raise SystemExit("CTS cases and dock assignments require an assembly layout and the native planner")
    if args.v41_stage == "transport":
        if args.dock_assignment:
            raise SystemExit("预挂接运输使用任务配置的挂点顺序。")
        assembly = False
    if (args.assembly_strategy is not None or args.assembly_fixture) and not assembly:
        raise SystemExit("--assembly-strategy requires a CTS assembly layout")
    if selected_case:
        centers = case_poses(selected_case)
        if selected_case["suite"] == "paper_v41":
            start, goal = (centers[key] for key in ("start", "goal"))
            if not all(math.isfinite(value) for pose in (start, goal) for value in pose):
                raise SystemExit("A V4.1 paper route requires finite reference poses")
        else:
            start, goal = (cargo_reference(centers[key], transport.cargo.offset) for key in ("start", "goal"))
        parking = selected_case.get("vehicle_starts")
        if parking is not None and assembly:
            if (len(parking) != len(transport.vehicle_ids) or
                    any(len(pose) != 3 or not all(map(math.isfinite, pose)) for pose in parking)):
                raise SystemExit("Each vehicle requires one finite staging pose")
            route["assembly_starts"] = [(x, y, math.radians(heading)) for x, y, heading in parking]
        waypoints = []
    mode = registry["formation"] if scene_task == "formation" else None
    overrides = registry["profiles"][args.task]
    speed_profile = registry["speed_profiles"][args.speed_profile]
    native_speed = speed_profile.get("native", {}) if alias == "hybrid_joint" else {}
    speeds = speed_profile.get(args.task, {}) | native_speed.get(args.task, {})
    if scene_task == "single":
        quality = overrides["quality"]
        overrides = dict(overrides, quality=dict(quality, limits=quality["limits"] | speeds),
                         single_method=args.method or "aos")
    else:
        overrides = dict(overrides, timing_limits=overrides["timing_limits"] | speeds)
    if alias == "hybrid_joint":
        if mode:
            mode = dict(mode, implementation="hybrid_joint")
        cap = experiment.get("task_duration_cap_s", 300.0)
        if experiment.get("use_scene_goal") and not args.interactive:
            cap = task.get("task_duration_cap_by_speed_s", {}).get(args.speed_profile, cap)
        overrides = dict(overrides, speed_profile=args.speed_profile, solve_budget_s=8.0 if scene_task == "single" else 12.0,
                         task_duration_cap_s=positive_seconds(cap))
        if frozen:
            # The frozen planner map carries the 0.15 m Euclidean environmental margin.
            overrides.update(collision_margin=0., solve_budget_s=35., task_duration_cap_s=900.)
            if args.scenario == "f_v5_1_trunk_transport":
                # The receiver certifies the full-resolution road and payload before release.
                mode = dict(mode, lead_s=3.5)
                overrides.update(lead_s=mode["lead_s"], receiver_certificate_budget_s=2.5)
        if (assembly or args.v41_stage == "transport") and not transport.goal_heading_free:
            overrides["align_terminal_chassis"] = True
    elif args.architecture_profile == "optimized":
        if scene_task == "formation":
            overrides = dict(overrides, reuse_terminal_certificate=True,
                             background_refinement_budget_s=1.0,
                             execution_without_playback=True)
        elif backend in ("single_continuous_mode_path", "single_state_lattice"):
            overrides = dict(overrides, search={"adaptive_reverse_competition": True},
                             quality=dict(overrides["quality"], seed_proposal_wait_s=0.0))
    if scene_task == "formation" and alias != "hybrid_joint":
        features = (registry.get("optimized_multi_defaults", {})
                    if args.architecture_profile == "optimized" else {})
        flags = {"native_frontier": args.multi_native_frontier,
                 "convex_corridor": args.multi_convex_corridor,
                 "reachability_retime": args.multi_reachable_clock}
        overrides.update(features)
        overrides.update({name: value for name, value in flags.items() if value is not None})
        if overrides.get("reachability_retime"):
            overrides["continuous_a_refinement"] = False
    if args.interactive and alias != "hybrid_joint":
        overrides = dict(overrides, publish_uniform_progress=True)
    transport_control = args.transport_control or "baseline"
    if (args.transport_control is None and os.environ.get("COPTRANS_TEST_VERSION") in ("v3", "v4")
            and args.task == "multi" and alias == "hybrid_joint" and algorithm == "nonlinear"):
        transport_control = "sccc"
    config = dict(mode=args.mode, task=args.task, scene_task=scene_task, scenario=args.scenario,
                  scene_variant=variant,
                  experiment="interactive" if args.interactive else args.experiment,
                  start=start, goal=goal, waypoints=waypoints,
                  planner=alias, planner_backend=backend, controller_backend=controller,
                  controller_algorithm=algorithm, formation=mode["name"] if mode else None,
                  transport_control=transport_control, sccc_kv=args.sccc_kv or 0.,
                  coordination=mode, planner_overrides=overrides,
                  architecture_profile=args.architecture_profile,
                  speed_profile=args.speed_profile,
                  controller_limit_overrides=speed_profile.get("controller", {}) | native_speed.get("controller", {}),
                  plant_overrides=speed_profile.get("plant", {}) | native_speed.get("plant", {}),
                  tracking_implementation=args.tracker_implementation,
                  planning_playback=not args.without_planning_playback,
                  acceptance=registry["acceptance"], gazebo_gui=not args.headless, rviz_gui=not args.headless,
                  record=args.record, replay_hz=args.replay_hz,
                  timeout_s=args.timeout or float(experiment.get("wall_timeout_s", registry["defaults"]["timeout_s"])),
                  no_build=args.no_build,
                  observation_s=registry["defaults"]["observation_s"], interactive=args.interactive)
    if transport is not None:
        config["transport_task"] = transport.snapshot()
    if args.workbench:
        config["workbench"] = True
    if assembly:
        single = registry["profiles"]["single"]
        quality = single["quality"]
        single_speeds = speed_profile.get("single", {}) | native_speed.get("single", {})
        config["assembly_planner_overrides"] = dict(
            single, quality=dict(quality, limits=quality["limits"] | single_speeds),
            speed_profile=args.speed_profile, solve_budget_s=8., task_duration_cap_s=300.,
            free_dock_heading=True)
        config.update(assembly=True, dock_assignment=args.dock_assignment,
                      assembly_strategy=args.assembly_strategy or registry["defaults"].get("assembly_strategy", "full"))
        if frozen:
            config["assembly_planner_overrides"]["vehicle"] = {
                **single["vehicle"], "safety_margin": 0., "assembly_pair_margin": .15}
            config["assembly_planner_overrides"]["solve_budget_s"] = 20.
            config["assembly_planner_overrides"]["assembly_approach"] = True
        if args.v41_stage == "assembly":
            config["assembly_only"] = True
    if selected_case:
        config.update(cts_case=args.case, required_map_sha256=selected_case["map_sha256"])
        if selected_case["suite"] == "paper_v41":
            config.update(paper_suite="v41", case_name=selected_case["name"])
        if "archived_docking" in selected_case:
            config["archived_docking"] = selected_case["archived_docking"]
    config.update(route)
    if os.environ.get("COPTRANS_PAPER_BATCH") == "1":
        config["paper_batch"] = True
        if fixture := os.environ.get("COPTRANS_PAPER_FIXTURE"):
            if not args.headless or args.v41_stage != "transport" or args.case != "INDOOR_S1_E":
                parser.error("Paper control fixtures require the fixed headless three-car transport entry")
            data = json.loads(Path(fixture).read_text())
            config.update(paper_special=data, start=data["start"], goal=data["goal"], waypoints=[])
            config.pop("required_map_sha256", None)
            config["transport_task"]["goal_heading_free"] = True
            config["transport_task"]["offsets"] = data["support_offsets"]
            config["planner_overrides"].pop("align_terminal_chassis", None)
            config["planner_overrides"]["timing_limits"].update(data["limits"])
    write_config(output, config, args.dry_run)


def write_config(output, config, dry_run):
    if dry_run:
        print(yaml.safe_dump(config, sort_keys=False), end="")
    else:
        output.write_text(json.dumps(config, indent=2) + "\n")


if __name__ == "__main__":
    source = Path(__file__).resolve().parents[1]
    resolve(sys.argv[1:], source / "config", source.parent / "ranger_mini_gz" / "scenarios",
            Path(os.environ["COPTRANS_CONFIG_OUT"]))
