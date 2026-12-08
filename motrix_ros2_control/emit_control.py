#!/usr/bin/env python3
"""Merge ros2_control YAML + xacro URDF for Motrix in-process ControllerManager.

Activate list mirrors FaSim ``emit_control`` / Isaac ROS2ControlLaunch demo mode:
``joint_state_broadcaster`` + ``ocs2_arm_controller`` (+ hand/gripper when enabled).

Runs under the host ROS Python (source ros2_ws first). Stdout is a single JSON
object with yaml_path, robot_description_path, and activate; diagnostics go to
stderr.
"""

from __future__ import annotations

import argparse
import copy
import json
import os
import sys
import tempfile
from xml.etree import ElementTree as ET


def _as_bool(value: str) -> bool:
    return str(value).strip().lower() in ("true", "1", "yes")


def _parse_args(argv: list[str] | None = None) -> argparse.Namespace:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--robot", required=True, help="Robot name without _description")
    parser.add_argument("--type", default="", dest="robot_type", help="ros2_control type / EE key")
    parser.add_argument("--mode", default="demo", choices=("demo", "split_body", "full_body"))
    parser.add_argument("--profile", default="", help="Optional robot profile YAML path")
    parser.add_argument(
        "--enable-gripper",
        default="true",
        choices=("true", "false", "1", "0", "yes", "no"),
    )
    parser.add_argument(
        "--enable-body",
        default="true",
        choices=("true", "false", "1", "0", "yes", "no"),
        help="Include body/head controllers in split_body mode (FaSim parity).",
    )
    parser.add_argument("--namespace", default="", help="ROS namespace for controller_manager")
    parser.add_argument(
        "--update-rate",
        type=int,
        default=0,
        help="Override controller_manager update_rate (Hz). 0 keeps YAML values.",
    )
    parser.add_argument(
        "--simple-position",
        default="false",
        choices=("true", "false", "1", "0", "yes", "no"),
        help=(
            "If true, inject/activate forward_position_controller instead of OCS2 "
            "(smoke-test shortcut). Default false = Isaac/FaSim demo activate list."
        ),
    )
    parser.add_argument(
        "--joints",
        default="",
        help="Comma-separated joints override (default: parse from ros2_control URDF).",
    )
    parser.add_argument(
        "--enable-arms-target-manager",
        default="true",
        choices=("true", "false", "1", "0", "yes", "no"),
        help="Emit merged params YAML for arms_target_manager_node (VR / marker teleop).",
    )
    parser.add_argument(
        "--info-file",
        default="",
        dest="info_file",
        help=(
            "Override the OCS2 .info basename used by the main controller "
            "(e.g. fixed_base_tcp). Empty keeps the robot description default."
        ),
    )
    return parser.parse_args(argv)


def _unwrap_ros_params(data: dict) -> dict:
    """Flatten ``/**`` / ``ros__parameters`` YAML shapes into a flat param dict."""
    if not isinstance(data, dict):
        return {}
    if "/**" in data and isinstance(data["/**"], dict):
        nested = data["/**"]
        params = nested.get("ros__parameters")
        return dict(params) if isinstance(params, dict) else dict(nested)
    if "ros__parameters" in data and isinstance(data["ros__parameters"], dict):
        return dict(data["ros__parameters"])
    for value in data.values():
        if isinstance(value, dict) and isinstance(value.get("ros__parameters"), dict):
            return dict(value["ros__parameters"])
    return dict(data)


def _write_arms_target_manager_params(param_sources: list, extras: dict) -> str:
    """Merge prepare_arms_target_manager_parameters sources + extras into one params file."""
    import yaml

    merged: dict = {}
    for src in param_sources:
        if isinstance(src, str):
            if not os.path.isfile(src):
                continue
            with open(src, encoding="utf-8") as handle:
                merged.update(_unwrap_ros_params(yaml.safe_load(handle) or {}))
        elif isinstance(src, dict):
            merged.update(src)
    merged.update(extras)
    payload = {"/**": {"ros__parameters": merged}}
    fd, path = tempfile.mkstemp(prefix="arms_target_manager_", suffix=".yaml")
    with os.fdopen(fd, "w", encoding="utf-8") as handle:
        yaml.safe_dump(payload, handle, default_flow_style=False, allow_unicode=True)
    return path


def _prepare_arms_target_manager_yaml(
    *,
    config: dict,
    mode: str,
    planning_robot_name: str,
    hand_controllers: list[str],
) -> str | None:
    """Mirror demo/split_body/full_body.launch ATM Node parameters → temp YAML path."""
    from robot_common_launch import (
        extract_info_file_name_from_config,
        get_robot_package_path,
        parse_task_info,
        prepare_arms_target_manager_parameters,
    )

    info_file_name = extract_info_file_name_from_config(config, launch_mode=mode)
    robot_pkg_path = get_robot_package_path(planning_robot_name)
    if not robot_pkg_path:
        print(
            f"[WARN] ATM: no description package for planning robot "
            f"'{planning_robot_name}'",
            file=sys.stderr,
        )
        return None

    task_file_path = os.path.join(
        robot_pkg_path, "config", "ocs2", f"{info_file_name}.info"
    )
    if not os.path.isfile(task_file_path):
        print(f"[WARN] ATM: task file missing: {task_file_path}", file=sys.stderr)
        return None
    print(f"[INFO] ATM task file: {task_file_path}", file=sys.stderr)

    marker_fixed_frame = None
    # Wall clock: ATM is a host process for VR/markers; do not gate on /clock.
    extras: dict = {"use_sim_time": False}
    if mode == "full_body":
        cm_params = (
            config.get("controller_manager", {}).get("ros__parameters", {})
            if isinstance(config.get("controller_manager"), dict)
            else {}
        )
        wbc_cfg = cm_params.get("ocs2_wbc_controller", {})
        wbc_type = wbc_cfg.get("type", "") if isinstance(wbc_cfg, dict) else ""
        wbc_available = wbc_type == "ocs2_wbc_controller/Ocs2WbcController"
        if wbc_available:
            marker_fixed_frame = "world"
            extras["control_base_frame"] = "world"
        else:
            _dual, control_base_frame, auto_marker = parse_task_info(task_file_path)
            marker_fixed_frame = auto_marker or control_base_frame
        extras["enable_movej_cartesian_markers"] = not wbc_available
        extras["enable_wbc_head_tracking_marker"] = wbc_available
        print(
            f"[INFO] ATM full_body: wbc_available={wbc_available} "
            f"marker_fixed_frame={marker_fixed_frame!r} "
            f"control_base_frame_override={extras.get('control_base_frame')!r}",
            file=sys.stderr,
        )

    arms_params = prepare_arms_target_manager_parameters(
        task_file_path=task_file_path,
        config_file_path=None,
        hand_controllers=hand_controllers or None,
        marker_fixed_frame=marker_fixed_frame,
    )
    if not arms_params:
        print(
            "[WARN] ATM: prepare_arms_target_manager_parameters returned empty",
            file=sys.stderr,
        )
        return None

    path = _write_arms_target_manager_params(arms_params, extras)
    print(f"[INFO] ATM params YAML: {path}", file=sys.stderr)
    return path


def _default_arm_joints() -> list[str]:
    return [f"joint{i}" for i in range(1, 7)]


def _joints_from_urdf(urdf_xml: str) -> list[str]:
    """Ordered unique joint names from <ros2_control><joint> blocks."""
    try:
        root = ET.fromstring(urdf_xml)
    except ET.ParseError:
        return []
    names: list[str] = []
    seen: set[str] = set()
    for rc in root.findall("ros2_control"):
        for jel in rc.findall("joint"):
            name = (jel.get("name") or "").strip()
            if not name or name in seen:
                continue
            seen.add(name)
            names.append(name)
    return names


def _inject_forward_position_controller(config: dict, joints: list[str], rate: int) -> None:
    cm = config.setdefault("controller_manager", {}).setdefault("ros__parameters", {})
    cm["forward_position_controller"] = {
        "type": "forward_command_controller/ForwardCommandController",
    }
    if rate > 0:
        cm["update_rate"] = int(rate)
    config["forward_position_controller"] = {
        "ros__parameters": {
            "joints": list(joints),
            "interface_name": "position",
        }
    }


def _apply_update_rate(config: dict, rate: int) -> None:
    rate = int(rate)
    if rate <= 0:
        return
    for key, section in config.items():
        if not isinstance(section, dict):
            continue
        params = section.get("ros__parameters")
        if isinstance(params, dict) and "update_rate" in params:
            params["update_rate"] = rate
        short = str(key).rstrip("/").split("/")[-1]
        if short == "controller_manager":
            rp = section.setdefault("ros__parameters", {})
            if isinstance(rp, dict):
                rp["update_rate"] = rate


def _deep_set_params(config: dict, controller: str, params: dict) -> None:
    section = config.setdefault(controller, {})
    ros_params = section.setdefault("ros__parameters", {})
    ros_params.update(params)


def _resolve_planning_robot_name(
    config: dict,
    controller_key: str,
    robot_name: str,
    robot_variant: str,
    robot_arms: str,
) -> str:
    from robot_common_launch.common.launch_arg_utils import (
        planning_robot_for_arm_family,
        robot_xacro_declares_arg,
    )

    planning_robot_name = robot_name
    try:
        config_robot_name = (
            config.get(controller_key, {}).get("ros__parameters", {}).get("robot_name")
        )
        if config_robot_name:
            planning_robot_name = config_robot_name
    except Exception:
        pass

    if controller_key == "ocs2_arm_controller" and not robot_xacro_declares_arg(
        robot_name, "topology"
    ):
        family_key = str(robot_arms or robot_variant or "").strip()
        variant_robot_name = planning_robot_for_arm_family(family_key)
        if variant_robot_name and variant_robot_name != planning_robot_name:
            print(
                f"[INFO] Arm family '{family_key}' selects planning robot "
                f"'{variant_robot_name}' (config requested: {planning_robot_name})",
                file=sys.stderr,
            )
            planning_robot_name = variant_robot_name
    return planning_robot_name


def emit(args: argparse.Namespace) -> dict:
    from robot_common_launch import (
        build_planning_urdf_launch_params,
        detect_controllers,
        get_ros2_control_robot_description,
        load_robot_config,
        load_robot_profile,
        resolve_control_patch,
        resolve_control_sides,
        resolve_robot_arms,
        resolve_robot_variant,
        write_temp_ros2_control_yaml,
    )
    from robot_common_launch.common.launch_arg_utils import (
        planning_robot_for_arm_family,
        robot_xacro_declares_arg,
    )

    robot_name = args.robot.strip()
    robot_type = (args.robot_type or "").strip()
    hardware = "motrix_sim"
    # Reuse isaac.yaml overlays when present (position claim tweaks).
    hardware_yaml = "isaac"
    enable_gripper = _as_bool(args.enable_gripper)
    enable_body = _as_bool(args.enable_body)
    simple_position = _as_bool(args.simple_position)
    update_rate = int(args.update_rate or 0)
    profile_path = (args.profile or "").strip()
    mode = args.mode

    launch_configurations: dict[str, str] = {
        "robot": robot_name,
        "type": robot_type,
        "hardware": hardware,
    }
    if profile_path:
        launch_configurations["robot_profile"] = profile_path

    profile = load_robot_profile(profile_path) if profile_path else {}
    control_left, control_right = resolve_control_sides(launch_configurations, profile)
    control_patch = resolve_control_patch(profile)
    robot_arms = resolve_robot_arms(launch_configurations, profile, robot_name=robot_name)
    if robot_arms and not str(launch_configurations.get("arms") or "").strip():
        launch_configurations["arms"] = robot_arms
        print(f"[INFO] Using robot xacro default arms '{robot_arms}'", file=sys.stderr)
    robot_variant = resolve_robot_variant(
        launch_configurations, profile, robot_name=robot_name
    )

    arm_family = robot_arms or robot_variant
    variant_arm_robot = planning_robot_for_arm_family(arm_family)
    if variant_arm_robot and not robot_xacro_declares_arg(robot_name, "topology"):
        control_patch = copy.deepcopy(control_patch)
        arm_params = control_patch.setdefault("ocs2_arm_controller", {}).setdefault(
            "ros__parameters", {}
        )
        arm_params["robot_name"] = variant_arm_robot

    config, _path, _meta = load_robot_config(
        robot_name,
        "ros2_control",
        robot_type,
        control_left=control_left,
        control_right=control_right,
        control_patch=control_patch,
        robot_variant=robot_variant,
        hardware=hardware_yaml,
    )
    if not config:
        raise RuntimeError(f"No ros2_control config for robot '{robot_name}'")

    info_override = str(getattr(args, "info_file", "") or "").strip()
    if info_override:
        target_ctrl = (
            "ocs2_wbc_controller" if mode == "full_body" else "ocs2_arm_controller"
        )
        section = config.get(target_ctrl)
        if not isinstance(section, dict):
            print(
                f"[WARN] --info-file given but config has no {target_ctrl!r} section",
                file=sys.stderr,
            )
        else:
            params = section.setdefault("ros__parameters", {})
            prev = params.get("info_file_name")
            params["info_file_name"] = info_override
            print(
                f"[INFO] OCS2 info override: {target_ctrl}.info_file_name "
                f"{prev!r} -> {info_override!r}",
                file=sys.stderr,
            )

    if mode in ("demo", "split_body"):
        main_controller = "ocs2_arm_controller"
        planning_scope = "arms"
    else:
        main_controller = "ocs2_wbc_controller"
        planning_scope = "full"

    # Always resolve planning robot (ATM + OCS2). OCS2 URDF inject only when not
    # using the forward_position smoke shortcut.
    planning_robot_name = _resolve_planning_robot_name(
        config,
        main_controller,
        robot_name,
        robot_variant,
        robot_arms,
    )
    if not simple_position:
        # FaSim parity: inject OCS2 planning URDF path into controller params.
        planning_urdf_params = build_planning_urdf_launch_params(
            planning_robot_name,
            launch_configurations,
            hardware,
            profile_path or None,
            planning_scope=planning_scope,
        )
        plan_path = (planning_urdf_params.get("planning_urdf_path") or "").strip()
        if planning_urdf_params.get("planning_urdf_variant") != "xacro" or not plan_path:
            raise RuntimeError(
                f"OCS2 requires xacro planning URDF for '{planning_robot_name}' "
                f"(scope={planning_scope}). path={plan_path!r}"
            )
        if not os.path.isfile(plan_path):
            raise RuntimeError(f"Planning URDF missing: {plan_path}")
        _deep_set_params(config, main_controller, planning_urdf_params)
        _deep_set_params(
            config,
            main_controller,
            {"recompile_libraries": False},
        )
        print(f"[INFO] OCS2 planning URDF: {plan_path}", file=sys.stderr)

    robot_description = get_ros2_control_robot_description(
        robot_name,
        robot_type=robot_type,
        hardware=hardware,
        launch_configurations=launch_configurations,
        robot_profile=profile_path or None,
    )
    if not isinstance(robot_description, str) or not robot_description.strip():
        raise RuntimeError(
            f"get_ros2_control_robot_description returned empty for '{robot_name}' "
            f"(type={robot_type!r}, hardware={hardware!r})"
        )
    if "motrix_ros2_control/MotrixSystem" not in robot_description:
        raise RuntimeError(
            f"robot_description missing MotrixSystem plugin "
            f"(hardware={hardware!r}). Check simulation_hardware.xacro."
        )
    print(
        f"[INFO] MotrixSystem robot_description ready ({len(robot_description)} bytes)",
        file=sys.stderr,
    )

    joints = [j.strip() for j in (args.joints or "").split(",") if j.strip()]
    if not joints:
        joints = _joints_from_urdf(robot_description) or _default_arm_joints()

    if simple_position:
        arm_joints = [j for j in joints if j.startswith("joint")] or _default_arm_joints()
        _inject_forward_position_controller(config, arm_joints, update_rate)
        activate = ["joint_state_broadcaster", "forward_position_controller"]
        print(
            "[INFO] simple-position=true → forward_position_controller "
            "(not Isaac/FaSim demo activate list)",
            file=sys.stderr,
        )
    else:
        activate = ["joint_state_broadcaster", main_controller]
        print(
            f"[INFO] Isaac/FaSim-aligned activate base: {activate} (mode={mode})",
            file=sys.stderr,
        )

    hand_controllers: list[str] = []
    if enable_gripper:
        hands = detect_controllers(
            robot_name,
            robot_type,
            ["hand", "gripper"],
            robot_description=robot_description,
            control_left=control_left,
            control_right=control_right,
            control_patch=control_patch,
            ros2_control_config=config,
        )
        hands = [c for c in hands if c.get("name") != "motion_control_handle"]
        hand_controllers = [c["name"] for c in hands]
        activate.extend(hand_controllers)
        for controller in hands:
            print(
                f"[INFO] Hand/gripper controller: {controller['name']} "
                f"({controller.get('type', '')})",
                file=sys.stderr,
            )
        if not hand_controllers:
            print(
                "[WARN] enable_gripper=true but no hand/gripper controller detected "
                f"(robot={robot_name!r}, type={robot_type!r})",
                file=sys.stderr,
            )

    if mode == "split_body" and enable_body and not simple_position:
        body = detect_controllers(
            robot_name,
            robot_type,
            ["body", "head"],
            control_left=control_left,
            control_right=control_right,
            control_patch=control_patch,
            ros2_control_config=config,
        )
        activate.extend(c["name"] for c in body)

    if not enable_gripper:
        cm_params = (
            config.get("controller_manager", {}).get("ros__parameters", {})
            if isinstance(config.get("controller_manager"), dict)
            else {}
        )
        for key in list(config.keys()):
            if key == "controller_manager":
                continue
            short = key.split("/")[-1]
            if "gripper" in short.lower() or short.endswith("_hand_controller"):
                config.pop(key, None)
                if isinstance(cm_params, dict):
                    cm_params.pop(short, None)
                print(
                    f"[INFO] Stripped controller '{short}' (enable_gripper=false)",
                    file=sys.stderr,
                )

    if update_rate > 0:
        _apply_update_rate(config, update_rate)

    unique_activate = list(dict.fromkeys(activate))

    # ATM before CM namespace rewrite (extract_info_file_name needs bare keys).
    atm_params_path = None
    if _as_bool(getattr(args, "enable_arms_target_manager", "true")):
        try:
            atm_params_path = _prepare_arms_target_manager_yaml(
                config=config,
                mode=mode,
                planning_robot_name=planning_robot_name,
                hand_controllers=hand_controllers,
            )
        except Exception as exc:
            print(f"[WARN] ATM params failed: {exc}", file=sys.stderr)

    ns = (args.namespace or "").strip().strip("/")
    if ns:
        if "controller_manager" in config:
            config[f"/{ns}/controller_manager"] = config.pop("controller_manager")
        for key in list(config.keys()):
            if key.startswith("/") or key == f"/{ns}/controller_manager":
                continue
            config[f"/{ns}/{key}"] = config.pop(key)

    yaml_path = write_temp_ros2_control_yaml(config, quiet=False)

    desc_fd, desc_path = tempfile.mkstemp(prefix="motrix_robot_description_", suffix=".urdf")
    with os.fdopen(desc_fd, "w", encoding="utf-8") as handle:
        handle.write(robot_description)
    print(
        f"[INFO] robot_description written: {desc_path} ({len(robot_description)} bytes)",
        file=sys.stderr,
    )
    print(f"[INFO] activate={unique_activate}", file=sys.stderr)

    return {
        "yaml_path": yaml_path,
        "activate": unique_activate,
        "hand_controllers": hand_controllers,
        "namespace": ns,
        "update_rate": update_rate or None,
        "robot_description_path": desc_path,
        "arms_target_manager_params": atm_params_path,
        "joints": joints,
        "hardware": hardware,
        "mode": mode,
        "simple_position": simple_position,
        "main_controller": (
            "forward_position_controller" if simple_position else main_controller
        ),
    }


def main(argv: list[str] | None = None) -> int:
    args = _parse_args(argv)
    try:
        payload = emit(args)
    except Exception as exc:
        print(f"[ERROR] motrix_emit_control failed: {exc}", file=sys.stderr)
        return 1
    print(json.dumps(payload, ensure_ascii=False))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
