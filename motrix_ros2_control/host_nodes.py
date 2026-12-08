"""FaSim-aligned host companions for in-process Motrix ros2_control.

Starts / stops (as sourced ROS host processes, not Kit threads):
- ``robot_state_publisher`` (param URDF → tf / tf_static + latched ``/robot_description``)
- ``arms_target_manager`` (VR / interactive markers; wall clock)
"""

from __future__ import annotations

import os
import shlex
import signal
import subprocess
import tempfile
from dataclasses import dataclass, field
from pathlib import Path


def _ns(namespace: str) -> str:
    return (namespace or "").strip().strip("/")


def _src_pythonpath(setup_bash: Path) -> str:
    """Prefer workspace src over install so host helpers see latest edits."""
    ws_root = setup_bash.resolve().parent.parent
    for candidate in (
        ws_root / "src" / "arms_ros2_control" / "hardwares" / "motrix_ros2_control",
        ws_root / "src" / "motrix_ros2_control",
    ):
        if (candidate / "motrix_ros2_control").is_dir():
            return str(candidate)
    # Fall back to the directory that contains this package (install or editable).
    return str(Path(__file__).resolve().parents[1])


def _host_bash(setup_bash: str | Path, inner: str) -> list[str]:
    setup = Path(setup_bash).expanduser()
    py_root = _src_pythonpath(setup)
    return [
        "bash",
        "-c",
        "unset AMENT_PREFIX_PATH COLCON_PREFIX_PATH CMAKE_PREFIX_PATH PYTHONPATH; "
        "export PATH=/usr/bin:/bin; "
        f'source /opt/ros/jazzy/setup.bash && source "{setup}" && '
        f'export PYTHONPATH="{py_root}${{PYTHONPATH:+:$PYTHONPATH}}" && {inner}',
    ]


def _write_rsp_params_yaml(
    path: str,
    *,
    urdf_xml: str,
    publish_frequency: float,
    use_sim_time: bool,
) -> None:
    """Write robot_state_publisher params without PyYAML (Motrix venv may lack it)."""
    # Literal block scalar: indent every URDF line under robot_description.
    indented = "\n".join(
        ("      " + line) if line else "      " for line in urdf_xml.splitlines()
    )
    # Ensure trailing newline so the block scalar terminates cleanly.
    if not indented.endswith("\n"):
        indented += "\n"
    body = (
        "/**:\n"
        "  ros__parameters:\n"
        "    robot_description: |\n"
        f"{indented}"
        f"    publish_frequency: {float(publish_frequency)}\n"
        "    use_tf_static: true\n"
        f"    use_sim_time: {'true' if use_sim_time else 'false'}\n"
    )
    with open(path, "w", encoding="utf-8") as handle:
        handle.write(body)


def _stop_proc(proc: subprocess.Popen | None, label: str) -> None:
    if proc is None:
        return
    try:
        if proc.poll() is None:
            # Prefer process-group kill (start_new_session=True); fall back when
            # sandboxes deny killpg.
            for send in (
                lambda: os.killpg(proc.pid, signal.SIGTERM),
                proc.terminate,
                lambda: os.kill(proc.pid, signal.SIGTERM),
            ):
                try:
                    send()
                    break
                except (ProcessLookupError, PermissionError, OSError):
                    continue
            try:
                proc.wait(timeout=3.0)
            except subprocess.TimeoutExpired:
                for send in (
                    lambda: os.killpg(proc.pid, signal.SIGKILL),
                    proc.kill,
                    lambda: os.kill(proc.pid, signal.SIGKILL),
                ):
                    try:
                        send()
                        break
                    except (ProcessLookupError, PermissionError, OSError):
                        continue
                try:
                    proc.wait(timeout=2.0)
                except Exception:
                    pass
        print(f"ros2-control: stopped {label}")
    except Exception as exc:
        print(f"ros2-control: stop {label} failed: {exc}")


@dataclass
class Ros2HostCompanions:
    """Lifecycle for RSP / ATM host processes."""

    setup_bash: Path
    namespace: str = ""
    use_sim_time: bool = True
    _procs: dict[str, subprocess.Popen] = field(default_factory=dict, repr=False)
    _tmp_files: list[str] = field(default_factory=list, repr=False)

    def start_robot_state_publisher(self, urdf_xml: str) -> None:
        self.stop_robot_state_publisher()
        if not (urdf_xml or "").strip():
            raise RuntimeError("robot_state_publisher: robot_description is empty")
        ns = _ns(self.namespace)
        node_name = f"robot_state_publisher_{ns}" if ns else "robot_state_publisher"
        fd, params_path = tempfile.mkstemp(
            prefix=f"robot_state_publisher_{ns or 'global'}_", suffix=".yaml"
        )
        os.close(fd)
        _write_rsp_params_yaml(
            params_path,
            urdf_xml=urdf_xml,
            publish_frequency=100.0,
            use_sim_time=bool(self.use_sim_time),
        )
        self._tmp_files.append(params_path)

        ros_args = [
            "--ros-args",
            "-r",
            f"__node:={node_name}",
        ]
        if ns:
            ros_args.extend(["-r", f"__ns:=/{ns}"])
        ros_args.extend(
            [
                "-r",
                "/tf:=tf",
                "-r",
                "/tf_static:=tf_static",
                "-r",
                "/joint_states:=joint_states",
                "--params-file",
                shlex.quote(params_path),
                "-p",
                f"use_sim_time:={'true' if self.use_sim_time else 'false'}",
            ]
        )
        inner = "exec ros2 run robot_state_publisher robot_state_publisher " + " ".join(
            ros_args
        )
        cmd = _host_bash(self.setup_bash, inner)
        self._procs["rsp"] = subprocess.Popen(
            cmd,
            stdout=subprocess.DEVNULL,
            stderr=subprocess.DEVNULL,
            start_new_session=True,
        )
        print(
            f"ros2-control: robot_state_publisher pid={self._procs['rsp'].pid} "
            f"(ns={ns or '(global)'}, use_sim_time={self.use_sim_time})"
        )

    def stop_robot_state_publisher(self) -> None:
        _stop_proc(self._procs.pop("rsp", None), "robot_state_publisher")

    def start_arms_target_manager(self, params_path: str) -> None:
        self.stop_arms_target_manager()
        if not params_path or not os.path.isfile(params_path):
            raise RuntimeError(f"ATM params missing: {params_path!r}")
        ns = _ns(self.namespace)
        node_name = f"arms_target_manager_{ns}" if ns else "arms_target_manager"
        ros_args = ["--ros-args", "-r", f"__node:={node_name}"]
        if ns:
            ros_args.extend(
                [
                    "-r",
                    f"__ns:=/{ns}",
                    "-r",
                    "/tf:=tf",
                    "-r",
                    "/tf_static:=tf_static",
                ]
            )
        # Wall clock like FaSim: ATM must not stall waiting on /clock.
        ros_args.extend(
            [
                "--params-file",
                shlex.quote(params_path),
                "-p",
                "use_sim_time:=false",
            ]
        )
        inner = (
            "exec nice -n 10 ros2 run arms_target_manager arms_target_manager_node "
            + " ".join(ros_args)
        )
        cmd = _host_bash(self.setup_bash, inner)
        self._procs["atm"] = subprocess.Popen(
            cmd,
            stdout=subprocess.DEVNULL,
            stderr=subprocess.DEVNULL,
            start_new_session=True,
        )
        print(
            f"ros2-control: arms_target_manager pid={self._procs['atm'].pid} "
            f"(wall-clock, ns={ns or '(global)'})"
        )

    def stop_arms_target_manager(self) -> None:
        _stop_proc(self._procs.pop("atm", None), "arms_target_manager")

    def start_all(
        self,
        *,
        urdf_xml: str,
        arms_target_manager_params: str | None = None,
        enable_atm: bool = True,
    ) -> None:
        self.start_robot_state_publisher(urdf_xml)
        if enable_atm and arms_target_manager_params:
            try:
                self.start_arms_target_manager(arms_target_manager_params)
            except Exception as exc:
                print(f"ros2-control: ATM start skipped: {exc}")

    def stop_all(self) -> None:
        self.stop_arms_target_manager()
        self.stop_robot_state_publisher()
        for path in self._tmp_files:
            try:
                os.unlink(path)
            except OSError:
                pass
        self._tmp_files.clear()
