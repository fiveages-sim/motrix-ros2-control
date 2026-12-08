# motrix_ros2_control

English | [简体中文](README_zh.md)

In-process `ros2_control` integration for MotrixSim. Connects the MotrixSim simulation step loop directly to a host `controller_manager::ControllerManager` and ROS 2 controllers (including `ocs2_arm_controller`, `ocs2_wbc_controller`, `joint_state_broadcaster`, and hand/gripper controllers) via zero-copy `float64` joint buffers.

## Architecture

```text
MotrixSim Step Loop (Python / NumPy length-1 float64 arrays)
  ├── motrix_ros2_control.bind_motrix_joints(...) ──► JointBufferRegistry (C++ singleton)
  └── MotrixControlManager.tick(sim_time_sec)
        ├── Optional /clock publisher (RCL_ROS_TIME)
        └── controller_manager::ControllerManager (read → update → write)
              └── MotrixSystem (hardware_interface::SystemInterface)
                    └── Cached state_bindings_ / command_bindings_ ──► float64 buffers
```

Instead of bridging `/joint_states` and joint command topics over DDS, `MotrixSystem` reads states from and writes commands to process-wide registered `double*` buffers resolved once on activation.

## Components

### C++ (`libmotrix_ros2_control.so`)

- **`MotrixSystem`** (`motrix_ros2_control/MotrixSystem`, exported via `pluginlib`):
  - `hardware_interface::SystemInterface` plugin that maps `position`, `velocity`, and `effort` state/command interfaces for each joint in `info_.joints` to `JointBuffers` pointers registered in `JointBufferRegistry`.
  - Pre-resolves `BoundStateInterface` and `BoundCommandInterface` vectors once in `on_activate()` (and clears them in `on_deactivate()`), keeping `read()` and `write()` strictly lock-free and allocation-free. Call `bind_motrix_joints(...)` / `register_joint_buffers(...)` before `MotrixControlManager.setup()`.
- **`MotrixControlManager`** (`include/motrix_ros2_control/motrix_control_manager.hpp`):
  - Hosts `controller_manager::ControllerManager` + `rclcpp::executors::MultiThreadedExecutor` in-process, with an optional `/clock` publisher (`motrix_sim_clock`).
  - `activate(controllers)` loads, configures, and switches controllers while pumping `tick()` on a background thread so `use_sim_time` switches do not block, then resets `has_last_time_` before the main step loop starts.
  - Suppresses noisy `pal_statistics` interface registration warnings (`pal_statistics` logger set to `Error`).
- **`c_api.h`** (`include/motrix_ros2_control/c_api.h`):
  - Stable C ABI (`motrix_r2c_clear_joint_buffers`, `motrix_r2c_register_joint`, `motrix_r2c_cm_create`, `motrix_r2c_cm_setup`, `motrix_r2c_cm_activate`, `motrix_r2c_cm_tick`, `motrix_r2c_cm_teardown`, `motrix_r2c_cm_is_ready`, `motrix_r2c_cm_destroy`).

### Python (`motrix_ros2_control`)

- **`motrix_ros2_control.__init__`**: `ctypes` bindings over `libmotrix_ros2_control.so` (`MOTRIX_R2C_LIB` or `AMENT_PREFIX_PATH`), exposing `MotrixControlManager`, `bind_motrix_joints`, `register_joint_buffers`, and `clear_joint_buffers`.
- **`motrix_ros2_control.emit_control`** (`ros2 run motrix_ros2_control motrix_emit_control`):
  - Generates a merged `ros2_control` parameter YAML, planning URDF injection (`recompile_libraries: false`), `robot_description` URDF (`hardware:=motrix_sim`), controller activation list, and optional `arms_target_manager` parameter YAML via `robot_common_launch`.
  - Prints a single JSON object to `stdout` (`yaml_path`, `activate`, `hand_controllers`, `namespace`, `update_rate`, `robot_description_path`, `arms_target_manager_params`, `joints`, `hardware`, `mode`, `simple_position`, `main_controller`); diagnostics go to `stderr`.
- **`motrix_ros2_control.host_nodes.Ros2HostCompanions`**:
  - Spawns and tears down host companion processes (`robot_state_publisher` for `/tf`, `/tf_static`, and latched `/robot_description`, plus wall-clock `arms_target_manager_node` for VR / interactive markers).

## Supported Modes & `motrix_emit_control` Options

| Option | Default | Description |
| --- | --- | --- |
| `--robot` | *(required)* | Robot stem without `_description` (e.g. `cr5`, `fiveages_w2`) |
| `--type` | `""` | End-effector / gripper type key (e.g. `AG2F90-C`, `xhand1`, `linkerhand_o7`) |
| `--mode` | `demo` | Control topology: `demo`, `split_body`, or `full_body` (`ocs2_wbc_controller` + `full` planning scope) |
| `--info-file` | `""` | Override OCS2 `.info` basename (`info_file_name`, e.g. `fixed_base_tcp`) |
| `--namespace` | `""` | ROS 2 namespace for `controller_manager` and controllers |
| `--update-rate` | `0` | Override `update_rate` (Hz); `0` keeps YAML defaults |
| `--enable-gripper` | `true` | Include detected hand/gripper controllers (`false` strips them from config) |
| `--enable-body` | `true` | Include `body`/`head` controllers in `split_body` mode |
| `--simple-position` | `false` | Smoke-test shortcut: injects `forward_position_controller` instead of OCS2 |
| `--enable-arms-target-manager` | `true` | Emit merged parameters YAML for `arms_target_manager_node` |
| `--profile` | `""` | Optional robot profile YAML path |
| `--joints` | `""` | Comma-separated joint override (default: parsed from `<ros2_control><joint>` tags) |

## Build

Requires ROS 2 Jazzy (`hardware_interface`, `controller_manager`, `controller_manager_msgs`, `pluginlib`, `rclcpp`, `rclcpp_lifecycle`, `rosgraph_msgs`) and `robot_common_launch`:

```bash
# If using as a submodule inside arms_ros2_control:
cd ~/ros2_ws/src/arms_ros2_control
git submodule update --init hardwares/motrix_ros2_control

source /opt/ros/jazzy/setup.bash
cd ~/ros2_ws
colcon build --packages-select motrix_ros2_control
source install/setup.bash
```

If `libmotrix_ros2_control.so` is in a non-standard location, set `MOTRIX_R2C_LIB=/path/to/libmotrix_ros2_control.so`.

## Usage

### Via `fasim-motrix`

```bash
source /opt/ros/jazzy/setup.bash
source ~/ros2_ws/install/setup.bash

# Full-body humanoid example (headless)
fasim-motrix run --robot fiveages_w2 --ros2-control --env xhand1 --headless --seconds 5

# Override OCS2 .info or run without host companions
fasim-motrix run --robot fiveages_w2 --ros2-control --ros2-info-file fixed_base_tcp --ros2-no-companions

# Position-controller smoke test (no OCS2)
fasim-motrix run --robot fiveages_w2 --ros2-control --ros2-simple-position --headless --seconds 5
```

### Standalone `motrix_emit_control`

```bash
source /opt/ros/jazzy/setup.bash
source ~/ros2_ws/install/setup.bash
ros2 run motrix_ros2_control motrix_emit_control --robot fiveages_w2 --type xhand1 --mode full_body
```

### Minimal Python Host Loop

```python
from pathlib import Path
from motrix_ros2_control import MotrixControlManager, bind_motrix_joints

buffers = {}
bind_motrix_joints(["joint1", "joint2", "joint3", "joint4", "joint5", "joint6"], buffers)

mcm = MotrixControlManager()
mcm.setup(Path(robot_description_path).read_text(), yaml_path, use_sim_time=True, publish_clock=True)
mcm.activate(activate_controllers)

try:
    t = 0.0
    for _ in range(1000):
        # Write joint measurements into buffers[name]["pos_state"][0] / vel_state / eff_state
        mcm.tick(t)
        # Read commands from buffers[name]["pos_cmd"][0] / vel_cmd / eff_cmd
        t += 0.002
finally:
    mcm.teardown()
```
