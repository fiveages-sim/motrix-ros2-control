# motrix_ros2_control

[English](README.md) | 简体中文

MotrixSim 的进程内（in-process）`ros2_control` 集成包。通过零拷贝的 `float64` 共享关节缓冲区，将 MotrixSim 仿真步进循环直接接入宿主 `controller_manager::ControllerManager` 与各类 ROS 2 控制器（包括 `ocs2_arm_controller`、`ocs2_wbc_controller`、`joint_state_broadcaster` 以及灵巧手/夹爪控制器）。

## 架构概览

```text
MotrixSim 步进循环（Python / 长度为 1 的 NumPy float64 数组）
  ├── motrix_ros2_control.bind_motrix_joints(...) ──► JointBufferRegistry（C++ 单例）
  └── MotrixControlManager.tick(sim_time_sec)
        ├── 可选 /clock 发布器（RCL_ROS_TIME）
        └── controller_manager::ControllerManager（read → update → write）
              └── MotrixSystem（hardware_interface::SystemInterface）
                    └── 缓存的 state_bindings_ / command_bindings_ ──► float64 缓冲区
```

与通过 DDS 话题桥接 `/joint_states` 和关节指令不同，`MotrixSystem` 在激活时一次性完成全进程注册 `double*` 缓冲区的句柄解析，在仿真步进中直接对指针进行读写。

## 核心组件

### C++（`libmotrix_ros2_control.so`）

- **`MotrixSystem`**（`motrix_ros2_control/MotrixSystem`，通过 `pluginlib` 导出）：
  - `hardware_interface::SystemInterface` 插件，将 `info_.joints` 中各关节的 `position`、`velocity`、`effort` 状态与指令接口映射到 `JointBufferRegistry` 注册的 `JointBuffers` 指针。
  - 在 `on_activate()` 中一次性预解析 `BoundStateInterface` 与 `BoundCommandInterface` 数组（并在 `on_deactivate()` 中清空），保证 `read()` 与 `write()` 热路径 **100% 无锁、无内存分配**。需在调用 `MotrixControlManager.setup()` 前先执行 `bind_motrix_joints(...)` / `register_joint_buffers(...)`。
- **`MotrixControlManager`**（[motrix_control_manager.hpp](include/motrix_ros2_control/motrix_control_manager.hpp)）：
  - 在进程内托管 `controller_manager::ControllerManager` 与 `rclcpp::executors::MultiThreadedExecutor`，并提供可选的 `/clock` 发布器（`motrix_sim_clock`）。
  - `activate(controllers)` 负责加载、配置并切换激活控制器；切换期间会在后台线程持续泵送 `tick()`，避免 `use_sim_time` 下阻塞等待时钟推进，激活完成后重置 `has_last_time_` 再交给主步进循环。
  - 将 `pal_statistics` 日志等级设置为 `Error`，抑制接口注册刷屏警告。
- **`c_api.h`**（[c_api.h](include/motrix_ros2_control/c_api.h)）：
  - 稳定的 C ABI（`motrix_r2c_clear_joint_buffers`、`motrix_r2c_register_joint`、`motrix_r2c_cm_create`、`motrix_r2c_cm_setup`、`motrix_r2c_cm_activate`、`motrix_r2c_cm_tick`、`motrix_r2c_cm_teardown`、`motrix_r2c_cm_is_ready`、`motrix_r2c_cm_destroy`）。

### Python（`motrix_ros2_control`）

- **`motrix_ros2_control.__init__`**：基于 `ctypes` 封装 `libmotrix_ros2_control.so`（按 `MOTRIX_R2C_LIB` 或 `AMENT_PREFIX_PATH` 查找），提供 `MotrixControlManager`、`bind_motrix_joints`、`register_joint_buffers` 与 `clear_joint_buffers`。
- **`motrix_ros2_control.emit_control`**（`ros2 run motrix_ros2_control motrix_emit_control`）：
  - 基于 `robot_common_launch` 生成合并后的 `ros2_control` 参数 YAML、注入规划 URDF（`recompile_libraries: false`）、生成 `hardware:=motrix_sim` 的 `robot_description` URDF、控制器激活列表以及可选的 `arms_target_manager` 参数 YAML。
  - 向 `stdout` 输出单行 JSON（包含 `yaml_path`、`activate`、`hand_controllers`、`namespace`、`update_rate`、`robot_description_path`、`arms_target_manager_params`、`joints`、`hardware`、`mode`、`simple_position`、`main_controller`）；诊断信息输出至 `stderr`。
- **`motrix_ros2_control.host_nodes.Ros2HostCompanions`**：
  - 负责启动与清理宿主机伴随进程：`robot_state_publisher`（发布 `/tf`、`/tf_static` 与 latched `/robot_description`）以及使用挂钟时间的 `arms_target_manager_node`（用于 VR 与交互式 Marker）。

## 支持模式与 `motrix_emit_control` 参数

| 参数 | 默认值 | 说明 |
| --- | --- | --- |
| `--robot` | *（必填）* | 不带 `_description` 后缀的机器人名称（如 `cr5`、`fiveages_w2`） |
| `--type` | `""` | 末端执行器 / 夹爪类型键（如 `AG2F90-C`、`xhand1`、`linkerhand_o7`） |
| `--mode` | `demo` | 控制拓扑：`demo`、`split_body` 或 `full_body`（`ocs2_wbc_controller` + `full` 规划范围） |
| `--info-file` | `""` | 覆盖 OCS2 `.info` 文件基名（`info_file_name`，如 `fixed_base_tcp`） |
| `--namespace` | `""` | `controller_manager` 及控制器的 ROS 2 命名空间 |
| `--update-rate` | `0` | 覆盖 `update_rate`（Hz）；`0` 表示保留 YAML 原值 |
| `--enable-gripper` | `true` | 是否激活检测到的手/夹爪控制器（`false` 时从配置中剥离） |
| `--enable-body` | `true` | 在 `split_body` 模式下是否包含 `body`/`head` 控制器 |
| `--simple-position` | `false` | 冒烟测试捷径：注入 `forward_position_controller` 替代 OCS2 |
| `--enable-arms-target-manager` | `true` | 是否为 `arms_target_manager_node` 生成合并参数 YAML |
| `--profile` | `""` | 可选的机器人 profile YAML 路径 |
| `--joints` | `""` | 逗号分隔的关节覆盖列表（默认从 `<ros2_control><joint>` 标签解析） |

## 编译

依赖 ROS 2 Jazzy（`hardware_interface`、`controller_manager`、`controller_manager_msgs`、`pluginlib`、`rclcpp`、`rclcpp_lifecycle`、`rosgraph_msgs`）及 `robot_common_launch`：

```bash
# 如果作为 arms_ros2_control 的子模块使用，先初始化子模块：
cd ~/ros2_ws/src/arms_ros2_control
git submodule update --init hardwares/motrix_ros2_control

source /opt/ros/jazzy/setup.bash
cd ~/ros2_ws
colcon build --packages-select motrix_ros2_control
source install/setup.bash
```

如果 `libmotrix_ros2_control.so` 位于非标准路径，可通过 `MOTRIX_R2C_LIB=/path/to/libmotrix_ros2_control.so` 指定。

## 使用示例

### 通过 `fasim-motrix` 启动

```bash
source /opt/ros/jazzy/setup.bash
source ~/ros2_ws/install/setup.bash

# 全身人形示例（无头模式）
fasim-motrix run --robot fiveages_w2 --ros2-control --env xhand1 --headless --seconds 5

# 指定 OCS2 .info 文件或跳过宿主机伴随节点
fasim-motrix run --robot fiveages_w2 --ros2-control --ros2-info-file fixed_base_tcp --ros2-no-companions

# 位置控制器冒烟测试（不启用 OCS2）
fasim-motrix run --robot fiveages_w2 --ros2-control --ros2-simple-position --headless --seconds 5
```

### 单独运行 `motrix_emit_control`

```bash
source /opt/ros/jazzy/setup.bash
source ~/ros2_ws/install/setup.bash
ros2 run motrix_ros2_control motrix_emit_control --robot fiveages_w2 --type xhand1 --mode full_body
```

### 最小 Python 宿主步进示例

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
        # 向 buffers[name]["pos_state"][0] / vel_state / eff_state 写入关节反馈
        mcm.tick(t)
        # 从 buffers[name]["pos_cmd"][0] / vel_cmd / eff_cmd 读取控制指令
        t += 0.002
finally:
    mcm.teardown()
```
