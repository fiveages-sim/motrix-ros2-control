#include "motrix_ros2_control/motrix_system.hpp"

#include <string>

#include "hardware_interface/types/hardware_interface_type_values.hpp"
#include "motrix_ros2_control/joint_buffer_registry.hpp"
#include "pluginlib/class_list_macros.hpp"
#include "rclcpp/logging.hpp"

namespace motrix_ros2_control {
    hardware_interface::CallbackReturn MotrixSystem::on_init(
        const hardware_interface::HardwareComponentInterfaceParams &params) {
        if (
            SystemInterface::on_init(params) !=
            hardware_interface::CallbackReturn::SUCCESS) {
            return hardware_interface::CallbackReturn::ERROR;
        }

        state_bindings_.clear();
        command_bindings_.clear();
        RCLCPP_INFO(
            get_logger(), "MotrixSystem initialized with %zu joints", info_.joints.size());
        return hardware_interface::CallbackReturn::SUCCESS;
    }

    void MotrixSystem::resolve_bindings() {
        const auto joints = JointBufferRegistry::instance().snapshot();
        state_bindings_.clear();
        command_bindings_.clear();

        for (const auto &joint: info_.joints) {
            const auto it = joints.find(joint.name);
            if (it == joints.end()) {
                RCLCPP_WARN(
                    get_logger(),
                    "MotrixSystem: joint '%s' has no registered buffers yet (will keep URDF initial values)",
                    joint.name.c_str());
                continue;
            }
            const JointBuffers &buf = it->second;

            for (const auto &state_if: joint.state_interfaces) {
                double *ptr = nullptr;
                if (state_if.name == hardware_interface::HW_IF_POSITION) {
                    ptr = buf.pos_state;
                } else if (state_if.name == hardware_interface::HW_IF_VELOCITY) {
                    ptr = buf.vel_state;
                } else if (state_if.name == hardware_interface::HW_IF_EFFORT) {
                    ptr = buf.eff_state;
                }
                if (!ptr) {
                    continue;
                }
                const std::string key = joint.name + "/" + state_if.name;
                if (has_state(key)) {
                    state_bindings_.push_back({get_state_interface_handle(key), ptr});
                }
            }

            for (const auto &cmd_if: joint.command_interfaces) {
                double *ptr = nullptr;
                if (cmd_if.name == hardware_interface::HW_IF_POSITION) {
                    ptr = buf.pos_cmd;
                } else if (cmd_if.name == hardware_interface::HW_IF_VELOCITY) {
                    ptr = buf.vel_cmd;
                } else if (cmd_if.name == hardware_interface::HW_IF_EFFORT) {
                    ptr = buf.eff_cmd;
                }
                if (!ptr) {
                    continue;
                }
                const std::string key = joint.name + "/" + cmd_if.name;
                if (has_command(key)) {
                    command_bindings_.push_back({get_command_interface_handle(key), ptr});
                }
            }
        }
    }

    hardware_interface::CallbackReturn MotrixSystem::on_activate(
        const rclcpp_lifecycle::State & /*previous_state*/) {
        resolve_bindings();
        return hardware_interface::CallbackReturn::SUCCESS;
    }

    hardware_interface::CallbackReturn MotrixSystem::on_deactivate(
        const rclcpp_lifecycle::State & /*previous_state*/) {
        state_bindings_.clear();
        command_bindings_.clear();
        return hardware_interface::CallbackReturn::SUCCESS;
    }

    hardware_interface::return_type MotrixSystem::read(
        const rclcpp::Time & /*time*/, const rclcpp::Duration & /*period*/) {
        for (const auto &binding: state_bindings_) {
            set_state(binding.handle, *binding.buffer, true);
        }
        return hardware_interface::return_type::OK;
    }

    hardware_interface::return_type MotrixSystem::write(
        const rclcpp::Time & /*time*/, const rclcpp::Duration & /*period*/) {
        for (const auto &binding: command_bindings_) {
            double val = 0.0;
            if (get_command(binding.handle, val, true)) {
                *binding.buffer = val;
            }
        }
        return hardware_interface::return_type::OK;
    }
} // namespace motrix_ros2_control

PLUGINLIB_EXPORT_CLASS(motrix_ros2_control::MotrixSystem, hardware_interface::SystemInterface)
