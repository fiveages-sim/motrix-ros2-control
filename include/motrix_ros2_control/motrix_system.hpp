#pragma once

#include <vector>

#include "hardware_interface/system_interface.hpp"
#include "hardware_interface/types/hardware_interface_return_values.hpp"
#include "rclcpp/macros.hpp"
#include "rclcpp_lifecycle/state.hpp"

namespace motrix_ros2_control {
    class MotrixSystem : public hardware_interface::SystemInterface {
    public:
        RCLCPP_SHARED_PTR_DEFINITIONS(MotrixSystem)

        hardware_interface::CallbackReturn on_init(
            const hardware_interface::HardwareComponentInterfaceParams &params) override;

        hardware_interface::CallbackReturn on_activate(
            const rclcpp_lifecycle::State &previous_state) override;

        hardware_interface::CallbackReturn on_deactivate(
            const rclcpp_lifecycle::State &previous_state) override;

        hardware_interface::return_type read(
            const rclcpp::Time &time, const rclcpp::Duration &period) override;

        hardware_interface::return_type write(
            const rclcpp::Time &time, const rclcpp::Duration &period) override;

    private:
        struct BoundStateInterface {
            hardware_interface::StateInterface::SharedPtr handle;
            double *buffer{nullptr};
        };

        struct BoundCommandInterface {
            hardware_interface::CommandInterface::SharedPtr handle;
            double *buffer{nullptr};
        };

        void resolve_bindings();

        std::vector<BoundStateInterface> state_bindings_;
        std::vector<BoundCommandInterface> command_bindings_;
    };
} // namespace motrix_ros2_control
