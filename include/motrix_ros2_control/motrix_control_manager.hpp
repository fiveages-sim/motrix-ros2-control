#pragma once

#include <atomic>
#include <memory>
#include <string>
#include <thread>
#include <vector>

#include "controller_manager/controller_manager.hpp"
#include "rclcpp/rclcpp.hpp"
#include "rosgraph_msgs/msg/clock.hpp"

namespace motrix_ros2_control {
    /// Hosts an in-process controller_manager and ticks it from the Motrix step loop.
    class MotrixControlManager {
    public:
        MotrixControlManager();

        ~MotrixControlManager();

        MotrixControlManager(const MotrixControlManager &) = delete;

        MotrixControlManager &operator=(const MotrixControlManager &) = delete;

        void setup(
            const std::string &urdf_xml, const std::string &controller_yaml_path,
            const std::string &node_namespace = "", bool use_sim_time = true,
            bool publish_clock = true);

        void activate(const std::vector<std::string> &controllers);

        /// One control cycle: optional /clock publish, then read → update → write.
        void tick(double sim_time_sec);

        void teardown();

        bool is_ready() const { return ready_.load(); }

        std::vector<std::string> hardware_joint_names() const;

    private:
        void spin_executor();

        std::shared_ptr<rclcpp::Executor> executor_;
        std::shared_ptr<controller_manager::ControllerManager> cm_;
        std::shared_ptr<rclcpp::Node> clock_node_;
        rclcpp::Publisher<rosgraph_msgs::msg::Clock>::SharedPtr clock_pub_;
        std::thread spin_thread_;
        std::atomic<bool> spinning_{false};
        std::atomic<bool> ready_{false};
        bool use_sim_time_{true};
        bool publish_clock_{true};
        bool has_last_time_{false};
        rclcpp::Time last_time_{0, 0, RCL_ROS_TIME};
    };
} // namespace motrix_ros2_control
