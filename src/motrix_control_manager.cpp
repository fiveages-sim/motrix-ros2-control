#include "motrix_ros2_control/motrix_control_manager.hpp"

#include <chrono>
#include <cstdint>
#include <stdexcept>

#include "controller_manager_msgs/srv/switch_controller.hpp"
#include "motrix_ros2_control/joint_buffer_registry.hpp"

namespace motrix_ros2_control {
    namespace {
        rclcpp::NodeOptions make_cm_options(const std::string &yaml_path, bool use_sim_time) {
            auto options = controller_manager::get_cm_node_options();
            options.arguments({"--ros-args", "--params-file", yaml_path});
            if (use_sim_time) {
                options.append_parameter_override("use_sim_time", true);
            }
            // Avoid accidental remapping collisions when multiple CMs exist.
            options.automatically_declare_parameters_from_overrides(true);
            return options;
        }
    } // namespace

    MotrixControlManager::MotrixControlManager() = default;

    MotrixControlManager::~MotrixControlManager() {
        teardown();
    }

    void MotrixControlManager::setup(
        const std::string &urdf_xml, const std::string &controller_yaml_path,
        const std::string &node_namespace, bool use_sim_time, bool publish_clock) {
        if (ready_.load()) {
            throw std::runtime_error("MotrixControlManager already set up; call teardown() first");
        }
        if (urdf_xml.empty()) {
            throw std::runtime_error("MotrixControlManager.setup: urdf_xml is empty");
        }
        if (controller_yaml_path.empty()) {
            throw std::runtime_error("MotrixControlManager.setup: controller_yaml_path is empty");
        }

        use_sim_time_ = use_sim_time;
        publish_clock_ = publish_clock;

        if (!rclcpp::ok()) {
            rclcpp::init(0, nullptr);
        }
        rclcpp::get_logger("pal_statistics").set_level(rclcpp::Logger::Level::Error);

        auto options = make_cm_options(controller_yaml_path, use_sim_time_);
        executor_ = std::make_shared<rclcpp::executors::MultiThreadedExecutor>();
        cm_ = std::make_shared<controller_manager::ControllerManager>(
            executor_, urdf_xml, /*activate_all_hw_components=*/true, "controller_manager",
            node_namespace, options);
        executor_->add_node(cm_);

        if (publish_clock_) {
            rclcpp::NodeOptions clock_opts;
            if (use_sim_time_) {
                clock_opts.append_parameter_override("use_sim_time", false);
            }
            clock_node_ = std::make_shared<rclcpp::Node>("motrix_sim_clock", node_namespace, clock_opts);
            clock_pub_ = clock_node_->create_publisher<rosgraph_msgs::msg::Clock>(
                "/clock", rclcpp::ClockQoS());
            executor_->add_node(clock_node_);
        }

        spinning_ = true;
        spin_thread_ = std::thread(&MotrixControlManager::spin_executor, this);

        // Give lifecycle transitions a moment to settle.
        for (int i = 0; i < 50 && !cm_->is_resource_manager_initialized(); ++i) {
            std::this_thread::sleep_for(std::chrono::milliseconds(20));
        }
        if (!cm_->is_resource_manager_initialized()) {
            teardown();
            throw std::runtime_error("MotrixControlManager: ResourceManager failed to initialize");
        }

        has_last_time_ = false;
        ready_ = true;
        RCLCPP_INFO(cm_->get_logger(), "MotrixControlManager ready (ns=%s)", node_namespace.c_str());
    }

    void MotrixControlManager::activate(const std::vector<std::string> &controllers) {
        if (!ready_.load() || !cm_) {
            throw std::runtime_error("MotrixControlManager.activate: not set up");
        }
        for (const auto &name: controllers) {
            if (!cm_->load_controller(name)) {
                throw std::runtime_error("load_controller failed: " + name);
            }
            if (cm_->configure_controller(name) != controller_interface::return_type::OK) {
                throw std::runtime_error("configure_controller failed: " + name);
            }
        }

        // switch_controller blocks until the next update() applies the switch. With
        // use_sim_time the CM will not progress unless we publish /clock and call
        // read/update/write from another thread while waiting.
        std::atomic switching{true};
        std::thread pump([this, &switching]() {
            double t = 0.0;
            while (switching.load()) {
                try {
                    tick(t);
                } catch (...) {
                }
                t += 1e-6;
                std::this_thread::sleep_for(std::chrono::milliseconds(5));
            }
        });

        controller_interface::return_type ret = controller_interface::return_type::ERROR;
        try {
            ret = cm_->switch_controller(
                controllers, /*deactivate=*/{},
                controller_manager_msgs::srv::SwitchController::Request::STRICT,
                /*activate_asap=*/true, rclcpp::Duration::from_seconds(30.0));
        } catch (...) {
            switching = false;
            if (pump.joinable()) {
                pump.join();
            }
            throw;
        }
        switching = false;
        if (pump.joinable()) {
            pump.join();
        }
        has_last_time_ = false;
        if (ret != controller_interface::return_type::OK) {
            throw std::runtime_error("switch_controller(activate) failed");
        }
        RCLCPP_INFO(cm_->get_logger(), "Activated %zu controllers", controllers.size());
    }

    void MotrixControlManager::tick(double sim_time_sec) {
        if (!ready_.load() || !cm_) {
            throw std::runtime_error("MotrixControlManager.tick: not set up");
        }
        const int64_t nanos = static_cast<int64_t>(sim_time_sec * 1e9);
        const rclcpp::Time now(nanos, RCL_ROS_TIME);

        if (publish_clock_ && clock_pub_) {
            rosgraph_msgs::msg::Clock msg;
            msg.clock = now;
            clock_pub_->publish(msg);
        }

        rclcpp::Duration period = rclcpp::Duration::from_seconds(0.0);
        if (has_last_time_) {
            period = now - last_time_;
            if (period.nanoseconds() <= 0) {
                period = rclcpp::Duration::from_seconds(1e-3);
            }
        } else {
            period = rclcpp::Duration::from_seconds(1e-3);
            has_last_time_ = true;
        }
        last_time_ = now;

        cm_->read(now, period);
        cm_->update(now, period);
        cm_->write(now, period);
    }

    void MotrixControlManager::teardown() {
        ready_ = false;
        spinning_ = false;
        if (executor_) {
            executor_->cancel();
        }
        if (spin_thread_.joinable()) {
            spin_thread_.join();
        }
        clock_pub_.reset();
        clock_node_.reset();
        if (cm_) {
            try {
                cm_->shutdown_controllers();
            } catch (...) {
            }
        }
        cm_.reset();
        executor_.reset();
        JointBufferRegistry::instance().clear();
        has_last_time_ = false;
    }

    std::vector<std::string> MotrixControlManager::hardware_joint_names() const {
        return JointBufferRegistry::instance().joint_names();
    }

    void MotrixControlManager::spin_executor() {
        if (spinning_.load() && rclcpp::ok()) {
            executor_->spin();
        }
    }
} // namespace motrix_ros2_control
