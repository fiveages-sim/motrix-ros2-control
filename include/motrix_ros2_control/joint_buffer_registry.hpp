#pragma once

#include <mutex>
#include <string>
#include <unordered_map>
#include <vector>

namespace motrix_ros2_control {
    struct JointBuffers {
        double *pos_state{nullptr};
        double *vel_state{nullptr};
        double *eff_state{nullptr};
        double *pos_cmd{nullptr};
        double *vel_cmd{nullptr};
        double *eff_cmd{nullptr};
    };

    /// Process-wide joint buffer table shared by MotrixSystem and the Python host.
    class JointBufferRegistry {
    public:
        static JointBufferRegistry &instance();

        void clear();

        void register_joint(const std::string &name, JointBuffers buffers);

        std::unordered_map<std::string, JointBuffers> snapshot() const;

        std::vector<std::string> joint_names() const;

    private:
        JointBufferRegistry() = default;

        mutable std::mutex mutex_;
        std::unordered_map<std::string, JointBuffers> joints_;
    };
} // namespace motrix_ros2_control
