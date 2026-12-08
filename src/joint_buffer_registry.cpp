#include "motrix_ros2_control/joint_buffer_registry.hpp"

namespace motrix_ros2_control {
    JointBufferRegistry &JointBufferRegistry::instance() {
        static JointBufferRegistry registry;
        return registry;
    }

    void JointBufferRegistry::clear() {
        std::lock_guard lock(mutex_);
        joints_.clear();
    }

    void JointBufferRegistry::register_joint(const std::string &name, JointBuffers buffers) {
        std::lock_guard lock(mutex_);
        joints_[name] = buffers;
    }

    std::unordered_map<std::string, JointBuffers> JointBufferRegistry::snapshot() const {
        std::lock_guard lock(mutex_);
        return joints_;
    }

    std::vector<std::string> JointBufferRegistry::joint_names() const {
        std::lock_guard lock(mutex_);
        std::vector<std::string> names;
        names.reserve(joints_.size());
        for (const auto &[name, _]: joints_) {
            names.push_back(name);
        }
        return names;
    }
} // namespace motrix_ros2_control
