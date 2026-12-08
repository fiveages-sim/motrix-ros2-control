#include "motrix_ros2_control/c_api.h"

#include <algorithm>
#include <cstddef>
#include <cstdio>
#include <exception>
#include <string>
#include <vector>

#include "motrix_ros2_control/joint_buffer_registry.hpp"
#include "motrix_ros2_control/motrix_control_manager.hpp"

struct MotrixCmHandle {
    motrix_ros2_control::MotrixControlManager cm;
};

namespace {
    void set_error(char *errbuf, int errbuf_len, const std::string &msg) {
        if (errbuf == nullptr || errbuf_len <= 0) {
            return;
        }
        std::snprintf(errbuf, static_cast<size_t>(errbuf_len), "%s", msg.c_str());
    }
} // namespace

extern "C" {
void motrix_r2c_clear_joint_buffers() {
    motrix_ros2_control::JointBufferRegistry::instance().clear();
}

void motrix_r2c_register_joint(
    const char *name, double *pos_state, double *vel_state, double *eff_state, double *pos_cmd,
    double *vel_cmd, double *eff_cmd) {
    if (name == nullptr || name[0] == '\0') {
        return;
    }
    motrix_ros2_control::JointBuffers buffers;
    buffers.pos_state = pos_state;
    buffers.vel_state = vel_state;
    buffers.eff_state = eff_state;
    buffers.pos_cmd = pos_cmd;
    buffers.vel_cmd = vel_cmd;
    buffers.eff_cmd = eff_cmd;
    motrix_ros2_control::JointBufferRegistry::instance().register_joint(name, buffers);
}

MotrixCmHandle *motrix_r2c_cm_create() {
    try {
        return new MotrixCmHandle();
    } catch (...) {
        return nullptr;
    }
}

void motrix_r2c_cm_destroy(MotrixCmHandle *handle) {
    if (handle == nullptr) {
        return;
    }
    handle->cm.teardown();
    delete handle;
}

int motrix_r2c_cm_setup(
    MotrixCmHandle *handle, const char *urdf_xml, const char *controller_yaml_path,
    const char *node_namespace, int use_sim_time, int publish_clock, char *errbuf, int errbuf_len) {
    if (handle == nullptr) {
        set_error(errbuf, errbuf_len, "null handle");
        return 1;
    }
    try {
        handle->cm.setup(
            urdf_xml ? urdf_xml : "", controller_yaml_path ? controller_yaml_path : "",
            node_namespace ? node_namespace : "", use_sim_time != 0, publish_clock != 0);
        return 0;
    } catch (const std::exception &ex) {
        set_error(errbuf, errbuf_len, ex.what());
        return 2;
    }
}

int motrix_r2c_cm_activate(
    MotrixCmHandle *handle, const char *const *controllers, int n_controllers, char *errbuf,
    int errbuf_len) {
    if (handle == nullptr) {
        set_error(errbuf, errbuf_len, "null handle");
        return 1;
    }
    try {
        std::vector<std::string> names;
        if (controllers != nullptr) {
            names.reserve(static_cast<size_t>(std::max(0, n_controllers)));
            for (int i = 0; i < n_controllers; ++i) {
                if (controllers[i] != nullptr && controllers[i][0] != '\0') {
                    names.emplace_back(controllers[i]);
                }
            }
        }
        handle->cm.activate(names);
        return 0;
    } catch (const std::exception &ex) {
        set_error(errbuf, errbuf_len, ex.what());
        return 2;
    }
}

int motrix_r2c_cm_tick(
    MotrixCmHandle *handle, double sim_time_sec, char *errbuf, int errbuf_len) {
    if (handle == nullptr) {
        set_error(errbuf, errbuf_len, "null handle");
        return 1;
    }
    try {
        handle->cm.tick(sim_time_sec);
        return 0;
    } catch (const std::exception &ex) {
        set_error(errbuf, errbuf_len, ex.what());
        return 2;
    }
}

void motrix_r2c_cm_teardown(MotrixCmHandle *handle) {
    if (handle == nullptr) {
        return;
    }
    handle->cm.teardown();
}

int motrix_r2c_cm_is_ready(MotrixCmHandle *handle) {
    if (handle == nullptr) {
        return 0;
    }
    return handle->cm.is_ready() ? 1 : 0;
}
} // extern "C"
