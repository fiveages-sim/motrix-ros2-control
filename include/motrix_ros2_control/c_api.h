#pragma once

#ifdef __cplusplus
extern "C" {
#endif

#ifdef _WIN32
#define MOTRIX_R2C_EXPORT __declspec(dllexport)
#else
#define MOTRIX_R2C_EXPORT __attribute__((visibility("default")))
#endif

/** Opaque ControllerManager host handle. */
typedef struct MotrixCmHandle MotrixCmHandle;

MOTRIX_R2C_EXPORT void motrix_r2c_clear_joint_buffers(void);

/** Register length-1 double buffers for one joint. Null pointers are allowed. */
MOTRIX_R2C_EXPORT void motrix_r2c_register_joint(
    const char *name, double *pos_state, double *vel_state, double *eff_state, double *pos_cmd,
    double *vel_cmd, double *eff_cmd);

MOTRIX_R2C_EXPORT MotrixCmHandle *motrix_r2c_cm_create(void);

MOTRIX_R2C_EXPORT void motrix_r2c_cm_destroy(MotrixCmHandle *handle);

/** Returns 0 on success, nonzero on failure. Message in errbuf when provided. */
MOTRIX_R2C_EXPORT int motrix_r2c_cm_setup(
    MotrixCmHandle *handle, const char *urdf_xml, const char *controller_yaml_path,
    const char *node_namespace, int use_sim_time, int publish_clock, char *errbuf,
    int errbuf_len);

MOTRIX_R2C_EXPORT int motrix_r2c_cm_activate(
    MotrixCmHandle *handle, const char *const *controllers, int n_controllers, char *errbuf,
    int errbuf_len);

MOTRIX_R2C_EXPORT int motrix_r2c_cm_tick(
    MotrixCmHandle *handle, double sim_time_sec, char *errbuf, int errbuf_len);

MOTRIX_R2C_EXPORT void motrix_r2c_cm_teardown(MotrixCmHandle *handle);

MOTRIX_R2C_EXPORT int motrix_r2c_cm_is_ready(MotrixCmHandle *handle);

#ifdef __cplusplus
}
#endif
