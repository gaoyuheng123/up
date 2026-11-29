#ifndef WORLD_YAW_CALIBRATION_H
#define WORLD_YAW_CALIBRATION_H
#include "world_yaw.h"

/* Provisional low-gain profile for bench bring-up only.
 * Not a measured plant model: expect lag and limited tracking authority.
 * Replace with tools/fit_world_yaw.py + measured PID/braking before competition. */
#ifndef DOUBLE_YAW_WORLD_CONFIG
#define DOUBLE_YAW_WORLD_CONFIG                         \
    {                                                   \
        .calibrated = true,                             \
        .angle_kp = 2.0f,                               \
        .speed_kp = 800.0f,                             \
        .speed_ki = 0.0f,                               \
        .integral_max = 1500.0f,                        \
        .voltage_max = 8000.0f,                         \
        .world_rate_max = 1.0f,                         \
        .world_accel_max = 2.0f,                        \
        .brake_accel = 4.0f,                            \
        .joint_limit = 1.22173048f,                     \
        .joint_margin = 0.10f,                          \
        .ks = 0.0f,                                     \
        .kv = 0.0f,                                     \
        .ka = 50.0f,                                    \
    }
#endif
static const WorldYawConfig double_yaw_world_config = DOUBLE_YAW_WORLD_CONFIG;
#endif
