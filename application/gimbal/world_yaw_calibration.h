#ifndef WORLD_YAW_CALIBRATION_H
#define WORLD_YAW_CALIBRATION_H
#include "world_yaw.h"
#include "world_pitch.h"

/* Bring-up profile aligned with QDU-Robomaster/Gimbal defaults:
 * j_yaw / yaw_k start at 0; tracking relies on IMU cascade PID first.
 * Raise j_yaw (inertia) and tune yaw_k (damping) after the rate loop is stable. */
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
        .j_yaw = 0.0f,                                  \
        .yaw_k = 0.0f,                                  \
    }
#endif
static const WorldYawConfig double_yaw_world_config = DOUBLE_YAW_WORLD_CONFIG;

/* Pitch outer loop: Quaternion-EKF feedback + MPC pitch/rate/accel.
 * j_pitch starts at 0 (same bring-up policy as j_yaw).
 * angle_kp: 下行 SIGN 补偿期间先降到 3.0，减轻过冲点头。 */
#ifndef DOUBLE_YAW_WORLD_PITCH_CONFIG
#define DOUBLE_YAW_WORLD_PITCH_CONFIG                   \
    {                                                   \
        .calibrated = true,                             \
        .angle_kp = 3.0f,                               \
        .world_rate_max = 4.0f,                         \
        .world_accel_max = 12.0f,                       \
        .joint_limit = 0.492f,                          \
        .joint_margin = 0.080f,                         \
        .j_pitch = 0.0f,                                \
    }
#endif
static const WorldPitchConfig double_yaw_world_pitch_config = DOUBLE_YAW_WORLD_PITCH_CONFIG;
#endif
