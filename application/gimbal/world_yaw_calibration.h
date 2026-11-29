#ifndef WORLD_YAW_CALIBRATION_H
#define WORLD_YAW_CALIBRATION_H
#include "world_yaw.h"
#include "world_pitch.h"
#include "robot_param.h"

/*
 * 世界系前馈增益直接吃 robot_param 里的视觉 MPC 宏：
 *   j_yaw   = DOUBLE_YAW_VISION_YAW_ACC_FF_KA   （电压单位 / (rad/s^2)）
 *   j_pitch = DOUBLE_YAW_VISION_PITCH_ACC_FF_KA （N·m / (rad/s^2)）
 * 角速度前馈在 ApplyVisionCommand 里用 DOUBLE_YAW_VISION_VEL_FF_KV 缩放后传入。
 * ka 默认 0 只接线；实车从小往大调。yaw_k 阻尼仍单独标定。
 */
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
        .j_yaw = DOUBLE_YAW_VISION_YAW_ACC_FF_KA,       \
        .yaw_k = 0.0f,                                  \
    }
#endif
static const WorldYawConfig double_yaw_world_config = DOUBLE_YAW_WORLD_CONFIG;

/* Pitch：MPC 角/速/加速 → rate_cmd + j_pitch*accel 力矩前馈；重力在灵足 MIT 里另加。 */
#ifndef DOUBLE_YAW_WORLD_PITCH_CONFIG
#define DOUBLE_YAW_WORLD_PITCH_CONFIG                   \
    {                                                   \
        .calibrated = true,                             \
        .angle_kp = 3.0f,                               \
        .world_rate_max = 4.0f,                         \
        .world_accel_max = 12.0f,                       \
        .joint_limit = 0.492f,                          \
        .joint_margin = 0.080f,                         \
        .j_pitch = DOUBLE_YAW_VISION_PITCH_ACC_FF_KA,   \
    }
#endif
static const WorldPitchConfig double_yaw_world_pitch_config = DOUBLE_YAW_WORLD_PITCH_CONFIG;
#endif
