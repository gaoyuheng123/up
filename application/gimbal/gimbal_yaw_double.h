#ifndef GIMBAL_YAW_DOUBLE_H
#define GIMBAL_YAW_DOUBLE_H

#include <stdbool.h>
#include <stdint.h>

/* 下板大 Yaw 使用 DM-J4310-2EC 驱动器原生速度模式。 */
#ifndef GIMBAL_YAW_DOUBLE_ENABLE
#define GIMBAL_YAW_DOUBLE_ENABLE 0
#endif
#ifndef BIG_YAW_OUTPUT_ENABLE
#define BIG_YAW_OUTPUT_ENABLE 1
#endif

#define BIG_YAW_CONTROL_PERIOD_MS 10U
#define BIG_YAW_CONTROL_MAX_GAP_MS 30U

#define BIG_YAW_ID 5U
#define BIG_YAW_CAN 1U
#define BIG_YAW_FEEDBACK_ID 0x000U
#define BIG_YAW_REDUCTION_RATIO 10.0f
#define BIG_YAW_DRIVER_VMAX_RAD_S 30.0f
#define BIG_YAW_DIRECTION 1
#define BIG_YAW_MECHANICAL_ZERO_XOUT_RAD (-0.0859029293f)

/* 2026-11-29 RTT 曲线（Kp5/Kd0.5）：静止 |err|p50≈1mrad 很好；动态 |err|p90≈0.9rad
 * 且符号翻转仅~8%→可略增 P 收滞后，Kd 微增抑抖。限幅未顶满（wr_max≈4.5）。 */
#define BIG_YAW_ANGLE_KP 4.5f
#define BIG_YAW_ANGLE_KD 0.55f
#define BIG_YAW_MAX_WORLD_RATE_RAD_S 10.0f
#define BIG_YAW_REFERENCE_RATE_RAD_S 8.0f
/* 软件侧发给 DM 速度环的 |set.vel| 上限；驱动器协议量程仍为 ±30 rad/s。 */
#define BIG_YAW_SPEED_MAX_RAD_S 12.0f
#define BIG_YAW_MOTOR_SIGN (CHASSIS_GIMBAL_YAW_SIGN * BIG_YAW_DIRECTION)

#define BIG_YAW_HOME_KP 4.0f
#define BIG_YAW_HOME_MAX_RATE_RAD_S 1.0f
#define BIG_YAW_HOME_TOLERANCE_RAD 0.052359878f
#define BIG_YAW_HOME_STOP_RATE_RAD_S 0.50f
#define BIG_YAW_HOME_SETTLE_MS 50U
#define BIG_YAW_HOME_TIMEOUT_MS 10000U
#define BIG_YAW_STATE_COMMAND_PERIOD_MS 100U

typedef enum {
    BIG_YAW_HOME_WAIT = 0,
    BIG_YAW_HOME_CENTER = 3,
    BIG_YAW_HOME_READY,
    BIG_YAW_HOME_ERROR
} BigYawHomeState_e;

typedef struct {
    float heading_rad;
    float relative_angle_rad;
    float platform_rate_rad_s;
    float accumulated_angle_rad;
    float target_rad;
    float reference_rad;
    float world_rate_target_rad_s;
    float motor_rate_target_rad_s;
    uint32_t last_update_ms;
    uint8_t driver_state;
    uint8_t home_state;
    uint8_t home_fault; /* 1: 回零超时，3: 回零期间 CAN 发送失败。 */
    bool initialized;
    bool configured;
    bool peer_online;
    bool peer_seen;
    bool motor_online;
    bool imu_ready;
    bool command_valid;
    bool ready;
    bool armed;
    bool timing_ok;
    bool tx_ok;
} GimbalYawDoubleDebug_t;

bool GimbalYawDoubleReadDebug(GimbalYawDoubleDebug_t *out);

#endif /* GIMBAL_YAW_DOUBLE_H */
