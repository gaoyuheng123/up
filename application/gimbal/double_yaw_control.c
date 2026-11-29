/**
 * @file double_yaw_control.c
 * @brief 双Yaw上下板控制器，按 ROBOT_BOARD_ROLE 分别编译。
 *
 * 上板直连GM6020小Yaw和遥控器，从CAN2接收下板大Yaw姿态，
 * 将整机航向目标分配给大小Yaw。协议与hua_gimbal的dual_yaw_task一致。
 */

#include "double_yaw_control.h"

#include "robot_param.h"

#if (GIMBAL_TYPE == GIMBAL_DOUBLE_YAW) && (ROBOT_BOARD_ROLE == BOARD_ROLE_GIMBAL)

#include <math.h>
#include <string.h>

#include "dual_yaw_can.h"
#include "CAN_cmd_dji.h"
#include "CAN_cmd_lingzu.h"
#include "CAN_receive.h"
#include "IMU.h"
#include "cmsis_os.h"
#include "gimbal.h"
#include "motor.h"
#if PC_LINK_ENABLE
#include "pc_usb_link.h"
extern const fp32 *get_INS_quat_point(void);
#endif
#include "pid.h"
#include "remote_control.h"
#include "bsp_log.h"

#define DOUBLE_YAW_PI 3.14159265358979323846f
#define DOUBLE_YAW_ECD_TO_RAD 0.000766990394f

/* 上板诊断日志：1 Hz 打印云台各子状态，用于上车前/上车后定位“为什么不动”。
 * 只读状态、不参与控制；上线稳定后把 DOUBLE_YAW_DIAG_LOG 置 0 即可全部消失。 */
#ifndef DOUBLE_YAW_DIAG_LOG
#define DOUBLE_YAW_DIAG_LOG 1
#endif

#if DOUBLE_YAW_DIAG_LOG
/* SEGGER_RTT_printf 不支持 %f，统一放大成整数打印。 */
#define DIAG_MRAD(v) ((long)((v) * 1000.0f))
#endif

enum {
    DOUBLE_YAW_BIG_VALID = 1U << 0,
    DOUBLE_YAW_BIG_ONLINE = 1U << 1,
    DOUBLE_YAW_BIG_READY = 1U << 2,
    DOUBLE_YAW_RATE_VALID = 1U << 3,
};

typedef enum {
    DOUBLE_YAW_HOME_WAIT,
    DOUBLE_YAW_HOME_CENTER,
    DOUBLE_YAW_HOME_READY,
    DOUBLE_YAW_HOME_ERROR,
} DoubleYawHomeState_e;

#if DOUBLE_YAW_DIAG_LOG
static const char *HomeStateName(DoubleYawHomeState_e s)
{
    switch (s) {
    case DOUBLE_YAW_HOME_WAIT:   return "WAIT";
    case DOUBLE_YAW_HOME_CENTER: return "CENTER";
    case DOUBLE_YAW_HOME_READY:  return "READY";
    case DOUBLE_YAW_HOME_ERROR:  return "ERROR";
    default:                     return "?";
    }
}
#endif

typedef struct {
    uint8_t flags;
    uint8_t mode;
    uint8_t seq;
    uint32_t received_ms;
    bool seen;
} DoubleYawBoardStatus_t;

typedef struct {
    float chassis_rate;
    float relative_angle;
    uint8_t flags;
    uint8_t seq;
    uint32_t received_ms;
    bool seen;
} DoubleYawBigFeedback_t;

typedef struct {
    Motor_s motor;
    pid_type_def angle_pid;
    pid_type_def speed_pid;
    RC_ctrl_t rc;
#if PC_LINK_ENABLE
    PcUsbSnapshot pc;
#endif

    float encoder_angle;
    float motor_speed;
    float imu_yaw_angle;
    float imu_yaw_rate;

    float manual_heading;
    float axis_target;
    float small_target;
    float speed_feedforward;   /* kv * yaw_vel，叠到速度环给定 */
    float current_feedforward; /* ka * yaw_acc，叠到电流指令 */
    float output;
    bool active;
    bool was_active;
    bool was_auto_target;


    DoubleYawHomeState_e home_state;
    uint32_t home_started_ms;
    uint32_t home_settled_ms;
    bool peer_seen;
    bool peer_was_online;

    DoubleYawBoardStatus_t status;
    DoubleYawBigFeedback_t feedback;
    bool rc_online;
    bool timing_ok;
    float dt;
    uint32_t now;
    uint32_t last_update_ms;

    float big_target;
    bool command_valid;
    BoardNavigation_t navigation;
    float spin_phase_rad;
    float spin_wz_output_rad_s;
    bool spin_wave_active;
    bool spin_profile_engaged;
    float pitch_target_joint;
    float pitch_velocity_joint;
#if PC_LINK_ENABLE
    uint8_t last_visual_mode;
    float last_search_relative;
    bool search_latched;
#endif
} DoubleYawControl_t;

static DoubleYawControl_t double_yaw;

/* 返回 true 表示误差超出小Yaw软限位，多余量已分给大Yaw。 */
static bool AllocateTargets(float target_heading);

_Static_assert(DOUBLE_YAW_SMALL_ID >= 1U && DOUBLE_YAW_SMALL_ID <= 7U,
               "Double yaw GM6020 ID must be 1..7");
_Static_assert(DOUBLE_YAW_RC_CHANNEL < 5U, "Invalid double yaw RC channel");
_Static_assert(DOUBLE_YAW_PITCH_RC_CHANNEL < 5U, "Invalid Pitch RC channel");
_Static_assert(DOUBLE_YAW_PITCH_RC_MAX_RATE > 0.0f,
               "Pitch RC maximum rate must be positive");
_Static_assert(DOUBLE_YAW_REQUIRE_PEER == 0 || DOUBLE_YAW_REQUIRE_PEER == 1,
               "DOUBLE_YAW_REQUIRE_PEER must be 0 or 1");

static float WrapAngle(float value)
{
    if (!isfinite(value)) return 0.0f;
    return remainderf(value, 2.0f * DOUBLE_YAW_PI);
}

static BoardUpperState_t upper_state_snapshot;

bool GimbalReadUpperState(BoardUpperState_t *out)
{
    if (out == NULL) return false;
    uint32_t mask = __get_PRIMASK();
    __disable_irq();
    *out = upper_state_snapshot;
    __set_PRIMASK(mask);
    return out->valid;
}

static float Clamp(float value, float minimum, float maximum)
{
    if (value < minimum) return minimum;
    if (value > maximum) return maximum;
    return value;
}

static float SpinWaveTarget(float phase_rad)
{
    if (!isfinite(phase_rad)) return 0.0f;
    return Clamp(CHASSIS_SPIN_WZ_CENTER +
                 CHASSIS_SPIN_WZ_AMPLITUDE * sinf(phase_rad),
                 CHASSIS_SPIN_WZ_MIN, CHASSIS_SPIN_WZ_MAX);
}

static float UpdateSpinYawRate(bool active, float desired_non_spin,
                               float dt_s, bool force_stop)
{
    if (force_stop || !isfinite(dt_s) || dt_s <= 0.0f ||
        !isfinite(desired_non_spin)) {
        double_yaw.spin_phase_rad = -0.5f * DOUBLE_YAW_PI;
        double_yaw.spin_wz_output_rad_s = 0.0f;
        double_yaw.spin_wave_active = false;
        double_yaw.spin_profile_engaged = false;
        return 0.0f;
    }

    if (active && !double_yaw.spin_wave_active) {
        double_yaw.spin_phase_rad = -0.5f * DOUBLE_YAW_PI;
        double_yaw.spin_profile_engaged = true;
    }

    const float desired = active ? SpinWaveTarget(double_yaw.spin_phase_rad)
                                 : desired_non_spin;
    const float max_step = CHASSIS_SPIN_SLEW_RATE * dt_s;
    const float error = desired - double_yaw.spin_wz_output_rad_s;
    if (fabsf(error) <= max_step) {
        double_yaw.spin_wz_output_rad_s = desired;
        if (!active) double_yaw.spin_profile_engaged = false;
    } else {
        double_yaw.spin_wz_output_rad_s += copysignf(max_step, error);
    }

    double_yaw.spin_wave_active = active;
    if (active) {
        double_yaw.spin_phase_rad = WrapAngle(double_yaw.spin_phase_rad +
            (2.0f * DOUBLE_YAW_PI / CHASSIS_SPIN_PERIOD_S) * dt_s);
    } else if (!double_yaw.spin_profile_engaged) {
        double_yaw.spin_phase_rad = -0.5f * DOUBLE_YAW_PI;
    }
    return double_yaw.spin_wz_output_rad_s;
}

#if PC_LINK_ENABLE
/*
 * Return the attitude of the small-yaw mechanical FLU frame in the same
 * gravity/world frame used by INS.q.
 *
 * Fixed body-frame chain:
 *   BMI088 raw B -> INS solver I: R_I_B = Rz(-90 deg)
 *   small-yaw M -> BMI088 raw B: R_B_M = Rz(180 deg)
 * hence R_I_M = R_I_B * R_B_M = Rz(+90 deg).
 *
 * INS.q is q_W_I, so q_W_M = q_W_I * q_I_M, where
 * q_I_M = [sqrt(1/2), 0, 0, sqrt(1/2)].  ZYX pitch is positive
 * downwards in the FLU convention used by the MiniPC protocol.
 */
static bool ReadVisionMechanicalAttitude(float *yaw, float *pitch)
{
    if (yaw == NULL || pitch == NULL) return false;
    const fp32 *solver_q = get_INS_quat_point();
    if (solver_q == NULL) return false;

    const float c = 0.70710678118654752440f;
    const float w = c * (solver_q[0] - solver_q[3]);
    const float x = c * (solver_q[1] + solver_q[2]);
    const float y = c * (solver_q[2] - solver_q[1]);
    const float z = c * (solver_q[0] + solver_q[3]);
    const float norm2 = w * w + x * x + y * y + z * z;
    if (!isfinite(norm2) || norm2 < 0.25f || norm2 > 2.25f) return false;

    const float inv_norm = 1.0f / sqrtf(norm2);
    const float nw = w * inv_norm;
    const float nx = x * inv_norm;
    const float ny = y * inv_norm;
    const float nz = z * inv_norm;
    const float sin_pitch = Clamp(2.0f * (nw * ny - nz * nx), -1.0f, 1.0f);
    *yaw = atan2f(2.0f * (nw * nz + nx * ny),
                  1.0f - 2.0f * (ny * ny + nz * nz));
    *pitch = asinf(sin_pitch);
    return isfinite(*yaw) && isfinite(*pitch);
}
#endif

static float RemoteAxis(uint8_t channel)
{
    float value = (float)double_yaw.rc.rc.ch[channel];
    if (fabsf(value) <= DOUBLE_YAW_RC_DEADBAND) return 0.0f;
    value += value > 0.0f ? -DOUBLE_YAW_RC_DEADBAND : DOUBLE_YAW_RC_DEADBAND;
    return Clamp(value / (DOUBLE_YAW_RC_MAX - DOUBLE_YAW_RC_DEADBAND), -1.0f, 1.0f);
}



static void ReadBoardSnapshots(void)
{
    BoardControlStatus_t status;
    BigYawFeedback_t feedback;
    memset(&double_yaw.status, 0, sizeof(double_yaw.status));
    memset(&double_yaw.feedback, 0, sizeof(double_yaw.feedback));
    if (BoardLinkGetStatus(&status)) {
        double_yaw.status.flags = status.flags;
        double_yaw.status.mode = status.mode;
        double_yaw.status.seq = status.seq;
        double_yaw.status.received_ms = status.received_ms;
        double_yaw.status.seen = true;
    }
    if (BoardLinkGetBigYawFeedback(&feedback)) {
        double_yaw.feedback.chassis_rate = feedback.chassis_rate_rad_s;
        double_yaw.feedback.relative_angle = feedback.relative_angle_rad;
        double_yaw.feedback.flags = feedback.flags;
        double_yaw.feedback.seq = feedback.seq;
        double_yaw.feedback.received_ms = feedback.sample_ms;
        double_yaw.feedback.seen = true;
    }
}

static float ManualAxis(void)
{
    return RemoteAxis(DOUBLE_YAW_RC_CHANNEL);
}

static void UpdateManualPitchTarget(void)
{
    const float pitch_axis = double_yaw.rc_online ? RemoteAxis(DOUBLE_YAW_PITCH_RC_CHANNEL) : 0.0f;
    double_yaw.pitch_velocity_joint = pitch_axis * DOUBLE_YAW_PITCH_RC_MAX_RATE;
    double_yaw.pitch_target_joint = Clamp(
        double_yaw.pitch_target_joint +
            double_yaw.pitch_velocity_joint * double_yaw.dt,
        GIMBAL_LOWER_LIMIT_PITCH, GIMBAL_UPPER_LIMIT_PITCH);
    if ((double_yaw.pitch_target_joint >= GIMBAL_UPPER_LIMIT_PITCH && double_yaw.pitch_velocity_joint > 0.0f) ||
        (double_yaw.pitch_target_joint <= GIMBAL_LOWER_LIMIT_PITCH && double_yaw.pitch_velocity_joint < 0.0f)) {
        double_yaw.pitch_velocity_joint = 0.0f;
    }
}

static void ResetControl(void)
{
    double_yaw.active = false;
    double_yaw.was_active = false;
    double_yaw.command_valid = false;
    double_yaw.output = 0.0f;
    double_yaw.speed_feedforward = 0.0f;
    double_yaw.current_feedforward = 0.0f;
    double_yaw.axis_target = double_yaw.imu_yaw_angle;
    PID_clear(&double_yaw.angle_pid);
    PID_clear(&double_yaw.speed_pid);
}

/**
 * @brief          施发灵足的三条握手命令：选运控模式 / 使能 / 开主动上报
 * @note           返回值不丢弃，失败由调用方决定是否重试。
 * @retval         true 三条都发出去了
 */
void GimbalInit(void)
{
    memset(&double_yaw, 0, sizeof(double_yaw));
    const fp32 angle_pid[3] = {
        DOUBLE_YAW_ANGLE_KP, DOUBLE_YAW_ANGLE_KI, DOUBLE_YAW_ANGLE_KD};
    const fp32 speed_pid[3] = {
        DOUBLE_YAW_SPEED_KP, DOUBLE_YAW_SPEED_KI, DOUBLE_YAW_SPEED_KD};

    PID_init(&double_yaw.angle_pid, PID_POSITION, angle_pid,
             DOUBLE_YAW_SPEED_MAX, DOUBLE_YAW_ANGLE_IOUT_MAX);
    PID_init(&double_yaw.speed_pid, PID_POSITION, speed_pid,
             DOUBLE_YAW_VOLTAGE_MAX, DOUBLE_YAW_SPEED_IOUT_MAX);
    MotorInit(&double_yaw.motor, DOUBLE_YAW_SMALL_ID, DOUBLE_YAW_SMALL_CAN,
              DJI_M6020, DOUBLE_YAW_SMALL_DIRECTION, 1.0f, DJI_VOLTAGE_MODE);
    LingzuPitchInit();

    double_yaw.home_state = DOUBLE_YAW_HOME_WAIT;
    double_yaw.last_update_ms = HAL_GetTick();
}

void GimbalSetMode(void)
{
    /* 双Yaw运行条件在Reference中由回零、遥控和对板状态共同判定。 */
}

/**
 * @brief          更新云台状态量（观测器）
 * @param[in]      none
 * @retval         none
 * @note           1. 计算控制周期 dt 与链路时序健康状态；
 *                 2. 采集 MiniPC、下板大 Yaw、本地电机与 IMU 反馈；
 *                 3. 小Yaw世界角直接取上板IMU，编码器仅保留机械关节角；
 */
void GimbalObserver(void)
{
    /* 计算本次与上次调用的时间间隔，作为本周期积分/微分的时间步长 dt。 */
    const uint32_t now = HAL_GetTick();
    uint32_t elapsed = now - double_yaw.last_update_ms;
    if (elapsed == 0U) elapsed = DOUBLE_YAW_CONTROL_PERIOD_MS;   // 同一 tick 内重复调用时用额定周期兜底
    double_yaw.last_update_ms = now;
    double_yaw.now = now;
    /* 链路时序是否健康：实际间隔是否在允许的最大间隔内。 */
    double_yaw.timing_ok = elapsed <= DOUBLE_YAW_CONTROL_MAX_GAP_MS;
    /* 时间步长钳位到合理范围，防止调度抖动或断流导致 dt 异常。 */
    double_yaw.dt = Clamp((float)elapsed * 0.001f, 0.0005f,
                          DOUBLE_YAW_CONTROL_MAX_GAP_MS * 0.001f);

    /* 1. 下板大Yaw反馈；2. 本地小Yaw编码器与C板IMU。 */
#if PC_LINK_ENABLE
    PcUsbRead(&double_yaw.pc);
#endif
    ReadBoardSnapshots();            // 读取下板大 Yaw 状态与反馈

    GetMotorMeasure(&double_yaw.motor);   // 本地小 Yaw(GM6020) 反馈
    /* 编码器 ecd 换算为小 Yaw 相对中位的关节角(rad)，并按方向归算。 */
    double_yaw.encoder_angle = WrapAngle(DOUBLE_YAW_SMALL_DIRECTION *
        ((float)double_yaw.motor.fdb.ecd - DOUBLE_YAW_SMALL_MID_ECD) *
        DOUBLE_YAW_ECD_TO_RAD);
    double_yaw.motor_speed = DOUBLE_YAW_SMALL_DIRECTION * double_yaw.motor.fdb.vel;
    double_yaw.imu_yaw_angle = WrapAngle(
        DOUBLE_YAW_IMU_YAW_SIGN * GetImuAngle(AX_YAW));
    double_yaw.imu_yaw_rate = DOUBLE_YAW_IMU_YAW_SIGN * GetImuVelocity(AX_YAW);

}

#if PC_LINK_ENABLE
static bool VisionAuthorized(void)
{
#if VISION_REMOTE_INTERLOCK_ENABLE
    return double_yaw.rc_online &&
        switch_is_mid(double_yaw.rc.rc.s[RC_SW_LEFT]) &&
        double_yaw.rc.mouse.press_r != 0U;
#else
    /* 临时视觉联调：合法且未超时的MiniPC指令无需遥控器授权。 */
    return true;
#endif
}
#endif

/* S(小Yaw/枪管)系速度转B(底盘)系。
 *
 * 双Yaw串联关系：
 *   theta_SB = theta_大Yaw相对底盘 + theta_小Yaw相对大Yaw
 *
 * 遥控器平移目标按小Yaw方向解释。已知S系相对B系逆时针为正的
 * 夹角theta_SB，坐标表达转换为：
 *
 *   v_B = R(theta_SB) * v_S
 *       = [ cos -sin ] [vx_S]
 *         [ sin  cos ] [vy_S]
 *
 * wz绕两坐标系共同的Z轴，符号约定一致时无需旋转。 */
static void UpdateRemoteNavigation(void)
{
    memset(&double_yaw.navigation, 0, sizeof(double_yaw.navigation));
    if (!double_yaw.rc_online || double_yaw.motor.offline || !double_yaw.timing_ok ||
        (DOUBLE_YAW_REQUIRE_PEER &&
         (!double_yaw.feedback.seen || !double_yaw.status.seen))) {
        (void)UpdateSpinYawRate(false, 0.0f, double_yaw.dt, true);
        return;
    }

    const uint16_t right_switch = double_yaw.rc.rc.s[RC_SW_RIGHT];
    const bool keyboard = switch_is_up(double_yaw.rc.rc.s[RC_SW_LEFT]);
    const bool keyboard_blocked = keyboard && !switch_is_down(right_switch);
    double_yaw.navigation.mode = BOARD_MODE_NORMAL;
    double_yaw.navigation.valid = true;

    float vx_small = RemoteAxis(RC_CH_LEFT_VERTICAL);
    float vy_small = -RemoteAxis(RC_CH_LEFT_HORIZONTAL);
    if (keyboard_blocked) {
        vx_small = 0.0f;
        vy_small = 0.0f;
    } else if (keyboard) {
        const uint16_t keys = double_yaw.rc.key.v;
        vx_small = (float)(!!(keys & KEY_PRESSED_OFFSET_W) - !!(keys & KEY_PRESSED_OFFSET_S));
        vy_small = (float)(!!(keys & KEY_PRESSED_OFFSET_A) - !!(keys & KEY_PRESSED_OFFSET_D));
        double_yaw.navigation.wz_rad_s = CHASSIS_RC_MAX_VELOCITY *
            (float)(!!(keys & KEY_PRESSED_OFFSET_Q) - !!(keys & KEY_PRESSED_OFFSET_E));
    }
    vx_small *= DOUBLE_YAW_CHASSIS_RC_MAX_SPEED;
    vy_small *= DOUBLE_YAW_CHASSIS_RC_MAX_SPEED;
    const float length = hypotf(vx_small, vy_small);
    if (length > DOUBLE_YAW_CHASSIS_RC_MAX_SPEED) {
        vx_small *= DOUBLE_YAW_CHASSIS_RC_MAX_SPEED / length;
        vy_small *= DOUBLE_YAW_CHASSIS_RC_MAX_SPEED / length;
    }

    const float small_yaw_to_body = WrapAngle(
        double_yaw.feedback.relative_angle + double_yaw.encoder_angle);
    const float c = cosf(small_yaw_to_body);
    const float s = sinf(small_yaw_to_body);
    double_yaw.navigation.vx_m_s = c * vx_small - s * vy_small;
    double_yaw.navigation.vy_m_s = s * vx_small + c * vy_small;
    if (!keyboard && switch_is_up(right_switch)) {
        double_yaw.navigation.mode = BOARD_MODE_SPIN;
        if (!(double_yaw.feedback.flags & DOUBLE_YAW_RATE_VALID) ||
            (double_yaw.feedback.flags & BIG_YAW_RATE_DEGRADED)) {
            double_yaw.navigation.valid = false;
            (void)UpdateSpinYawRate(false, 0.0f, double_yaw.dt, true);
            return;
        }
        double_yaw.navigation.wz_rad_s = UpdateSpinYawRate(
            true, 0.0f, double_yaw.dt, false);
    } else if (!keyboard && switch_is_mid(right_switch)) {
        double_yaw.navigation.mode = BOARD_MODE_FOLLOW;
        double_yaw.navigation.wz_rad_s =
            Clamp(DOUBLE_YAW_CHASSIS_FOLLOW_KP * small_yaw_to_body,
                  -DOUBLE_YAW_CHASSIS_FOLLOW_MAX_RATE,
                  DOUBLE_YAW_CHASSIS_FOLLOW_MAX_RATE);
    }
    if (double_yaw.navigation.mode != BOARD_MODE_SPIN) {
        if (double_yaw.spin_profile_engaged || double_yaw.spin_wave_active) {
            double_yaw.navigation.wz_rad_s = UpdateSpinYawRate(
                false, double_yaw.navigation.wz_rad_s, double_yaw.dt, false);
        } else {
            double_yaw.spin_wz_output_rad_s = double_yaw.navigation.wz_rad_s;
        }
    }
}

#if PC_LINK_ENABLE
static void PublishPcPose(void)
{
    const fp32 *quaternion = get_INS_quat_point();
    if (quaternion == NULL) return;
    float vision_yaw, vision_pitch;
    if (!ReadVisionMechanicalAttitude(&vision_yaw, &vision_pitch)) return;
    SpGimbalState state = {
        .mode = VisionAuthorized() ? SP_VISION_AIM : SP_VISION_IDLE,
        /* 与上行机械FLU四元数直接解算出的ZYX欧拉角一致。 */
        .yaw = vision_yaw,
        .yaw_vel = GetImuVelocity(AX_YAW),
        .pitch = vision_pitch,
        /* v_M = Rz(-90 deg) * v_I，因此机械Pitch角速度为-solver_x。 */
        .pitch_vel = -GetImuVelocity(AX_X),
        .bullet_speed = 24.0f,
    };
    memcpy(state.q, quaternion, sizeof(state.q));
    BoardRefereeState_t referee;
    if (BoardLinkGetRefereeState(&referee) &&
        isfinite(referee.bullet_speed_m_s) && referee.bullet_speed_m_s > 0.0f)
        state.bullet_speed = referee.bullet_speed_m_s;
    PcUsbSetState(&state);
}

static bool ApplyVisionCommand(void)
{
    if (!VisionAuthorized() || !double_yaw.pc.command_valid ||
        !double_yaw.feedback.seen) return false;
    const SpVisionCommand *command = &double_yaw.pc.command;
    if (command->mode == SP_VISION_AIM || command->mode == SP_VISION_AIM_FIRE) {
        float current_vision_yaw, current_vision_pitch;
        if (!ReadVisionMechanicalAttitude(&current_vision_yaw,
                                          &current_vision_pitch)) return false;
        const float current_mechanical_yaw = double_yaw.imu_yaw_angle;
        /*
         * MiniPC的绝对Yaw基于上板INS世界零点，而大小Yaw机械闭环使用下板
         * 世界零点。只传递同帧相对误差，再叠加当前机械航向，避免两套世界
         * 零点不同导致一看到目标就按固定偏角甩开。
         */
        const float vision_yaw_error = WrapAngle(
            command->yaw - current_vision_yaw);
        const float aim_heading = WrapAngle(current_mechanical_yaw +
            DOUBLE_YAW_VISION_YAW_SIGN * vision_yaw_error);
        /* 大偏差时多余误差进大Yaw；顶限位期间清层级前馈，避免硬推。 */
        if (AllocateTargets(aim_heading)) {
            double_yaw.speed_feedforward = 0.0f;
            double_yaw.current_feedforward = 0.0f;
            double_yaw.pitch_velocity_joint = 0.0f;
            LingzuPitchSetTorqueFeedforward(GIMBAL_PITCH_MOTION_TORQUE_FF);
        } else {
            double_yaw.speed_feedforward = DOUBLE_YAW_VISION_VEL_FF_KV *
                DOUBLE_YAW_VISION_YAW_SIGN * command->yaw_vel;
            double_yaw.current_feedforward = DOUBLE_YAW_VISION_YAW_ACC_FF_KA *
                DOUBLE_YAW_VISION_YAW_SIGN * command->yaw_acc;
            double_yaw.pitch_velocity_joint = DOUBLE_YAW_VISION_PITCH_SIGN *
                command->pitch_vel;
            LingzuPitchSetTorqueFeedforward(
                GIMBAL_PITCH_MOTION_TORQUE_FF +
                DOUBLE_YAW_VISION_PITCH_ACC_FF_KA *
                    DOUBLE_YAW_VISION_PITCH_SIGN * command->pitch_acc);
        }
        const float current_joint = LingzuPitchJointPosition();
        double_yaw.pitch_target_joint = Clamp(
            current_joint - (command->pitch - current_vision_pitch),
            GIMBAL_LOWER_LIMIT_PITCH, GIMBAL_UPPER_LIMIT_PITCH);
        double_yaw.search_latched = false;
    } else if (command->mode == SP_VISION_SEARCH) {
        const bool changed = !double_yaw.search_latched ||
            double_yaw.last_visual_mode != SP_VISION_SEARCH ||
            fabsf(WrapAngle(command->big_yaw_yaw -
                            double_yaw.last_search_relative)) > 0.0087266463f;
        if (changed) {
            double_yaw.big_target = WrapAngle(
                double_yaw.feedback.relative_angle + command->big_yaw_yaw);
            double_yaw.last_search_relative = command->big_yaw_yaw;
            double_yaw.search_latched = true;
        }
        /* 搜寻帧的相对角只锁存一次；小Yaw保持当前方向，禁止重复累加。 */
        double_yaw.small_target = double_yaw.imu_yaw_angle;
        double_yaw.speed_feedforward = 0.0f;
        double_yaw.current_feedforward = 0.0f;
        double_yaw.pitch_velocity_joint = 0.0f;
        LingzuPitchSetTorqueFeedforward(GIMBAL_PITCH_MOTION_TORQUE_FF);
        double_yaw.pitch_target_joint = Clamp(-command->big_yaw_pitch,
            GIMBAL_LOWER_LIMIT_PITCH, GIMBAL_UPPER_LIMIT_PITCH);
    } else {
        return false;
    }
    double_yaw.last_visual_mode = command->mode;
    return true;
}
#endif

static void UpdateHome(void)
{
    const bool board_ok = double_yaw.status.seen;
    const bool enabled =
        (!VISION_REMOTE_INTERLOCK_ENABLE || double_yaw.rc_online) &&
        !double_yaw.motor.offline &&
        double_yaw.timing_ok &&
        (!DOUBLE_YAW_REQUIRE_PEER || board_ok);

    if (double_yaw.home_state == DOUBLE_YAW_HOME_READY ||
        double_yaw.home_state == DOUBLE_YAW_HOME_ERROR) return;
    if (!enabled) {
        double_yaw.home_state = DOUBLE_YAW_HOME_WAIT;
        double_yaw.output = 0.0f;
        PID_clear(&double_yaw.speed_pid);
        return;
    }
    if (double_yaw.home_state == DOUBLE_YAW_HOME_WAIT) {
        double_yaw.home_state = DOUBLE_YAW_HOME_CENTER;
        double_yaw.home_started_ms = double_yaw.home_settled_ms = double_yaw.now;
    }
    if ((uint32_t)(double_yaw.now - double_yaw.home_started_ms) >= DOUBLE_YAW_HOME_TIMEOUT_MS) {
        double_yaw.home_state = DOUBLE_YAW_HOME_ERROR;
        double_yaw.output = 0.0f;
        return;
    }
    if (fabsf(double_yaw.encoder_angle) > DOUBLE_YAW_HOME_TOLERANCE_RAD ||
        fabsf(double_yaw.motor_speed) > DOUBLE_YAW_HOME_STOP_SPEED) {
        double_yaw.home_settled_ms = double_yaw.now;
    } else if ((uint32_t)(double_yaw.now - double_yaw.home_settled_ms) >=
               DOUBLE_YAW_HOME_SETTLE_MS) {
        double_yaw.home_state = DOUBLE_YAW_HOME_READY;
        double_yaw.output = 0.0f;
        PID_clear(&double_yaw.speed_pid);
    }
}

static bool AllocateTargets(float target_heading)
{
    const float err = WrapAngle(target_heading - double_yaw.imu_yaw_angle);
    const float small_share = Clamp(err, -DOUBLE_YAW_SMALL_LIMIT_RAD,
                                    DOUBLE_YAW_SMALL_LIMIT_RAD);
    const float excess = err - small_share;
    double_yaw.small_target =
        WrapAngle(double_yaw.imu_yaw_angle + small_share);
    if (fabsf(excess) <= 1.0e-6f) return false;
    /* 超出小Yaw行程的世界误差由大Yaw相对角一次性承担，避免每周期重复累加。 */
    double_yaw.big_target = WrapAngle(
        double_yaw.feedback.relative_angle + excess);
    return true;
}

static void UpdateBigYawTarget(bool hold_search_target)
{
    float target_rate = 0.0f;
    if (hold_search_target) {
        /* SEARCH锁存扫描角时不回中，但仍要在小陀螺下按实际底盘转速反转。 */
        if (double_yaw.navigation.mode != BOARD_MODE_SPIN) return;
        target_rate = -double_yaw.feedback.chassis_rate;
    } else {
        target_rate = Clamp(
            DOUBLE_YAW_BIG_RECENTER_KP * double_yaw.encoder_angle,
            -DOUBLE_YAW_BIG_RECENTER_MAX_RATE,
            DOUBLE_YAW_BIG_RECENTER_MAX_RATE);
        if (double_yaw.navigation.mode == BOARD_MODE_SPIN)
            target_rate -= double_yaw.feedback.chassis_rate;
    }
    target_rate = Clamp(target_rate, -DOUBLE_YAW_BIG_TARGET_MAX_RATE,
                        DOUBLE_YAW_BIG_TARGET_MAX_RATE);
    double_yaw.big_target = WrapAngle(
        double_yaw.big_target + target_rate * double_yaw.dt);
}

#if DOUBLE_YAW_DIAG_LOG
/* 1 Hz 云台全景。刻意放在所有提前 return 之前，保证任何状态下都有一条。
 * 关注的顺序：rc=遥控 → yaw=小Yaw反馈 → home=回零 → pitch=灵足 → peer=下板 → nav=是否在发底盘指令 */
static void LogDiag(void)
{
    static uint32_t last_ms;
    static uint8_t printed;
    const uint32_t now = double_yaw.now;
    if (printed && (uint32_t)(now - last_ms) < 1000U) return;
    printed = 1;
    last_ms = now;

    LOGINFO(
        "[gimbal] rc=%u yaw_off=%u enc=%ld home=%s "
        "peer_seen=%u peer_now=%u nav=%u act=%u go=%u",
        (unsigned)double_yaw.rc_online,
        (unsigned)double_yaw.motor.offline,
        DIAG_MRAD(double_yaw.encoder_angle),
        HomeStateName(double_yaw.home_state),
        (unsigned)double_yaw.peer_seen,
        (unsigned)double_yaw.status.seen,
        (unsigned)double_yaw.navigation.valid,
        (unsigned)double_yaw.active,
        (unsigned)(double_yaw.home_state == DOUBLE_YAW_HOME_READY ? 1 : 0));

    /* 灵足收发诊断。判读顺序：
     *   1. tx_ok 不涨            → 帧压根没进邮箱
     *   2. tx_ok 涨但 rx_tot=0   → 仅确认入队，检查仲裁重发、应答、接线和电机状态
     *   3. rx_tot 涨但 rx_t2=0   → 电机在回，但不是类型2（协议理解错）
     *   4. rx_t2 涨但 pitch_off=1→ 类型2 收到了，但 motor_id 解析/索引不对
     * rx_mid 是最近一条类型2解出来的 motor_id，正常应等于 GIMBAL_DIRECT_PITCH_ID。
     * last_id 是最近一条扩展帧的原始 ExtId，十六进制打印。 */
    LOGINFO("[lingzu] tx_ok=%lu tx_busy=%lu tx_err=%lu rx_tot=%lu rx_t2=%lu rx_mid=%lu last_id=%08lX",
        (unsigned long)LingzuTxOk, (unsigned long)LingzuTxBusy,
        (unsigned long)LingzuTxErr, (unsigned long)LingzuExtRxTotal,
        (unsigned long)LingzuExtRxType2, (unsigned long)LingzuExtRxMotorId,
        (unsigned long)LingzuLastExtId);
}
#endif

void GimbalReference(void)
{
    /* 每周期清除手动速度，自瞄、失联或未就绪时不沿用上一帧摇杆输入。 */
    double_yaw.pitch_velocity_joint = 0.0f;
    double_yaw.rc_online = RC_ReadSnapshot(&double_yaw.rc);
#if DOUBLE_YAW_DIAG_LOG
    LogDiag();
#endif
    const bool board_ok = double_yaw.status.seen;
#if DOUBLE_YAW_REQUIRE_PEER
    if (board_ok) double_yaw.peer_seen = true;
    if (double_yaw.peer_was_online && !board_ok &&
        double_yaw.home_state != DOUBLE_YAW_HOME_ERROR) {
        if (double_yaw.home_state != DOUBLE_YAW_HOME_READY)
            double_yaw.home_state = DOUBLE_YAW_HOME_WAIT;
        ResetControl();
    }
    double_yaw.peer_was_online = board_ok;
#else
    /* 上板单机测试：忽略下板从未上线或运行中掉线，不复位回零与控制状态。 */
    (void)board_ok;
#endif
    UpdateRemoteNavigation();
#if PC_LINK_ENABLE
    PublishPcPose();
#endif

    UpdateHome();
    if (double_yaw.home_state != DOUBLE_YAW_HOME_READY) {
        double_yaw.command_valid = false;
        double_yaw.active = false;
        return;
    }
    double_yaw.active =
        (!VISION_REMOTE_INTERLOCK_ENABLE || double_yaw.rc_online) &&
        !double_yaw.motor.offline &&
        double_yaw.timing_ok &&
        (!DOUBLE_YAW_REQUIRE_PEER ||
         (board_ok && double_yaw.feedback.seen &&
          (double_yaw.feedback.flags & DOUBLE_YAW_BIG_READY))) &&
        (double_yaw.navigation.mode != BOARD_MODE_SPIN ||
         ((double_yaw.feedback.flags & DOUBLE_YAW_RATE_VALID) &&
          !(double_yaw.feedback.flags & BIG_YAW_RATE_DEGRADED)));
    if (!double_yaw.active) {
        ResetControl();
        return;
    }

    if (!double_yaw.was_active) {
        double_yaw.manual_heading = double_yaw.imu_yaw_angle;
        double_yaw.axis_target = double_yaw.imu_yaw_angle;
        double_yaw.big_target = double_yaw.feedback.relative_angle;
        PID_clear(&double_yaw.angle_pid);
        PID_clear(&double_yaw.speed_pid);
    }

#if PC_LINK_ENABLE
    if (ApplyVisionCommand()) {
        double_yaw.was_auto_target = true;
    } else
#endif
    {
#if PC_LINK_ENABLE
        if (double_yaw.was_auto_target) {
            double_yaw.manual_heading = double_yaw.imu_yaw_angle;
            double_yaw.was_auto_target = false;
        }
        double_yaw.search_latched = false;
        double_yaw.last_visual_mode = SP_VISION_IDLE;
#endif
        /* 右摇杆纵向给 Pitch 速度目标，积分成关节角并在机械安全范围内限幅。 */
        UpdateManualPitchTarget();
        /* Positive horizontal input commands clockwise (negative yaw). */
        const bool keyboard = switch_is_up(double_yaw.rc.rc.s[RC_SW_LEFT]);
        const float yaw_step = keyboard ?
            (switch_is_down(double_yaw.rc.rc.s[RC_SW_RIGHT]) ?
             (float)double_yaw.rc.mouse.x / MOUSE_SENSITIVITY : 0.0f) :
            ManualAxis() * DOUBLE_YAW_RC_MAX_RATE * double_yaw.dt;
        float lead = WrapAngle(double_yaw.manual_heading - double_yaw.imu_yaw_angle) - yaw_step;
        lead = Clamp(lead, -DOUBLE_YAW_RC_MAX_LEAD_RAD, DOUBLE_YAW_RC_MAX_LEAD_RAD);
        double_yaw.manual_heading = WrapAngle(double_yaw.imu_yaw_angle + lead);
        double_yaw.speed_feedforward = 0.0f;
        double_yaw.current_feedforward = 0.0f;
        LingzuPitchSetTorqueFeedforward(GIMBAL_PITCH_MOTION_TORQUE_FF);
        AllocateTargets(double_yaw.manual_heading);
    }
    UpdateBigYawTarget(
#if PC_LINK_ENABLE
        double_yaw.search_latched
#else
        false
#endif
    );
    double_yaw.command_valid = true;
    double_yaw.was_active = true;
}

/**
 * @brief          计算云台控制量（控制器）
 * @param[in]      none
 * @retval         none
 * @note           1. 小 Yaw：回中态做速度闭环，激活态做位置+速度级联闭环；
 *                 2. 末端机械限位保护，仅允许向中位退回；
 */
void GimbalConsole(void)
{
    if (double_yaw.home_state == DOUBLE_YAW_HOME_CENTER) {
        /* 回中态：按编码器角成比例给速度目标，速度环把轴带回中位。 */
        const float speed_target = Clamp(-DOUBLE_YAW_HOME_KP * double_yaw.encoder_angle,
            -DOUBLE_YAW_HOME_MAX_RATE, DOUBLE_YAW_HOME_MAX_RATE);
        double_yaw.output = PID_calc(
            &double_yaw.speed_pid, double_yaw.motor_speed, speed_target);
    } else if (double_yaw.active) {
        /* 激活态：axis_target 以限速斜坡逼近 small_target，再做位置环+速度环级联。 */
        const float max_step = DOUBLE_YAW_REFERENCE_SLEW * double_yaw.dt;
        const float target_error = WrapAngle(
            double_yaw.small_target - double_yaw.axis_target);
        double_yaw.axis_target += Clamp(target_error, -max_step, max_step);   // 目标角限速平滑
        double_yaw.axis_target = WrapAngle(double_yaw.axis_target);
        const float wrapped_axis_target = double_yaw.imu_yaw_angle +
            WrapAngle(double_yaw.axis_target - double_yaw.imu_yaw_angle);
        /* v_ref = PIDpos + kv * yaw_vel */
        float speed_target = PID_calc(&double_yaw.angle_pid,
            double_yaw.imu_yaw_angle, wrapped_axis_target) +
            double_yaw.speed_feedforward;
        speed_target = Clamp(speed_target, -DOUBLE_YAW_SPEED_MAX, DOUBLE_YAW_SPEED_MAX);
        /* I_cmd = PIDvel + ka * yaw_acc */
        double_yaw.output = PID_calc(
            &double_yaw.speed_pid, double_yaw.imu_yaw_rate, speed_target) +
            double_yaw.current_feedforward;
        double_yaw.output = Clamp(double_yaw.output,
            -DOUBLE_YAW_VOLTAGE_MAX, DOUBLE_YAW_VOLTAGE_MAX);
    } else {
        /* 未激活/回零未完成：输出清零并清除 PID 积分，避免重启时突跳。 */
        double_yaw.output = 0.0f;
        double_yaw.current_feedforward = 0.0f;
        PID_clear(&double_yaw.angle_pid);
        PID_clear(&double_yaw.speed_pid);
    }

    /* 不依赖融合角的最后一道机械限位，仍允许向中位退回。 */
    if ((double_yaw.encoder_angle >= DOUBLE_YAW_SMALL_LIMIT_RAD && double_yaw.output > 0.0f) ||
        (double_yaw.encoder_angle <= -DOUBLE_YAW_SMALL_LIMIT_RAD && double_yaw.output < 0.0f)) {
        double_yaw.output = 0.0f;                    // 到达软限位且输出方向朝越界侧，则切断输出
        double_yaw.current_feedforward = 0.0f;
        PID_clear(&double_yaw.speed_pid);
    }
}

/**
 * @brief          下发云台控制量
 * @param[in]      none
 * @retval         none
 * @note           1. 小 Yaw：DJI 电调电流指令通过 CAN 直接发送；
 *                 2. Pitch uses the EL05 motion handshake and calibrated homing.
 *                 3. 下板：发布导航速度与大 Yaw 目标航向控制快照。
 */
void GimbalSendCmd(void)
{
    /* 小 Yaw 使用 4 电机分组发送，先按 ID 定位到对应槽位写入电流指令。 */
    int16_t slots[4] = {0};
    slots[(DOUBLE_YAW_SMALL_ID - 1U) % 4U] =
        (int16_t)(DOUBLE_YAW_SMALL_DIRECTION * double_yaw.output);
    /* ID<=4 用 0x1FF(电调组1)，ID>4 用 0x2FF(电调组2)，一次性下发 4 槽电流。 */
    const HAL_StatusTypeDef motor_tx = CanCmdDjiMotorChecked(
        DOUBLE_YAW_SMALL_CAN, DOUBLE_YAW_SMALL_ID <= 4U ? 0x1FFU : 0x2FFU,
        slots[0], slots[1], slots[2], slots[3]);
    if (motor_tx != HAL_OK) {
        /* 小 Yaw 发送失败属于致命故障：回中态转错误态，并复位整条云台链路。 */
        if (double_yaw.home_state == DOUBLE_YAW_HOME_CENTER)
            double_yaw.home_state = DOUBLE_YAW_HOME_ERROR;
        ResetControl();
        double_yaw.command_valid = false;   // 撤销大 Yaw 目标指令
        double_yaw.navigation.valid = false; // 撤销导航速度发布
    }

    /* 发射机构独立运行：上电自动使能 Pitch，按标定编码器零位回零并保持。
     * 不等待遥控器、下板或小Yaw回零；电机自身反馈和故障保护仍由原状态机裁决。 */
    LingzuPitchSetLinkOnline(true);
    LingzuPitchSetJointTarget(double_yaw.pitch_target_joint);
    LingzuPitchSetJointVelocity(double_yaw.pitch_velocity_joint);
    /* 原始 stick 保留用于上电握手中位保护；运动指令使用关节位置和速度目标。 */
    LingzuPitchStep(true, true,
        double_yaw.rc_online ? double_yaw.rc.rc.ch[DOUBLE_YAW_PITCH_RC_CHANNEL] : 0);

    /* 只发布控制快照；0x550/0x551编码、序号和实际CAN发送由通信任务负责。 */
    BoardLinkPublishNavigation(&double_yaw.navigation);   // 底盘系导航速度 → 下板
    const BigYawCommand_t command = {
        .relative_target_rad = double_yaw.command_valid ? double_yaw.big_target : 0.0f,
        .request = BIG_YAW_REQUEST_AIM,
        .valid = double_yaw.command_valid,
    };
    BoardLinkPublishBigYawCommand(&command);   // 大 Yaw 目标航向快照 → 下板
    BoardUpperState_t state = {
        .small_yaw_angle_rad = double_yaw.encoder_angle,
        .pitch_angle_rad = LingzuPitchJointPosition(),
        .valid = !double_yaw.motor.offline,
    };
    if (LingzuPitchOnline()) state.flags |= UPPER_PITCH_ONLINE;
    if (double_yaw.active && double_yaw.was_auto_target) state.flags |= UPPER_AUTO_AIM_ACTIVE;
    uint32_t mask = __get_PRIMASK();
    __disable_irq();
    upper_state_snapshot = state;
    __set_PRIMASK(mask);
}

float GetGimbalDeltaYawMid(void)
{
    return double_yaw.encoder_angle;
}

bool GetGimbalInitJudgeReturn(void)
{
    return double_yaw.home_state == DOUBLE_YAW_HOME_READY;
}

float CmdGimbalJointState(uint8_t axis)
{
    if (axis == AX_YAW) return double_yaw.encoder_angle;
    if (axis == AX_PITCH) return LingzuPitchJointPosition();
    return 0.0f;
}

float GetGimbalPitchMotorPosition(void)
{
    return LingzuPitchMotorPosition();
}

#elif (GIMBAL_TYPE == GIMBAL_DOUBLE_YAW) && (ROBOT_BOARD_ROLE == BOARD_ROLE_CHASSIS)

/* ==================== 下板专用大 Yaw 控制器（直连 DM-J4310 + 底盘 IMU + CAN2 通信） ==================== */
#include "gimbal_yaw_double.h"

#include <math.h>
#include <string.h>

#include "CAN_cmd_damiao.h"
#include "CAN_receive.h"
#include "IMU.h"
#include "chassis.h"
#include "dual_yaw_can.h"
#include "macro_typedef.h"
#include "motor.h"
#include "bsp_log.h"

/* 下板大 Yaw 诊断日志：1 Hz。只读状态、不参与控制；稳定后置 0 即可消失。 */
#ifndef BIG_YAW_DIAG_LOG
#define BIG_YAW_DIAG_LOG 1
#endif

_Static_assert(BIG_YAW_ID >= 1U && BIG_YAW_ID <= DM_NUM,
               "Big yaw DM4310 ID is outside the receive cache");
_Static_assert(BIG_YAW_CAN == 1U || BIG_YAW_CAN == 2U,
               "Big yaw CAN must be 1 or 2");
_Static_assert(BIG_YAW_FEEDBACK_ID <= 0x7FFU,
               "Big yaw feedback ID must be an 11-bit standard CAN ID");
_Static_assert(BIG_YAW_DIRECTION == 1 || BIG_YAW_DIRECTION == -1,
               "Big yaw direction must be +1 or -1");
_Static_assert(BIG_YAW_SPEED_MAX_RAD_S <= BIG_YAW_DRIVER_VMAX_RAD_S,
               "Big yaw speed limit exceeds the configured DM4310 VMAX");

static Motor_s big_yaw_motor;
static GimbalYawDoubleDebug_t debug;
static bool encoder_seen;
static bool control_active;
static bool peer_was_online;
static float previous_motor_position;
static uint32_t last_control_ms;
static uint32_t last_state_command_ms;
static uint32_t home_started_ms;
static uint32_t home_settled_ms;

static float WrapAngle(float value)
{
    return remainderf(value, 2.0f * M_PI);
}

static float Limit(float value, float maximum)
{
    return fmaxf(-maximum, fminf(value, maximum));
}

bool GimbalYawDoubleReadDebug(GimbalYawDoubleDebug_t *out)
{
    if (out == NULL) return false;
    const uint32_t mask = __get_PRIMASK();
    __disable_irq();
    *out = debug;
    __set_PRIMASK(mask);
    return debug.initialized;
}

/* chassis_omni 会在接口外乘 CHASSIS_GIMBAL_YAW_SIGN，兼容原接口。 */
float GetGimbalDeltaYawMid(void)
{
    return debug.relative_angle_rad / CHASSIS_GIMBAL_YAW_SIGN;
}

bool GetGimbalInitJudgeReturn(void)
{
    return debug.ready && debug.command_valid;
}

float CmdGimbalJointState(uint8_t axis)
{
    return axis == AX_YAW ? debug.relative_angle_rad : 0.0f;
}

void GimbalInit(void)
{
    memset(&big_yaw_motor, 0, sizeof(big_yaw_motor));
    memset(&debug, 0, sizeof(debug));

    MotorInit(&big_yaw_motor, BIG_YAW_ID, BIG_YAW_CAN, DM_4310,
              BIG_YAW_DIRECTION, BIG_YAW_REDUCTION_RATIO, DM_MODE_SPEED);

    debug.initialized = true;
    debug.configured = BIG_YAW_OUTPUT_ENABLE != 0;
    debug.tx_ok = true;
    encoder_seen = false;
    control_active = false;
    peer_was_online = false;
    previous_motor_position = 0.0f;
    last_control_ms = HAL_GetTick();
    last_state_command_ms = last_control_ms - BIG_YAW_STATE_COMMAND_PERIOD_MS;
    home_started_ms = last_control_ms;
    home_settled_ms = last_control_ms;
}

void GimbalObserver(void)
{
    const uint32_t mask = __get_PRIMASK();
    __disable_irq();
    GetMotorMeasure(&big_yaw_motor);
    __set_PRIMASK(mask);

    debug.motor_online = !big_yaw_motor.offline &&
        isfinite(big_yaw_motor.fdb.pos) && isfinite(big_yaw_motor.fdb.vel);
    debug.driver_state = big_yaw_motor.fdb.state;

    if (debug.motor_online) {
        if (!encoder_seen) {
            debug.accumulated_angle_rad = BIG_YAW_MOTOR_SIGN *
                (big_yaw_motor.fdb.pos - BIG_YAW_MECHANICAL_ZERO_XOUT_RAD);
            encoder_seen = true;
        } else {
            /* DM 位置反馈在协议量程端点回绕，使用最短增量累计多圈角。 */
            debug.accumulated_angle_rad += BIG_YAW_MOTOR_SIGN *
                remainderf(big_yaw_motor.fdb.pos - previous_motor_position,
                           DM_P_MAX - DM_P_MIN);
        }
        previous_motor_position = big_yaw_motor.fdb.pos;
    }

    debug.relative_angle_rad = WrapAngle(debug.accumulated_angle_rad);
    ChassisYawRateEstimate_t rate = {0};
    const bool rate_valid = ChassisReadYawRateEstimate(&rate);
    debug.imu_ready = rate_valid &&
        !(rate.flags & CHASSIS_YAW_RATE_DEGRADED);
    debug.peer_online = BoardLinkPeerOnline();
    if (debug.peer_online) debug.peer_seen = true;

    if (peer_was_online && !debug.peer_online &&
        debug.home_state != BIG_YAW_HOME_ERROR) {
        if (debug.home_state != BIG_YAW_HOME_READY)
            debug.home_state = BIG_YAW_HOME_WAIT;
        debug.command_valid = false;
        control_active = false;
    }
    peer_was_online = debug.peer_online;

    if (rate_valid) {
        debug.chassis_rate_rad_s = rate.yaw_rate_rad_s;
        debug.platform_rate_rad_s =
            debug.chassis_rate_rad_s +
            (debug.motor_online ? BIG_YAW_MOTOR_SIGN * big_yaw_motor.fdb.vel : 0.0f);
    } else {
        debug.chassis_rate_rad_s = 0.0f;
        debug.platform_rate_rad_s = 0.0f;
    }

    debug.ready = debug.configured && debug.motor_online &&
        debug.peer_online && big_yaw_motor.fdb.state == DM_STATE_ENABLE &&
        debug.home_state == BIG_YAW_HOME_READY;

    BigYawFeedback_t feedback = {
        .chassis_rate_rad_s = debug.chassis_rate_rad_s,
        .relative_angle_rad = debug.relative_angle_rad,
        .platform_rate_rad_s = debug.platform_rate_rad_s,
        .sample_ms = HAL_GetTick()
    };
    if (debug.motor_online) feedback.flags |= BIG_YAW_MOTOR_ONLINE;
    if (debug.motor_online) feedback.flags |= BIG_YAW_FEEDBACK_VALID;
    if (rate_valid) feedback.flags |= BIG_YAW_RATE_VALID;
    if (rate.flags & CHASSIS_YAW_RATE_DEGRADED)
        feedback.flags |= BIG_YAW_RATE_DEGRADED;
    if (rate.flags & CHASSIS_YAW_RATE_DISAGREE)
        feedback.flags |= BIG_YAW_RATE_DISAGREE;
    if (debug.ready) feedback.flags |= BIG_YAW_READY;
    BoardLinkPublishBigYawFeedback(&feedback);
}

void GimbalSetMode(void)
{
}

void GimbalReference(void)
{
}

void GimbalConsole(void)
{
    const uint32_t now = HAL_GetTick();
    const uint32_t elapsed_ms = now - last_control_ms;
    last_control_ms = now;
    debug.last_update_ms = now;
    debug.timing_ok = elapsed_ms > 0U && elapsed_ms <= BIG_YAW_CONTROL_MAX_GAP_MS;

    BigYawCommand_t command = {0};
    debug.command_valid = BoardLinkGetBigYawCommand(&command);

#if BIG_YAW_DIAG_LOG
    /* 放在所有 return 之前，保证任何状态下都有输出。
     * peer=0 时回零根本不会开始（local_ready 含 peer_online），这是最常见的一种“大Yaw不动”。 */
    {
        static uint32_t last_log_ms;
        static uint8_t printed;
        if (!printed || (uint32_t)(now - last_log_ms) >= 1000U) {
            printed = 1;
            last_log_ms = now;
            LOGINFO(
                "[bigyaw] motor=%u imu=%u peer=%u cmd=%u st=%u home=%u fault=%u "
                "rel=%ld z=%ld target=%ld ready=%u arm=%u tx=%u",
                (unsigned)debug.motor_online, (unsigned)debug.imu_ready,
                (unsigned)debug.peer_online, (unsigned)debug.command_valid,
                (unsigned)debug.driver_state, (unsigned)debug.home_state,
                (unsigned)debug.home_fault,
                (long)(debug.relative_angle_rad * 1000.0f),
                (long)(debug.accumulated_angle_rad * 1000.0f),
                (long)(debug.target_rad * 1000.0f),
                (unsigned)debug.ready, (unsigned)debug.armed, (unsigned)debug.tx_ok);
        }
    }
#endif

    if (!debug.configured) {
        big_yaw_motor.set.vel = 0.0f;
        debug.armed = false;
        control_active = false;
        return;
    }

    if (debug.home_state != BIG_YAW_HOME_READY) {
        const bool local_ready = debug.motor_online &&
            debug.peer_online && big_yaw_motor.fdb.state == DM_STATE_ENABLE &&
            debug.timing_ok;

        debug.armed = false;
        control_active = false;
        big_yaw_motor.set.vel = 0.0f;

        if (debug.home_state != BIG_YAW_HOME_ERROR) {
            if (!local_ready) {
                debug.home_state = BIG_YAW_HOME_WAIT;
            } else {
                if (debug.home_state == BIG_YAW_HOME_WAIT) {
                    debug.home_state = BIG_YAW_HOME_CENTER;
                    home_started_ms = now;
                    home_settled_ms = now;
                }

                if (fabsf(debug.relative_angle_rad) > BIG_YAW_HOME_TOLERANCE_RAD ||
                    fabsf(big_yaw_motor.fdb.vel) > BIG_YAW_HOME_STOP_RATE_RAD_S) {
                    home_settled_ms = now;
                }

                if ((uint32_t)(now - home_started_ms) >= BIG_YAW_HOME_TIMEOUT_MS) {
                    debug.home_state = BIG_YAW_HOME_ERROR;
                    debug.home_fault = 1U;
                } else if ((uint32_t)(now - home_settled_ms) >= BIG_YAW_HOME_SETTLE_MS) {
                    debug.home_state = BIG_YAW_HOME_READY;
                } else if (fabsf(debug.relative_angle_rad) > BIG_YAW_HOME_TOLERANCE_RAD) {
                    big_yaw_motor.set.vel = BIG_YAW_MOTOR_SIGN *
                        Limit(-BIG_YAW_HOME_KP * debug.relative_angle_rad,
                              BIG_YAW_HOME_MAX_RATE_RAD_S);
                }
            }
        }

        debug.motor_rate_target_rad_s = big_yaw_motor.set.vel;
        return;
    }

    debug.armed = debug.ready && debug.command_valid && debug.timing_ok;
    big_yaw_motor.set.vel = 0.0f;

    if (debug.armed) {
        if (!control_active) debug.reference_rad = debug.accumulated_angle_rad;
        debug.target_rad = debug.accumulated_angle_rad +
            WrapAngle(command.relative_target_rad - debug.relative_angle_rad);
        debug.reference_rad += Limit(debug.target_rad - debug.reference_rad,
            BIG_YAW_REFERENCE_RATE_RAD_S * elapsed_ms * 0.001f);
        debug.joint_rate_target_rad_s = Limit(
            BIG_YAW_ANGLE_KP * (debug.reference_rad - debug.accumulated_angle_rad),
            BIG_YAW_SPEED_MAX_RAD_S);
        big_yaw_motor.set.vel = BIG_YAW_MOTOR_SIGN * debug.joint_rate_target_rad_s;
    } else {
        debug.target_rad = debug.accumulated_angle_rad;
        debug.reference_rad = debug.accumulated_angle_rad;
        debug.joint_rate_target_rad_s = 0.0f;
    }

    debug.motor_rate_target_rad_s = big_yaw_motor.set.vel;
    control_active = debug.armed;
}

void GimbalSendCmd(void)
{
    const uint32_t now = HAL_GetTick();
    const bool driver_fault = debug.motor_online &&
        big_yaw_motor.fdb.state != DM_STATE_ENABLE &&
        big_yaw_motor.fdb.state != DM_STATE_DISABLE;
    const bool allow_driver = debug.configured && debug.peer_online && !driver_fault;

    debug.tx_ok = true;

    if (!allow_driver) {
        big_yaw_motor.set.vel = 0.0f;
        if (debug.motor_online && big_yaw_motor.fdb.state == DM_STATE_ENABLE)
            debug.tx_ok = DmSpeedCtrlChecked(&big_yaw_motor) == HAL_OK;
        if ((uint32_t)(now - last_state_command_ms) >=
            BIG_YAW_STATE_COMMAND_PERIOD_MS) {
            debug.tx_ok = (DmDisableChecked(&big_yaw_motor) == HAL_OK) && debug.tx_ok;
            last_state_command_ms = now;
        }
    } else if (!debug.motor_online ||
               big_yaw_motor.fdb.state == DM_STATE_DISABLE) {
        /* 无反馈时仍发送零速和周期使能帧，打破首次启动闭锁。 */
        big_yaw_motor.set.vel = 0.0f;
        debug.tx_ok = DmSpeedCtrlChecked(&big_yaw_motor) == HAL_OK;
        if ((uint32_t)(now - last_state_command_ms) >=
            BIG_YAW_STATE_COMMAND_PERIOD_MS) {
            debug.tx_ok = (DmEnableChecked(&big_yaw_motor) == HAL_OK) && debug.tx_ok;
            last_state_command_ms = now;
        }
    } else {
        debug.tx_ok = DmSpeedCtrlChecked(&big_yaw_motor) == HAL_OK;
    }

    if (!debug.tx_ok) {
        debug.armed = false;
        control_active = false;
        if (debug.home_state == BIG_YAW_HOME_CENTER) {
            debug.home_state = BIG_YAW_HOME_ERROR;
            debug.home_fault = 3U;
        }
    }
}

#endif  // (GIMBAL_TYPE == GIMBAL_DOUBLE_YAW) && ROBOT_BOARD_ROLE
