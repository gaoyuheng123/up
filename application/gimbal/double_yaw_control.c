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
#include "pitch_test.h"
#if PC_LINK_ENABLE
#include "pc_usb_link.h"
#include "world_yaw_calibration.h"
#include <stdio.h>
#endif
#include "gimbal_yaw_double.h"
#include "pid.h"
#include "remote_control.h"
#include "bsp_can.h"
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
    IMUAttitude_t attitude;
    WorldYawPose world_pose;
    WorldYawState world;
    WorldYawOutput world_output;
    WorldPitchState world_pitch;
    WorldPitchOutput world_pitch_output;
    bool world_pose_valid;
    bool world_selected;
    bool world_alignment_valid;
    bool world_epoch_seen;
    uint32_t world_epoch;
    float manual_pitch_imu_ref;
    bool manual_pitch_imu_ref_valid;
    bool pitch_imu_cmd_active; /* this cycle: WorldPitch output drives Lingzu */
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
    bool big_yaw_follow_hold; /* 小 Yaw 落入 ±45° 死区后大 Yaw 不跟编码器 */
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
#if PC_LINK_ENABLE
static float Clamp(float value, float minimum, float maximum);
static char world_trace_buffer[4096];
static bool world_trace_ready;
static void PublishWorldTrace(bool tx_ok)
{
    if(!world_trace_ready)return;
    char row[512];
    const WorldYawOutput *o=&double_yaw.world_output;
    const WorldYawPose *p=&double_yaw.world_pose;
    /* Integer SI*1000 CSV, no printf-float dependency or blocking writes. */
#define TRACE_MILLI(x) ((long)(isfinite(x)?Clamp((x)*1000.0f,-2000000000.0f,2000000000.0f):0))
    const int n=snprintf(row,sizeof(row),
        "WY,%lu,%lu,%u,%u,%lu,%lu,%u,%u,%u,%ld,%ld,%ld,%ld,%ld,%ld,%ld,%ld,%ld,%ld,%ld,%ld,%ld,%ld,%ld,%ld\n",
        (unsigned long)double_yaw.now,(unsigned long)double_yaw.attitude.sample_ms,
        (unsigned)double_yaw.last_visual_mode,(unsigned)o->status,
        (unsigned long)double_yaw.pc.command_count,
        (unsigned long)(double_yaw.now-double_yaw.pc.command_received_ms),
        (unsigned)o->limited,(unsigned)double_yaw.world_pose_valid,(unsigned)tx_ok,
        TRACE_MILLI(p->yaw),TRACE_MILLI(p->yaw_rate),TRACE_MILLI(p->pitch),
        TRACE_MILLI(double_yaw.encoder_angle),TRACE_MILLI(double_yaw.motor_speed),
        TRACE_MILLI(double_yaw.pc.command.yaw),TRACE_MILLI(double_yaw.pc.command.yaw_vel),
        TRACE_MILLI(double_yaw.pc.command.yaw_acc),TRACE_MILLI(o->angle_reference),
        TRACE_MILLI(o->world_rate_target),TRACE_MILLI(o->relative_rate_reference),
        TRACE_MILLI(o->damping_ff),TRACE_MILLI(o->inertia_ff),
        (long)double_yaw.output,TRACE_MILLI(double_yaw.big_target),
        TRACE_MILLI(double_yaw.feedback.relative_angle));
    if(n>0 && (size_t)n<sizeof(row))SEGGER_RTT_Write(2,row,(unsigned)n);

    /* Pitch IMU outer loop: WP CSV for angle_kp / rate cascade tuning. */
    const WorldPitchOutput *wp=&double_yaw.world_pitch_output;
    /* WP: pc_pitch,pc_vel,pc_acc,mapped,angle_ref,imu,err,imu_rate,rate_ref,rate_cmd,joint,toff */
    const int np=snprintf(row,sizeof(row),
        "WP,%lu,%u,%u,%u,%u,%ld,%ld,%ld,%ld,%ld,%ld,%ld,%ld,%ld,%ld,%ld,%ld\n",
        (unsigned long)double_yaw.now,
        (unsigned)wp->status,(unsigned)wp->tracking,(unsigned)wp->limited,
        (unsigned)double_yaw.pitch_imu_cmd_active,
        TRACE_MILLI(double_yaw.pc.command.pitch),
        TRACE_MILLI(double_yaw.pc.command.pitch_vel),
        TRACE_MILLI(double_yaw.pc.command.pitch_acc),
        TRACE_MILLI(DOUBLE_YAW_VISION_PITCH_SIGN * double_yaw.pc.command.pitch),
        TRACE_MILLI(wp->angle_reference),
        TRACE_MILLI(p->pitch),
        TRACE_MILLI(wp->imu_error),
        TRACE_MILLI(p->pitch_rate),
        TRACE_MILLI(wp->rate_reference),
        TRACE_MILLI(wp->rate_cmd),
        TRACE_MILLI(LingzuPitchJointPosition()),
        TRACE_MILLI(wp->torque_ff));
#undef TRACE_MILLI
    if(np>0 && (size_t)np<sizeof(row))SEGGER_RTT_Write(2,row,(unsigned)np);
}
#endif

/* 返回 true 表示误差超出小Yaw软限位，多余量已分给大Yaw。 */
static bool AllocateTargets(float target_heading);

_Static_assert(DOUBLE_YAW_SMALL_ID >= 1U && DOUBLE_YAW_SMALL_ID <= 7U,
               "Double yaw GM6020 ID must be 1..7");
_Static_assert(DOUBLE_YAW_RC_CHANNEL < 5U, "Invalid double yaw RC channel");
_Static_assert(DOUBLE_YAW_PITCH_RC_CHANNEL < 5U, "Invalid Pitch RC channel");
_Static_assert(DOUBLE_YAW_PITCH_RC_POSITION_MODE == 0 ||
               DOUBLE_YAW_PITCH_RC_POSITION_MODE == 1,
               "Pitch RC position mode must be 0 or 1");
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
/* world_pose 已是机械 FLU（INS 经 board_rotate 对齐）。 */
static bool ReadVisionMechanicalAttitude(float *yaw, float *pitch)
{
    if (!yaw || !pitch || !double_yaw.world_pose_valid) return false;
    *yaw = double_yaw.world_pose.yaw;
    *pitch = double_yaw.world_pose.pitch;
    return true;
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
    const float pitch_axis =
        double_yaw.rc_online ? RemoteAxis(DOUBLE_YAW_PITCH_RC_CHANNEL) : 0.0f;
#if DOUBLE_YAW_PITCH_RC_POSITION_MODE
    /* Stick → absolute joint angle. Center=0, +axis→UPPER, −axis→LOWER.
     * Velocity feedforward stays 0 so MIT holds a fixed pose (IMU isolation). */
    double_yaw.pitch_velocity_joint = 0.0f;
    const float joint_pos =
        (pitch_axis >= 0.0f) ? (pitch_axis * GIMBAL_UPPER_LIMIT_PITCH)
                             : ((-pitch_axis) * GIMBAL_LOWER_LIMIT_PITCH);
    double_yaw.pitch_target_joint =
        Clamp(joint_pos, GIMBAL_LOWER_LIMIT_PITCH, GIMBAL_UPPER_LIMIT_PITCH);
#if PC_LINK_ENABLE
    /* Manual RC uses joint MIT only; invalidate IMU ref so SendCmd stays joint. */
    double_yaw.manual_pitch_imu_ref_valid = false;
#endif
#else
    double_yaw.pitch_velocity_joint = pitch_axis * DOUBLE_YAW_PITCH_RC_MAX_RATE;
#if PC_LINK_ENABLE
    /* 参考在 GimbalReference 里被置为 FLU 水平 0，这里只积分摇杆。 */
    if (double_yaw.world_pose_valid && double_yaw.manual_pitch_imu_ref_valid) {
        /* Stick + → joint +（低头）；imu 同号，IMU_TO_JOINT=+1。 */
        const float imu_stick_rate =
            DOUBLE_YAW_PITCH_IMU_TO_JOINT_SIGN * double_yaw.pitch_velocity_joint;
        double_yaw.manual_pitch_imu_ref = Clamp(
            double_yaw.manual_pitch_imu_ref + imu_stick_rate * double_yaw.dt,
            -double_yaw_world_pitch_config.joint_limit,
            double_yaw_world_pitch_config.joint_limit);
        if ((double_yaw.manual_pitch_imu_ref >= double_yaw_world_pitch_config.joint_limit &&
             imu_stick_rate > 0.0f) ||
            (double_yaw.manual_pitch_imu_ref <= -double_yaw_world_pitch_config.joint_limit &&
             imu_stick_rate < 0.0f)) {
            double_yaw.pitch_velocity_joint = 0.0f;
        }
    }
#endif
    double_yaw.pitch_target_joint = Clamp(
        double_yaw.pitch_target_joint +
            double_yaw.pitch_velocity_joint * double_yaw.dt,
        GIMBAL_LOWER_LIMIT_PITCH, GIMBAL_UPPER_LIMIT_PITCH);
    if ((double_yaw.pitch_target_joint >= GIMBAL_UPPER_LIMIT_PITCH &&
         double_yaw.pitch_velocity_joint > 0.0f) ||
        (double_yaw.pitch_target_joint <= GIMBAL_LOWER_LIMIT_PITCH &&
         double_yaw.pitch_velocity_joint < 0.0f)) {
        double_yaw.pitch_velocity_joint = 0.0f;
    }
#endif
}

#if PC_LINK_ENABLE
/* vision_stamp: age/extrapolate from last PC packet; else stamp as fresh (RC). */
static void RunWorldPitchCommand(float angle, float rate, float accel,
                                 bool command_valid, bool vision_stamp)
{
    const WorldPitchInput input = {
        .now_ms = double_yaw.now,
        .received_ms = (command_valid && vision_stamp) ?
            double_yaw.pc.command_received_ms : double_yaw.now,
        .frame = (command_valid && vision_stamp) ?
            double_yaw.pc.command_count : double_yaw.now,
        .dt = double_yaw.dt,
        .angle = angle,
        .rate = rate,
        .accel = accel,
        .imu_pitch = double_yaw.world_pose.pitch,
        .imu_pitch_rate = double_yaw.world_pose.pitch_rate,
        .command_valid = command_valid,
        .feedback_valid = double_yaw.world_pose_valid,
    };
    WorldPitchStep(&double_yaw.world_pitch, &double_yaw_world_pitch_config, &input,
                   &double_yaw.world_pitch_output);
    double_yaw.pitch_imu_cmd_active = double_yaw.world_pitch_output.valid;
}

/* 上电与手动：IMU pitch 参考从 FLU 水平 0 起，不锁重力下垂角。 */
static void RunManualPitchImu(void)
{
#if !DOUBLE_YAW_PITCH_RC_POSITION_MODE
    if (!double_yaw.world_pose_valid) return;
    if (!double_yaw.manual_pitch_imu_ref_valid) {
        double_yaw.manual_pitch_imu_ref = 0.0f;
        double_yaw.manual_pitch_imu_ref_valid = true;
    }
    /* 摇杆已积进角度，这里速度给 0，避免和角度积分重复。 */
    RunWorldPitchCommand(double_yaw.manual_pitch_imu_ref, 0.0f, 0.0f, true, false);
#else
    (void)0;
#endif
}
#endif

static void ResetControl(void)
{
#if PC_LINK_ENABLE
    WorldYawReset(&double_yaw.world);
    memset(&double_yaw.world_output, 0, sizeof(double_yaw.world_output));
    double_yaw.world_selected = false;
    double_yaw.world_alignment_valid = false;
    double_yaw.search_latched = false;
#endif
    double_yaw.active = false;
    double_yaw.was_active = false;
    double_yaw.command_valid = false;
    double_yaw.big_yaw_follow_hold = false;
    double_yaw.output = 0.0f;
    double_yaw.speed_feedforward = 0.0f;
    double_yaw.current_feedforward = 0.0f;
    double_yaw.axis_target = double_yaw.imu_yaw_angle;
    PID_clear(&double_yaw.angle_pid);
    PID_clear(&double_yaw.speed_pid);
#if PC_LINK_ENABLE
    WorldPitchReset(&double_yaw.world_pitch);
    memset(&double_yaw.world_pitch_output, 0, sizeof(double_yaw.world_pitch_output));
    double_yaw.pitch_imu_cmd_active = false;
    double_yaw.manual_pitch_imu_ref_valid = false;
#endif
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
#if PC_LINK_ENABLE
    world_trace_ready=SEGGER_RTT_ConfigUpBuffer(2,"world_yaw_csv",world_trace_buffer,
        sizeof(world_trace_buffer),SEGGER_RTT_MODE_NO_BLOCK_SKIP)==0;
    if (!WorldYawConfigValid(&double_yaw_world_config))
        LOGERROR("[worldyaw] calibration invalid: MPC yaw and visual fire are inhibited");
    WorldPitchReset(&double_yaw.world_pitch);
    if (!WorldPitchConfigValid(&double_yaw_world_pitch_config))
        LOGERROR("[worldpitch] calibration invalid: MPC pitch IMU cascade inhibited");
#endif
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
#if PC_LINK_ENABLE
    const bool attitude_ok = IMU_ReadAttitude(&double_yaw.attitude);
    if (double_yaw.world_epoch_seen && double_yaw.world_epoch != double_yaw.attitude.epoch) {
        WorldYawReset(&double_yaw.world);
        WorldPitchReset(&double_yaw.world_pitch);
        double_yaw.world_alignment_valid = false;
        double_yaw.manual_pitch_imu_ref_valid = false;
    }
    double_yaw.world_epoch = double_yaw.attitude.epoch;
    double_yaw.world_epoch_seen = attitude_ok;
    double_yaw.world_pose_valid = attitude_ok && WorldYawObserve(
        double_yaw.attitude.q, double_yaw.attitude.gyro, LingzuPitchJointPosition(),
        double_yaw.encoder_angle, &double_yaw.world_pose);
#endif

}

#if PC_LINK_ENABLE
static bool VisionAuthorized(void)
{
#if VISION_REMOTE_INTERLOCK_ENABLE
    /* 无鼠标右键时：左拨杆中位即授权自瞄；有键鼠后再加 press_r 互锁。 */
    return double_yaw.rc_online &&
        switch_is_mid(double_yaw.rc.rc.s[RC_SW_LEFT]);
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
    const fp32 *quaternion = double_yaw.attitude.q;
    float vision_yaw, vision_pitch;
    if (!ReadVisionMechanicalAttitude(&vision_yaw, &vision_pitch)) return;
    SpGimbalState state = {
        .mode = VisionAuthorized() ? SP_VISION_AIM : SP_VISION_IDLE,
        .yaw = vision_yaw,
        .yaw_vel = double_yaw.world_pose.yaw_rate,
        /* Uplink euler must match FLU/q (下正上负). Do NOT apply VISION_PITCH_SIGN
         * here — that sign only remaps MiniPC downlink commands into IMU frame. */
        .pitch = vision_pitch,
        .pitch_vel = double_yaw.world_pose.pitch_rate,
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
    if (!VisionAuthorized() || !double_yaw.feedback.seen) return false;
    const SpVisionCommand *command = &double_yaw.pc.command;
    const bool aiming = double_yaw.pc.command_valid &&
        (command->mode == SP_VISION_AIM || command->mode == SP_VISION_AIM_FIRE);
    /* Loss of vision after acquisition stays in controlled hold; a real mode=0
     * or loss of operator authorization explicitly returns to manual. */
    if (aiming || (double_yaw.world_selected && !double_yaw.pc.online)) {
        if (!double_yaw.world_selected) {
            WorldYawReset(&double_yaw.world);
            double_yaw.world_alignment_valid = false;
            PID_clear(&double_yaw.angle_pid);
            PID_clear(&double_yaw.speed_pid);
        }
        double_yaw.world_selected = true;
        const bool lower_fresh = (uint32_t)(double_yaw.now-double_yaw.feedback.received_ms) <
            WORLD_YAW_REFERENCE_MAX_AGE_MS;
        if (!double_yaw.world_alignment_valid && double_yaw.world_pose_valid && lower_fresh)
            double_yaw.world_alignment_valid = true;
        const WorldYawInput input = {
            .now_ms=double_yaw.now, .received_ms=double_yaw.pc.command_received_ms,
            .frame=double_yaw.pc.command_count, .dt=double_yaw.dt,
            /* 角速度前馈 kv；角加速度经 WorldYaw.j_yaw(=YAW_ACC_FF_KA) 进惯性前馈。 */
            .angle=command->yaw,
            .rate=DOUBLE_YAW_VISION_VEL_FF_KV * command->yaw_vel,
            .accel=command->yaw_acc,
            .joint_angle=double_yaw.encoder_angle, .joint_rate=double_yaw.motor_speed,
            .command_valid=aiming,
            .feedback_valid=double_yaw.world_pose_valid && double_yaw.world_alignment_valid &&
                !double_yaw.motor.offline && lower_fresh,
            .pose=double_yaw.world_pose};
        WorldYawStep(&double_yaw.world, &double_yaw_world_config, &input, &double_yaw.world_output);
        double_yaw.command_valid = double_yaw.world_output.valid;
        /* 大 Yaw 不在这里写目标。自瞄时小 Yaw 锁世界航向，
         * 大 Yaw 仍由 UpdateBigYawTarget 按编码器角归中。 */
        if (double_yaw.world_pose_valid) {
            if (aiming) {
                /* Pitch：kv 缩放角速度；加速度经 j_pitch(=PITCH_ACC_FF_KA)→MIT 力矩前馈。 */
                RunWorldPitchCommand(
                    DOUBLE_YAW_VISION_PITCH_SIGN * command->pitch,
                    DOUBLE_YAW_VISION_VEL_FF_KV *
                        DOUBLE_YAW_VISION_PITCH_SIGN * command->pitch_vel,
                    DOUBLE_YAW_VISION_PITCH_SIGN * command->pitch_acc,
                    true, true);
                double_yaw.manual_pitch_imu_ref =
                    double_yaw.world_pitch_output.angle_reference;
                double_yaw.manual_pitch_imu_ref_valid = true;
            } else {
                /* Vision hold: decelerate IMU pitch reference without encoder loop. */
                RunWorldPitchCommand(0.0f, 0.0f, 0.0f, false, false);
            }
        }
        double_yaw.speed_feedforward = 0.0f;
        double_yaw.current_feedforward = 0.0f;
        double_yaw.search_latched = false;
    } else if (double_yaw.pc.command_valid && command->mode == SP_VISION_SEARCH) {
        if (double_yaw.world_selected || double_yaw.last_visual_mode != SP_VISION_SEARCH) {
            WorldYawReset(&double_yaw.world);
            memset(&double_yaw.world_output,0,sizeof(double_yaw.world_output));
            double_yaw.world_selected = false;
            double_yaw.world_alignment_valid = false;
            double_yaw.axis_target = double_yaw.imu_yaw_angle;
            PID_clear(&double_yaw.angle_pid);
            PID_clear(&double_yaw.speed_pid);
        }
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
        /* 搜寻帧锁存相对角；小 Yaw 保持当前 IMU 航向，不回编码器 0。 */
        double_yaw.small_target = double_yaw.imu_yaw_angle;
        double_yaw.speed_feedforward = 0.0f;
        double_yaw.current_feedforward = 0.0f;
        /* Mode3 pitch: same protocol frame as Mode 1/2 (下正上负). */
        const float search_pitch = Clamp(
            DOUBLE_YAW_VISION_PITCH_SIGN * command->big_yaw_pitch,
            -double_yaw_world_pitch_config.joint_limit,
            double_yaw_world_pitch_config.joint_limit);
        if (double_yaw.world_pose_valid)
            RunWorldPitchCommand(search_pitch, 0.0f, 0.0f, true, true);
        double_yaw.manual_pitch_imu_ref = search_pitch;
        double_yaw.manual_pitch_imu_ref_valid = true;
#if PC_LINK_ENABLE
        if (!double_yaw.world_selected) double_yaw.command_valid = true;
#else
        double_yaw.command_valid = true;
#endif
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

    if (double_yaw.home_state == DOUBLE_YAW_HOME_READY) return;

    /* ERROR 可恢复：条件恢复后重新回中，避免卡死导致遥控全无。 */
    if (double_yaw.home_state == DOUBLE_YAW_HOME_ERROR) {
        if (enabled) {
            double_yaw.home_state = DOUBLE_YAW_HOME_WAIT;
            double_yaw.output = 0.0f;
            PID_clear(&double_yaw.speed_pid);
        }
        return;
    }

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
        /* 超时不永久锁死：回到 WAIT 下一圈再试。 */
        double_yaw.home_state = DOUBLE_YAW_HOME_WAIT;
        double_yaw.output = 0.0f;
        PID_clear(&double_yaw.speed_pid);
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
    /* 目标不能超过编码器还剩的行程，否则角度环会顶着限位继续要力矩。 */
    const float room_pos = DOUBLE_YAW_SMALL_LIMIT_RAD - double_yaw.encoder_angle;
    const float room_neg = DOUBLE_YAW_SMALL_LIMIT_RAD + double_yaw.encoder_angle;
    const float small_share = Clamp(err, -room_neg, room_pos);
    const float excess = err - small_share;
    double_yaw.small_target =
        WrapAngle(double_yaw.imu_yaw_angle + small_share);
    return fabsf(excess) > 1.0e-6f;
}

/* 进入 ±45° 后粘住：校正量清零，大 Yaw 不再追小 Yaw；只有 |enc|>60° 才再跟。
 * 小陀螺的底盘角速度前馈在死区内也保留。 */
static void UpdateBigYawTarget(bool hold_search_target)
{
    if (hold_search_target) {
        if (double_yaw.navigation.mode != BOARD_MODE_SPIN) return;
        const float target_rate = Clamp(
            -double_yaw.feedback.chassis_rate,
            -DOUBLE_YAW_BIG_TARGET_MAX_RATE, DOUBLE_YAW_BIG_TARGET_MAX_RATE);
        double_yaw.big_target = WrapAngle(
            double_yaw.big_target + target_rate * double_yaw.dt);
        return;
    }

    const float abs_enc = fabsf(double_yaw.encoder_angle);
    if (double_yaw.big_yaw_follow_hold) {
        if (abs_enc > BIG_YAW_FOLLOW_DEADBAND_OUT_RAD)
            double_yaw.big_yaw_follow_hold = false;
    } else if (abs_enc <= BIG_YAW_FOLLOW_DEADBAND_RAD) {
        double_yaw.big_yaw_follow_hold = true;
    }

    /* 死区内校正量必须为 0：大 Yaw 目标锁在当前相对角，不再追编码器。 */
    float correction =
        double_yaw.big_yaw_follow_hold ? 0.0f : double_yaw.encoder_angle;
    if (double_yaw.navigation.mode == BOARD_MODE_SPIN)
        correction -= double_yaw.feedback.chassis_rate / BIG_YAW_ANGLE_KP;
    double_yaw.big_target = WrapAngle(
        double_yaw.feedback.relative_angle + correction);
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

    /* Pitch RC 位置闭环诊断：stick/tgt/meas 同号且中位能稳住 → 关节/MIT OK；
     * 若 tgt 固定仍慢抬头 → 非 IMU，查关节方向/重力/MIT；imu 仅作对照。 */
    LOGINFO(
        "[pitch-rc] pos=%u stick=%ld tgt=%ld meas=%ld imu=%ld imu_drv=%u",
        (unsigned)DOUBLE_YAW_PITCH_RC_POSITION_MODE,
        DIAG_MRAD(double_yaw.rc_online ?
            RemoteAxis(DOUBLE_YAW_PITCH_RC_CHANNEL) : 0.0f),
        DIAG_MRAD(double_yaw.pitch_target_joint),
        DIAG_MRAD(LingzuPitchJointPosition()),
#if PC_LINK_ENABLE
        DIAG_MRAD(double_yaw.world_pose_valid ? double_yaw.world_pose.pitch : 0.0f),
        (unsigned)double_yaw.pitch_imu_cmd_active
#else
        0L,
        0U
#endif
    );
#if PC_LINK_ENABLE
    LOGINFO(
        "[pc-pitch] mode=%u raw=%ld vel=%ld acc=%ld map=%ld ref=%ld imu=%ld rref=%ld rcmd=%ld",
        (unsigned)double_yaw.pc.command.mode,
        DIAG_MRAD(double_yaw.pc.command.pitch),
        DIAG_MRAD(double_yaw.pc.command.pitch_vel),
        DIAG_MRAD(double_yaw.pc.command.pitch_acc),
        DIAG_MRAD(DOUBLE_YAW_VISION_PITCH_SIGN * double_yaw.pc.command.pitch),
        DIAG_MRAD(double_yaw.world_pitch_output.angle_reference),
        DIAG_MRAD(double_yaw.world_pose_valid ? double_yaw.world_pose.pitch : 0.0f),
        DIAG_MRAD(double_yaw.world_pitch_output.rate_reference),
        DIAG_MRAD(double_yaw.world_pitch_output.rate_cmd));
    {
        const float *q = double_yaw.attitude.q;
        LOGINFO(
            "[q] flu=%ld,%ld,%ld,%ld",
            DIAG_MRAD(q[0]), DIAG_MRAD(q[1]), DIAG_MRAD(q[2]), DIAG_MRAD(q[3]));
    }
#endif

    /* 灵足收发诊断。判读顺序：
     *   1. tx_ok 不涨            → 帧压根没进邮箱
     *   2. tx_ok 涨但 rx_tot=0   → 仅确认入队，检查仲裁重发、应答、接线和电机状态
     *   3. rx_tot 涨但 rx_t2=0   → 电机在回，但不是类型2（协议理解错）
     *   4. rx_t2 涨但 pitch_off=1→ 类型2 收到了，但 motor_id 解析/索引不对
     * rx_mid 是最近一条类型2解出来的 motor_id，正常应等于 GIMBAL_DIRECT_PITCH_ID。
     * last_id 是最近一条扩展帧的原始 ExtId，十六进制打印。 */
    LOGINFO("[lingzu] tx_ok=%lu tx_busy=%lu tx_err=%lu can1_exp=%lu rx_tot=%lu rx_t2=%lu rx_mid=%lu last_id=%08lX",
        (unsigned long)LingzuTxOk, (unsigned long)LingzuTxBusy,
        (unsigned long)LingzuTxErr, (unsigned long)can1_tx_expired,
        (unsigned long)LingzuExtRxTotal,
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
#if PC_LINK_ENABLE
    PublishPcPose();
#endif

    UpdateHome();
#if PC_LINK_ENABLE
    double_yaw.pitch_imu_cmd_active = false;
#endif
    /* 初始化/回零未完成：不吃遥控，避免 pitch/航向/底盘指令积分饱和。 */
    if (double_yaw.home_state != DOUBLE_YAW_HOME_READY) {
        memset(&double_yaw.navigation, 0, sizeof(double_yaw.navigation));
        (void)UpdateSpinYawRate(false, 0.0f, double_yaw.dt, true);
        double_yaw.pitch_velocity_joint = 0.0f;
        double_yaw.command_valid = false;
        double_yaw.active = false;
        double_yaw.was_active = false;
#if PC_LINK_ENABLE
        /* 回中期间只做水平保持，不积分摇杆。 */
        RunManualPitchImu();
#endif
        return;
    }

    UpdateRemoteNavigation();
    if (double_yaw.rc_online) UpdateManualPitchTarget();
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
        double_yaw.big_yaw_follow_hold = false;
        double_yaw.pitch_target_joint = LingzuPitchJointPosition();
        double_yaw.pitch_velocity_joint = 0.0f;
#if PC_LINK_ENABLE
        if (double_yaw.world_pose_valid) {
            double_yaw.manual_pitch_imu_ref = double_yaw.world_pose.pitch;
            double_yaw.manual_pitch_imu_ref_valid = true;
        }
        WorldPitchReset(&double_yaw.world_pitch);
#endif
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
            WorldYawReset(&double_yaw.world);
            memset(&double_yaw.world_output,0,sizeof(double_yaw.world_output));
            double_yaw.world_selected = false;
            double_yaw.world_alignment_valid = false;
            double_yaw.axis_target = double_yaw.imu_yaw_angle;
            PID_clear(&double_yaw.angle_pid);
            PID_clear(&double_yaw.speed_pid);
        }
        double_yaw.search_latched = false;
        double_yaw.last_visual_mode = SP_VISION_IDLE;
#endif
        /* 手动 pitch 由 IMU 闭环跟踪参考（上电为 0）。位置遥控诊断才走关节 MIT。 */
#if PC_LINK_ENABLE
        RunManualPitchImu();
#endif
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
#if !PC_LINK_ENABLE
        /* PC 构建由 RunManualPitchImu 的 IMU 力矩独占；这里再写会覆盖。 */
        LingzuPitchSetTorqueFeedforward(GIMBAL_PITCH_MOTION_TORQUE_FF);
#endif
        AllocateTargets(double_yaw.manual_heading);
        double_yaw.command_valid = true;
    }
#if PC_LINK_ENABLE
    /* 手动和自瞄都按小 Yaw 编码器归中。SEARCH 锁存扫描角时不覆盖。 */
    UpdateBigYawTarget(double_yaw.search_latched && !double_yaw.world_selected);
#else
    UpdateBigYawTarget(false);
    double_yaw.command_valid = true;
#endif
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
        /* 回中态：按编码器角成比例给速度目标；清积分，只用比例把轴带回中位。 */
        const float speed_target = Clamp(-DOUBLE_YAW_HOME_KP * double_yaw.encoder_angle,
            -DOUBLE_YAW_HOME_MAX_RATE, DOUBLE_YAW_HOME_MAX_RATE);
        double_yaw.speed_pid.Iout = 0.0f;
        double_yaw.output = PID_calc(
            &double_yaw.speed_pid, double_yaw.motor_speed, speed_target);
        double_yaw.speed_pid.Iout = 0.0f;
    }
#if PC_LINK_ENABLE
    else if (double_yaw.active && double_yaw.world_selected) {
        double_yaw.output = double_yaw.world_output.valid ? double_yaw.world_output.voltage : 0;
    }
#endif
    else if (double_yaw.active) {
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
        /* 编码器已经在限位上时，不再往外要速度，并清掉往外的速度环积分。 */
        if (double_yaw.encoder_angle >= DOUBLE_YAW_SMALL_LIMIT_RAD) {
            if (speed_target > 0.0f) speed_target = 0.0f;
            if (double_yaw.speed_pid.Iout > 0.0f) double_yaw.speed_pid.Iout = 0.0f;
        } else if (double_yaw.encoder_angle <= -DOUBLE_YAW_SMALL_LIMIT_RAD) {
            if (speed_target < 0.0f) speed_target = 0.0f;
            if (double_yaw.speed_pid.Iout < 0.0f) double_yaw.speed_pid.Iout = 0.0f;
        }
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
        /* 单次 CAN 失败不永久 ERROR：回中退回 WAIT 重试，避免整机卡死。 */
        if (double_yaw.home_state == DOUBLE_YAW_HOME_CENTER ||
            double_yaw.home_state == DOUBLE_YAW_HOME_ERROR)
            double_yaw.home_state = DOUBLE_YAW_HOME_WAIT;
        ResetControl();
        double_yaw.command_valid = false;   // 撤销大 Yaw 目标指令
        double_yaw.navigation.valid = false; // 撤销导航速度发布
        PID_clear(&double_yaw.speed_pid);
    }

#if PITCH_LIMIT_TEST_ENABLE
    /* 机械限位标定：旁路正常 pitch 控制，被动读编码器极值。 */
    PitchLimitTestControlStep();
#else
    /* Pitch：IMU EKF 外环 + MPC/遥控参考；MIT 仅执行。无有效姿态时退回关节目标。 */
    LingzuPitchSetLinkOnline(true);
    /* 姿态无效时关节环保持上电位置，避免用编码器零点代替 IMU 水平。 */
    {
        static bool pitch_joint_synced;
        if (!LingzuPitchMitReady()) {
            pitch_joint_synced = false;
        } else if (!pitch_joint_synced) {
            double_yaw.pitch_target_joint = LingzuPitchJointPosition();
            pitch_joint_synced = true;
        }
    }
#if PC_LINK_ENABLE
    if (double_yaw.pitch_imu_cmd_active && double_yaw.world_pitch_output.valid) {
        /* 掉回关节环时保持 IMU 已经到达的位置，而不是上电时的下垂角。 */
        double_yaw.pitch_target_joint = LingzuPitchJointPosition();
        LingzuPitchSetImuTrack(double_yaw.world_pitch_output.imu_error,
                               double_yaw.world_pitch_output.rate_cmd,
                               double_yaw.world_pitch_output.torque_ff);
    } else {
        LingzuPitchClearImuTrack();
        LingzuPitchSetJointTarget(double_yaw.pitch_target_joint);
        LingzuPitchSetJointVelocity(double_yaw.pitch_velocity_joint);
    }
#else
    LingzuPitchClearImuTrack();
    LingzuPitchSetJointTarget(double_yaw.pitch_target_joint);
    LingzuPitchSetJointVelocity(double_yaw.pitch_velocity_joint);
#endif
    LingzuPitchStep(true, true,
        double_yaw.rc_online ? double_yaw.rc.rc.ch[DOUBLE_YAW_PITCH_RC_CHANNEL] : 0);
#endif

    /* 只发布控制快照；0x550/0x551编码、序号和实际CAN发送由通信任务负责。 */
    BoardLinkPublishNavigation(&double_yaw.navigation);   // 底盘系导航速度 → 下板
    const BigYawCommand_t command = {
        .relative_target_rad = double_yaw.command_valid ? double_yaw.big_target : 0.0f,
#if PC_LINK_ENABLE
        .request = double_yaw.last_visual_mode == SP_VISION_SEARCH ? BIG_YAW_REQUEST_SCAN : BIG_YAW_REQUEST_AIM,
#else
        .request = BIG_YAW_REQUEST_AIM,
#endif
        .valid = double_yaw.command_valid,
    };
    BoardLinkPublishBigYawCommand(&command);   // 大 Yaw 目标航向快照 → 下板
    BoardUpperState_t state = {
        .small_yaw_angle_rad = double_yaw.encoder_angle,
        .pitch_angle_rad = LingzuPitchJointPosition(),
        .valid = !double_yaw.motor.offline,
    };
    if (LingzuPitchOnline()) state.flags |= UPPER_PITCH_ONLINE;
    if (GimbalVisionFireAllowed()) state.flags |= UPPER_AUTO_AIM_ACTIVE;
    uint32_t mask = __get_PRIMASK();
    __disable_irq();
    upper_state_snapshot = state;
    __set_PRIMASK(mask);
#if PC_LINK_ENABLE
    PublishWorldTrace(motor_tx==HAL_OK);
#endif
}

bool GimbalVisionFireAllowed(void)
{
#if PC_LINK_ENABLE
    return double_yaw.active && double_yaw.world_selected &&
        double_yaw.world_output.fire_allowed &&
        double_yaw.pc.command_valid && double_yaw.pc.command.mode == SP_VISION_AIM_FIRE &&
        (uint32_t)(HAL_GetTick()-double_yaw.pc.command_received_ms)<WORLD_YAW_REFERENCE_MAX_AGE_MS &&
        (uint32_t)(HAL_GetTick()-double_yaw.now)<=DOUBLE_YAW_CONTROL_MAX_GAP_MS;
#else
    return false;
#endif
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
static bool big_yaw_cmd_hold; /* 下板对指令误差的粘滞死区 */
static uint32_t last_control_ms;
static uint32_t last_state_command_ms;
static uint32_t home_started_ms;
static uint32_t home_settled_ms;

static void ResetBigYawFollowState(void)
{
    big_yaw_cmd_hold = false;
}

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
     * peer=0 时回零根本不会开始（local_ready 含 peer_online），这是最常见的一种“大Yaw不动”。
     * armed 时 200ms 打航向误差/速度，便于调 BIG_YAW_ANGLE_KP。 */
    {
        static uint32_t last_log_ms;
        static uint8_t printed;
        const uint32_t period_ms = debug.armed ? 200U : 1000U;
        if (!printed || (uint32_t)(now - last_log_ms) >= period_ms) {
            const float err_rad = debug.reference_rad - debug.accumulated_angle_rad;
            printed = 1;
            last_log_ms = now;
            LOGINFO(
                "[bigyaw] motor=%u imu=%u peer=%u cmd=%u st=%u home=%u fault=%u "
                "rel=%ld z=%ld tgt=%ld ref=%ld err=%ld jr=%ld ms=%ld fv=%ld "
                "ready=%u arm=%u tx=%u",
                (unsigned)debug.motor_online, (unsigned)debug.imu_ready,
                (unsigned)debug.peer_online, (unsigned)debug.command_valid,
                (unsigned)debug.driver_state, (unsigned)debug.home_state,
                (unsigned)debug.home_fault,
                (long)(debug.relative_angle_rad * 1000.0f),
                (long)(debug.accumulated_angle_rad * 1000.0f),
                (long)(debug.target_rad * 1000.0f),
                (long)(debug.reference_rad * 1000.0f),
                (long)(err_rad * 1000.0f),
                (long)(debug.joint_rate_target_rad_s * 1000.0f),
                (long)(big_yaw_motor.set.vel * 1000.0f),
                (long)(big_yaw_motor.fdb.vel * 1000.0f),
                (unsigned)debug.ready, (unsigned)debug.armed, (unsigned)debug.tx_ok);
        }
    }
#endif

    if (!debug.configured) {
        ResetBigYawFollowState();
        big_yaw_motor.set.vel = 0.0f;
        debug.armed = false;
        control_active = false;
        return;
    }

    if (debug.home_state != BIG_YAW_HOME_READY) {
        const bool local_ready = debug.motor_online &&
            debug.peer_online && big_yaw_motor.fdb.state == DM_STATE_ENABLE &&
            debug.timing_ok;

        ResetBigYawFollowState();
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
        /* 与上板一致的粘滞死区：|e|≤45° 进入后停跟，须 |e|>60° 才再追。 */
        const float angle_error = WrapAngle(
            command.relative_target_rad - debug.relative_angle_rad);
        const float abs_error = fabsf(angle_error);

        if (big_yaw_cmd_hold) {
            if (abs_error > BIG_YAW_FOLLOW_DEADBAND_OUT_RAD)
                big_yaw_cmd_hold = false;
        } else if (abs_error <= BIG_YAW_FOLLOW_DEADBAND_RAD) {
            big_yaw_cmd_hold = true;
        }

        debug.target_rad = debug.accumulated_angle_rad + angle_error;
        debug.reference_rad = debug.target_rad;
        if (big_yaw_cmd_hold) {
            debug.joint_rate_target_rad_s = 0.0f;
        } else {
            const float joint_vel = BIG_YAW_MOTOR_SIGN * big_yaw_motor.fdb.vel;
            debug.joint_rate_target_rad_s = Limit(
                BIG_YAW_ANGLE_KP * angle_error - BIG_YAW_ANGLE_KD * joint_vel,
                BIG_YAW_SPEED_MAX_RAD_S);
        }
        big_yaw_motor.set.vel = BIG_YAW_MOTOR_SIGN * debug.joint_rate_target_rad_s;
    } else {
        ResetBigYawFollowState();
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
