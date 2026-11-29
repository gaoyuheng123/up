#include <assert.h>
#include <stdio.h>
#define DOUBLE_YAW_DIAG_LOG 0
#include "hardware.h"
#include "../../application/gimbal/double_yaw_control.c"

static int16_t yaw_stick, pitch_stick;
static uint8_t left_switch = RC_SW_MID, right_switch = RC_SW_MID;
static uint16_t keys;
bool RC_ReadSnapshot(RC_ctrl_t *out)
{
    memset(out, 0, sizeof(*out));
    out->rc.s[RC_SW_LEFT] = left_switch;
    out->rc.s[RC_SW_RIGHT] = right_switch;
    out->key.v = keys;
    out->rc.ch[RC_CH_RIGHT_HORIZONTAL] = yaw_stick;
    out->rc.ch[RC_CH_RIGHT_VERTICAL] = pitch_stick;
    return true;
}
void PID_clear(pid_type_def *pid) { memset(pid, 0, sizeof(*pid)); }

int main(void)
{
    assert(fabsf(SpinWaveTarget(-0.5f * DOUBLE_YAW_PI) - 0.5f) < 0.0001f);
    assert(fabsf(SpinWaveTarget(0.0f) - 1.15f) < 0.0001f);
    assert(fabsf(SpinWaveTarget(0.5f * DOUBLE_YAW_PI) - 1.8f) < 0.0001f);
    assert(fabsf(SpinWaveTarget(DOUBLE_YAW_PI) - 1.15f) < 0.0001f);
    assert(fabsf(SpinWaveTarget(1.5f * DOUBLE_YAW_PI) - 0.5f) < 0.0001f);

    double_yaw.home_state = DOUBLE_YAW_HOME_READY;
    double_yaw.timing_ok = true;
    double_yaw.dt = 0.01f;
    double_yaw.encoder_angle = 0.2f;
    double_yaw.imu_yaw_angle = 0.6f;
    double_yaw.imu_yaw_rate = 0.0f;
    double_yaw.feedback.relative_angle = 0.4f;
    double_yaw.feedback.chassis_rate = 1.0f;
    double_yaw.feedback.seen = double_yaw.status.seen = true;
    double_yaw.feedback.flags = DOUBLE_YAW_BIG_READY | DOUBLE_YAW_RATE_VALID;
    double_yaw.speed_feedforward = 0.7f;
    GimbalReference();
    assert(double_yaw.active && double_yaw.command_valid);
    assert(fabsf(double_yaw.manual_heading - 0.6f) < 0.0001f);
    assert(double_yaw.speed_feedforward == 0.0f);
    assert(double_yaw.navigation.mode == BOARD_MODE_FOLLOW && double_yaw.navigation.wz_rad_s > 0.0f);
    assert(double_yaw.big_target > double_yaw.feedback.relative_angle);
    const float follow_wz_before_spin = double_yaw.navigation.wz_rad_s;
    const float big_target_before_spin = double_yaw.big_target;
    right_switch = RC_SW_UP;
    GimbalReference();
    assert(double_yaw.navigation.mode == BOARD_MODE_SPIN);
    assert(double_yaw.big_target < big_target_before_spin);
    assert(double_yaw.navigation.wz_rad_s > 0.0f);
    assert(fabsf(double_yaw.navigation.wz_rad_s - follow_wz_before_spin) <=
           CHASSIS_SPIN_SLEW_RATE * double_yaw.dt + 0.0001f);
    for (unsigned i = 0; i < 400U; ++i) {
        GimbalReference();
        assert(double_yaw.navigation.wz_rad_s > 0.0f);
        if (i > 100U) {
            assert(double_yaw.navigation.wz_rad_s <= CHASSIS_SPIN_WZ_MAX + 0.0001f);
            assert(double_yaw.navigation.wz_rad_s >= CHASSIS_SPIN_WZ_MIN - 0.0001f);
        }
    }
    const float spin_wz_before_keyboard_block = double_yaw.navigation.wz_rad_s;
    left_switch = RC_SW_UP;
    right_switch = RC_SW_UP;
    GimbalReference();
    assert(double_yaw.navigation.mode == BOARD_MODE_NORMAL);
    assert(double_yaw.navigation.wz_rad_s > 0.0f);
    assert(spin_wz_before_keyboard_block - double_yaw.navigation.wz_rad_s <=
           CHASSIS_SPIN_SLEW_RATE * double_yaw.dt + 0.0001f);
    left_switch = RC_SW_DOWN;
    right_switch = RC_SW_DOWN;
    const float spin_wz_before_exit = double_yaw.navigation.wz_rad_s;
    GimbalReference();
    assert(double_yaw.navigation.mode == BOARD_MODE_NORMAL);
    assert(double_yaw.navigation.wz_rad_s >= 0.0f);
    assert(spin_wz_before_exit - double_yaw.navigation.wz_rad_s <=
           CHASSIS_SPIN_SLEW_RATE * double_yaw.dt + 0.0001f);
    for (unsigned i = 0; i < 60U; ++i) GimbalReference();
    assert(double_yaw.navigation.wz_rad_s == 0.0f);
    left_switch = RC_SW_UP;
    keys = KEY_PRESSED_OFFSET_W | KEY_PRESSED_OFFSET_Q;
    GimbalReference();
    assert(double_yaw.navigation.vx_m_s > 0.0f && double_yaw.navigation.wz_rad_s > 0.0f);
    right_switch = RC_SW_UP;
    GimbalReference();
    assert(double_yaw.navigation.vx_m_s == 0.0f && double_yaw.navigation.wz_rad_s == 0.0f);
    left_switch = right_switch = RC_SW_MID;
    keys = 0U;
    yaw_stick = 300;
    GimbalReference();
    const float right_heading = double_yaw.manual_heading;
    yaw_stick = -300;
    GimbalReference();
    assert(right_heading < 0.6f && double_yaw.manual_heading > right_heading);
    yaw_stick = 0;
    pitch_stick = 330;
    const float pitch_before = double_yaw.pitch_target_joint;
    GimbalReference();
    assert(double_yaw.pitch_target_joint > pitch_before);
    const float positive_pitch_velocity = double_yaw.pitch_velocity_joint;
    assert(positive_pitch_velocity > 0.0f && positive_pitch_velocity < DOUBLE_YAW_PITCH_RC_MAX_RATE);
    pitch_stick = -330;
    GimbalReference();
    assert(fabsf(double_yaw.pitch_target_joint - pitch_before) < 0.0001f);
    assert(fabsf(double_yaw.pitch_velocity_joint + positive_pitch_velocity) < 0.0001f);
    pitch_stick = 20;
    GimbalReference();
    assert(double_yaw.pitch_velocity_joint == 0.0f);
    assert(fabsf(double_yaw.pitch_target_joint - pitch_before) < 0.0001f);
    pitch_stick = 660;
    for (unsigned i = 0; i < 200U; ++i) GimbalReference();
    assert(double_yaw.pitch_target_joint == GIMBAL_UPPER_LIMIT_PITCH);
    assert(double_yaw.pitch_velocity_joint == 0.0f);
    pitch_stick = -660;
    for (unsigned i = 0; i < 400U; ++i) GimbalReference();
    assert(double_yaw.pitch_target_joint == GIMBAL_LOWER_LIMIT_PITCH);
    assert(double_yaw.pitch_velocity_joint == 0.0f);
    pitch_stick = 0;
    double_yaw.manual_heading = -2.0f;
    double_yaw.status.seen = double_yaw.feedback.seen = false;
    GimbalReference();
    assert(!double_yaw.active && !double_yaw.command_valid && !double_yaw.navigation.valid);
    assert(double_yaw.home_state == DOUBLE_YAW_HOME_READY);
    double_yaw.status.seen = double_yaw.feedback.seen = true;
    GimbalReference();
    assert(double_yaw.active && double_yaw.command_valid);
    assert(fabsf(double_yaw.manual_heading - 0.6f) < 0.0001f);
    double_yaw.home_state = DOUBLE_YAW_HOME_CENTER;
    double_yaw.status.seen = false;
    GimbalReference();
    assert(double_yaw.home_state == DOUBLE_YAW_HOME_WAIT);
    puts("PASS upper gimbal: yaw reconnect and bounded manual Pitch target");
    return 0;
}
