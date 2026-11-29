#ifndef MECH_FLU_H
#define MECH_FLU_H

/*
 * BMI088 solver (I) → small-yaw mechanical FLU (M).
 *
 * Physical mount (实测):
 *   - 枪管前方 = 机械 +X
 *   - 小Yaw C 板“前方”朝向机械 −X（相对枪管绕共同 Z 转 180°）
 *   - 假定 C 板 Z 仍朝上（仅偏航装反，未倒置）
 *
 * INS 解算轴 I 相对 BMI088 封装轴 B：R_I_B = Rz(−90)
 * （见 IMU_task.c BMI088_BOARD_INSTALL_SPIN_MATRIX）
 *
 * 封装轴 B → 机械 M：R_B_M = Rz(180)（C 板前向 = 枪管后向）
 * ⇒ q_W_M = q_W_I * q_I_M，q_I_M = Rz(+90) = (√½, 0, 0, √½)
 *
 * 等价实现：q_raw = q_I * Rz(−90) 还原封装轴，再 * qz(180) → 机械 FLU。
 *
 * FLU ZYX：低头 pitch>0、抬头 pitch<0（下正上负），与视觉协议一致。
 * 实机：关节角与 flu pitch 同号（+关节=低头）⇒ joint_rate = (+1) * imu_rate。
 */

#ifndef DOUBLE_YAW_PITCH_IMU_TO_JOINT_SIGN
#define DOUBLE_YAW_PITCH_IMU_TO_JOINT_SIGN (1.0f)
#endif

static inline void MechFluQuatMultiply(const float a[4], const float b[4], float o[4])
{
    o[0] = a[0] * b[0] - a[1] * b[1] - a[2] * b[2] - a[3] * b[3];
    o[1] = a[0] * b[1] + a[1] * b[0] + a[2] * b[3] - a[3] * b[2];
    o[2] = a[0] * b[2] - a[1] * b[3] + a[2] * b[0] + a[3] * b[1];
    o[3] = a[0] * b[3] + a[1] * b[2] - a[2] * b[1] + a[3] * b[0];
}

/* q_mech = q_solver * Rz(+90). Not normalized. */
static inline void MechFluFromSolverQ(const float solver_q[4], float q_mech[4])
{
    const float h = 0.7071067811865475f;
    const float rz90[4] = {h, 0.0f, 0.0f, h};
    MechFluQuatMultiply(solver_q, rz90, q_mech);
}

#endif
