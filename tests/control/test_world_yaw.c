#include <assert.h>
#include <math.h>
#include <stdio.h>
#include "world_yaw.h"

static const float pi = 3.14159265358979323846f;
uint32_t DWT_GetCycleCount(void){return 0;}
float DWT_GetDeltaT(uint32_t *count){(void)count;return 0.01f;}
static WorldYawConfig config(void)
{
    /* Synthetic plant coefficients for tests, never hardware calibration. */
    return (WorldYawConfig){.calibrated=true, .angle_kp=5, .speed_kp=100,
        .speed_ki=10, .integral_max=100, .voltage_max=1000,
        .world_rate_max=4, .world_accel_max=10, .brake_accel=10,
        .joint_limit=1.22173048f, .joint_margin=0.08726646f,
        .ks=0, .kv=10, .ka=20};
}
static WorldYawInput input(uint32_t now)
{
    return (WorldYawInput){.now_ms=now, .received_ms=now, .frame=now,
        .dt=0.01f, .command_valid=true, .feedback_valid=true,
        .pose={.joint_jacobian=1}, .angle=0, .rate=0, .accel=0};
}
static void test_attitude(void)
{
    WorldYawPose pose;
    /* q_W_M = Ry(pitch), q_W_I = q_W_M * Rz(-90deg). */
    for (int i=-2;i<=2;i++) {
        const float p=i*0.2f, c=cosf(p/2), s=sinf(p/2), h=sqrtf(0.5f);
        const float q[4]={c*h,-s*h,s*h,-c*h};
        /* World yaw rate 2 -> mechanical body [-2sin(p),0,2cos(p)]. */
        const float gyro[3]={0, -2*sinf(p), 2*cosf(p)};
        assert(WorldYawObserve(q,gyro,p,0,&pose));
        assert(fabsf(pose.yaw)<1e-5f);
        assert(fabsf(pose.yaw_rate-2)<1e-5f);
        assert(fabsf(pose.platform_yaw)<1e-5f);
        assert(fabsf(pose.joint_jacobian-1)<1e-5f);
        const float pitch_only[3]={-1,0,0};
        assert(WorldYawObserve(q,pitch_only,p,0,&pose));
        assert(fabsf(pose.yaw_rate)<1e-5f);
    }
    float bad[4]={NAN,0,0,0}, zero[3]={0};
    assert(!WorldYawObserve(bad,zero,0,0,&pose));
    const float singular[4]={0.5f,-0.5f,0.5f,-0.5f};
    assert(!WorldYawObserve(singular,zero,pi/2,0,&pose));
}
static void test_mpc_and_platform(void)
{
    WorldYawConfig cfg=config(); WorldYawState state={0}; WorldYawOutput out;
    WorldYawInput in=input(100);
    in.rate=1; in.accel=2; in.pose.yaw_rate=1; in.joint_rate=1;
    for(unsigned i=0;i<3;i++){in.now_ms=in.received_ms=in.frame=100+10*i; WorldYawStep(&state,&cfg,&in,&out);}
    assert(out.tracking);
    assert(fabsf(out.rate_reference-1)<1e-5f);
    assert(fabsf(out.accel_reference-2)<1e-5f);
    assert(fabsf(out.acceleration_ff-40)<1e-4f);
    assert(fabsf(out.relative_rate_reference-1)<1e-4f);
    in.pose.yaw_rate=0; in.joint_rate=-1; /* platform rotates +1, gun stays still */
    WorldYawStep(&state,&cfg,&in,&out);
    assert(fabsf(out.relative_rate_reference)<1e-4f);
    assert(fabsf(out.rate_reference-1)<1e-5f); /* do NOT subtract platform in world loop */
    in.now_ms+=5; /* only post-reception age; no extra MPC horizon */
    WorldYawStep(&state,&cfg,&in,&out);
    assert(fabsf(out.angle_reference-(0.005f+0.5f*2*0.005f*0.005f))<1e-6f);
    assert(fabsf(out.rate_reference-1.01f)<1e-5f);
    in.now_ms=in.received_ms+30;
    WorldYawStep(&state,&cfg,&in,&out);
    assert(!out.tracking && out.holding && !out.fire_allowed);
    in.feedback_valid=false;
    WorldYawStep(&state,&cfg,&in,&out);
    assert(out.voltage==0 && !out.valid);
    cfg.calibrated=false; in.feedback_valid=true;
    WorldYawStep(&state,&cfg,&in,&out);
    assert(out.voltage==0 && !out.valid);
}
static void test_limits_and_wrap(void)
{
    WorldYawConfig cfg=config(); WorldYawState state={0}; WorldYawOutput out;
    WorldYawInput in=input(100); in.pose.yaw=pi-0.01f; in.angle=-pi+0.01f;
    for(unsigned i=0;i<3;i++){in.now_ms=in.received_ms=in.frame=100+i*10;WorldYawStep(&state,&cfg,&in,&out);}
    assert(out.world_rate_target>0 && out.world_rate_target<0.2f);
    in.joint_angle=cfg.joint_limit; in.rate=2;
    WorldYawStep(&state,&cfg,&in,&out);
    assert(out.limited && out.voltage<=0 && !out.fire_allowed);
    in.joint_angle=0;in.angle=NAN;
    WorldYawStep(&state,&cfg,&in,&out);
    assert(!out.valid && out.voltage==0);
    cfg=config();cfg.ka=NAN; assert(!WorldYawConfigValid(&cfg));
    cfg=config();cfg.brake_accel=0;assert(!WorldYawConfigValid(&cfg));
}
static void test_closed_loop(void)
{
    WorldYawConfig cfg=config();WorldYawState state={0};WorldYawOutput out;
    float yaw=0,rate=0,position_error=0,rate_error=0;
    unsigned samples=0;
    for(unsigned i=0;i<1200;i++) {
        const float t=i*0.01f;
        const float platform=0.2f*sinf(0.7f*t), platform_rate=0.14f*cosf(0.7f*t);
        WorldYawInput in=input(100+i*10);
        in.angle=0.4f*sinf(t);in.rate=0.4f*cosf(t);in.accel=-0.4f*sinf(t);
        in.pose.yaw=yaw;in.pose.yaw_rate=rate;in.pose.platform_yaw=platform;
        in.joint_angle=yaw-platform;in.joint_rate=rate-platform_rate;
        WorldYawStep(&state,&cfg,&in,&out);
        /* Independent linear mechanism: voltage = kv*qdot + ka*world_accel.
         * External platform motion is NOT cancelled by mocking the controller. */
        rate+=(out.voltage-cfg.kv*in.joint_rate)/cfg.ka*in.dt;
        yaw+=rate*in.dt;
        assert(isfinite(yaw) && fabsf(in.joint_angle)<cfg.joint_limit);
        if(i>100) {
            position_error+=(in.angle-in.pose.yaw)*(in.angle-in.pose.yaw);
            rate_error+=(in.rate-in.pose.yaw_rate)*(in.rate-in.pose.yaw_rate);
            samples++;
        }
    }
    assert(sqrtf(position_error/samples)<0.03f);
    assert(sqrtf(rate_error/samples)<0.1f);
}
int main(void)
{
    test_attitude();test_mpc_and_platform();test_limits_and_wrap();test_closed_loop();
    puts("PASS world yaw: tilted IMU, MPC v/a, platform decoupling, age, wrap, limits and fail-fast");
}
