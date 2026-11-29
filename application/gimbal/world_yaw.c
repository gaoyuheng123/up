#include "world_yaw.h"
#include <math.h>
#include <string.h>

static const float pi = 3.14159265358979323846f;
static float wrap(float x) { return remainderf(x, 2.0f*pi); }
static float clamp(float x, float lo, float hi) { return fmaxf(lo,fminf(x,hi)); }
static void multiply(const float a[4], const float b[4], float o[4])
{
    o[0]=a[0]*b[0]-a[1]*b[1]-a[2]*b[2]-a[3]*b[3];
    o[1]=a[0]*b[1]+a[1]*b[0]+a[2]*b[3]-a[3]*b[2];
    o[2]=a[0]*b[2]-a[1]*b[3]+a[2]*b[0]+a[3]*b[1];
    o[3]=a[0]*b[3]+a[1]*b[2]-a[2]*b[1]+a[3]*b[0];
}
static float heading(const float q[4])
{ return atan2f(2*(q[0]*q[3]+q[1]*q[2]),1-2*(q[2]*q[2]+q[3]*q[3])); }

bool WorldYawObserve(const float q[4], const float gyro[3],
                     float pitch_joint, float small_joint, WorldYawPose *out)
{
    if(!q || !gyro || !out) return false;
    memset(out,0,sizeof(*out));
    if(!isfinite(pitch_joint) || !isfinite(small_joint)) return false;
    float norm=0;
    for(unsigned i=0;i<4;i++) { if(!isfinite(q[i]))return false; norm+=q[i]*q[i]; }
    for(unsigned i=0;i<3;i++) if(!isfinite(gyro[i]) || fabsf(gyro[i])>35)return false;
    if(norm<0.25f || norm>2.25f)return false;
    /* Existing installation: q_I_M = Rz(+90deg), w_M = Rz(-90deg) w_I. */
    const float h=0.7071067811865475f, install[4]={h,0,0,h};
    float m[4];multiply(q,install,m);
    for(unsigned i=0;i<4;i++)m[i]/=sqrtf(norm);
    const float roll=atan2f(2*(m[0]*m[1]+m[2]*m[3]),1-2*(m[1]*m[1]+m[2]*m[2]));
    const float pitch=asinf(clamp(2*(m[0]*m[2]-m[3]*m[1]),-1,1));
    const float cp=cosf(pitch);
    if(fabsf(cp)<0.5f)return false;
    out->yaw=heading(m);out->pitch=pitch;
    out->yaw_rate=(sinf(roll)*(-gyro[0])+cosf(roll)*gyro[2])/cp;
    out->pitch_rate=cosf(roll)*(-gyro[0])-sinf(roll)*gyro[2];
    /* Remove physical pitch, then small-yaw rotation, to get the big platform
     * in the UPPER INS world. Pitch joint positive is up, ZYX pitch is down. */
    const float undo_pitch[4]={cosf(pitch_joint/2),0,sinf(pitch_joint/2),0};
    const float undo_small[4]={cosf(small_joint/2),0,0,-sinf(small_joint/2)};
    float unpitched[4], platform[4];
    multiply(m,undo_pitch,unpitched);multiply(unpitched,undo_small,platform);
    out->pitch_yaw_offset=wrap(out->yaw-heading(unpitched));
    out->platform_yaw=heading(platform);
    out->joint_jacobian=cosf(roll)*cosf(pitch_joint)/cp;
    return isfinite(out->yaw_rate) && out->joint_jacobian>=0.5f;
}

bool WorldYawConfigValid(const WorldYawConfig *c)
{
    if(!c || !c->calibrated)return false;
    const float positive[]={c->angle_kp,c->speed_kp,c->integral_max,c->voltage_max,
        c->world_rate_max,c->world_accel_max,c->brake_accel,c->joint_limit,c->joint_margin,c->ka};
    for(unsigned i=0;i<sizeof(positive)/sizeof(*positive);i++)
        if(!isfinite(positive[i]) || positive[i]<=0)return false;
    return isfinite(c->speed_ki) && c->speed_ki>=0 && isfinite(c->ks) && c->ks>=0 &&
        isfinite(c->kv) && c->kv>=0 && c->joint_margin<c->joint_limit && c->joint_limit<pi;
}
void WorldYawReset(WorldYawState *s) { if(s) memset(s,0,sizeof(*s)); }

static bool input_valid(const WorldYawInput *in)
{
    if(!in || !in->feedback_valid || !isfinite(in->dt) || in->dt<=0 || in->dt>0.03f)return false;
    const float values[]={in->pose.yaw,in->pose.yaw_rate,in->pose.pitch,in->pose.platform_yaw,
        in->pose.joint_jacobian,in->joint_angle,in->joint_rate};
    for(unsigned i=0;i<sizeof(values)/sizeof(*values);i++)if(!isfinite(values[i]))return false;
    return in->pose.joint_jacobian>=0.5f;
}
void WorldYawStep(WorldYawState *s,const WorldYawConfig *c,const WorldYawInput *in,WorldYawOutput *o)
{
    if(!o)return;
    memset(o,0,sizeof(*o));o->status=WORLD_YAW_UNCALIBRATED;
    if(!s)return;
    if(!WorldYawConfigValid(c)){WorldYawReset(s);return;}
    o->status=WORLD_YAW_BAD_FEEDBACK;
    if(!input_valid(in)){WorldYawReset(s);return;}
    /* Invalid command payload is a fault, not an old trajectory to extrapolate. */
    if(in->command_valid && (!isfinite(in->angle)||!isfinite(in->rate)||!isfinite(in->accel)))
    {WorldYawReset(s);return;}
    if(!s->initialized) {
        const PID_Config_t p={.mode=PID_POSITION,.Kp=c->speed_kp,.Ki=c->speed_ki,
            .max_out=c->voltage_max,.max_iout=c->integral_max,.integral_limit=c->integral_max,
            .improve=PID_INTEGRAL_LIMIT|PID_CLAMP_ANTI_WINDUP|PID_TRAPEZOID_INTEGRAL};
        PID_config(&s->speed_pid,&p);s->initialized=true;s->last_rate_target=in->pose.yaw_rate;
    }
    const uint32_t age=in->now_ms-in->received_ms;
    const bool fresh=in->command_valid && age<WORLD_YAW_REFERENCE_MAX_AGE_MS;
    if(fresh) {
        if(!s->seen_frame || in->frame!=s->last_frame) {
            if(!s->seen_frame || (uint32_t)(in->received_ms-s->last_received_ms)>=WORLD_YAW_REFERENCE_MAX_AGE_MS)
                s->good_frames=0;
            if(s->good_frames<WORLD_YAW_RECOVERY_FRAMES)s->good_frames++;
            s->last_frame=in->frame;s->last_received_ms=in->received_ms;s->seen_frame=true;
        }
    } else s->good_frames=0;
    o->tracking=fresh && s->good_frames>=WORLD_YAW_RECOVERY_FRAMES;
    if(o->tracking) {
        const float t=age*0.001f;
        o->angle_reference=wrap(in->angle+in->rate*t+0.5f*in->accel*t*t);
        o->rate_reference=in->rate+in->accel*t;o->accel_reference=in->accel;
        s->had_tracking=true;s->holding=false;
    } else {
        o->status=WORLD_YAW_ACQUIRING;
        if(!s->had_tracking)return;
        if(!s->holding){s->hold_angle=in->pose.yaw;s->hold_rate=in->pose.yaw_rate;s->holding=true;}
        const float previous=s->hold_rate;
        s->hold_rate+=clamp(-s->hold_rate,-c->world_accel_max*in->dt,c->world_accel_max*in->dt);
        s->hold_angle=wrap(s->hold_angle+0.5f*(previous+s->hold_rate)*in->dt);
        o->angle_reference=s->hold_angle;o->rate_reference=s->hold_rate;
        o->accel_reference=(s->hold_rate-previous)/in->dt;o->holding=true;
    }
    const float requested=o->rate_reference+c->angle_kp*wrap(o->angle_reference-in->pose.yaw);
    float target=clamp(requested,-c->world_rate_max,c->world_rate_max);
    o->limited=fabsf(target-requested)>1e-5f || fabsf(o->accel_reference)>c->world_accel_max;
    /* Bound actuator rate changes, including entry/recovery. */
    float ramped=s->last_rate_target+clamp(target-s->last_rate_target,
        -c->world_accel_max*in->dt,c->world_accel_max*in->dt);
    if(fabsf(ramped-target)>1e-5f)o->limited=true;
    target=ramped;
    const float jac=in->pose.joint_jacobian;
    const float platform_rate=in->pose.yaw_rate-jac*in->joint_rate;
    float relative=(target-platform_rate)/jac;
    /* Reserve a fixed margin AND one control period before braking. */
    const float max_joint=c->joint_limit-c->joint_margin;
    const float delay_distance=fabsf(in->joint_rate)*in->dt;
    const float pos=fmaxf(0,max_joint-in->joint_angle-delay_distance);
    const float neg=fmaxf(0,max_joint+in->joint_angle-delay_distance);
    const float safe=clamp(relative,-sqrtf(2*c->brake_accel*neg),sqrtf(2*c->brake_accel*pos));
    if(fabsf(safe-relative)>1e-5f){relative=safe;target=platform_rate+jac*relative;o->limited=true;}
    if(o->limited)o->accel_reference=clamp((target-s->last_rate_target)/in->dt,-c->world_accel_max,c->world_accel_max);
    o->world_rate_target=target;o->relative_rate_reference=relative;
    o->velocity_ff=c->kv*relative;
    o->acceleration_ff=c->ka*o->accel_reference;
    const float static_ff=fabsf(relative)>0.01f?copysignf(c->ks,relative):0;
    const float ff=static_ff+o->velocity_ff+o->acceleration_ff;
    if(!isfinite(ff) || !isfinite(target) || !isfinite(o->angle_reference)) {
        memset(o,0,sizeof(*o));o->status=WORLD_YAW_BAD_FEEDBACK;WorldYawReset(s);return;
    }
    const float old_i=s->speed_pid.Iout;
    float fb=PID_calc_dt(&s->speed_pid,in->pose.yaw_rate,target,in->dt);
    float voltage=fb+ff;
    if(fabsf(voltage)>c->voltage_max) {
        o->limited=true;
        if(voltage*(target-in->pose.yaw_rate)>0) {
            fb-=s->speed_pid.Iout-old_i;s->speed_pid.Iout=old_i;voltage=fb+ff;
        }
    }
    o->voltage=clamp(voltage,-c->voltage_max,c->voltage_max);
    /* Final guard is unconditional and uses the raw encoder. */
    if((in->joint_angle>=c->joint_limit && o->voltage>0) ||
       (in->joint_angle<=-c->joint_limit && o->voltage<0))
    {o->voltage=0;o->limited=true;PID_clear(&s->speed_pid);}
    s->last_rate_target=target;o->valid=true;
    o->fire_allowed=o->tracking && !o->limited;
    o->status=o->limited?WORLD_YAW_LIMITED:(o->tracking?WORLD_YAW_TRACKING:WORLD_YAW_HOLDING);
}
