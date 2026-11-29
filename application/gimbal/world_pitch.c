#include "world_pitch.h"

#include <math.h>
#include <string.h>

static float clamp(float x, float lo, float hi) { return fmaxf(lo, fminf(x, hi)); }

bool WorldPitchConfigValid(const WorldPitchConfig *c)
{
    if (!c || !c->calibrated) return false;
    if (!isfinite(c->angle_kp) || c->angle_kp <= 0) return false;
    if (!isfinite(c->world_rate_max) || c->world_rate_max <= 0) return false;
    if (!isfinite(c->world_accel_max) || c->world_accel_max <= 0) return false;
    if (!isfinite(c->joint_limit) || c->joint_limit <= 0) return false;
    if (!isfinite(c->joint_margin) || c->joint_margin <= 0 ||
        c->joint_margin >= c->joint_limit)
        return false;
    return isfinite(c->j_pitch) && c->j_pitch >= 0;
}

void WorldPitchReset(WorldPitchState *s)
{
    if (s) memset(s, 0, sizeof(*s));
}

static bool input_valid(const WorldPitchInput *in)
{
    if (!in || !in->feedback_valid || !isfinite(in->dt) || in->dt <= 0 || in->dt > 0.03f)
        return false;
    return isfinite(in->imu_pitch) && isfinite(in->imu_pitch_rate);
}

void WorldPitchStep(WorldPitchState *s, const WorldPitchConfig *c,
                    const WorldPitchInput *in, WorldPitchOutput *o)
{
    if (!o) return;
    memset(o, 0, sizeof(*o));
    o->status = WORLD_PITCH_UNCALIBRATED;
    if (!s) return;
    if (!WorldPitchConfigValid(c)) {
        WorldPitchReset(s);
        return;
    }
    o->status = WORLD_PITCH_BAD_FEEDBACK;
    if (!input_valid(in)) {
        WorldPitchReset(s);
        return;
    }
    if (in->command_valid &&
        (!isfinite(in->angle) || !isfinite(in->rate) || !isfinite(in->accel))) {
        WorldPitchReset(s);
        return;
    }
    if (!s->initialized) {
        s->initialized = true;
        s->last_rate_target = in->imu_pitch_rate;
    }

    const uint32_t age = in->now_ms - in->received_ms;
    const bool fresh = in->command_valid && age < WORLD_PITCH_REFERENCE_MAX_AGE_MS;
    if (fresh) {
        if (!s->seen_frame || in->frame != s->last_frame) {
            if (!s->seen_frame ||
                (uint32_t)(in->received_ms - s->last_received_ms) >=
                    WORLD_PITCH_REFERENCE_MAX_AGE_MS)
                s->good_frames = 0;
            if (s->good_frames < WORLD_PITCH_RECOVERY_FRAMES) s->good_frames++;
            s->last_frame = in->frame;
            s->last_received_ms = in->received_ms;
            s->seen_frame = true;
        }
    } else {
        s->good_frames = 0;
    }
    o->tracking = fresh && s->good_frames >= WORLD_PITCH_RECOVERY_FRAMES;

    if (o->tracking) {
        const float t = age * 0.001f;
        o->angle_reference = in->angle + in->rate * t + 0.5f * in->accel * t * t;
        o->rate_reference = in->rate + in->accel * t;
        o->accel_reference = in->accel;
        s->had_tracking = true;
        s->holding = false;
    } else {
        o->status = WORLD_PITCH_ACQUIRING;
        if (!s->had_tracking) return;
        if (!s->holding) {
            s->hold_angle = in->imu_pitch;
            s->hold_rate = in->imu_pitch_rate;
            s->holding = true;
        }
        const float previous = s->hold_rate;
        s->hold_rate += clamp(-s->hold_rate, -c->world_accel_max * in->dt,
                              c->world_accel_max * in->dt);
        s->hold_angle += 0.5f * (previous + s->hold_rate) * in->dt;
        o->angle_reference = s->hold_angle;
        o->rate_reference = s->hold_rate;
        o->accel_reference = (s->hold_rate - previous) / in->dt;
        o->holding = true;
    }

    o->imu_error = o->angle_reference - in->imu_pitch;
    const float requested =
        o->rate_reference + c->angle_kp * o->imu_error;
    float target = clamp(requested, -c->world_rate_max, c->world_rate_max);
    o->limited = fabsf(target - requested) > 1e-5f ||
                 fabsf(o->accel_reference) > c->world_accel_max;

    float ramped = s->last_rate_target +
                   clamp(target - s->last_rate_target, -c->world_accel_max * in->dt,
                         c->world_accel_max * in->dt);
    if (fabsf(ramped - target) > 1e-5f) o->limited = true;
    target = ramped;

    /* Soft approach then hard cut at |imu pitch| limit (high-rate safe). */
    if (target > 0.0f) {
        const float room = c->joint_limit - in->imu_pitch;
        if (room <= 0.0f) {
            target = 0.0f;
            o->limited = true;
        } else if (room < c->joint_margin) {
            target *= room / c->joint_margin;
            o->limited = true;
        }
    } else if (target < 0.0f) {
        const float room = in->imu_pitch + c->joint_limit;
        if (room <= 0.0f) {
            target = 0.0f;
            o->limited = true;
        } else if (room < c->joint_margin) {
            target *= room / c->joint_margin;
            o->limited = true;
        }
    }

    o->rate_cmd = target;
    o->torque_ff = c->j_pitch * o->accel_reference;
    if (!isfinite(o->rate_cmd) || !isfinite(o->torque_ff) || !isfinite(o->imu_error)) {
        memset(o, 0, sizeof(*o));
        o->status = WORLD_PITCH_BAD_FEEDBACK;
        WorldPitchReset(s);
        return;
    }
    s->last_rate_target = target;
    o->valid = true;
    o->status = o->limited ? WORLD_PITCH_LIMITED
                           : (o->tracking ? WORLD_PITCH_TRACKING : WORLD_PITCH_HOLDING);
}
