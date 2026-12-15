#include "arm_control.h"
#include "slave_link.h"
#include <math.h>
#include <string.h>

/* Existing UI limits expressed once in motor coordinates. */
static const float low[]  = {-3.14f,0,-3.14f,-3.14f,-3.14f,-3.14f,-3.14f,-3.14f};
static const float high[] = { 3.14f,3.14f,3.14f,0,3.14f,3.14f,3.14f,3.14f};
static const float follow[] = {-1,-1,1,-1,0.2f,1,1};
static const float ff_cap[] = {0,10,4,2.5f,3,0,0,0};
static arm_status_t arm;
static float goal[MOTOR_NUM], rate[MOTOR_NUM], previous[MOTOR_NUM];
static float bias[4], learned_at[4];
static uint32_t tick, last_cmd, started, last_frame, still_since, zero_at, learn_at;
static bool zero_wait, zero_failed, training;
static uint8_t zero_mask;
static uint32_t zero_rx[MOTOR_NUM];
static uint8_t bad;
uint8_t Arm_BadMask(void) { return bad; }

static float clamp(float v, float lo, float hi)
{
    return fminf(hi, fmaxf(lo, v));
}

static float approach(float x, float y, float step)
{
    return x + clamp(y-x, -step, step);
}

static bool inside(unsigned i, float q)
{
    /* Feedback margin for a resting axis near a soft limit. */
    return isfinite(q) && q >= low[i]-ARM_FEEDBACK_MARGIN && q <= high[i]+ARM_FEEDBACK_MARGIN;
}

static void align(void)
{
    for (unsigned i=0; i<MOTOR_NUM; ++i) {
        previous[i] = Joint_GetPos(i);
        goal[i] = clamp(previous[i], low[i], high[i]);
        rate[i] = 0;
        Joint_SetPos(i, goal[i]);
    }
    last_frame = SlaveLink_GetFrameCount();
    training = false;
    still_since = tick;
}

const arm_status_t *Arm_Status(void) { return &arm; }

void Arm_Init(uint32_t now)
{
    arm = (arm_status_t){ARM_OFF,'M',"OFF",100,1.5f,1,false,false};
    tick = now;
    bad = 0;
    zero_wait = zero_failed = false;
    memset(bias,0,sizeof bias);
    align();
}

/* Never resume a trajectory on reconnection. Keep the last bounded reference.
 * In free drag mode the reference already follows the measured position. */
void Arm_Stop(const char *reason)
{
    if (arm.state == ARM_STARTING) {
        Arm_Disable();
        return;
    }
    if (arm.state != ARM_ACTIVE) return;
    arm.state = ARM_HOLD;
    arm.reason = reason;
    training = false;
    for (unsigned i=0; i<MOTOR_NUM; ++i) {
        goal[i] = Joint_GetPosRef(i);
        rate[i] = 0;
    }
}

void Arm_Disable(void)
{
    Joint_DisableAll();
    for (unsigned i=0; i<MOTOR_NUM; ++i) Joint_Release(i);
    bad = 0;
    arm.state = ARM_OFF;
    arm.reason = zero_failed ? "ZERO_FAIL":"OFF";
    arm.play_ff = false;
    training = false;
}

static bool at_rest(uint32_t now, bool check_limits, uint8_t mask)
{
    for (unsigned i=0; i<MOTOR_NUM; ++i) {
        if (!(mask & (1u<<i))) continue;
        const motor_t *m = Motor_Get(i);
        if (!Motor_Fresh(i,now) || m->fault != 0 || m->state == MOTOR_STATE_RUN ||
            fabsf(m->vel) > 0.08f || (check_limits && !inside(i,m->pos))) return false;
    }
    return true;
}

void Arm_Zero(uint32_t now)
{
    Arm_ZeroSelected(0xFFu, now);
}

void Arm_ZeroSelected(uint8_t mask, uint32_t now)
{
    if (arm.state != ARM_OFF || zero_wait || mask==0u) return;
    if (!at_rest(now,false,mask)) { arm.reason="CHECK_AXIS"; return; }
    zero_at = now;
    zero_wait = true;
    zero_failed = false;
    zero_mask = mask;
    arm.ff = arm.play_ff = training = false;
    memset(bias,0,sizeof bias);
    for (uint8_t i=0; i<MOTOR_NUM; ++i) {
        if (!(mask & (1u<<i))) continue;
        zero_rx[i] = Motor_Get(i)->rx_count;
        if (!Joint_SetZero(i)) zero_failed=true;
    }
    if (zero_failed) {
        arm.state = ARM_FAULT;
        zero_failed = true;
        arm.reason = "ZERO_FAIL";
    } else arm.reason = "ZERO_WAIT";
}

void Arm_Enable(uint32_t now)
{
    if (arm.state != ARM_OFF || zero_wait) return;
    if (zero_failed) { arm.reason="ZERO_FAIL"; return; }
    if (!at_rest(now,true,0xFFu)) { arm.reason = "CHECK_AXIS"; return; }
    align();
    arm.mode = 'M';
    arm.play_ff = false;
    started = now;
    arm.state = ARM_STARTING;
    arm.reason = "START";
    if (Joint_EnableAll(now) != MOTOR_NUM) {
        Arm_Disable();
        arm.state = ARM_FAULT;
        arm.reason = "ENABLE_FAIL";
    }
}

void Arm_Mode(char mode, uint32_t now)
{
    if (arm.state != ARM_ACTIVE && arm.state != ARM_HOLD) return;
    if (mode != 'M' && mode != 'F' && mode != 'O') return;
    if (mode == 'O' && !arm.ff) return;
    if (arm.state == ARM_ACTIVE && arm.mode == mode) return;
    /* Keep position references continuous, including during mode changes. */
    for (unsigned i=0; i<MOTOR_NUM; ++i) {
        goal[i] = Joint_GetPosRef(i);
        rate[i] = 0;
    }
    last_frame = SlaveLink_GetFrameCount();
    last_cmd = still_since = now;
    arm.state = ARM_ACTIVE;
    arm.reason = "OK";
    arm.mode = mode;
    arm.play_ff = training = false;
}

void Arm_Heartbeat(uint32_t now)
{
    if (arm.state != ARM_ACTIVE) return;
    if (arm.mode != 'F' && now-last_cmd >= ARM_MANUAL_MS) Arm_Stop("UI_LOST");
    if (arm.state == ARM_ACTIVE && arm.mode != 'F') last_cmd = now;
}

/* Validate a whole pose before committing any axis. Never clamp a wild
 * packet into a smaller command that can ratchet forward on repeat. */
static bool accept(const float *q, unsigned n)
{
    for (unsigned i=0; i<n; ++i) {
        if (!isfinite(q[i]) || q[i]<low[i] || q[i]>high[i] ||
            fabsf(q[i]-Joint_GetPosRef(i)) > ARM_MAX_REQUEST ||
            fabsf(q[i]-Joint_GetPos(i)) > ARM_MAX_REQUEST + ARM_MAX_LEAD) {
            Arm_Stop("JUMP");
            return false;
        }
    }
    for (unsigned i=0; i<n; ++i) goal[i] = clamp(q[i],low[i],high[i]);
    return true;
}

void Arm_Manual(const float *ui, int axis, uint32_t now)
{
    if (arm.state != ARM_ACTIVE || arm.mode != 'M') return;
    if (now-last_cmd >= ARM_MANUAL_MS) { Arm_Stop("UI_LOST"); return; }
    float q[MOTOR_NUM];
    for (int i=0; i<(int)MOTOR_NUM; ++i)
        q[i] = axis < 0 || axis == i ? (i == 3 ? -ui[i] : ui[i]) : goal[i];
    if (accept(q,MOTOR_NUM)) last_cmd = now;
}

void Arm_Gains(float kp, float kd)
{
    if (kp >= 10 && kp <= ARM_KP_MAX && kd >= 0.2f && kd <= ARM_KD_MAX) {
        arm.kp = kp;
        arm.kd = kd;
    }
}

void Arm_Scale(float scale)
{
    if (scale >= 0.2f && scale <= 1.2f) arm.scale = scale;
}

void Arm_Feedforward(bool enabled, bool playback)
{
    if (playback) arm.play_ff = enabled && arm.mode == 'M' && arm.state == ARM_ACTIVE;
    else arm.ff = enabled;
    if (!enabled) training = false;
    if (!arm.ff && arm.mode == 'O') Arm_Stop("FF_OFF");
}

void Arm_Learn(bool enable, uint32_t now)
{
    training = enable && arm.state == ARM_ACTIVE && arm.mode=='M' && arm.ff && arm.play_ff;
    learn_at = still_since = now;
    if (!enable) memset(bias,0,sizeof bias);
}

/* Original calibrated model. Limit corrections to a neighbourhood of the
 * sampled pose (including J3/J5), not the entire J2/J4 plane. */
static void gravity(float *out, float dt, uint32_t now)
{
    float a = Joint_GetPos(1), b = Joint_GetPos(2), c = a+Joint_GetPos(3), d = Joint_GetPos(4);
    float model[4] = {
        5.0836f*cosf(a)+0.8437f*sinf(a)-2.5028f*cosf(c)+0.132f*sinf(c)-1.7413f,
        0.85f*(-3.0567f*sinf(b)-1.1735f*cosf(b)+0.8606f),
        -1.4141f*cosf(c)-0.2582f*sinf(c)-0.417f,
        0.7f*(-0.359f*sinf(d)-2.542f*cosf(d)+0.538f*sinf(b)-0.132f*cosf(b)+2.417f)
    };
    float distance = 0;
    for (unsigned i=0; i<4; ++i)
        distance = fmaxf(distance,fabsf(Joint_GetPos(i+1)-learned_at[i]));
    float weight = clamp(1-distance/0.30f,0,1);
    if (now-learn_at > 5000u) training=false;
    bool settled = training;
    for (unsigned j=0; j<MOTOR_NUM; ++j) {
        const joint_t *x = Joint_Get(j);
        if (fabsf(x->pos_vel)>0.04f || fabsf(goal[j]-x->target)>0.002f ||
            fabsf(x->target-x->pos)>0.08f || fabsf(x->kp-arm.kp)>0.1f) settled=false;
    }
    for (unsigned i=0; i<4; ++i) {
        unsigned j = i+1;
        float wanted = arm.scale*model[i]+weight*bias[i];
        out[j] = clamp(wanted,-ff_cap[j],ff_cap[j]);
        if (out[j]!=wanted || fabsf(Joint_Get(j)->tor-wanted)>0.02f) settled=false;
    }
    if (!settled) still_since=now;
    else if (now-still_since >= 500u) {
        for (unsigned i=0; i<4; ++i) {
            const joint_t *x=Joint_Get(i+1);
            learned_at[i]=x->pos;
            /* With FF applied, Kp*error is the residual. */
            bias[i]=clamp(weight*bias[i]+0.30f*dt*x->kp*(x->target-x->pos),-0.6f,0.6f);
        }
        if (now-still_since >= 2500u) training=false;
    }
}

static void watch_inputs(uint32_t now)
{
    if (arm.mode != 'F') {
        if (now-last_cmd >= ARM_MANUAL_MS) Arm_Stop("UI_LOST");
        return;
    }
    if (now-last_cmd > SLAVE_LINK_TIMEOUT_MS) { Arm_Stop("MASTER_LOST"); return; }
    if (!SlaveLink_IsAlive(now) || last_frame==SlaveLink_GetFrameCount()) return;
    float q[SLAVE_LINK_MAX_JOINTS];
    if (SlaveLink_GetPositions(q,SLAVE_LINK_MAX_JOINTS) != SLAVE_LINK_MAX_JOINTS) return;
    last_frame = SlaveLink_GetFrameCount();
    for (unsigned i=0; i<SLAVE_LINK_MAX_JOINTS; ++i) q[i] *= follow[i];
    if (accept(q,SLAVE_LINK_MAX_JOINTS)) last_cmd=now;
}

/* One bounded step per tick. A delayed task must not catch up in one jump. */
static float next_ref(unsigned i, float ref, float dt)
{
    float e = goal[i]-ref;
    /* Include one half-step for discrete-time braking near an end stop. */
    float half = 0.5f*ARM_AMAX*dt;
    float speed = fminf(ARM_VMAX,sqrtf(2*ARM_AMAX*fabsf(e)+half*half)-half);
    float wanted = copysignf(fminf(speed, fabsf(e)*12.0f),e);
    rate[i] = approach(rate[i],wanted,ARM_AMAX*dt);
    float next = ref+rate[i]*dt;
    return clamp(next,low[i],high[i]);
}

void Arm_Tick(uint32_t now)
{
    uint32_t elapsed = now-tick;
    tick=now;
    if (zero_wait && now-zero_at >= 300u) {
        zero_wait=false;
        for (unsigned i=0; i<MOTOR_NUM; ++i)
            if ((zero_mask & (1u<<i)) && (!Motor_Fresh(i,now) ||
                Motor_Get(i)->rx_count==zero_rx[i] || fabsf(Joint_GetPos(i))>0.03f)) {
                arm.state=ARM_FAULT;
                zero_failed=true;
                arm.reason="ZERO_FAIL";
            }
        if (arm.state==ARM_OFF) arm.reason=zero_failed ? "ZERO_FAIL":"ZERO_OK";
    }
    if (arm.state==ARM_OFF || (arm.state==ARM_FAULT && !bad)) return;
    if (arm.state==ARM_STARTING) {
        bool ready=true, fail=now-started > MOTOR_RUN_GRACE_MS;
        for (unsigned i=0; i<MOTOR_NUM; ++i) {
            if (!Motor_Confirmed(i,now)) ready=false;
            if (!Motor_Fresh(i,now) || Joint_GetFault(i)>1 || !inside(i,Joint_GetPos(i)) ||
                fabsf(Joint_GetVel(i))>ARM_MAX_SPEED_FB ||
                fabsf(Joint_GetPos(i)-previous[i])>ARM_MAX_FB_STEP) fail=true;
        }
        if (fail) {
            Arm_Disable();
            arm.state=ARM_FAULT;
            arm.reason="ENABLE_FAIL";
            return;
        }
        if (!ready) return;
        align();
        last_cmd=now;
        arm.state=ARM_ACTIVE;
        arm.reason="OK";
    }
    if (elapsed>ARM_MAX_GAP_MS) Arm_Stop("TIMING");
    float dt = elapsed ? 0.001f : 0;
    for (unsigned i=0; i<MOTOR_NUM; ++i) {
        if (bad & (1u<<i)) continue;
        const joint_t *x=Joint_Get(i);
        if (!Motor_Confirmed(i,now) || !inside(i,x->pos) ||
            fabsf(x->pos-previous[i])>ARM_MAX_FB_STEP ||
            fabsf(x->pos_vel)>ARM_MAX_SPEED_FB || fabsf(x->target-x->pos)>ARM_MAX_LEAD) {
            if (arm.state != ARM_FAULT) {
                Arm_Stop("AXIS");
                arm.state=ARM_FAULT;
                arm.reason="AXIS";
            }
            bad |= (uint8_t)(1u<<i);
            Joint_Release(i);
            Joint_Disable(i);
        }
        previous[i]=x->pos;
    }
    if (arm.state==ARM_ACTIVE) watch_inputs(now);
    bool drag = arm.state==ARM_ACTIVE && arm.mode=='O';
    float ff[MOTOR_NUM]={0};
    if (arm.state==ARM_ACTIVE && arm.ff && (drag || (arm.mode=='M' && arm.play_ff)))
        gravity(ff,dt,now);
    for (unsigned i=0; i<MOTOR_NUM; ++i) {
        if (bad & (1u<<i)) continue;
        const joint_t *x=Joint_Get(i);
        float ref=x->target;
        if (drag) {
            /* Do not step the position command while the spring is still loaded. */
            goal[i]=clamp(x->pos,low[i],high[i]);
            ref=x->kp>0 ? next_ref(i,ref,dt) : goal[i];
        } else if (arm.state==ARM_ACTIVE) {
            ref=next_ref(i,ref,dt);
            if (fabsf(ref-x->pos)>ARM_MAX_LEAD) {
                Arm_Stop("LAG");
                ref=x->target;
            }
        }
        float kp=approach(x->kp,drag ? 0 : arm.kp,ARM_KP_RATE*dt);
        float kd=approach(x->kd,drag ? 0.6f : arm.kd,ARM_KD_RATE*dt);
        float torque=approach(x->tor,ff[i],ARM_TOR_RATE*dt);
        Joint_SetMit(i,ref,0,kp,kd,torque);
    }
}
