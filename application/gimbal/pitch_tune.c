#include "pitch_tune.h"
#include <math.h>

#define PT_RAD 0.01745329252f
#define PT_RATE 4.0f          // 斜坡指令速度，°/s
#define PT_PERIOD_MS 600u     // 小幅往复周期
#define PT_BLOCK_MS 50u
#define PT_CYCLES 6u

static float bound(float value, float lo, float hi)
{
    return value < lo ? lo : value > hi ? hi : value;
}

int PitchTuneRunning(const PitchTune *t)
{
    return t->state >= PT_SETTLE && t->state <= PT_RETURN;
}

void PitchTuneFail(PitchTune *t, PitchTuneError error)
{
    t->state = PT_FAILED;
    t->error = error;
}

static PitchTuneError check_sample(const PitchSample *s)
{
    if (!s->feedback_ok || !isfinite(s->angle) || !isfinite(s->speed) || !isfinite(s->command))
        return PT_FEEDBACK;
    if (s->overload || fabsf(s->command) >= 23000.0f)
        return PT_LOAD;
    if (s->angle < -18.0f || s->angle > 4.5f || fabsf(s->speed) > 45.0f)
        return PT_TRAVEL;
    return PT_OK;
}

void PitchTuneBegin(PitchTune *t, const PitchSample *s, const PitchGains *initial,
                    float ref, float min_angle, float max_angle)
{
    const PitchTune empty = {0};
    *t = empty;
    const PitchTuneError err = check_sample(s);
    if (err != PT_OK) {
        PitchTuneFail(t, err);
        return;
    }
    if (!isfinite(initial->a) || !isfinite(initial->b) ||
        !(initial->angle_kp > 0 && initial->angle_kp <= 50 &&
          initial->speed_kp > 0 && initial->speed_kp <= 200 &&
          initial->speed_ki > 0 && initial->speed_ki <= 1000) ||
        !(min_angle < max_angle && min_angle >= -90 && max_angle <= 90)) {
        PitchTuneFail(t, PT_SETTINGS);
        return;
    }
    // 保留原先抵消重力所需的跟踪偏差，避免启动时跳回零点。
    t->span = bound(ref - (min_angle + 3.0f), 0.0f, 12.0f);
    if (!isfinite(ref) || ref > max_angle - 3.0f || ref > 4.0f || t->span < 7.0f ||
        s->angle < -3.0f || s->angle > 2.0f || fabsf(s->speed) > 2.0f ||
        fabsf(ref - s->angle) > 18.0f || fabsf(s->command) < 1.0f) {
        PitchTuneFail(t, PT_START);
        return;
    }
    t->initial = *initial;
    t->min_angle = min_angle;
    t->max_angle = max_angle;
    t->ref = t->home_ref = ref;
    t->home_angle = s->angle;
    t->start_ms = t->last_ms = t->phase_ms = s->ms;
    t->state = PT_SETTLE;
}

// 用实测角度和保持指令拟合 u = A cos(theta) + B sin(theta)。
static int fit_gravity(PitchTune *t)
{
    float cc = 0, cs = 0, ss = 0, cu = 0, su = 0;
    for (unsigned i = 0; i < 4; ++i) {
        const float c = cosf(t->angle[i] * PT_RAD), s = sinf(t->angle[i] * PT_RAD);
        cc += c*c;
        cs += c*s;
        ss += s*s;
        cu += c*t->command[i];
        su += s*t->command[i];
    }
    const float det = cc*ss - cs*cs;
    if (t->angle[0] - t->angle[2] < 5.0f || det < 0.01f)
        return 0;
    const float a = (cu*ss - su*cs) / det, b = (su*cc - cu*cs) / det;
    if (!isfinite(a) || !isfinite(b) || fabsf(a) > 20000 || fabsf(b) > 30000)
        return 0;
    // 在整个软件行程给反馈控制留出余量，包括区间内的极值点。
    const float lo = t->min_angle * PT_RAD, hi = t->max_angle * PT_RAD;
    const float dlo = b*cosf(lo) - a*sinf(lo), dhi = b*cosf(hi) - a*sinf(hi);
    if (fabsf(a*cosf(lo) + b*sinf(lo)) > 20000.0f ||
        fabsf(a*cosf(hi) + b*sinf(hi)) > 20000.0f ||
        (dlo*dhi <= 0 && a*a+b*b > 20000.0f*20000.0f))
        return 0;
    // 两个方向经过中间位置，可发现卡滞、过大的静摩擦或外力干扰。
    for (unsigned i = 0; i < 4; ++i) {
        const float rad = t->angle[i] * PT_RAD;
        if (fabsf(a*cosf(rad) + b*sinf(rad) - t->command[i]) > 600.0f)
            return 0;
    }
    t->result.a = a;
    t->result.b = b;
    return 1;
}

// 扣掉重力后，u ≈ J·dω/dt + D·ω + 常数偏差。
// 对时间窗积分，避免直接对逐帧陀螺仪读数求导。
static void sample_block(PitchTune *t, const PitchSample *s, float dt)
{
    const float rad = s->angle * PT_RAD;
    const float net = s->command - t->result.a*cosf(rad) - t->result.b*sinf(rad);
    t->velocity_area += 0.5f * (t->last_v + s->speed) * dt;
    t->drive_area += net * dt;
    t->last_v = s->speed;
    const uint32_t ms = s->ms - t->block_ms;
    if (ms < PT_BLOCK_MS)
        return;
    const float scale = 1000.0f / ms;
    const float x = (s->speed - t->v0) * scale;
    const float y = t->velocity_area * scale, z = t->drive_area * scale;
    t->blocks++;
    t->sx += x; t->sy += y; t->sz += z;
    t->sxx += x*x; t->syy += y*y; t->szz += z*z;
    t->sxy += x*y; t->sxz += x*z; t->syz += y*z;
    t->block_ms = s->ms;
    t->v0 = s->speed;
    t->velocity_area = t->drive_area = 0;
}

static int fit_speed(PitchTune *t)
{
    if (t->blocks < 40)
        return 0;
    const float n = (float)t->blocks;
    const float xx = t->sxx - t->sx*t->sx/n, yy = t->syy - t->sy*t->sy/n;
    const float zz = t->szz - t->sz*t->sz/n, xy = t->sxy - t->sx*t->sy/n;
    const float xz = t->sxz - t->sx*t->sz/n, yz = t->syz - t->sy*t->sz/n;
    const float det = xx*yy - xy*xy;
    if (xx < 100*n || yy < 2*n || zz < 100*n || det < 0.1f*xx*yy)
        return 0;
    const float j = (xz*yy - yz*xy) / det, d = (yz*xx - xz*xy) / det;
    t->inertia = j;
    t->damping = d;
    t->quality = (j*xz + d*yz) / zz;
    if (!(j > 0 && d > 0 && t->quality >= 0.65f && t->quality <= 1.01f))
        return 0;

    // 一阶速度模型的 PI 零点抵消，目标带宽 40 rad/s。
    // 角度环按速度带宽的 1/5 估计，每次变化限制在原增益的 ±20%。
    const PitchGains *old = &t->initial;
    PitchGains *g = &t->result;
    g->speed_kp = bound(j*40.0f, old->speed_kp*0.8f, old->speed_kp*1.2f);
    g->speed_ki = bound(d*40.0f, old->speed_ki*0.8f, old->speed_ki*1.2f);
    g->angle_kp = bound(g->speed_kp/(5.0f*j), old->angle_kp*0.8f, old->angle_kp*1.2f);
    return 1;
}

static void move_start(PitchTune *t, const PitchSample *s, PitchTuneState state)
{
    t->progress_ms = t->phase_ms = s->ms;
    t->progress_angle = s->angle;
    t->state = state;
}

static void move_ref(PitchTune *t, const PitchSample *s, float dt)
{
    const float target = t->home_ref - (t->point == 4 ? 0.0f : t->point == 2 ? t->span : 0.5f*t->span);
    const float step = PT_RATE * dt;
    if (fabsf(target - t->ref) <= step) {
        t->ref = target;
        t->state = PT_SETTLE;
        t->phase_ms = s->ms;
        t->count = 0;
        return;
    }
    if (s->ms - t->progress_ms >= 900u) {
        const float change = s->angle - t->progress_angle;
        if ((target > t->ref ? change : -change) < 0.35f) {
            PitchTuneFail(t, PT_STUCK);
            return;
        }
        t->progress_angle = s->angle;
        t->progress_ms = s->ms;
    }
    t->ref += bound(target - t->ref, -step, step);
}

static void settle(PitchTune *t, const PitchSample *s)
{
    const uint32_t elapsed = s->ms - t->phase_ms;
    if (elapsed > 3500u) {
        PitchTuneFail(t, PT_TIMEOUT);
        return;
    }
    if (elapsed < 450u || fabsf(s->speed) > 1.5f ||
        (t->count && fabsf(s->angle - t->first_angle) > 0.25f)) {
        t->count = 0;
        return;
    }
    if (!t->count) {
        t->sum_angle = t->sum_command = 0;
        t->first_angle = s->angle;
        t->steady_ms = s->ms;
    }
    t->sum_angle += s->angle;
    t->sum_command += s->command;
    t->count++;
    if (s->ms - t->steady_ms < 400u || t->count < 40)
        return;
    if (t->point == 4) {
        if (fabsf(t->sum_angle/t->count - t->angle[0]) > 2.0f)
            PitchTuneFail(t, PT_STUCK);
        else
            t->state = PT_READY;
        return;
    }
    t->angle[t->point] = t->sum_angle/t->count;
    t->command[t->point] = t->sum_command/t->count;
    if (++t->point < 4) {
        move_start(t, s, PT_MOVE);
    } else if (!fit_gravity(t)) {
        PitchTuneFail(t, PT_GRAVITY);
    } else {
        t->phase_ms = s->ms;
        t->state = PT_PROBE;
    }
}

void PitchTuneStep(PitchTune *t, const PitchSample *s)
{
    if (!PitchTuneRunning(t))
        return;
    const PitchTuneError err = check_sample(s);
    const uint32_t elapsed = s->ms - t->phase_ms, step = s->ms - t->last_ms;
    if (err != PT_OK)
        PitchTuneFail(t, err);
    else if (step > 20u)
        PitchTuneFail(t, PT_TIMING);
    else if (s->ms - t->start_ms > 30000u)
        PitchTuneFail(t, PT_TIMEOUT);
    else if (fabsf((t->ref - t->home_ref) - (s->angle - t->home_angle)) > 9.0f)
        PitchTuneFail(t, PT_TRAVEL);
    if (!PitchTuneRunning(t) || !step)
        return;
    t->last_ms = s->ms;
    const float dt = step * 0.001f;
    if (t->state == PT_SETTLE)
        settle(t, s);
    else if (t->state == PT_MOVE || t->state == PT_RETURN)
        move_ref(t, s, dt);
    else if (t->state == PT_PROBE) {
        // 中点 ±2° 正弦角度指令，舍弃首周期，不直接激励电流或切断闭环。
        const float mid = t->home_ref - 0.5f*t->span;
        if (elapsed >= 2u*PT_PERIOD_MS && t->syy < t->blocks*1.0f) {
            PitchTuneFail(t, PT_STUCK);
            return;
        }
        if (elapsed < PT_PERIOD_MS) {
            t->block_ms = s->ms;
            t->last_v = t->v0 = s->speed;
        } else {
            sample_block(t, s, dt);
        }
        if (elapsed >= PT_CYCLES * PT_PERIOD_MS) {
            t->ref = mid;
            if (!fit_speed(t))
                PitchTuneFail(t, PT_MODEL);
            else
                move_start(t, s, PT_RETURN);
        } else {
            t->ref = mid + 2.0f * sinf(6.2831853f * (elapsed % PT_PERIOD_MS) / PT_PERIOD_MS);
        }
    }
}
