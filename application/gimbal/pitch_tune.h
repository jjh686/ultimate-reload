#ifndef PITCH_TUNE_H
#define PITCH_TUNE_H

#include <stdint.h>

// 独立于硬件的整定状态机，输入为一次实测，输出为下一次角度指令。
typedef enum {
    PT_IDLE = 0, PT_SETTLE = 1, PT_MOVE = 2, PT_PROBE = 3, PT_RETURN = 4,
    PT_READY = 5, PT_APPLIED = 6, PT_RESTORED = 7, PT_FAILED = 8
} PitchTuneState;

typedef enum {
    PT_OK = 0, PT_OPERATOR = 1, PT_FEEDBACK = 2, PT_START = 3, PT_TRAVEL = 4,
    PT_LOAD = 5, PT_TIMEOUT = 6, PT_STUCK = 7, PT_GRAVITY = 8, PT_MODEL = 9,
    PT_SETTINGS = 10, PT_TIMING = 11
} PitchTuneError;

typedef struct {
    float a, b;
    float angle_kp, speed_kp, speed_ki;
} PitchGains;

typedef struct {
    uint32_t ms;
    float angle, speed, command; // °、°/s、反向前的实际驱动指令（-last_command）
    uint8_t feedback_ok, overload;
} PitchSample;

typedef struct {
    PitchTuneState state;
    PitchTuneError error;
    PitchGains initial, result;
    uint32_t start_ms, last_ms, phase_ms, steady_ms, progress_ms;
    float ref, home_ref, home_angle, span, progress_angle, min_angle, max_angle;
    unsigned point, count;
    float sum_angle, sum_command, first_angle;
    float angle[4], command[4];
    // 速度模型每 50 ms 积分一次。在线累计最小二乘统计量，无需保存整条曲线。
    uint32_t block_ms;
    float v0, last_v, velocity_area, drive_area;
    unsigned blocks;
    float sx, sy, sz, sxx, syy, szz, sxy, sxz, syz;
    float inertia, damping, quality;
} PitchTune;

int PitchTuneRunning(const PitchTune *t);
void PitchTuneBegin(PitchTune *t, const PitchSample *s, const PitchGains *initial,
                    float ref, float min_angle, float max_angle);
void PitchTuneStep(PitchTune *t, const PitchSample *s);
void PitchTuneFail(PitchTune *t, PitchTuneError error);

#endif
