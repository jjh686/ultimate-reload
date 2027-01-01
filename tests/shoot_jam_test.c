#include "shoot_test_mocks.h"

static float ref(void) { return loader->motor_controller.pid_ref; }
static void near(float actual, float expected)
{ assert(fabsf(actual - expected) < 0.01f); }

static void reset(uint32_t now)
{
    remote[TEMP].rc.switch_right_1 = FS_RC_SW_UP;
    loader->motor_settings.motor_reverse_flag = MOTOR_DIRECTION_NORMAL;
    step(now - FRICTION_READY_MS - 1u, 0, 0);
    remote[TEMP].rc.switch_right_1 = FS_RC_SW_MID;
    remote[TEMP].rc.switch_left_2 = FS_RC_SW_UP;
    chassis_fetch_data.rest_heat = 150;
    wait_ready(now);
}

int main(void)
{
    init_applications();
    reset(0);
    // First high-current sample at tick 0, exact confirmation boundary, fixed target.
    step(0, 8000, 100.25f);
    assert(shoot_cmd_send.jam_state == DOUBT && doubt_current_time == 0);
    step(29, 8000, 100.25f);
    assert(shoot_cmd_send.jam_state == DOUBT && doubt_current_time == 29);
    step(30, 8000, 100.25f);
    assert(shoot_cmd_send.jam_state == ABNORMAL && jam_retry_count == 1);
    const float target = 100.25f - JAM_BACK_ANGLE * REDUCTION_RATIO_LOADER;
    near(ref(), target); // Includes negative and fractional target.
    step(35, 0, 50.0f);
    assert(shoot_cmd_send.jam_state == ABNORMAL);
    near(ref(), target); // Falling current/moving feedback cannot move the target.
    step(40, 0, target - 2.0f);
    assert(shoot_cmd_send.jam_state == JAM_RECOVER);
    near(ref(), 0);
    step(119, 0, target);
    assert(shoot_cmd_send.jam_state == JAM_RECOVER);
    step(120, 0, target);
    assert(shoot_cmd_send.jam_state == NORMAL);
    near(ref(), shoot_cmd_send.shoot_rate * 360.0f * REDUCTION_RATIO_LOADER / NUM_PER_CIRCLE);
    step(120 + JAM_HEALTHY_RESET_MS - 1, 0, target);
    assert(jam_retry_count == 1);
    step(120 + JAM_HEALTHY_RESET_MS, 0, target);
    assert(jam_retry_count == 0);

    // Discontinuous spikes do not accumulate; threshold itself is not overcurrent.
    reset(1000);
    step(1000, 8000, 0);
    step(1029, (int16_t)JAM_CURRENT_TH, 0);
    assert(shoot_cmd_send.jam_state == NORMAL && doubt_current_time == 0);
    step(1030, 8000, 0);
    step(1059, 8000, 0);
    assert(shoot_cmd_send.jam_state == DOUBT);

    // Negative current retains its sign and uses the same magnitude threshold.
    reset(2000);
    step(2000, -100, 0);
    assert(shoot_fetch_data.loader_current == -100 && shoot_cmd_send.jam_state == NORMAL);
    step(2001, -8000, 0);
    step(2031, -8000, 0);
    assert(shoot_fetch_data.loader_current == -8000 && shoot_cmd_send.jam_state == ABNORMAL);

    // Reverse timeout removes torque and stays locked until stop is commanded.
    step(2031 + JAM_REVERSE_TIMEOUT_MS, 0, 0);
    assert(shoot_cmd_send.jam_state == JAM_LOCKED && loader->stop_flag == MOTOR_STOP);
    step(5000, 0, 0);
    assert(shoot_cmd_send.jam_state == JAM_LOCKED && loader->stop_flag == MOTOR_STOP);
    remote[TEMP].rc.switch_left_2 = FS_RC_SW_MID;
    step(5005, 8000, 0);
    assert(shoot_cmd_send.jam_state == NORMAL && jam_retry_count == 0);
    near(ref(), 0);
    remote[TEMP].rc.switch_left_2 = FS_RC_SW_UP;
    step(5010, 0, 0);
    assert(loader->stop_flag == MOTOR_ENABLED);

    // Continuous re-jams permit only the configured number of reverse attempts.
    reset(6000);
    uint32_t now = 6000;
    float position = 0;
    for (unsigned i = 0; i < JAM_MAX_RETRIES; ++i)
    {
        step(now, 8000, position);
        now += JAM_DOUBT_TIME;
        step(now, 8000, position);
        assert(shoot_cmd_send.jam_state == ABNORMAL && jam_retry_count == i + 1);
        position = ref();
        step(++now, 8000, position);
        assert(shoot_cmd_send.jam_state == JAM_RECOVER);
        now += JAM_RECOVER_MS;
        step(now, 8000, position);
        assert(shoot_cmd_send.jam_state == NORMAL);
        ++now;
    }
    step(now, 8000, position);
    step(now + JAM_DOUBT_TIME, 8000, position);
    assert(shoot_cmd_send.jam_state == JAM_LOCKED && loader->stop_flag == MOTOR_STOP);

    // Emergency stop overrides recovery and clears all motor references.
    reset(8000);
    step(8000, 8000, 0);
    step(8030, 8000, 0);
    remote[TEMP].rc.switch_right_1 = FS_RC_SW_UP;
    remote[TEMP].rc.switch_right_2 = FS_RC_SW_UP;
    step(8031, 8000, 0);
    assert(shoot_cmd_send.jam_state == NORMAL && doubt_current_time == 0);
    assert(loader->stop_flag == MOTOR_STOP && friction_l->stop_flag == MOTOR_STOP);
    near(ref(), 0);
    near(friction_l->motor_controller.pid_ref, 0);
    near(friction_r->motor_controller.pid_ref, 0);

    // Stop/zero-rate commands cancel reversal instead of continuing to move.
    for (unsigned zero_rate = 0; zero_rate < (SHOOT_HEAT_LIMIT_ENABLE ? 2u : 1u); ++zero_rate)
    {
        reset(9000);
        step(9000, 8000, 0);
        step(9030, 8000, 0);
        if (zero_rate) chassis_fetch_data.rest_heat = 0;
        else remote[TEMP].rc.switch_left_2 = FS_RC_SW_MID;
        step(9031, 8000, 0);
        assert(shoot_cmd_send.jam_state == NORMAL && doubt_current_time == 0);
        near(ref(), 0);
    }

    // Single-shot target remains fixed while held and survives jam recovery.
    reset(10000);
    remote[TEMP].rc.switch_left_2 = FS_RC_SW_DOWN;
    step(10000, 0, 100.0f);
    const float single = ref();
    near(single, 100.0f + ONE_BULLET_DELTA_ANGLE * REDUCTION_RATIO_LOADER);
    step(10005, 8000, 150.0f);
    near(ref(), single);
    step(10035, 8000, 150.0f);
    const float reverse = ref();
    step(10040, 0, reverse);
    step(10120, 0, reverse);
    near(ref(), single);
    step(10125, 0, single);
    near(ref(), 0);
    step(10130, 8000, single + 10);
    assert(shoot_cmd_send.jam_state == NORMAL);
    near(ref(), 0); // Holding single-shot does not issue another shot.

    // Reverse motor configuration uses the same logical firing direction.
    reset(11000);
    loader->motor_settings.motor_reverse_flag = MOTOR_DIRECTION_REVERSE;
    step(11000, -8000, -100.0f);
    step(11030, -8000, -100.0f);
    near(ref(), 100.0f - JAM_BACK_ANGLE * REDUCTION_RATIO_LOADER);
    step(11035, 0, -ref());
    assert(shoot_cmd_send.jam_state == JAM_RECOVER);

    // Millisecond counter wrap preserves confirmation and recovery intervals.
    reset(UINT32_MAX - 20u);
    step(UINT32_MAX - 20u, 8000, 0);
    step(8, 8000, 0);
    assert(shoot_cmd_send.jam_state == DOUBT && doubt_current_time == 29);
    step(9, 8000, 0);
    assert(shoot_cmd_send.jam_state == ABNORMAL);
    position = ref();
    step(10, 0, position);
    step(10 + JAM_RECOVER_MS, 0, position);
    assert(shoot_cmd_send.jam_state == NORMAL);

    // Shoot alone cannot detect a jam, complete reversal or advance recovery.
    reset(12000);
    step(12000, 0, 0);
    loader->measure.real_current = 9000;
    for (unsigned i = 0; i < 20; ++i)
    {
        tick += 10;
        repeat_command();
    }
    assert(shoot_cmd_send.jam_state == NORMAL && shoot_cmd_recv.jam_state == NORMAL);
    RobotCMDTask();
    ShootTask();
    assert(shoot_cmd_send.jam_state == DOUBT);
    step(tick + JAM_DOUBT_TIME, 9000, 0);
    assert(shoot_cmd_send.jam_state == ABNORMAL);
    position = ref();
    loader->measure.total_angle = position;
    tick += JAM_REVERSE_TIMEOUT_MS;
    repeat_command();
    assert(shoot_cmd_recv.jam_state == ABNORMAL);
    near(ref(), position); // Arrival is a CMD decision, not a Shoot decision.
    RobotCMDTask();
    ShootTask();
    assert(shoot_cmd_send.jam_state == JAM_RECOVER);
    tick += JAM_RECOVER_MS;
    repeat_command();
    assert(shoot_cmd_recv.jam_state == JAM_RECOVER);
    near(ref(), 0);
    RobotCMDTask();
    ShootTask();
    assert(shoot_cmd_recv.jam_state == NORMAL);
    assert(ref() > 0);

    // No new feedback: stop and restart confirmation from a fresh sample.
    reset(16000);
    step(16000, 8000, 0);
    assert(shoot_cmd_send.jam_state == DOUBT);
    has_feedback = 0;
    tick = 17000;
    RobotCMDTask();
    assert(shoot_cmd_send.jam_state == NORMAL && shoot_cmd_send.load_mode == LOAD_STOP);
    ShootTask();
    near(ref(), 0);
    step(17005, 8000, 0);
    assert(shoot_cmd_send.jam_state == DOUBT && doubt_current_time == 0);

    // Actual scheduler order is CMD first, then Shoot: it consumes last cycle's feedback.
    reset(18000);
    step(18000, 0, 0);
    loader->measure.real_current = 8000;
    tick = 18005;
    RobotCMDTask();
    assert(shoot_cmd_send.jam_state == NORMAL);
    ShootTask();
    tick = 18010;
    RobotCMDTask();
    ShootTask();
    assert(shoot_cmd_send.jam_state == DOUBT);
    tick = 18040;
    RobotCMDTask();
    ShootTask();
    assert(shoot_cmd_send.jam_state == ABNORMAL);
    near(ref(), shoot_cmd_send.loader_angle_ref);

    puts("CMD jam detection and Shoot execution tests passed");
    return 0;
}
