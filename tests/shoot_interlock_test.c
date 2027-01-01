#include "shoot_test_mocks.h"

// Real task order: CMD consumes last cycle's feedback, then Shoot checks live measurements.
static void cycle(uint32_t elapsed_ms)
{
    tick += elapsed_ms;
    RobotCMDTask();
    ShootTask();
}

static void stopped(void)
{
    assert(loader->stop_flag == MOTOR_STOP);
    assert(loader->motor_settings.outer_loop_type == SPEED_LOOP);
    assert(loader->motor_controller.pid_ref == 0.0f);
}

static void ready_for_burst(void)
{
    cycle(1);
    stopped();
    cycle(FRICTION_READY_MS - 1u);
    stopped();
    cycle(1);
    assert(queued_feedback.friction_ready);
    assert(loader->motor_controller.pid_ref == 0.0f);
    cycle(1);
    assert(loader->stop_flag == MOTOR_ENABLED);
    assert(fabsf(loader->motor_controller.pid_ref -
                 shoot_cmd_send.shoot_rate * 60.0f * (3591.0f / 187.0f)) < 0.01f);
}

int main(void)
{
    init_applications();
    assert(loader->motor_type == M3508 && NUM_PER_CIRCLE == 6);
    assert(ONE_BULLET_DELTA_ANGLE == 60.0f);
    stopped();

    // The wheel watchdog starts positive, but the first wheel frame is still required.
    friction_l->feed_cnt = 0;
    cycle(1);
    cycle(FRICTION_READY_MS);
    stopped();
    assert(!queued_feedback.friction_ready);
    friction_l->feed_cnt = 1;

    // Both the sign and the magnitude must match, including the reversed left wheel.
    friction_l->measure.speed_aps = FRICTION_DEFAULT_SPEED_APS;
    cycle(1);
    cycle(FRICTION_READY_MS);
    stopped();
    friction_l->measure.speed_aps = -FRICTION_DEFAULT_SPEED_APS;
    friction_r->measure.speed_aps = 0;
    cycle(1);
    cycle(FRICTION_READY_MS);
    stopped();
    friction_r->measure.speed_aps = FRICTION_DEFAULT_SPEED_APS;
    cycle(1);
    cycle(FRICTION_READY_MS - 1u);
    stopped();
    friction_r->measure.speed_aps *= 1.2f;
    cycle(1);
    stopped();
    friction_r->measure.speed_aps = FRICTION_DEFAULT_SPEED_APS;
    tick = UINT32_MAX - FRICTION_READY_MS / 2u;
    ready_for_burst(); // Timer wraps; the interrupted interval must not count.

    // A speed dip must take effect even if CMD still sees a ready report.
    friction_l->measure.speed_aps *= 0.5f;
    cycle(1);
    assert(shoot_cmd_send.load_mode == LOAD_BURSTFIRE);
    stopped();
    friction_l->measure.speed_aps = -FRICTION_DEFAULT_SPEED_APS;
    ready_for_burst();

    // Stale in-range speeds are invalid if either wheel drops offline.
    DJIMotorInstance *wheels[] = {friction_l, friction_r};
    for (unsigned i = 0; i < 2; ++i)
    {
        wheels[i]->daemon->temp_count = 0;
        cycle(1);
        stopped();
        assert(!queued_feedback.friction_ready);
        assert(friction_l->stop_flag == MOTOR_STOP && friction_r->stop_flag == MOTOR_STOP);
        wheels[i]->daemon->temp_count = 2;
        ready_for_burst();
    }

    // Switch off while moving. A blocked single request is never replayed when ready.
    remote[TEMP].rc.switch_right_2 = FS_RC_SW_MID;
    cycle(1);
    stopped();
    assert(!queued_feedback.friction_ready && shoot_cmd_send.load_mode == LOAD_STOP);
    remote[TEMP].rc.switch_left_2 = FS_RC_SW_DOWN;
    cycle(1);
    remote[TEMP].rc.switch_right_2 = FS_RC_SW_UP;
    cycle(1);
    cycle(FRICTION_READY_MS);
    cycle(1);
    assert(!single_pending && loader->motor_controller.pid_ref == 0);
    remote[TEMP].rc.switch_left_2 = FS_RC_SW_MID;
    loader->measure.total_angle = 80.0f;
    cycle(1);
    remote[TEMP].rc.switch_left_2 = FS_RC_SW_DOWN;
    cycle(1);
    assert(single_pending && loader->motor_settings.outer_loop_type == ANGLE_LOOP);
    assert(fabsf(loader->motor_controller.pid_ref - (80.0f + 60.0f * 3591.0f / 187.0f)) < 0.01f);

    // The loader watchdog alone does not revoke an otherwise valid command.
    loader->daemon->temp_count = 0;
    cycle(1);
    cycle(1);
    assert(single_pending && loader->stop_flag == MOTOR_ENABLED);
    assert(loader->motor_controller.pid_ref == single_target);
    loader->daemon->temp_count = 2;

    // Losing a wheel during a single still cancels the target and clears old PID state.
    friction_r->daemon->temp_count = 0;
    cycle(1);
    stopped();
    cycle(1);
    stopped();
    assert(!single_pending && !queued_feedback.friction_ready);
    loader->motor_controller.speed_PID.Iout = 123;
    friction_r->daemon->temp_count = 2;
    cycle(1);
    cycle(FRICTION_READY_MS);
    cycle(1);
    assert(loader->motor_controller.speed_PID.Iout == 0);
    assert(!single_pending && loader->motor_controller.pid_ref == 0);

    // Interruption of an active reversal locks it until the operator sends stop.
    remote[TEMP].rc.switch_left_2 = FS_RC_SW_UP;
    loader->measure.real_current = 8000;
    cycle(1);
    cycle(1);
    cycle(JAM_DOUBT_TIME);
    assert(shoot_cmd_send.jam_state == ABNORMAL);
    friction_r->daemon->temp_count = 0;
    cycle(1);
    stopped();
    cycle(1);
    assert(shoot_cmd_send.jam_state == JAM_LOCKED);
    friction_r->daemon->temp_count = 2;
    loader->measure.real_current = 0;
    cycle(1);
    cycle(FRICTION_READY_MS);
    cycle(1);
    stopped();
    assert(shoot_cmd_send.jam_state == JAM_LOCKED);
    remote[TEMP].rc.switch_left_2 = FS_RC_SW_MID;
    cycle(1);
    assert(shoot_cmd_send.jam_state == NORMAL);
    remote[TEMP].rc.switch_left_2 = FS_RC_SW_UP;
    cycle(1);
    assert(loader->motor_controller.pid_ref > 0);

    // Never repeat stale motor references when the current CMD message is absent.
    ShootTask();
    stopped();
    assert(!queued_feedback.friction_ready);
    assert(friction_l->stop_flag == MOTOR_STOP && friction_r->stop_flag == MOTOR_STOP);
    puts("Shoot motor interlock tests passed");
    return 0;
}
