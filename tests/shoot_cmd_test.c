#include "shoot_test_mocks.h"

static void update(void)
{
    ++tick;
    RobotCMDTask();
    ShootTask();
}

int main(void)
{
    init_applications();
    remote[TEMP].rc.switch_left_1 = FS_RC_SW_DOWN;
    remote[TEMP].rc.switch_left_2 = FS_RC_SW_UP;
    remote[TEMP].rc.switch_right_1 = FS_RC_SW_MID;
    remote[TEMP].rc.switch_right_2 = FS_RC_SW_UP;
    robot_state = ROBOT_READY;
    wait_ready(0);
    shoot_cmd_send.shoot_mode = SHOOT_OFF; // Startup default before any emergency toggle.

    chassis_fetch_data.rest_heat = 80;
    update();
    assert(shoot_cmd_send.shoot_mode == SHOOT_ON);
    assert(shoot_cmd_send.load_mode == LOAD_BURSTFIRE);
    assert(shoot_cmd_send.friction_mode == FRICTION_ON);
#if SHOOT_HEAT_LIMIT_ENABLE
    assert(shoot_cmd_send.shoot_rate == 3);
#else
    assert(shoot_cmd_send.shoot_rate == SHOOT_FIXED_RATE);
#endif

    // Retain heat protection, including low-heat values that used to wrap to 255.
    const uint8_t heat[] = {0, HEAT_MIN, HEAT_MIN + 1, 40, 49, 50, 80, 150, 255};
#if SHOOT_HEAT_LIMIT_ENABLE
    const float expected[] = {0, 0, RATE_MIN, RATE_MIN, RATE_MIN, RATE_MIN, 3, RATE_MAX, RATE_MAX};
#endif
    for (unsigned i = 0; i < sizeof(heat) / sizeof(heat[0]); ++i)
    {
        chassis_fetch_data.rest_heat = heat[i];
        update();
#if SHOOT_HEAT_LIMIT_ENABLE
        assert(shoot_cmd_send.shoot_rate == expected[i]);
#else
        assert(shoot_cmd_send.shoot_rate == SHOOT_FIXED_RATE);
#endif
    }

    remote[TEMP].rc.switch_left_2 = FS_RC_SW_MID;
    update();
    assert(shoot_cmd_send.load_mode == LOAD_STOP);
    remote[TEMP].rc.switch_left_2 = FS_RC_SW_DOWN;
    update();
    assert(shoot_cmd_send.load_mode == LOAD_1_BULLET);

    remote[TEMP].rc.switch_left_2 = FS_RC_SW_MID;
    remote[TEMP].rc.switch_right_2 = FS_RC_SW_MID;
    update();
    assert(shoot_cmd_send.load_mode == LOAD_STOP);
    assert(shoot_cmd_send.friction_mode == FRICTION_OFF);
    remote[TEMP].rc.switch_left_2 = FS_RC_SW_DOWN;
    update();
    assert(shoot_cmd_send.load_mode == LOAD_STOP && loader->stop_flag == MOTOR_STOP);

    // Emergency wins over active loader/friction switches on every cycle.
    remote[TEMP].rc.switch_left_2 = FS_RC_SW_UP;
    remote[TEMP].rc.switch_right_2 = FS_RC_SW_UP;
    remote[TEMP].rc.switch_right_1 = FS_RC_SW_UP;
    update();
    update();
    assert(robot_state == ROBOT_STOP);
    assert(shoot_cmd_send.shoot_mode == SHOOT_OFF);
    assert(shoot_cmd_send.load_mode == LOAD_STOP);
    assert(shoot_cmd_send.friction_mode == FRICTION_OFF);
    remote[TEMP].rc.switch_right_1 = FS_RC_SW_MID;
    update();
    assert(robot_state == ROBOT_READY && shoot_cmd_send.shoot_mode == SHOOT_ON);

    puts(SHOOT_HEAT_LIMIT_ENABLE ? "shoot command heat-limit tests passed"
                                : "shoot command fixed-rate tests passed");
    return 0;
}
