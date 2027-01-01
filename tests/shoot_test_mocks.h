// Host harness: run real CMD and Shoot applications through message mocks.
#ifndef SHOOT_TEST_MOCKS_H
#define SHOOT_TEST_MOCKS_H
#include <assert.h>
#include <stdio.h>
#include <string.h>
#define DISABLE_LOG_SYSTEM 1
#include "../application/cmd/robot_cmd.c"
#include "../application/shoot/shoot.c"

CAN_HandleTypeDef hcan1, hcan2;
UART_HandleTypeDef huart1, huart3;
static FS_RC_ctrl_t remote[2];
static Vision_Recv_s vision;
static DJIMotorInstance motors[3];
static DaemonInstance motor_daemons[3];
static unsigned motor_count;
static uint32_t tick;
static CANCommInstance comm;
static Publisher_t command_pub, feedback_pub, other_pub;
static Subscriber_t command_sub, feedback_sub, other_sub;
static Shoot_Ctrl_Cmd_s queued_command;
static Shoot_Upload_Data_s queued_feedback;
static uint8_t has_command, has_feedback;

uint32_t HAL_GetTick(void) { return tick; }
FS_RC_ctrl_t *FS_RemoteControlInit(UART_HandleTypeDef *handle)
{ (void)handle; return remote; }
Vision_Recv_s *VisionInit(UART_HandleTypeDef *handle)
{ (void)handle; return &vision; }
CANCommInstance *CANCommInit(CANComm_Init_Config_s *config)
{ (void)config; return &comm; }
void *CANCommGet(CANCommInstance *instance)
{ (void)instance; return &chassis_fetch_data; }
void CANCommSend(CANCommInstance *instance, uint8_t *data)
{ (void)instance; (void)data; }
uint8_t DaemonIsOnline(DaemonInstance *daemon) { return daemon->temp_count > 0; }
void PIDClear(PIDInstance *pid) { pid->Iout = 0; }
DJIMotorInstance *DJIMotorInit(Motor_Init_Config_s *config)
{
    assert(motor_count < 3);
    DJIMotorInstance *motor = &motors[motor_count];
    motor->daemon = &motor_daemons[motor_count++];
    motor->daemon->temp_count = 2;
    motor->feed_cnt = 1;
    motor->motor_type = config->motor_type;
    motor->motor_settings = config->controller_setting_init_config;
    return motor;
}
void DJIMotorOuterLoop(DJIMotorInstance *motor, Closeloop_Type_e loop)
{ motor->motor_settings.outer_loop_type = loop; }
void DJIMotorSetRef(DJIMotorInstance *motor, float ref)
{ motor->motor_controller.pid_ref = ref; }
void DJIMotorEnable(DJIMotorInstance *motor) { motor->stop_flag = MOTOR_ENABLED; }
void DJIMotorStop(DJIMotorInstance *motor) { motor->stop_flag = MOTOR_STOP; }
Publisher_t *PubRegister(char *name, uint8_t size)
{
    if (!strcmp(name, "shoot_cmd"))
    { assert(size == sizeof(queued_command)); return &command_pub; }
    if (!strcmp(name, "shoot_feed"))
    { assert(size == sizeof(queued_feedback)); return &feedback_pub; }
    return &other_pub;
}
Subscriber_t *SubRegister(char *name, uint8_t size)
{
    if (!strcmp(name, "shoot_cmd"))
    { assert(size == sizeof(queued_command)); return &command_sub; }
    if (!strcmp(name, "shoot_feed"))
    { assert(size == sizeof(queued_feedback)); return &feedback_sub; }
    return &other_sub;
}
uint8_t SubGetMessage(Subscriber_t *sub, void *data)
{
    if (sub == &command_sub && has_command)
    { memcpy(data, &queued_command, sizeof(queued_command)); has_command = 0; return 1; }
    if (sub == &feedback_sub && has_feedback)
    { memcpy(data, &queued_feedback, sizeof(queued_feedback)); has_feedback = 0; return 1; }
    return 0;
}
uint8_t PubPushMessage(Publisher_t *pub, void *data)
{
    if (pub == &command_pub)
    { memcpy(&queued_command, data, sizeof(queued_command)); has_command = 1; }
    if (pub == &feedback_pub)
    { memcpy(&queued_feedback, data, sizeof(queued_feedback)); has_feedback = 1; }
    return 1;
}

static void init_applications(void)
{
    RobotCMDInit();
    ShootInit();
    remote[TEMP].rc.switch_left_1 = FS_RC_SW_DOWN;
    remote[TEMP].rc.switch_left_2 = FS_RC_SW_UP;
    remote[TEMP].rc.switch_right_1 = FS_RC_SW_MID;
    remote[TEMP].rc.switch_right_2 = FS_RC_SW_UP;
    chassis_fetch_data.rest_heat = 150;
    friction_l->measure.speed_aps = -FRICTION_DEFAULT_SPEED_APS;
    friction_r->measure.speed_aps = FRICTION_DEFAULT_SPEED_APS;
}

// Arm the wheel feedback before a test of the CMD state machine.
static inline void wait_ready(uint32_t now)
{
    const uint8_t requested = remote[TEMP].rc.switch_left_2;
    remote[TEMP].rc.switch_left_2 = FS_RC_SW_MID;
    tick = now - FRICTION_READY_MS;
    RobotCMDTask();
    ShootTask();
    tick = now;
    RobotCMDTask();
    ShootTask();
    assert(queued_feedback.friction_ready);
    remote[TEMP].rc.switch_left_2 = requested;
}

static inline void repeat_command(void)
{
    PubPushMessage(shoot_cmd_pub, &shoot_cmd_send);
    ShootTask();
}

static inline void step(uint32_t now, int16_t current, float angle)
{
    tick = now;
    loader->measure.real_current = current;
    loader->measure.total_angle = angle;
    repeat_command(); // Publish latest feedback, executing the previous command.
    RobotCMDTask();
    ShootTask(); // Execute resulting command; no jam transition occurs here.
}
#endif
