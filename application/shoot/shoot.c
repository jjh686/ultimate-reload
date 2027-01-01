#include "shoot.h"
#include "robot_def.h"

#include "dji_motor.h"
#include "message_center.h"
#include "general_def.h"
#include <math.h>

/* 对于双发射机构的机器人,将下面的数据封装成结构体即可,生成两份shoot应用实例 */
static DJIMotorInstance *friction_l, *friction_r, *loader; //左摩擦轮电机，右摩擦轮电机，拨盘电机
// static servo_instance *lid; 需要增加弹舱盖

static Publisher_t *shoot_pub;
static Shoot_Ctrl_Cmd_s shoot_cmd_recv; // 来自cmd的发射控制信息
static Subscriber_t *shoot_sub;
static Shoot_Upload_Data_s shoot_feedback_data;

// Daemon 注册会预装计数值，首次收到 CAN 反馈后 feed_cnt 才有时间戳。
static uint8_t MotorOnline(const DJIMotorInstance *motor)
{
    return motor->feed_cnt != 0 && DaemonIsOnline(motor->daemon);
}

static void EnableAfterStop(DJIMotorInstance *motor)
{
    if (motor->stop_flag == MOTOR_STOP)
    {
        // 驱动停机期间仍计算 PID，重新使能前清除累积的积分。
        PIDClear(&motor->motor_controller.angle_PID);
        PIDClear(&motor->motor_controller.speed_PID);
        PIDClear(&motor->motor_controller.current_PID);
        DJIMotorEnable(motor);
    }
}

static uint8_t WheelAtSpeed(const DJIMotorInstance *motor, float target)
{
    const float expected = motor->motor_settings.motor_reverse_flag == MOTOR_DIRECTION_REVERSE
                               ? -target : target;
    return fabsf(motor->measure.speed_aps - expected) <= target * FRICTION_READY_TOLERANCE;
}

static uint8_t UpdateFriction(uint8_t enabled)
{
    static uint32_t ready_since;
    static uint8_t ready_timing;
    const uint8_t online = MotorOnline(friction_l) && MotorOnline(friction_r);
    // 未接裁判系统，只使用默认转速。未标定的弹速档位禁止拨弹。
    const uint8_t run = enabled && online && shoot_cmd_recv.friction_mode == FRICTION_ON &&
                        shoot_cmd_recv.bullet_speed == BULLET_SPEED_NONE;
    const float target = run ? FRICTION_DEFAULT_SPEED_APS : 0.0f;

    if (!enabled || !online)
    {
        DJIMotorStop(friction_l);
        DJIMotorStop(friction_r);
    }
    DJIMotorSetRef(friction_l, target);
    DJIMotorSetRef(friction_r, target);
    if (enabled && online)
    {
        EnableAfterStop(friction_l);
        EnableAfterStop(friction_r);
    }

    if (!(target > 0.0f) || !WheelAtSpeed(friction_l, target) || !WheelAtSpeed(friction_r, target))
    {
        ready_timing = 0;
        return 0;
    }
    const uint32_t now = HAL_GetTick();
    if (!ready_timing)
    {
        ready_since = now;
        ready_timing = 1;
    }
    return now - ready_since >= FRICTION_READY_MS;
}

static void ShootPublishFeedback(void)
{
    shoot_feedback_data.loader_current = loader->measure.real_current;
    shoot_feedback_data.loader_angle =
        loader->motor_settings.motor_reverse_flag == MOTOR_DIRECTION_REVERSE
            ? -loader->measure.total_angle : loader->measure.total_angle;
    PubPushMessage(shoot_pub, &shoot_feedback_data);
}

static void LoaderStop(void)
{
    DJIMotorOuterLoop(loader, SPEED_LOOP);
    DJIMotorSetRef(loader, 0);
}

static void LoaderExecute(void)
{
    if (shoot_cmd_recv.load_mode == LOAD_STOP)
    {
        LoaderStop();
        return;
    }

    switch (shoot_cmd_recv.jam_state)
    {
    case ABNORMAL:
        DJIMotorOuterLoop(loader, ANGLE_LOOP);
        DJIMotorSetRef(loader, shoot_cmd_recv.loader_angle_ref);
        return;
    case JAM_RECOVER:
        LoaderStop();
        return;
    case NORMAL:
    case DOUBT:
        break;
    default:
        LoaderStop();
        DJIMotorStop(loader);
        return;
    }

    switch (shoot_cmd_recv.load_mode)
    {
    case LOAD_1_BULLET:
        DJIMotorOuterLoop(loader, ANGLE_LOOP);
        DJIMotorSetRef(loader, shoot_cmd_recv.loader_angle_ref);
        break;
    case LOAD_BURSTFIRE:
        DJIMotorOuterLoop(loader, SPEED_LOOP);
        DJIMotorSetRef(loader, shoot_cmd_recv.shoot_rate * LOADER_STEP_ROTOR_DEG);
        break;
    default:
        LoaderStop();
        break;
    }
}

void ShootInit()
{
    // 左摩擦轮
    Motor_Init_Config_s friction_config = {
        .can_init_config = {
            .can_handle = &hcan2,
        },
        .controller_param_init_config = {
            .speed_PID = {
                .Kp = 20, // 20
                .Ki = 1, // 1
                .Kd = 0,
                .Improve = PID_Integral_Limit,
                .IntegralLimit = 10000,
                .MaxOut = 15000,
            },
            .current_PID = {
                .Kp = 0.7, // 0.7
                .Ki = 0.1, // 0.1
                .Kd = 0,
                .Improve = PID_Integral_Limit,
                .IntegralLimit = 10000,
                .MaxOut = 15000,
            },
        },
        .controller_setting_init_config = {
            .angle_feedback_source = MOTOR_FEED,
            .speed_feedback_source = MOTOR_FEED,

            .outer_loop_type = SPEED_LOOP,
            .close_loop_type = SPEED_LOOP | CURRENT_LOOP,
            .motor_reverse_flag = MOTOR_DIRECTION_REVERSE, // 左摩擦轮反向
        },
        .motor_type = M3508};
    friction_config.can_init_config.tx_id = 1;
    friction_l = DJIMotorInit(&friction_config);

    friction_config.can_init_config.tx_id = 2; // 右摩擦轮,改txid和方向就行
    friction_config.controller_setting_init_config.motor_reverse_flag = MOTOR_DIRECTION_NORMAL;
    friction_r = DJIMotorInit(&friction_config);

    // 42 mm 六弹位拨盘，M3508/C620 直连，PID 和限幅保留旧初值，待实机标定。
    Motor_Init_Config_s loader_config = {
        .can_init_config = {
            .can_handle = &hcan2,
            .tx_id = 3,
        },
        .controller_param_init_config = {
            .angle_PID = {
                .Kp = 10, // 10
                .Ki = 0,
                .Kd = 0,
                .MaxOut = 200,
            },
            .speed_PID = {
                .Kp = 10, // 恢复原有初值, 实机继续整定
                .Ki = 1,
                .Kd = 0,
                .Improve = PID_Integral_Limit,
                .IntegralLimit = 5000,
                .MaxOut = 5000,
            },
            .current_PID = {
                .Kp = 0.7f,
                .Ki = 0.1f,
                .Kd = 0,
                .Improve = PID_Integral_Limit,
                .IntegralLimit = 5000,
                .MaxOut = 5000,
            },
        },
        .controller_setting_init_config = {
            .angle_feedback_source = MOTOR_FEED, .speed_feedback_source = MOTOR_FEED,
            .outer_loop_type = SPEED_LOOP, // 初始化成SPEED_LOOP,让拨盘停在原地,防止拨盘上电时乱转
            .close_loop_type = CURRENT_LOOP | SPEED_LOOP | ANGLE_LOOP,
            .motor_reverse_flag = MOTOR_DIRECTION_NORMAL, // 注意方向设置为拨盘的拨出的击发方向
        },
        .motor_type = M3508
    };
    loader = DJIMotorInit(&loader_config);
    DJIMotorStop(loader);
    DJIMotorStop(friction_l);
    DJIMotorStop(friction_r);

    shoot_pub = PubRegister("shoot_feed", sizeof(Shoot_Upload_Data_s));
    shoot_sub = SubRegister("shoot_cmd", sizeof(Shoot_Ctrl_Cmd_s));
}

/* 机器人发射机构控制核心任务 */
void ShootTask()
{
    const uint8_t enabled = SubGetMessage(shoot_sub, &shoot_cmd_recv) &&
                            shoot_cmd_recv.shoot_mode == SHOOT_ON;
    shoot_feedback_data.friction_ready = UpdateFriction(enabled);

    // CMD 消费上一周期的反馈，执行本周期指令（包括退卡）前再次检查。
    if (!shoot_feedback_data.friction_ready || shoot_cmd_recv.jam_state == JAM_LOCKED)
    {
        DJIMotorStop(loader);
        LoaderStop();
    }
    else
    {
        EnableAfterStop(loader);
        LoaderExecute();
    }

    ShootPublishFeedback();
}
