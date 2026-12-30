#include "gimbal.h"
#include "robot_def.h"
#include "dji_motor.h"
#include "ins_task.h"
#include "message_center.h"
#include "general_def.h"
#include "bmi088.h"

static attitude_t *gimba_IMU_data; // 云台IMU数据
static DJIMotorInstance *yaw_motor, *pitch_motor;
static DJIMotorInstance *gimbal_2006; // 云台侧 M2006 电机(CAN2, ID4)
#define GIMBAL_2006_RPM 300.0f       // 旋转速度(转子rpm), 按手感调
static float pitch_current_ff;
static float yaw_speed_ff;
static float last_offset = 0.0f;
static float d_offset;

static float pitch_angle_fb;
static float pitch_rate_fb;
static float yaw_rate_fb;   // yaw角速度反馈(deg/s),由rad/s转换

static Publisher_t *gimbal_pub;                   // 云台应用消息发布者(云台反馈给cmd)
static Subscriber_t *gimbal_sub;                  // cmd控制消息订阅者
static Gimbal_Upload_Data_s gimbal_feedback_data; // 回传给cmd的云台状态信息
static Gimbal_Ctrl_Cmd_s gimbal_cmd_recv;   // 来自cmd的控制信息


//pitch 重力前馈
//volatile int32_t dbg_pitch_spd10;

//yaw轴调参

// volatile int32_t dbg_yaw_err10;     // 角度环误差 ×10 (度)  ← 主曲线
// volatile int32_t dbg_yaw_aout10;    // 角度环输出 ×10 (deg/s) = 速度环目标
// volatile int32_t dbg_yaw_smeas10;   // 速度环反馈 ×10 (deg/s = Gyro[2])
// volatile int32_t dbg_yaw_sref10;    // ③ 速度环实际目标 ×10 (含前馈)
// volatile int32_t dbg_yaw_sout;      // 速度环输出 (电流指令, ±20000)
// volatile int32_t dbg_yaw_siout;     // 速度环积分项
// volatile uint8_t dbg_yaw_stop;      // 1=使能 0=停机
// volatile int16_t dbg_yaw_cur;       // 实际电流

// /* ===== 在线整定 (EmberProbe 里可直接改) ===== */
// volatile int32_t dbg_yaw_akp10 = 80;    // 角度环 Kp = 8.0
// volatile int32_t dbg_yaw_skp10 = 600;   // 速度环 Kp = 60.0 (与GimbalInit一致)
// volatile int32_t dbg_yaw_ski10 = 150;   // 速度环 Ki = 15.0 (与GimbalInit一致)

// /* ===== pitch 观测曲线 ===== */
// volatile int32_t dbg_pitch_err10;    // 角度环误差 ×10 (度)  ← 主曲线
// volatile int32_t dbg_pitch_aout10;   // 角度环输出 ×10 (deg/s) = 速度环目标
// volatile int32_t dbg_pitch_smeas10;  // 速度环反馈 ×10 (deg/s = Gyro[0])
// volatile int32_t dbg_pitch_siout;    // 速度环积分项
// volatile int32_t dbg_pitch_out;

// /* ===== pitch 在线整定 (EmberProbe 里可直接改) ===== */
// volatile int32_t dbg_pitch_akp10 = 100;   // 角度环 Kp = 10.0
// volatile int32_t dbg_pitch_skp10 = 240;   // 速度环 Kp = 24.0 (与GimbalInit一致)
// volatile int32_t dbg_pitch_ski10 = 500;   // 速度环 Ki = 50.0 (与GimbalInit一致)
// volatile int32_t dbg_pitch_ffa   = 8100;  // 前馈 cos 系数
// volatile int32_t dbg_pitch_ffb   = 3200;  // 前馈 sin 系数




// static BMI088Instance *bmi088; // 云台IMU
void GimbalInit()
{   
    gimba_IMU_data = INS_Init(); // IMU先初始化,获取姿态数据指针赋给yaw电机的其他数据来源
    // YAW
    Motor_Init_Config_s yaw_config = {
        .can_init_config = {
            .can_handle = &hcan2,
            .tx_id = 1,
        },
        .controller_param_init_config = {
            .angle_PID = {
                .Kp = 8, // 8
                .Ki = 0,
                .Kd = 0,
                .DeadBand = 0.5,
                .Improve = PID_Trapezoid_Intergral | PID_Integral_Limit | PID_Derivative_On_Measurement,
                .IntegralLimit = 100,

                .MaxOut = 500,
            },
            .speed_PID = {
                .Kp = 150,  // 50
                .Ki = 16, // 200
                .Kd = 0,
                .Improve = PID_Trapezoid_Intergral | PID_Integral_Limit | PID_Derivative_On_Measurement,
                .IntegralLimit = 3000,
                .MaxOut = 20000,
            },
            .other_angle_feedback_ptr = &gimba_IMU_data->YawTotalAngle,
            // 还需要增加角速度额外反馈指针,注意方向,ins_task.md中有c板的bodyframe坐标系说明
            .other_speed_feedback_ptr = &yaw_rate_fb,   // 用转换后的deg/s反馈
            .current_feedforward_ptr = &yaw_speed_ff,
        },
        .controller_setting_init_config = {
            .angle_feedback_source = OTHER_FEED,
            .speed_feedback_source = OTHER_FEED,
            .outer_loop_type = ANGLE_LOOP,
            // .close_loop_type = SPEED_LOOP,
            .close_loop_type = ANGLE_LOOP | SPEED_LOOP,
            .motor_reverse_flag = MOTOR_DIRECTION_NORMAL,
            .feedforward_flag = SPEED_FEEDFORWARD,
        },
        .motor_type = GM6020};
    // PITCH
    Motor_Init_Config_s pitch_config = {
        .can_init_config = {
            .can_handle = &hcan2,
            .tx_id = 2,
        },
        .controller_param_init_config = {
            .angle_PID = {
                .Kp = 10, // 10
                .Ki = 0,
                .Kd = 0,
                .Improve = PID_Trapezoid_Intergral | PID_Integral_Limit | PID_Derivative_On_Measurement,
                .IntegralLimit = 100,
                .MaxOut = 500,
            },
            .speed_PID = {
                .Kp = 50,  // 50
                .Ki = 350, // 350
                .Kd = 0,   // 0
                .Improve = PID_Trapezoid_Intergral | PID_Integral_Limit | PID_Derivative_On_Measurement,
                .IntegralLimit = 2500,
                .MaxOut = 20000,
            },
            .other_angle_feedback_ptr = &pitch_angle_fb,
            // 还需要增加角速度额外反馈指针,注意方向,ins_task.md中有c板的bodyframe坐标系说明
            .other_speed_feedback_ptr = &pitch_rate_fb,
            .current_feedforward_ptr = &pitch_current_ff,
        },
        .motor_type = GM6020,
        .controller_setting_init_config = {
            .angle_feedback_source = OTHER_FEED,
            .speed_feedback_source = OTHER_FEED,
            .outer_loop_type = ANGLE_LOOP,
            .close_loop_type = SPEED_LOOP | ANGLE_LOOP,
            .motor_reverse_flag = MOTOR_DIRECTION_NORMAL,
            .feedforward_flag = CURRENT_FEEDFORWARD,
        },
    };
    // M2006 电机(云台侧扩展), CAN2 ID4; 注意避开已用的 ID: 摩擦轮3508 1/2, 拨盘2006 3
    Motor_Init_Config_s motor2006_config = {
        .can_init_config = {
            .can_handle = &hcan2,
            .tx_id = 4,
        },
        .controller_param_init_config = {
            .angle_PID = {
                .Kp = 10,
                .Ki = 0,
                .Kd = 0,
                .DeadBand = 0.5f,
                .IntegralLimit = 100,
                .Improve = PID_Trapezoid_Intergral | PID_Integral_Limit | PID_Derivative_On_Measurement,
                .MaxOut = 200,
            },
            .speed_PID = {
                .Kp = 10,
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
            .angle_feedback_source = MOTOR_FEED,
            .speed_feedback_source = MOTOR_FEED,
            .outer_loop_type = SPEED_LOOP,
            .close_loop_type = CURRENT_LOOP | SPEED_LOOP | ANGLE_LOOP,
            .motor_reverse_flag = MOTOR_DIRECTION_NORMAL,
        },
        .motor_type = M2006,
    };
    // 电机对total_angle闭环,上电时为零,会保持静止,收到遥控器数据再动
    yaw_motor = DJIMotorInit(&yaw_config);
    pitch_motor = DJIMotorInit(&pitch_config);
    gimbal_2006 = DJIMotorInit(&motor2006_config);

    gimbal_pub = PubRegister("gimbal_feed", sizeof(Gimbal_Upload_Data_s));
    gimbal_sub = SubRegister("gimbal_cmd", sizeof(Gimbal_Ctrl_Cmd_s));
}

/* 机器人云台控制核心任务,后续考虑只保留IMU控制,不再需要电机的反馈 */
void GimbalTask()
{
    // 获取云台控制数据
    // 后续增加未收到数据的处理
    SubGetMessage(gimbal_sub, &gimbal_cmd_recv);

    pitch_angle_fb = gimba_IMU_data->Pitch;
    pitch_rate_fb  = gimba_IMU_data->Gyro[0] * RAD_2_DEGREE;   // IMU Gyro是rad/s,速度环要deg/s
    yaw_rate_fb    = gimba_IMU_data->Gyro[2] * RAD_2_DEGREE;   // 同上


    // @todo:现在已不再需要电机反馈,实际上可以始终使用IMU的姿态数据来作为云台的反馈,yaw电机的offset只是用来跟随底盘
    // 根据控制模式进行电机反馈切换和过渡,视觉模式在robot_cmd模块就已经设置好,gimbal只看yaw_ref和pitch_ref
    switch (gimbal_cmd_recv.gimbal_mode)
    {
    // 停止
    case GIMBAL_ZERO_FORCE:
        DJIMotorStop(yaw_motor);
        DJIMotorStop(pitch_motor);
        DJIMotorStop(gimbal_2006);
        break;
    // 使用陀螺仪的反馈,底盘根据yaw电机的offset跟随云台或视觉模式采用
    case GIMBAL_GYRO_MODE: // 后续只保留此模式
        DJIMotorEnable(yaw_motor);
        DJIMotorEnable(pitch_motor);
        DJIMotorChangeFeed(yaw_motor, ANGLE_LOOP, OTHER_FEED);
        DJIMotorChangeFeed(yaw_motor, SPEED_LOOP, OTHER_FEED);
        DJIMotorChangeFeed(pitch_motor, ANGLE_LOOP, OTHER_FEED);
        DJIMotorChangeFeed(pitch_motor, SPEED_LOOP, OTHER_FEED);
        DJIMotorSetRef(yaw_motor, gimbal_cmd_recv.yaw); // yaw和pitch会在robot_cmd中处理好多圈和单圈
        DJIMotorSetRef(pitch_motor, gimbal_cmd_recv.pitch);
        break;
    // 云台自由模式,使用编码器反馈,底盘和云台分离,仅云台旋转,一般用于调整云台姿态(英雄吊射等)/能量机关
    case GIMBAL_FREE_MODE: // 后续删除,或加入云台追地盘的跟随模式(响应速度更快)
        DJIMotorEnable(yaw_motor);
        DJIMotorEnable(pitch_motor);
        DJIMotorChangeFeed(yaw_motor, ANGLE_LOOP, OTHER_FEED);
        DJIMotorChangeFeed(yaw_motor, SPEED_LOOP, OTHER_FEED);
        DJIMotorChangeFeed(pitch_motor, ANGLE_LOOP, OTHER_FEED);
        DJIMotorChangeFeed(pitch_motor, SPEED_LOOP, OTHER_FEED);
        DJIMotorSetRef(yaw_motor, gimbal_cmd_recv.yaw); // yaw和pitch会在robot_cmd中处理好多圈和单圈
        DJIMotorSetRef(pitch_motor, gimbal_cmd_recv.pitch);
        break;
    default:
        break;
    }

    // 云台侧 M2006: 左开关1 上=停止, 中=顺时针转, 下=逆时针转
    if (gimbal_cmd_recv.gimbal_mode == GIMBAL_ZERO_FORCE || gimbal_cmd_recv.motor2006_dir == 0)
    {
        DJIMotorStop(gimbal_2006);
    }
    else
    {
        DJIMotorEnable(gimbal_2006);
        DJIMotorSetRef(gimbal_2006, (gimbal_cmd_recv.motor2006_dir > 0 ? GIMBAL_2006_RPM : -GIMBAL_2006_RPM));
    }

    // 在合适的地方添加pitch重力补偿前馈力矩
    // 根据IMU姿态/pitch电机角度反馈计算出当前配重下的重力矩
    pitch_current_ff = PITCH_FFA * arm_cos_f32(pitch_angle_fb * DEGREE_2_RAD)
                     - PITCH_FFB * arm_sin_f32(pitch_angle_fb * DEGREE_2_RAD);  

    // 设置反馈数据,主要是imu和yaw的ecd
    gimbal_feedback_data.gimbal_imu_data = *gimba_IMU_data;
    gimbal_feedback_data.yaw_motor_single_round_angle = yaw_motor->measure.angle_single_round;

    //YAW自稳前馈
    d_offset = (gimbal_cmd_recv.offset_angle - last_offset) / 0.001f;
    last_offset = gimbal_cmd_recv.offset_angle;
    yaw_speed_ff = 0.8f * d_offset;

    // // pitch 观测曲线
    // dbg_pitch_err10   = (int32_t)((pitch_motor->motor_controller.angle_PID.Ref - pitch_motor->motor_controller.angle_PID.Measure) * 10.0f);
    // dbg_pitch_aout10  = (int32_t)(pitch_motor->motor_controller.angle_PID.Output * 10.0f);
    // dbg_pitch_smeas10 = (int32_t)(pitch_motor->motor_controller.speed_PID.Measure * 10.0f);
    // dbg_pitch_siout   = (int32_t)pitch_motor->motor_controller.speed_PID.Iout;
    // dbg_pitch_out = (int32_t)pitch_motor->motor_controller.speed_PID.Output;

    /* ===== 在线整定:EmberProbe 改 dbg_* 变量即可实时生效 ===== */
    // yaw PID
    // yaw_motor->motor_controller.angle_PID.Kp = dbg_yaw_akp10 / 10.0f;
    // yaw_motor->motor_controller.speed_PID.Kp = dbg_yaw_skp10 / 10.0f;
    // yaw_motor->motor_controller.speed_PID.Ki = dbg_yaw_ski10 / 10.0f;
    // pitch PID
    // pitch_motor->motor_controller.angle_PID.Kp = dbg_pitch_akp10 / 10.0f;
    // pitch_motor->motor_controller.speed_PID.Kp = dbg_pitch_skp10 / 10.0f;
    // pitch_motor->motor_controller.speed_PID.Ki = dbg_pitch_ski10 / 10.0f;

    // // yaw 观测曲线
    // dbg_yaw_err10   = (int32_t)((yaw_motor->motor_controller.angle_PID.Ref - yaw_motor->motor_controller.angle_PID.Measure) * 10.0f);
    // dbg_yaw_aout10  = (int32_t)(yaw_motor->motor_controller.angle_PID.Output * 10.0f);
    // dbg_yaw_smeas10 = (int32_t)(yaw_motor->motor_controller.speed_PID.Measure * 10.0f);
    // dbg_yaw_sout    = (int32_t)yaw_motor->motor_controller.speed_PID.Output;
    // dbg_yaw_siout   = (int32_t)yaw_motor->motor_controller.speed_PID.Iout;
    // dbg_yaw_cur     = (int16_t)yaw_motor->measure.real_current;
    

    // DJIMotorSetRef(yaw_motor, 80.0f);   // 恒定 300 deg/s

   

    // 推送消息
    PubPushMessage(gimbal_pub, (void *)&gimbal_feedback_data);
}