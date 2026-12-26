/**
 * @file chassis.c
 * @author NeoZeng neozng1@hnu.edu.cn
 * @brief 底盘应用,负责接收robot_cmd的控制命令并根据命令进行运动学解算,得到输出
 *        注意底盘采取右手系,对于平面视图,底盘纵向运动的正前方为x正方向;横向运动的左侧为y正方向
 *
 * @version 0.1
 * @date 2022-12-04
 *
 * @copyright Copyright (c) 2022
 *
 */

#include "chassis.h"
#include "robot_def.h"
#include "steering.h"
#include "power_control.h"
#include "message_center.h"
#include "referee_task.h"
#include "general_def.h"
#include "bsp_dwt.h"
#include "referee_UI.h"
#include "arm_math.h"
#include <string.h>

/* 根据robot_def.h中的macro自动计算的参数 */
#define HALF_WHEEL_BASE (WHEEL_BASE / 2.0f)     // 半轴距(纵向)
#define HALF_TRACK_WIDTH (TRACK_WIDTH / 2.0f)   // 半轮距(横向)
#define PERIMETER_WHEEL (RADIUS_WHEEL * 2 * PI) // 轮子周长
// 轮心线速度(mm/s) -> 3508转子转速(rpm): v/(2πR)*60*减速比
#define MMPS_2_ROTOR_RPM (60.0f * REDUCTION_RATIO_WHEEL / PERIMETER_WHEEL)

/* 舵轮底盘的限幅与判断阈值 */
#define SWERVE_SPEED_DEADBAND  20.0f   // 轮心线速度死区(mm/s),低于此值不改变舵向角
#define SWERVE_VXY_MAX         2500.0f // 底盘平移速度限幅(mm/s),约2.5m/s
#define SWERVE_WZ_MAX          600.0f  // 底盘角速度限幅(°/s)

/* 舵轮硬件配置,与实物接线/拨码不符时只需要改这张表 */
typedef struct
{
    CAN_HandleTypeDef *can; // 舵向电机挂载的总线
    uint8_t steer_id;       // 舵向GM6020拨码ID
    uint8_t drive_id;       // 驱动C620闪动ID
    Motor_Reverse_Flag_e steer_reverse; // 舵向电机安装方向
    Motor_Reverse_Flag_e drive_reverse; // 驱动轮安装方向
    float pos_x, pos_y;     // 轮心相对底盘中心的位置(mm),前正/左正
    float steer_offset;     // 舵向机械零位(°)
    float steer_dir;        // 舵向角方向修正(+1/-1)
} SwerveCfg_s;

/*上下板是否成功通信*/
// volatile uint8_t dbg_can_comm_online;

/* 底盘应用包含的模块和信息存储,底盘是单例模式,因此不需要为底盘建立单独的结构体 */
#ifdef CHASSIS_BOARD // 如果是底盘板,使用板载IMU获取底盘转动角速度
#include "can_comm.h"
#include "ins_task.h"
static CANCommInstance *chasiss_can_comm; // 双板通信CAN comm
attitude_t *Chassis_IMU_data;
#endif // CHASSIS_BOARD
#ifdef ONE_BOARD
static Publisher_t *chassis_pub;                    // 用于发布底盘的数据
static Subscriber_t *chassis_sub;                   // 用于订阅底盘的控制命令
#endif                                              // !ONE_BOARD
static Chassis_Ctrl_Cmd_s chassis_cmd_recv;         // 底盘接收到的控制命令
static Chassis_Upload_Data_s chassis_feedback_data; // 底盘回传的反馈数据

static referee_info_t *referee_data;       // 用于获取裁判系统的数据
static Referee_Interactive_info_t ui_data; // UI数据，将底盘中的数据传入此结构体的对应变量中，UI会自动检测是否变化，对应显示UI

static SwerveWheel_s swerve[4]; // 4个舵轮轮组(驱动轮+舵向电机+几何参数)

/* 用于自旋变速策略的时间变量 */
static float sin_t;

/* 下档(NO_FOLLOW): 1=刚拨入下档, 需要把舵向回正到 0°(标定正前) */
static uint8_t nofollow_need_home = 1;



volatile uint16_t dbg_steer_ecd[4];
volatile uint8_t  dbg_steer_online[4]; // 舵向电机在线状态(1在线 0离线), 用DaemonIsOnline判断
volatile float dbg_cmd_vx, dbg_cmd_vy;          // cmd下发的速度(遥控器解析结果)
volatile float dbg_chassis_vx, dbg_chassis_vy;  // 解算用的底盘系速度
volatile float dbg_angle_ref[4];                // 舵向目标角(°)
volatile float dbg_angle_fb[4];                 // 舵向当前角(°)
volatile float dbg_drive_rpm[4];                // 驱动轮目标转速(转子rpm)
volatile float dbg_drive_spd[4];                // 驱动轮实际转速反馈(rpm)
volatile uint8_t dbg_drive_online[4];           // 驱动轮在线状态(1在线 0离线)
volatile float dbg_steer_spd[4];                // 舵向速度环反馈(°/s, speed_aps)
volatile float dbg_steer_aout[4];               // 舵向角度环输出(°/s, 速度环给定)
volatile float dbg_steer_sout[4];               // 舵向速度环输出(下发给6020的值)
/* 私有函数计算的中介变量,设为静态避免参数传递的开销 */
static float chassis_vx, chassis_vy; // 将云台系的速度投影到底盘(mm/s)

/**
 * @brief 舵向角(底盘坐标系,°) -> 舵向电机 total_angle(°)
 */

static inline float SteerAngleToMotor(const SwerveWheel_s *wheel, float angle)
{
    return wheel->steer_dir * angle + wheel->steer_offset;
}

/**
 * @brief 舵向电机 total_angle(°) -> 舵向角(底盘坐标系,°)
 */
static inline float SteerMotorToAngle(const SwerveWheel_s *wheel, float motor_angle)
{
    return wheel->steer_dir * (motor_angle - wheel->steer_offset);
}

/**
 * @brief 把角度折算到 (-180, 180]
 */
static inline float Wrap180(float angle)
{
    angle = fmodf(angle, 360.0f);
    if (angle > 180.0f)
        angle -= 360.0f;
    else if (angle <= -180.0f)
        angle += 360.0f;
    return angle;
}

//上下板是否通信
volatile uint16_t dbg_comm_temp_count;   // daemon 计数: 0=离线, ~100=在线
volatile uint8_t  dbg_comm_update_flag;  // 收到完整帧时置1

void ChassisInit()
{
    static const SwerveCfg_s swerve_cfg[4] = {
        [0] = {.can = &hcan1, .steer_id = 2, .drive_id = 2,
               .steer_reverse = MOTOR_DIRECTION_NORMAL, .drive_reverse = MOTOR_DIRECTION_NORMAL,
               .pos_x = +HALF_WHEEL_BASE, .pos_y = +HALF_TRACK_WIDTH,   // 左前
               .steer_offset = LF_STEER_ECD * ECD_ANGLE_COEF_DJI, .steer_dir = -1.0f},
        [1] = {.can = &hcan1, .steer_id = 4, .drive_id = 4,
               .steer_reverse = MOTOR_DIRECTION_NORMAL, .drive_reverse = MOTOR_DIRECTION_REVERSE,
               .pos_x = +HALF_WHEEL_BASE, .pos_y = -HALF_TRACK_WIDTH,   // 右前
               .steer_offset = RF_STEER_ECD * ECD_ANGLE_COEF_DJI, .steer_dir = -1.0f},
        [2] = {.can = &hcan1, .steer_id = 1 , .drive_id = 1,
               .steer_reverse = MOTOR_DIRECTION_NORMAL, .drive_reverse = MOTOR_DIRECTION_NORMAL,
               .pos_x = -HALF_WHEEL_BASE, .pos_y = +HALF_TRACK_WIDTH,   // 左后
               .steer_offset = LB_STEER_ECD * ECD_ANGLE_COEF_DJI, .steer_dir = -1.0f},
        [3] = {.can = &hcan1, .steer_id = 3, .drive_id = 3,
               .steer_reverse = MOTOR_DIRECTION_NORMAL, .drive_reverse = MOTOR_DIRECTION_REVERSE,
               .pos_x = -HALF_WHEEL_BASE, .pos_y = -HALF_TRACK_WIDTH,   // 右后
               .steer_offset = RB_STEER_ECD * ECD_ANGLE_COEF_DJI, .steer_dir = -1.0f},
    };

    /* ② 电机参数模板 */
    // 3508驱动轮: 走功率控制, 速度环由PowerControl()统一计算
    Motor_Init_Config_s drive_cfg = {
        .can_init_config.can_handle = &hcan1,
        .controller_param_init_config = {
            .speed_PID = {
                .Kp = 5.5,
                .Ki = 0,
                .Kd = 0,
                .IntegralLimit = 3000,
                .Improve = PID_Trapezoid_Intergral | PID_Integral_Limit | PID_Derivative_On_Measurement,
                .MaxOut = 15000,
                .Output_LPF_RC = 0.3,
            },
        },
        .controller_setting_init_config = {
            .angle_feedback_source = MOTOR_FEED,
            .speed_feedback_source = MOTOR_FEED,
            .outer_loop_type = SPEED_LOOP, // 功率控制模块接管,不走普通PID
            .close_loop_type = SPEED_LOOP,
        },
        .motor_type = M3508,
    };
    // GM6020舵向电机: 角度环外环 + 速度环内环, 不参与底盘功率控制
    Motor_Init_Config_s steer_cfg = {
        .can_init_config.can_handle = &hcan1,
        .controller_param_init_config = {
            .angle_PID = {
                .Kp = 8.0f,
                .Ki = 0,
                .Kd = 0,
                .DeadBand = 0.5f,
                .IntegralLimit = 100,
                .Improve = PID_Trapezoid_Intergral | PID_Integral_Limit | PID_Derivative_On_Measurement,
                .MaxOut = 500, // 角度环输出为速度环目标,单位°/s
            },
            .speed_PID = {
                .Kp = 30.0f,
                .Ki = 0.0f,
                .Kd = 0,
                .DeadBand = 6.0f, // 抑制静止时速度反馈量化噪声(1rpm≈6°/s)
                .IntegralLimit = 2500,
                .Improve = PID_Trapezoid_Intergral | PID_Integral_Limit | PID_Derivative_On_Measurement,
                .MaxOut = 20000,
            },
        },
        .controller_setting_init_config = {
            .angle_feedback_source = MOTOR_FEED,
            .speed_feedback_source = MOTOR_FEED,
            .outer_loop_type = ANGLE_LOOP,
            .close_loop_type = ANGLE_LOOP | SPEED_LOOP,
            // motor_reverse_flag 在下面循环里按配置表设置
        },
        .motor_type = GM6020,
    };

    /* ③ 注册4个轮组: 驱动轮 + 舵向电机, 并写入几何/标定参数 */
    for (uint8_t i = 0; i < 4; i++)
    { // 直接速度模式: 舵向电机给角速度(°/s), 不做舵角闭环
        drive_cfg.can_init_config.tx_id = swerve_cfg[i].drive_id;
        drive_cfg.controller_setting_init_config.motor_reverse_flag = swerve_cfg[i].drive_reverse;
        swerve[i].drive = PowerControlInit(&drive_cfg);

        steer_cfg.can_init_config.can_handle = swerve_cfg[i].can;
        steer_cfg.can_init_config.tx_id = swerve_cfg[i].steer_id;
        steer_cfg.controller_setting_init_config.motor_reverse_flag = swerve_cfg[i].steer_reverse;
        swerve[i].steer = DJIMotorInit(&steer_cfg);

        swerve[i].pos_x = swerve_cfg[i].pos_x;
        swerve[i].pos_y = swerve_cfg[i].pos_y;
        swerve[i].steer_offset = swerve_cfg[i].steer_offset;
        swerve[i].steer_dir = swerve_cfg[i].steer_dir;
        // angle_fb / angle_ref 在首次 SwerveUpdateFeedback() 和静止锁定时赋值, 上电不抢方向
    }

    /* ④ 裁判系统 / UI */
    referee_data = UITaskInit(&huart6, &ui_data);

    /* ⑤ 消息中心: 单板用 pub/sub, 双板用 CANComm */
#ifdef CHASSIS_BOARD
    Chassis_IMU_data = INS_Init(); // 底盘IMU初始化

    CANComm_Init_Config_s comm_conf = {
        .can_config = {
            .can_handle = &hcan2,
            .tx_id = 0x311,
            .rx_id = 0x312,
        },
        .recv_data_len = sizeof(Chassis_Ctrl_Cmd_s),
        .send_data_len = sizeof(Chassis_Upload_Data_s),
    };
    chasiss_can_comm = CANCommInit(&comm_conf); // can comm初始化
#endif                                          // CHASSIS_BOARD

#ifdef ONE_BOARD
    chassis_sub = SubRegister("chassis_cmd", sizeof(Chassis_Ctrl_Cmd_s));
    chassis_pub = PubRegister("chassis_feed", sizeof(Chassis_Upload_Data_s));
#endif // ONE_BOARD
}

/**
 * @brief 刷新舵向角反馈(底盘坐标系), 供解算与到位判断使用
 */
static void SwerveUpdateFeedback(void)
{
    for (uint8_t i = 0; i < 4; i++)
        swerve[i].angle_fb = SteerMotorToAngle(&swerve[i], swerve[i].steer->measure.total_angle);
}

/**
 * @brief 舵轮底盘逆运动学解算
 *        输入: chassis_vx / chassis_vy (mm/s, 底盘坐标系) 与 chassis_cmd_recv.wz(°/s)
 *        输出: swerve[i].angle_ref(°) 与 swerve[i].drive_rpm(转子rpm)
 *
 * @note  轮心速度 = 底盘速度 + ω × 轮心位矢(x前向, y左向, z向上);
 *        舵角 = atan2(vy, vx); 舵角差超过90°时把目标角翻转180°并让轮子反转,
 *        保证转向走最短路径; 舵角还在转的过程中按 cos(偏差) 衰减轮速, 避免轮子横着蹭地.
 */
static void SteeringCalculate()
{
    // 刚拨入中档(NO_FOLLOW)且摇杆没动: 先把舵向回正到 0°(标定正前)
    if (chassis_cmd_recv.chassis_mode == CHASSIS_NO_FOLLOW && nofollow_need_home)
    {
        if (chassis_vx * chassis_vx + chassis_vy * chassis_vy >= SWERVE_SPEED_DEADBAND * SWERVE_SPEED_DEADBAND)
        { // 已经有平移指令, 不回正, 直接进入手动
            nofollow_need_home = 0;
        }
        else
        {
            uint8_t all_home = 1;
            for (uint8_t i = 0; i < 4; i++)
            {
                if (fabsf(Wrap180(swerve[i].angle_fb)) > 1.0f)
                    all_home = 0;
                swerve[i].angle_ref = swerve[i].angle_fb + Wrap180(-swerve[i].angle_fb); // 最近的 0°
                swerve[i].drive_rpm = 0.0f;
            }
            if (all_home)
                nofollow_need_home = 0;
            return;
        }
    }

    const float wz_rad = chassis_cmd_recv.wz * DEGREE_2_RAD; // 角速度转弧度

    for (uint8_t i = 0; i < 4; i++)
    {
        // 轮心速度 = 底盘速度 + ω × 位矢
        float vx = chassis_vx - wz_rad * swerve[i].pos_y;
        float vy = chassis_vy + wz_rad * swerve[i].pos_x;
        float spd = sqrtf(vx * vx + vy * vy);

        if (spd < SWERVE_SPEED_DEADBAND)
        { // 轮速太小: 停轮并锁定当前舵角, 避免原地搓胎或上电抢方向
            swerve[i].drive_rpm = 0.0f;
            swerve[i].angle_ref = swerve[i].angle_fb;
            continue;
        }

        // 解算角(°)与就近化: 偏差超过90°就让轮子反向转
        float err = Wrap180(atan2f(vy, vx) * RAD_2_DEGREE - swerve[i].angle_fb);
        float dir = 1.0f;
        if (err > 90.0f)
        {
            err -= 180.0f;
            dir = -1.0f;
        }
        else if (err < -90.0f)
        {
            err += 180.0f;
            dir = -1.0f;
        }

        swerve[i].angle_ref = swerve[i].angle_fb + err; // 相对当前角给目标, 避免total_angle跳变

        // 舵角未到位时按cos衰减轮速(偏差已就近化到±90°内, 故k恒非负)
        float k = arm_cos_f32(err * DEGREE_2_RAD);
        if (k < 0.0f)
            k = 0.0f;
        swerve[i].drive_rpm = dir * k * spd * MMPS_2_ROTOR_RPM;
    }
}

/**
 * @brief 设置电机参考值: 舵向走角度环, 轮毂走速度环
 *
 * @note 轮速只靠解算里的 per-wheel cos 衰减, 不做全局到位闸门
 */
static void LimitChassisOutput()
{
    for (uint8_t i = 0; i < 4; i++)
    {
        DJIMotorSetRef(swerve[i].steer, SteerAngleToMotor(&swerve[i], swerve[i].angle_ref));
        DJIMotorSetRef(swerve[i].drive, swerve[i].drive_rpm);
    }
}

/**
 * @brief 根据每个轮子的速度反馈,计算底盘的实际运动速度,逆运动解算
 *        对于双板的情况,考虑增加来自底盘板IMU的数据
 *
 */
static void EstimateSpeed()
{
    // 根据电机速度和陀螺仪的角速度进行解算,还可以利用加速度计判断是否打滑(如果有)
    // chassis_feedback_data.vx vy wz =
    //  ...
}

/* 机器人底盘控制核心任务 */
void ChassisTask()
{
    // 获取新的控制信息
#ifdef ONE_BOARD
    SubGetMessage(chassis_sub, &chassis_cmd_recv);
#endif
#ifdef CHASSIS_BOARD
    chassis_cmd_recv = *(Chassis_Ctrl_Cmd_s *)CANCommGet(chasiss_can_comm);
    dbg_comm_temp_count  = chasiss_can_comm->comm_daemon->temp_count;
    dbg_comm_update_flag = chasiss_can_comm->update_flag;
#endif // CHASSIS_BOARD

    // 功率限制: 有裁判系统用它的限制, 没接时用默认 50W
    {
        float power_limit = referee_data->GameRobotState.chassis_power_limit;
        if (power_limit < 10.0f) power_limit = 150.0f;
        SetPowerLimit(power_limit);
    }

    if (chassis_cmd_recv.chassis_mode == CHASSIS_ZERO_FORCE)
    { // 如果出现重要模块离线或遥控器设置为急停,让电机停止
        for (uint8_t i = 0; i < 4; i++)
        {
            DJIMotorStop(swerve[i].drive);
            DJIMotorStop(swerve[i].steer);
        }
    }
    else
    { // 正常工作
        for (uint8_t i = 0; i < 4; i++)
        {
            DJIMotorEnable(swerve[i].drive);
            DJIMotorEnable(swerve[i].steer);
        }
    }

    // 根据控制模式设定旋转速度(单位: °/s)
    switch (chassis_cmd_recv.chassis_mode)
    {
    case CHASSIS_NO_FOLLOW: // 底盘不旋转,但维持全向机动,一般用于调整云台姿态
        sin_t = 0.0f;
        chassis_cmd_recv.wz = 0;
        break;
    case CHASSIS_FOLLOW_GIMBAL_YAW: // 跟随云台,以误差角度平方为速度输出
        chassis_cmd_recv.wz = chassis_cmd_recv.offset_angle * fabsf(chassis_cmd_recv.offset_angle);
        break;
    case CHASSIS_ROTATE: // 自旋,同时保持全向机动
        sin_t += 0.005f;
        if (sin_t > 1000.0f)
            sin_t -= 1000.0f;
        float s = arm_sin_f32(2.0f * PI * SPINT_WZ_FREQ_HZ * sin_t);
        chassis_cmd_recv.wz = SPIN_WZ_CENTER_DPS + SPIN_WZ_AMPLITUDE_DPS * s;
        break;
    case CHASSIS_RECOVER: // 小陀螺退出过渡: 保持低速自旋等待对齐, 平移置零
        chassis_cmd_recv.wz = SPIN_WZ_CENTER_DPS * 0.5f;
        chassis_cmd_recv.vx = 0.0f;
        chassis_cmd_recv.vy = 0.0f;
        break;
    default:
        break;
    }
    // 角速度限幅, 防止跟随模式的 offset² 或自旋参数把指令放大到不可实现的程度
    LIMIT_MIN_MAX(chassis_cmd_recv.wz, -SWERVE_WZ_MAX, SWERVE_WZ_MAX);

    // 把云台系的速度投影到底盘坐标系; 自旋模式额外加入前馈角和行进缩放
    if (chassis_cmd_recv.chassis_mode == CHASSIS_NO_FOLLOW)
    {
        // 下档: 上下=前进/后退, 左右=左右平移
        chassis_vx = chassis_cmd_recv.vx;
        chassis_vy = chassis_cmd_recv.vy;
    }
    else
    {
        nofollow_need_home = 1; // 离开下档, 下次再拨入需要重新回正
        float theta = chassis_cmd_recv.offset_angle;
        float translate_scale = 1.0f;
        if (chassis_cmd_recv.chassis_mode == CHASSIS_ROTATE)
        {
            theta += chassis_cmd_recv.wz * SPIN_OFFSET_FF_DELAY;
            translate_scale = SPIN_TRANSLATE_SCALE;
        }
        float cos_theta = arm_cos_f32(theta * DEGREE_2_RAD);
        float sin_theta = arm_sin_f32(theta * DEGREE_2_RAD);
        chassis_vx = (chassis_cmd_recv.vx * cos_theta - chassis_cmd_recv.vy * sin_theta) * translate_scale;
        chassis_vy = (chassis_cmd_recv.vx * sin_theta + chassis_cmd_recv.vy * cos_theta) * translate_scale;
    }

    // 平移速度限幅: 遥控器满量程时指令会超过3508的实际能力, 这里统一钳位
    LIMIT_MIN_MAX(chassis_vx, -SWERVE_VXY_MAX, SWERVE_VXY_MAX);
    LIMIT_MIN_MAX(chassis_vy, -SWERVE_VXY_MAX, SWERVE_VXY_MAX);

    // 舵轮运动学解算 + 下发参考值
    SwerveUpdateFeedback();
    for (uint8_t i = 0; i < 4; i++)
    {
        dbg_steer_ecd[i] = swerve[i].steer->measure.ecd;
        dbg_steer_online[i] = DaemonIsOnline(swerve[i].steer->daemon);
    }
    SteeringCalculate();
    dbg_cmd_vx = chassis_cmd_recv.vx;
    dbg_cmd_vy = chassis_cmd_recv.vy;
    dbg_chassis_vx = chassis_vx;
    dbg_chassis_vy = chassis_vy;
    for (uint8_t i = 0; i < 4; i++)
    {
        dbg_angle_ref[i] = swerve[i].angle_ref;
        dbg_angle_fb[i] = swerve[i].angle_fb;
        dbg_drive_rpm[i] = swerve[i].drive_rpm;
        dbg_drive_spd[i] = swerve[i].drive->measure.speed_aps / 6.0f;
        dbg_drive_online[i] = DaemonIsOnline(swerve[i].drive->daemon);
        dbg_steer_spd[i] = swerve[i].steer->motor_controller.speed_PID.Measure;
        dbg_steer_aout[i] = swerve[i].steer->motor_controller.angle_PID.Output;
        dbg_steer_sout[i] = swerve[i].steer->motor_controller.speed_PID.Output;
    }
    LimitChassisOutput();

    // 根据电机的反馈速度和IMU(如果有)计算真实速度
    EstimateSpeed();

    // 设置底盘反馈数据, 主要是热量等裁判系统数据
    chassis_feedback_data.rest_heat = referee_data->GameRobotState.shooter_barrel_heat_limit - referee_data->PowerHeatData.shooter_17mm_barrel_heat;
    chassis_feedback_data.cooling_value = referee_data->GameRobotState.shooter_barrel_cooling_value;

    // 推送反馈消息
#ifdef ONE_BOARD
    PubPushMessage(chassis_pub, (void *)&chassis_feedback_data);
#endif
#ifdef CHASSIS_BOARD
    CANCommSend(chasiss_can_comm, (void *)&chassis_feedback_data);
    dbg_can_comm_online = CANCommIsOnline(chasiss_can_comm);
#endif // CHASSIS_BOARD
}
