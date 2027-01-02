/**
 * @file robot_def.h
 * @author NeoZeng ne
 * 
 * 
 * 
 *ozng1@hnu.edu.cn
 * @author Even
 * @version 0.1
 * @date 2022-12-02
 *
 * @copyright Copyright (c) HNU YueLu EC 2022 all rights reserved
 *
 */
#pragma once // 可以用#pragma once代替#ifndef ROBOT_DEF_H(header guard)
#ifndef ROBOT_DEF_H
#define ROBOT_DEF_H

#include "ins_task.h"
#include "master_process.h"
#include "stdint.h"

/* 开发板类型定义,烧录时注意不要弄错对应功能;修改定义后需要重新编译,只能存在一个定义! */
// #define ONE_BOARD // 单板控制整车
// #define CHASSIS_BOARD //底盘板
#define GIMBAL_BOARD  //云台板

#define VISION_USE_VCP  // 使用虚拟串口发送视觉数据
// #define VISION_USE_UART // 使用串口发送视觉数据

//热量参数
#define HEAT_MIN 30
#define RATE_MAX 10
#define RATE_MIN 1

// 未接裁判系统时使用固定射频调试; 接入后改为1启用热量限制
#ifndef SHOOT_HEAT_LIMIT_ENABLE
#define SHOOT_HEAT_LIMIT_ENABLE 0
#endif
#define SHOOT_FIXED_RATE 8.0f // 连发射频, 发/秒
#define FRICTION_DEFAULT_SPEED_APS 10000.0f // 摩擦轮默认转子角速度, °/s, 约1667 rpm
#define FRICTION_READY_TOLERANCE 0.05f // 每只轮相对自身有符号目标的允许误差，待实测
#define FRICTION_READY_MS 100u         // 两轮同时连续达标时长，ms

//卡弹参数
#define JAM_CURRENT_TH      7000.0f  // 旧机构的反馈电流原始值阈值，M3508/C620 待空载和受控负载标定
#define JAM_DOUBT_TIME          30u      // 连续过流确认时间, ms
#define JAM_BACK_ANGLE          8.0f     // 拨盘输出轴回退角度, °
#define JAM_ANGLE_TOLERANCE     0.5f     // 输出轴到位容差, °
#define JAM_REVERSE_TIMEOUT_MS  2000u    // 回退超时则停机, ms
#define JAM_RECOVER_MS          80u      // 回退到位后等待时间, ms
#define JAM_MAX_RETRIES         3u       // 连续卡弹最多自动回退次数
#define JAM_HEALTHY_RESET_MS    500u     // 正常拨弹持续此时间后清除重试计数, ms

/* 机器人重要参数定义,注意根据不同机器人进行修改,浮点数需要以.0或f结尾,无符号以u结尾 */
// 云台参数
#define YAW_CHASSIS_ALIGN_ECD 6795  // 云台和底盘对齐指向相同方向时的电机编码器值(实测6795),若对云台有机械改动需要修改
#define YAW_ECD_GREATER_THAN_4096 1 // ALIGN_ECD值是否大于4096,是为1,否为0(CalcOffsetAngle已统一±180°折算)
#define PITCH_HORIZON_ECD 4227      // 云台处于水平位置(0°)时实测编码器值(连杆反面工作区),若对云台有机械改动需要修改
#define PITCH_ECD_SAFE_MIN 2800u    // 连杆反面安全编码器下限(抬头实测3205留405格余量, 越界自动卸力)
#define PITCH_ECD_BRAKE_START 5200u // 连杆反面编码器防死点刹车墙起始值(下死点实测5631, 提前431格清正向积分+转子阻尼刹车)
#define PITCH_ECD_SAFE_MAX 5660u    // 连杆反面安全编码器上限(精准卡在5631下死点外侧, 允许断电靠底解锁, 翻过即断力)
#define PITCH_MAX_ANGLE 11.5f       // 云台竖直方向最大角度(对应ecd≈4980, 距5631下死点留650格安全缓冲)
#define PITCH_MIN_ANGLE -15.5f      // 云台竖直方向最小角度(避开-16.7°上端阻力区, 总有效行程 27.0°)
#define PITCH_GRAVITY_FF_COEF 2950.0f          //pitch 重力前馈
#define NUM_PER_CIRCLE 6u                            // 42 mm 拨盘每圈 6 个等分弹位
#define ONE_BULLET_DELTA_ANGLE (360.0f / NUM_PER_CIRCLE) // 拨盘输出轴每格角度
#define REDUCTION_RATIO_LOADER (3591.0f / 187.0f)     // M3508 原装减速箱直连，无额外传动
#define LOADER_STEP_ROTOR_DEG (ONE_BULLET_DELTA_ANGLE * REDUCTION_RATIO_LOADER)
#define PITCH_FFA  8900
#define PITCH_FFB  1800

// 重装云台双 GM6020(电压模式 0x1FF) 实物 ID 定义
#define GIMBAL_PITCH_MOTOR_ID   1u      // Pitch GM6020 (CAN2, rx=0x205)
#define GIMBAL_YAW_MOTOR_ID     2u      // Yaw   GM6020 (云台CAN1/底盘CAN2共享总线, rx=0x206)
#define GIMBAL_DOCK_2006_ID     4u      // 结合机构 M2006 (CAN2, rx=0x204)

// 重装 Pitch 连杆反面统一重力前馈参数 (电压 counts)
// 反面增力比大: 实测空载(+1800/-3300)与带载(-300/-2600)仅差 ~2100 (< 静摩擦全宽 ~4000),
// 取居中统一前馈 (+750 / -2950) 残余误差仅 ±1050, 一套参数空载/带载通吃且 0 误切、0 切档扰动
// 公式: u_ff = (ff_cos * cos(pitch_fb_lpf) + ff_sin * sin(pitch_fb_lpf)) * (24.0f / V_bus)
#define PITCH_FF_EMPTY_COS      750.0f   // 反面居中统一 cos项 (实测空载+1800 / 带载-300 之中值)
#define PITCH_FF_EMPTY_SIN      -2950.0f // 反面居中统一 sin项 (实测空载-3300 / 带载-2600 之中值)
#define PITCH_FF_LOADED_COS     750.0f   // 与空载统一, 空/带载无缝通吃
#define PITCH_FF_LOADED_SIN     -2950.0f // 与空载统一, 空/带载无缝通吃
#define PITCH_LOAD_BLEND_S      0.4f     // 保留双参数集过渡接口 (s)

// 结合机构 M2006 (CAN2, ID 4) 手动点动与堵转保护参数
// 注意: dji_motor 速度环单位为转子角速度 °/s (1 rpm = 6 °/s), 2006 减速比 36:1
#define DOCK_2006_REDUCTION_RATIO 36.0f   // M2006 减速比
#define DOCK_2006_SPEED_APS       1800.0f // 手动点动转速: 1800 °/s = 300 rpm转子 (输出轴约 8.3 rpm)
#define DOCK_2006_STALL_CURR_TH   4500.0f // 堵转电流阈值 (C610满量程 ±10000 ≈ ±10A, 4500 ≈ 4.5A)
#define DOCK_2006_STALL_SPD_APS   120.0f  // 堵转低速阈值 (转子角速度 < 120 °/s ≈ 20 rpm)
#define DOCK_2006_STALL_TIME_MS   150u    // 连续过流且低速确认堵转时长 (ms), 触发后自动卸力防烧电机
// FS-i6X 通道5 (VRA 旋钮 -> knob_l = raw - 240, 左端≈0 / 居中≈768 / 右端≈1567)
#define DOCK_VRA_NEG_TH           400     // knob_l < 400  (左拧): 结合2006反转 (-1)
#define DOCK_VRA_POS_TH           1150    // knob_l > 1150 (右拧): 结合2006正转 (+1); 400~1150 为中间停止死区

// 机器人底盘修改的参数,单位为mm(毫米)
// 正方形舵轮底盘: 纵向轴距 == 横向轮距
#define WHEEL_BASE 430              // 纵向轴距(前进后退方向)
#define TRACK_WIDTH 430             // 横向轮距(左右平移方向)
#define CENTER_GIMBAL_OFFSET_X 0    // 云台旋转中心距底盘几何中心的距离,前后方向,云台位于正中心时默认设为0
#define CENTER_GIMBAL_OFFSET_Y 0    // 云台旋转中心距底盘几何中心的距离,左右方向,云台位于正中心时默认设为0
#define RADIUS_WHEEL 60             // 轮子半径
#define REDUCTION_RATIO_WHEEL 19.0f // 电机减速比,因为编码器量测的是转子的速度而不是输出轴的速度故需进行转换
#define SPIN_OFFSET_FF_DELAY 0.025f //小陀螺行进偏转的ff延迟时间/
#define SPIN_TRANSLATE_SCALE  0.6f   // 自转行进时平动缩放(0.6=降到60%)

// 舵向机械零位(编码器0~8191): 轮子朝正前方时舵向电机的编码器值
// 标定: 上电后手动把轮子摆正, 读 steer->measure.total_angle, 除以 ECD_ANGLE_COEF_DJI(0.043945) 即为该值
#define LF_STEER_ECD 3450
#define RF_STEER_ECD 2400
#define LB_STEER_ECD 1020
#define RB_STEER_ECD 6200

// #define GYRO2GIMBAL_DIR_YAW 1   // 陀螺仪数据相较于云台的yaw的方向,1为相同,-1为相反
// #define GYRO2GIMBAL_DIR_PITCH 1 // 陀螺仪数据相较于云台的pitch的方向,1为相同,-1为相反
// #define GYRO2GIMBAL_DIR_ROLL 1  // 陀螺仪数据相较于云台的roll的方向,1为相同,-1为相反

// 自旋(小陀螺)参数, 舵轮底盘直接给底盘角速度, 单位°/s
#define SPIN_WZ_CENTER_DPS    100.0f // 自旋中心角速度(°/s)
#define SPIN_WZ_AMPLITUDE_DPS  80.0f // 自旋角速度波动幅度(°/s)
#define SPINT_WZ_FREQ_HZ       0.5f  // 2秒为一个自转周期
#define SPIN_RECOVER_ANGLE_TOLERANCE 5.0f // 退出小陀螺时, 底盘-云台夹角对齐容差(°)

// 检查是否出现主控板定义冲突,只允许一个开发板定义存在,否则编译会自动报错
#if (defined(ONE_BOARD) && defined(CHASSIS_BOARD)) || \
    (defined(ONE_BOARD) && defined(GIMBAL_BOARD)) ||  \
    (defined(CHASSIS_BOARD) && defined(GIMBAL_BOARD))
#error Conflict board definition! You can only define one board type.
#endif

#pragma pack(1) // 压缩结构体,取消字节对齐,下面的数据都可能被传输
/* -------------------------基本控制模式和数据类型定义-------------------------*/
/**
 * @brief 这些枚举类型和结构体会作为CMD控制数据和各应用的反馈数据的一部分
 *
 */
// 机器人状态
typedef enum
{
    ROBOT_STOP = 0,
    ROBOT_READY,
} Robot_Status_e;

// 应用状态
typedef enum
{
    APP_OFFLINE = 0,
    APP_ONLINE,
    APP_ERROR,
} App_Status_e;

// 底盘模式设置
/**
 * @brief 后续考虑修改为云台跟随底盘,而不是让底盘去追云台,云台的惯量比底盘小.
 *
 */
typedef enum
{
    CHASSIS_ZERO_FORCE = 0,    // 电流零输入
    CHASSIS_ROTATE,            // 小陀螺模式
    CHASSIS_NO_FOLLOW,         // 不跟随，允许全向平移
    CHASSIS_FOLLOW_GIMBAL_YAW, // 跟随模式，底盘叠加角度环控制
    CHASSIS_RECOVER,       //小陀螺结束后的过度态
} chassis_mode_e;

// 云台模式设置
typedef enum
{
    GIMBAL_ZERO_FORCE = 0, // 电流零输入
    GIMBAL_FREE_MODE,      // 云台自由运动模式,即与底盘分离(底盘此时应为NO_FOLLOW)反馈值为电机total_angle;似乎可以改为全部用IMU数据?
    GIMBAL_GYRO_MODE,      // 云台陀螺仪反馈模式,反馈值为陀螺仪pitch,total_yaw_angle,底盘可以为小陀螺和跟随模式
} gimbal_mode_e;

// 发射模式设置
typedef enum
{
    SHOOT_OFF = 0,
    SHOOT_ON,
} shoot_mode_e;
typedef enum
{
    FRICTION_OFF = 0, // 摩擦轮关闭
    FRICTION_ON,      // 摩擦轮开启
} friction_mode_e;

typedef enum
{
    LID_OPEN = 0, // 弹舱盖打开
    LID_CLOSE,    // 弹舱盖关闭
} lid_mode_e;

typedef enum
{
    LOAD_STOP = 0,  // 停止发射
    LOAD_1_BULLET,  // 单发
    LOAD_BURSTFIRE, // 连发
} loader_mode_e;

typedef enum
{
    NORMAL = 0,
    DOUBT,       // 持续过流待确认
    ABNORMAL,    // 已确认卡弹, 正在回退
    JAM_RECOVER, // 回退到位, 等待恢复
    JAM_LOCKED,  // 回退超时或连续卡弹, 停发/急停后复位
}JAM_STATE;

// 功率限制,从裁判系统获取,是否有必要保留?
typedef struct
{ // 功率控制
    float chassis_power_mx;
} Chassis_Power_Data_s;

/* ----------------CMD应用发布的控制数据,应当由gimbal/chassis/shoot订阅---------------- */
/**
 * @brief 对于双板情况,遥控器和pc在云台,裁判系统在底盘
 *
 */
// cmd发布的底盘控制数据,由chassis订阅
typedef struct
{
    // 控制部分
    float vx;           // 前进方向速度
    float vy;           // 横移方向速度
    float wz;           // 旋转速度
    float offset_angle; // 底盘和归中位置的夹角
    chassis_mode_e chassis_mode;
    int chassis_speed_buff;


    // UI部分
    //  ...

} Chassis_Ctrl_Cmd_s;


// cmd发布的云台控制数据,由gimbal订阅
typedef struct
{ // 云台角度控制
    float yaw;
    float pitch;
    float chassis_rotate_wz;
    float offset_angle;
    
    gimbal_mode_e gimbal_mode;
    int8_t motor2006_dir; // 云台侧结合M2006: 1=正转, -1=反转, 0=停止 (由FS-i6X CH5 旋钮VRA控制)
} Gimbal_Ctrl_Cmd_s;

// cmd发布的发射控制数据,由shoot订阅
typedef struct
{
    shoot_mode_e shoot_mode;
    loader_mode_e load_mode;
    lid_mode_e lid_mode;
    friction_mode_e friction_mode;
    Bullet_Speed_e bullet_speed; // 弹速枚举
    uint8_t rest_heat;
    float shoot_rate; // 连续发射的射频,unit per s,发/秒
    JAM_STATE jam_state; // CMD完成卡弹检查与状态切换, Shoot只执行
    float loader_angle_ref; // CMD锁存的单发/回退目标, 转子累计角度, 拨弹方向为正
} Shoot_Ctrl_Cmd_s;

/* ----------------gimbal/shoot/chassis发布的反馈数据----------------*/
/**
 * @brief 由cmd订阅,其他应用也可以根据需要获取.
 *
 */

typedef struct
{
#if defined(CHASSIS_BOARD) || defined(GIMBAL_BOARD) // 非单板的时候底盘还将imu数据回传(若有必要)
    // attitude_t chassis_imu_data;
#endif
    // 后续增加底盘的真实速度
    // float real_vx;
    // float real_vy;
    // float real_wz;
    uint16_t cooling_value;
    uint16_t heat_limit;
    uint8_t rest_heat;           // 剩余枪口热量
    Bullet_Speed_e bullet_speed; // 弹速限制
    Enemy_Color_e enemy_color;   // 0 for blue, 1 for red

} Chassis_Upload_Data_s;


typedef struct
{
    attitude_t gimbal_imu_data;
    uint16_t yaw_motor_single_round_angle;
} Gimbal_Upload_Data_s;

typedef struct
{
    int16_t loader_current;       // 保留电流方向, 避免负电流转成无符号数
    float loader_angle;          // 转子累计角度, 已统一为拨弹方向为正
    uint8_t friction_ready;      // 双轮在线且均已按指定方向稳定到速
} Shoot_Upload_Data_s;

/* ----------------ui绘制所需----------------*/
typedef enum
{
    UI_KEEP,
    UI_REFRESH,
} ui_mode_e;

#pragma pack() // 开启字节对齐,结束前面的#pragma pack(1)

#endif // !ROBOT_DEF_H
