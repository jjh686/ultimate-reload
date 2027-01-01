// app
#include "robot_def.h"
#include "robot_cmd.h"
// module
#include "remote_control.h"
#include "ins_task.h"
#include "master_process.h"
#include "message_center.h"
#include "general_def.h"
#include "dji_motor.h"
#include "bmi088.h"
// bsp
#include "bsp_dwt.h"
#include "bsp_log.h"
#include <math.h>

// 私有宏,自动将编码器转换成角度值
#define YAW_ALIGN_ANGLE (YAW_CHASSIS_ALIGN_ECD * ECD_ANGLE_COEF_DJI) // 对齐时的角度,0-360
#define PTICH_HORIZON_ANGLE (PITCH_HORIZON_ECD * ECD_ANGLE_COEF_DJI) // pitch水平时电机的角度,0-360

/* ------------------- FS遥控器(SBUS)控制映射 -------------------
 * 摇杆:   左水平(CH4)->云台yaw    左竖直(CH3)->云台pitch
 *         右水平(CH1)->底盘vy     右竖直(CH2)->底盘vx
 * 旋钮 VRA (CH5, knob_l): 左拧=结合2006反转  居中=停止/解锁堵转  右拧=结合2006正转 (上电/急停后需先回中解锁)
 * 左开关1 switch_left_1 (CH7): 上=视觉辅助  下=纯手动
 * 左开关2 switch_left_2 (CH8): 上=连发      中=停发  下=单发
 * 右开关1 switch_right_1(CH9, SWC三档): 上=急停零力  中=自由平移  下=小陀螺
 * 右开关2 switch_right_2(CH10): 上=摩擦轮开  中/下=摩擦轮关
 * 说明: 各开关所在通道由接收机/发射机决定,若与实物不符请修改这里或remote_control.c的解析
 * ------------------------------------------------------------ */

/* cmd应用包含的模块实例指针和交互信息存储*/
#ifdef GIMBAL_BOARD // 对双板的兼容,条件编译
#include "can_comm.h"
static CANCommInstance *cmd_can_comm; // 双板通信
#endif
#ifdef ONE_BOARD
static Publisher_t *chassis_cmd_pub;   // 底盘控制消息发布者
static Subscriber_t *chassis_feed_sub; // 底盘反馈信息订阅者
#endif                                 // ONE_BOARD

static Chassis_Ctrl_Cmd_s chassis_cmd_send;      // 发送给底盘应用的信息,包括控制信息和UI绘制相关
static Chassis_Upload_Data_s chassis_fetch_data; // 从底盘应用接收的反馈信息信息,底盘功率枪口热量与底盘运动状态等

static FS_RC_ctrl_t *rc_data;           // FS遥控器(SBUS)数据,初始化时返回
// static RC_ctrl_t *rc_data;           // [原DT7遥控器数据]已切换为FS遥控,回退时取消本行注释并注释上一行
static Vision_Recv_s *vision_recv_data; // 视觉接收数据指针,初始化时返回
// static Vision_Send_s vision_send_data;  // 视觉发送数据

static Publisher_t *gimbal_cmd_pub;            // 云台控制消息发布者
static Subscriber_t *gimbal_feed_sub;          // 云台反馈信息订阅者
static Gimbal_Ctrl_Cmd_s gimbal_cmd_send;      // 传递给云台的控制信息
static Gimbal_Upload_Data_s gimbal_fetch_data; // 从云台获取的反馈信息
static uint8_t gimbal_pose_synced = 0;         // 上电首次收到云台IMU后再允许闭环,防止启动甩头
static uint8_t dock_knob_armed = 0;            // VRA旋钮安全上膛标志: 上电/急停后需先拧回中间死区才允许动2006
volatile int16_t dbg_vra_knob = 0;             // EmberProbe观测: CH5 VRA旋钮解析值(左≈0 / 中≈768 / 右≈1567)
volatile uint8_t dbg_dock_knob_armed = 0;      // EmberProbe观测: 1=VRA已回中上膛, 0=待回中解锁

static Publisher_t *shoot_cmd_pub;           // 发射控制消息发布者
static Subscriber_t *shoot_feed_sub;         // 发射反馈信息订阅者
static Shoot_Ctrl_Cmd_s shoot_cmd_send;      // 传递给发射的控制信息
static Shoot_Upload_Data_s shoot_fetch_data;// 从发射获取的反馈信息
static chassis_mode_e last_chassis_state = CHASSIS_ROTATE; // 上一周期底盘模式,用于检测刚离开小陀螺




// 防卡弹的计时、目标和状态切换由CMD维护
static uint32_t over_t0, phase_t0, healthy_t0;
static uint32_t doubt_current_time;
static float back_angle, single_target;
static uint8_t jam_retry_count, single_pending;
static loader_mode_e previous_load_mode = LOAD_STOP;

static void JamReset(uint32_t now)
{
    shoot_cmd_send.jam_state = NORMAL;
    shoot_cmd_send.loader_angle_ref = 0;
    jam_retry_count = 0;
    doubt_current_time = 0;
    single_pending = 0;
    previous_load_mode = LOAD_STOP;
    healthy_t0 = now;
}

// 沿用原先的JAM_CHECK入口, 在遥控模式和急停处理之后执行
static void JAM_CHECK(uint32_t now, uint8_t feedback_updated)
{
    const float angle = shoot_fetch_data.loader_angle;
    const float tolerance = JAM_ANGLE_TOLERANCE * REDUCTION_RATIO_LOADER;
    const loader_mode_e mode = shoot_cmd_send.load_mode;

    // 停发、零射频和非法模式优先于自动回退, 同时允许解除锁定
    if (shoot_cmd_send.shoot_mode == SHOOT_OFF ||
        (mode != LOAD_1_BULLET && mode != LOAD_BURSTFIRE) ||
        (mode == LOAD_BURSTFIRE && !(shoot_cmd_send.shoot_rate > 0.0f)))
    {
        JamReset(now);
        shoot_cmd_send.load_mode = LOAD_STOP;
        return;
    }

    // 先检查拨弹许可，再判断单发边沿和卡弹。Shoot 还会在执行前复查本周期反馈。
    if (!feedback_updated || shoot_cmd_send.friction_mode != FRICTION_ON ||
        !shoot_fetch_data.friction_ready)
    {
        shoot_cmd_send.load_mode = LOAD_STOP;
        // 摩擦轮恢复就绪后不补发被拦截的单发，也不追赶旧目标。
        previous_load_mode = mode;
        single_pending = 0;
        shoot_cmd_send.loader_angle_ref = 0;
        if (shoot_cmd_send.jam_state == ABNORMAL || shoot_cmd_send.jam_state == JAM_RECOVER)
            shoot_cmd_send.jam_state = JAM_LOCKED; // 退卡中断后需先停发复位
        else if (shoot_cmd_send.jam_state == DOUBT)
            shoot_cmd_send.jam_state = NORMAL;
        doubt_current_time = 0;
        healthy_t0 = now;
        return;
    }

    if (mode == LOAD_1_BULLET && previous_load_mode != LOAD_1_BULLET)
    {
        single_target = angle + LOADER_STEP_ROTOR_DEG;
        single_pending = 1; // 单发指令只锁存一次目标, 回退后继续完成原目标
    }
    previous_load_mode = mode;

    if (shoot_cmd_send.jam_state == NORMAL || shoot_cmd_send.jam_state == DOUBT)
    {
        if (mode == LOAD_1_BULLET && angle >= single_target - tolerance)
            single_pending = 0;

        if (mode == LOAD_1_BULLET && !single_pending)
        {
            shoot_cmd_send.jam_state = NORMAL;
            doubt_current_time = 0;
            jam_retry_count = 0;
            shoot_cmd_send.load_mode = LOAD_STOP;
            return;
        }

        if (fabsf((float)shoot_fetch_data.loader_current) > JAM_CURRENT_TH)
        {
            if (shoot_cmd_send.jam_state != DOUBT)
            {
                over_t0 = now; // 仅在首次过流时记录, 时间戳为0也有效
                shoot_cmd_send.jam_state = DOUBT;
            }
            doubt_current_time = now - over_t0;
            if (doubt_current_time >= JAM_DOUBT_TIME)
            {
                if (jam_retry_count >= JAM_MAX_RETRIES)
                    shoot_cmd_send.jam_state = JAM_LOCKED;
                else
                {
                    ++jam_retry_count;
                    back_angle = angle - JAM_BACK_ANGLE * REDUCTION_RATIO_LOADER;
                    phase_t0 = now;
                    shoot_cmd_send.jam_state = ABNORMAL;
                }
            }
        }
        else
        {
            if (shoot_cmd_send.jam_state == DOUBT)
                healthy_t0 = now;
            shoot_cmd_send.jam_state = NORMAL;
            doubt_current_time = 0;
            if (now - healthy_t0 >= JAM_HEALTHY_RESET_MS)
                jam_retry_count = 0;
        }
    }

    if (shoot_cmd_send.jam_state == ABNORMAL)
    {
        if (angle <= back_angle + tolerance)
        {
            shoot_cmd_send.jam_state = JAM_RECOVER;
            phase_t0 = now;
        }
        else if (now - phase_t0 >= JAM_REVERSE_TIMEOUT_MS)
            shoot_cmd_send.jam_state = JAM_LOCKED;
        else
        {
            shoot_cmd_send.loader_angle_ref = back_angle; // 回退期间目标固定, 不随当前位置后移
            return;
        }
    }

    if (shoot_cmd_send.jam_state == JAM_LOCKED)
    {
        shoot_cmd_send.load_mode = LOAD_STOP;
        // Shoot依据JAM_LOCKED指令解除拨盘力矩
        return;
    }

    if (shoot_cmd_send.jam_state == JAM_RECOVER)
    {
        if (now - phase_t0 < JAM_RECOVER_MS)
            return;
        shoot_cmd_send.jam_state = NORMAL;
        healthy_t0 = now;
        doubt_current_time = 0;
    }

    if (mode == LOAD_1_BULLET)
        shoot_cmd_send.loader_angle_ref = single_target;
}

static Robot_Status_e robot_state; // 机器人整体工作状态

BMI088Instance *bmi088_test; // 云台IMU
BMI088_Data_t bmi088_data;
void RobotCMDInit()
{
    // BMI088_Init_Config_s bmi088_config = {
    //     .cali_mode = BMI088_CALIBRATE_ONLINE_MODE,
    //     .work_mode = BMI088_BLOCK_TRIGGER_MODE,
    //     .spi_acc_config = {
    //         .spi_handle = &hspi1,
    //         .GPIOx = GPIOA,
    //         .cs_pin = GPIO_PIN_4,
    //         .spi_work_mode = SPI_DMA_MODE,
    //     },
    //     .acc_int_config = {
    //         .GPIOx = GPIOC,
    //         .GPIO_Pin = GPIO_PIN_4,
    //         .exti_mode = GPIO_EXTI_MODE_RISING,
    //     },
    //     .spi_gyro_config = {
    //         .spi_handle = &hspi1,
    //         .GPIOx = GPIOB,
    //         .cs_pin = GPIO_PIN_0,
    //         .spi_work_mode = SPI_DMA_MODE,
    //     },
    //     .gyro_int_config = {
    //         .GPIO_Pin = GPIO_PIN_5,
    //         .GPIOx = GPIOC,
    //         .exti_mode = GPIO_EXTI_MODE_RISING,
    //     },
    //     .heat_pwm_config = {
    //         .htim = &htim10,
    //         .channel = TIM_CHANNEL_1,
    //         .period = 1,
    //     },
    //     .heat_pid_config = {
    //         .Kp = 0.5,
    //         .Ki = 0,
    //         .Kd = 0,
    //         .DeadBand = 0.1,
    //         .Improve = PID_Trapezoid_Intergral | PID_Integral_Limit | PID_Derivative_On_Measurement,
    //         .IntegralLimit = 100,
    //         .MaxOut = 100,
    //     },
    // };
    //bmi088_test = BMI088Register(&bmi088_config);
    rc_data = FS_RemoteControlInit(&huart3); // FS接收机SBUS输出接USART3(C板DBUS口),100000 8E1
    // rc_data = RemoteControlInit(&huart3);   // [原DT7初始化]已切换为FS遥控,回退时取消本行注释并注释上一行;
    //                                         // 注意如果是自研板,dbus协议串口需选用添加了反相器的那个
    vision_recv_data = VisionInit(&huart1); // 视觉通信串口

    gimbal_cmd_pub = PubRegister("gimbal_cmd", sizeof(Gimbal_Ctrl_Cmd_s));
    gimbal_feed_sub = SubRegister("gimbal_feed", sizeof(Gimbal_Upload_Data_s));
    shoot_cmd_pub = PubRegister("shoot_cmd", sizeof(Shoot_Ctrl_Cmd_s));
    shoot_feed_sub = SubRegister("shoot_feed", sizeof(Shoot_Upload_Data_s));

#ifdef ONE_BOARD // 双板兼容
    chassis_cmd_pub = PubRegister("chassis_cmd", sizeof(Chassis_Ctrl_Cmd_s));
    chassis_feed_sub = SubRegister("chassis_feed", sizeof(Chassis_Upload_Data_s));
#endif // ONE_BOARD
#ifdef GIMBAL_BOARD
    CANComm_Init_Config_s comm_conf = {
        .can_config = {
            .can_handle = &hcan1,
            .tx_id = 0x312,
            .rx_id = 0x311,
        },
        .recv_data_len = sizeof(Chassis_Upload_Data_s),
        .send_data_len = sizeof(Chassis_Ctrl_Cmd_s),
        .daemon_count = 100, // 1s 未收到帧判定双板通信离线
    };
    cmd_can_comm = CANCommInit(&comm_conf);
#endif // GIMBAL_BOARD
    gimbal_cmd_send.pitch = 0;
    gimbal_pose_synced = 0;
    dock_knob_armed = 0;

    JamReset(HAL_GetTick());
    robot_state = ROBOT_READY; // 启动时机器人进入工作模式,后续加入所有应用初始化完成之后再进入
}

/**
 * @brief 根据gimbal app传回的当前电机角度计算和零位的误差
 *        单圈绝对角度的范围是0~360,说明文档中有图示
 *
 */
static void CalcOffsetAngle()
{
    // 别名angle提高可读性,不然太长了不好看,虽然基本不会动这个函数
    static float angle;
    angle = gimbal_fetch_data.yaw_motor_single_round_angle; // 从云台获取的当前yaw电机单圈角度
#if YAW_ECD_GREATER_THAN_4096                               // 如果大于180度
    if (angle > YAW_ALIGN_ANGLE && angle <= 180.0f + YAW_ALIGN_ANGLE)
        {
            gimbal_cmd_send.offset_angle = angle - YAW_ALIGN_ANGLE;
            chassis_cmd_send.offset_angle = angle - YAW_ALIGN_ANGLE;
        }
    else if (angle > 180.0f + YAW_ALIGN_ANGLE)
        {
            gimbal_cmd_send.offset_angle = angle - YAW_ALIGN_ANGLE - 360.0f;
            chassis_cmd_send.offset_angle = angle - YAW_ALIGN_ANGLE - 360.0f;
        }
    else
        {
            gimbal_cmd_send.offset_angle = angle - YAW_ALIGN_ANGLE;
            chassis_cmd_send.offset_angle = angle - YAW_ALIGN_ANGLE;
        }
#else // 小于180度
    // if (angle > YAW_ALIGN_ANGLE)
    //     {
    //         gimbal_cmd_send.offset_angle = angle - YAW_ALIGN_ANGLE;
    //         chassis_cmd_send.offset_angle = angle - YAW_ALIGN_ANGLE;
    //     }
    // else if (angle <= YAW_ALIGN_ANGLE && angle >= YAW_ALIGN_ANGLE - 180.0f)
    //     {
    //         gimbal_cmd_send.offset_angle = angle - YAW_ALIGN_ANGLE;
    //         chassis_cmd_send.offset_angle = angle - YAW_ALIGN_ANGLE;
    //     }
    // else
    //     {
    //         gimbal_cmd_send.offset_angle = angle - YAW_ALIGN_ANGLE + 360.0f;
    //         chassis_cmd_send.offset_angle = angle - YAW_ALIGN_ANGLE + 360.0f;
    //     }
     angle = angle - YAW_ALIGN_ANGLE;
    if (angle > 180.0f)
        angle -= 360.0f;
    else if (angle < -180.0f)
        angle += 360.0f;
        //  gimbal_cmd_send.offset_angle = angle;
        //  chassis_cmd_send.offset_angle = angle;
    if(chassis_cmd_send.chassis_mode == CHASSIS_FOLLOW_GIMBAL_YAW)
    {
        gimbal_cmd_send.offset_angle = angle;
        chassis_cmd_send.offset_angle = angle;
        
    }
    else if (chassis_cmd_send.chassis_mode == CHASSIS_ROTATE ||
             chassis_cmd_send.chassis_mode == CHASSIS_RECOVER)
    {
        gimbal_cmd_send.offset_angle = -angle;
        chassis_cmd_send.offset_angle = -angle;
    }
#endif
}

/**
 * @brief 控制输入为FS遥控器(SBUS)时的模式和控制量设置,具体映射见文件头注释
 *
 */
static void RemoteControlSet()
{
    // 右开关1控制底盘和云台运行模式
    if (fs_switch_is_down(rc_data[TEMP].rc.switch_right_1))      // 下: 小陀螺
    {
        chassis_cmd_send.chassis_mode = CHASSIS_ROTATE;
        gimbal_cmd_send.gimbal_mode = GIMBAL_GYRO_MODE;
    }
    else if (fs_switch_is_mid(rc_data[TEMP].rc.switch_right_1)) 
    {
        chassis_cmd_send.chassis_mode = CHASSIS_NO_FOLLOW;
        gimbal_cmd_send.gimbal_mode = GIMBAL_FREE_MODE;
    }
    // else if (fs_switch_is_mid(rc_data[TEMP].rc.switch_right_1))  // 中: 跟随云台
    // {
    //     if (last_chassis_state == CHASSIS_ROTATE)
    //     { // 刚离开小陀螺 → 进入过渡态
    //         chassis_cmd_send.chassis_mode = CHASSIS_RECOVER;
    //     }
    //     else if (last_chassis_state == CHASSIS_RECOVER)
    //     { // 过渡中 → 底盘-云台夹角对齐到 0/±90/±180 后再切到跟随
    //         float a = fabsf(chassis_cmd_send.offset_angle);
    //         if (a < SPIN_RECOVER_ANGLE_TOLERANCE ||
    //             fabsf(a - 90.0f) < SPIN_RECOVER_ANGLE_TOLERANCE ||
    //             fabsf(a - 180.0f) < SPIN_RECOVER_ANGLE_TOLERANCE)
    //             chassis_cmd_send.chassis_mode = CHASSIS_FOLLOW_GIMBAL_YAW;
    //         else
    //             chassis_cmd_send.chassis_mode = CHASSIS_RECOVER;
    //     }
    //     else
    //     {
    //         chassis_cmd_send.chassis_mode = CHASSIS_FOLLOW_GIMBAL_YAW;
    //     }
    //     gimbal_cmd_send.gimbal_mode = GIMBAL_GYRO_MODE;
    // }
    else                                                          // 上: 停止/急停
    {
        chassis_cmd_send.chassis_mode = CHASSIS_ZERO_FORCE;
        gimbal_cmd_send.gimbal_mode = GIMBAL_ZERO_FORCE;
    }
    last_chassis_state = chassis_cmd_send.chassis_mode;

    // 云台侧结合 M2006: 由 FS-i6X 通道5 (VRA旋钮, knob_l) 控制
    // 范围约 0(左到底) ~ 768(居中) ~ 1567(右到底); 上电/急停后需先拧回中间停区一次再允许动作, 防误触
    {
        const int16_t vra = rc_data[TEMP].rc.knob_l;
        const uint8_t vra_in_center = (vra >= DOCK_VRA_NEG_TH && vra <= DOCK_VRA_POS_TH);
        dbg_vra_knob = vra;

        if (gimbal_cmd_send.gimbal_mode == GIMBAL_ZERO_FORCE || robot_state == ROBOT_STOP)
        {
            dock_knob_armed = 0;
            gimbal_cmd_send.motor2006_dir = 0;
        }
        else if (!dock_knob_armed)
        {
            gimbal_cmd_send.motor2006_dir = 0;
            if (vra_in_center)
                dock_knob_armed = 1;
        }
        else if (vra > DOCK_VRA_POS_TH)
        {
            gimbal_cmd_send.motor2006_dir = 1;  // VRA 右拧: 正转
        }
        else if (vra < DOCK_VRA_NEG_TH)
        {
            gimbal_cmd_send.motor2006_dir = -1; // VRA 左拧: 反转
        }
        else
        {
            gimbal_cmd_send.motor2006_dir = 0;  // VRA 居中死区: 停止并解除堵转锁存
        }
        dbg_dock_knob_armed = dock_knob_armed;
    }

    /* 停止档/急停: 目标角跟随当前姿态, 不累加摇杆输入
     * 本函数每 5ms 无条件执行, 若未使能时仍然执行 yaw += 摇杆,
     * 目标角会在停止期间"攒账", 切回使能档时电机要转很多圈去追(现象: 一使能就疯转).
     * 这里把 yaw/pitch 同步成 IMU 当前姿态并跳过累加, 切档瞬间不会跳.
     * 必须同时判断 robot_state: EmergencyHandler() 是在本函数之后才把模式改成零力的,
     * 只看 gimbal_mode 会漏掉急停期间. */
    if (gimbal_cmd_send.gimbal_mode == GIMBAL_ZERO_FORCE || robot_state == ROBOT_STOP || !gimbal_pose_synced)
    {
        gimbal_cmd_send.yaw   = gimbal_fetch_data.gimbal_imu_data.YawTotalAngle;
        gimbal_cmd_send.pitch = gimbal_fetch_data.gimbal_imu_data.Pitch;
        if (!gimbal_pose_synced)
            gimbal_cmd_send.gimbal_mode = GIMBAL_ZERO_FORCE;
        chassis_cmd_send.vx = 0; // 停止档底盘也不输出速度
        chassis_cmd_send.vy = 0;
    }
    else
    {
        // 云台参数,确定云台控制数据
        if (fs_switch_is_up(rc_data[TEMP].rc.switch_left_1)) // 左开关1状态为[上],视觉模式
        {
            // 待添加,视觉会发来和目标的误差,同样将其转化为total angle的增量进行控制
            // ...
        }
        // [修改] 原来是 "左开关[下] || 视觉丢目标". 视觉没接入时 target_state 恒为 NO_TARGET,
        //        这个条件在视觉档也成立, 会让"视觉模式"下摇杆照样累加;
        //        改成"非视觉档 || 视觉丢目标"才与注释语义一致.
        const float prev_pitch = gimbal_cmd_send.pitch;
        if (!fs_switch_is_up(rc_data[TEMP].rc.switch_left_1) || vision_recv_data->target_state == NO_TARGET)
        { // 按照摇杆的输出大小进行角度增量,增益系数需调整
            // [修改] 摇杆向右时 yaw 目标应减小; 实测抬头为负/低头为正, 上推左摇杆(rocker_l1>0)抬头应减小 pitch
            //        0.0006f 对应满杆约 79°/s (< angle_PID.MaxOut 110°/s), 避免目标角甩开云台导致松手拖尾
            gimbal_cmd_send.yaw -= 0.002f * (float)rc_data[TEMP].rc.rocker_l_;
            gimbal_cmd_send.pitch -= 0.0006f * (float)rc_data[TEMP].rc.rocker_l1;
        }
        // 云台软件限位: 解锁瞬间若初始角在限位外(如靠在 +11.1° 硬限位), 以 15°/s(0.075°/5ms) 柔和滑回限位内, 避免阶跃冲击震动
        if (prev_pitch > (float)PITCH_MAX_ANGLE)
        {
            const float soft_max = (prev_pitch - 0.075f > (float)PITCH_MAX_ANGLE) ? (prev_pitch - 0.075f) : (float)PITCH_MAX_ANGLE;
            if (gimbal_cmd_send.pitch > soft_max)
                gimbal_cmd_send.pitch = soft_max;
            if (gimbal_cmd_send.pitch < (float)PITCH_MIN_ANGLE)
                gimbal_cmd_send.pitch = (float)PITCH_MIN_ANGLE;
        }
        else if (prev_pitch < (float)PITCH_MIN_ANGLE)
        {
            const float soft_min = (prev_pitch + 0.075f < (float)PITCH_MIN_ANGLE) ? (prev_pitch + 0.075f) : (float)PITCH_MIN_ANGLE;
            if (gimbal_cmd_send.pitch < soft_min)
                gimbal_cmd_send.pitch = soft_min;
            if (gimbal_cmd_send.pitch > (float)PITCH_MAX_ANGLE)
                gimbal_cmd_send.pitch = (float)PITCH_MAX_ANGLE;
        }
        else
        {
            LIMIT_MIN_MAX(gimbal_cmd_send.pitch, (float)PITCH_MIN_ANGLE, (float)PITCH_MAX_ANGLE);
        }

        // 底盘参数: 右摇杆 上下=前进/后退, 左右=左右平移
        chassis_cmd_send.vx = 1.0f * (float)rc_data[TEMP].rc.rocker_r1; // 竖直 -> 前进/后退
        chassis_cmd_send.vy = -1.0f * (float)rc_data[TEMP].rc.rocker_r_; // 水平 -> 左右平移
    }

    // 发射参数: 右开关2[上]打开弹舱
    // if (fs_switch_is_up(rc_data[TEMP].rc.switch_right_2))
    //     shoot_cmd_send.lid_mode = LID_OPEN;
    // else
    //     shoot_cmd_send.lid_mode = LID_CLOSE;

    // 摩擦轮控制,右开关2[上]打开摩擦轮
    if (fs_switch_is_up(rc_data[TEMP].rc.switch_right_2))
        shoot_cmd_send.friction_mode = FRICTION_ON;
    else
        shoot_cmd_send.friction_mode = FRICTION_OFF;
    // 拨弹控制,左开关2: 上=连发 中=停发 下=单发
    switch (rc_data[TEMP].rc.switch_left_2)
    {
    case FS_RC_SW_UP:
        shoot_cmd_send.load_mode = LOAD_BURSTFIRE;
        break;
    case FS_RC_SW_DOWN:
        shoot_cmd_send.load_mode = LOAD_1_BULLET;
        break;
    default:
        shoot_cmd_send.load_mode = LOAD_STOP;
        break;
    }
    // 未接裁判系统时采用固定射频, 避免默认0热量挡住连发
#if SHOOT_HEAT_LIMIT_ENABLE
    if(chassis_fetch_data.rest_heat > HEAT_MIN)
    {
        const int16_t rate = (int16_t)chassis_fetch_data.rest_heat / 10 - 5;
        if(rate > RATE_MAX)
        {
            shoot_cmd_send.shoot_rate = RATE_MAX;
        }
        else if(rate < RATE_MIN)
        {
            shoot_cmd_send.shoot_rate = RATE_MIN;
        }
        else
        {
            shoot_cmd_send.shoot_rate = rate;
        }
    }
    else
    shoot_cmd_send.shoot_rate = 0;
#else
    shoot_cmd_send.shoot_rate = SHOOT_FIXED_RATE;
#endif
}

/* ==================== 以下为原 DT7(DBUS)遥控器 + 键鼠 控制代码 ====================
 * 已切换为 FS 遥控(SBUS),原代码按原样保留为注释,便于对照或回退.
 * 回退方法:
 *   1. 恢复 rc_data 的类型(RC_ctrl_t)与初始化(RemoteControlInit),见文件上方注释;
 *   2. 删除上面 FS 版的 RemoteControlSet(),再取消本段注释;
 *   3. 恢复 RobotCMDTask 中的模式选择分支,见该函数内注释.
 * 注意: 取消注释前必须先删掉同名函数,否则重复定义.
 * ============================================================================ */
// /**
//  * @brief 控制输入为遥控器(调试时)的模式和控制量设置
//  *
//  */
// static void RemoteControlSet()
// {
//     // 控制底盘和云台运行模式,云台待添加,云台是否始终使用IMU数据?
//     if (switch_is_down(rc_data[TEMP].rc.switch_right)) // 右侧开关状态[下],底盘跟随云台
//     {
//         chassis_cmd_send.chassis_mode = CHASSIS_ROTATE;
//         gimbal_cmd_send.gimbal_mode = GIMBAL_GYRO_MODE;
//     }
//     else if (switch_is_mid(rc_data[TEMP].rc.switch_right)) // 右侧开关状态[中],底盘和云台分离,底盘保持不转动
//     {
//         chassis_cmd_send.chassis_mode = CHASSIS_NO_FOLLOW;
//         gimbal_cmd_send.gimbal_mode = GIMBAL_FREE_MODE;
//     }
//
//     // 云台参数,确定云台控制数据
//     if (switch_is_mid(rc_data[TEMP].rc.switch_left)) // 左侧开关状态为[中],视觉模式
//     {
//         // 待添加,视觉会发来和目标的误差,同样将其转化为total angle的增量进行控制
//         // ...
//     }
//     // 左侧开关状态为[下],或视觉未识别到目标,纯遥控器拨杆控制
//     if (switch_is_down(rc_data[TEMP].rc.switch_left) || vision_recv_data->target_state == NO_TARGET)
//     { // 按照摇杆的输出大小进行角度增量,增益系数需调整
//         gimbal_cmd_send.yaw += 0.005f * (float)rc_data[TEMP].rc.rocker_l_;
//         gimbal_cmd_send.pitch += 0.001f * (float)rc_data[TEMP].rc.rocker_l1;
//     }
//     // 云台软件限位
//
//     // 底盘参数,目前没有加入小陀螺(调试似乎暂时没有必要),系数需要调整
//     chassis_cmd_send.vx = 10.0f * (float)rc_data[TEMP].rc.rocker_r_; // _水平方向
//     chassis_cmd_send.vy = 10.0f * (float)rc_data[TEMP].rc.rocker_r1; // 1数值方向
//
//     // 发射参数
//     if (switch_is_up(rc_data[TEMP].rc.switch_right)) // 右侧开关状态[上],弹舱打开
//         ;                                            // 弹舱舵机控制,待添加servo_motor模块,开启
//     else
//         ; // 弹舱舵机控制,待添加servo_motor模块,关闭
//
//     // 摩擦轮控制,拨轮向上打为负,向下为正
//     if (rc_data[TEMP].rc.dial < -100) // 向上超过100,打开摩擦轮
//         shoot_cmd_send.friction_mode = FRICTION_ON;
//     else
//         shoot_cmd_send.friction_mode = FRICTION_OFF;
//     // 拨弹控制,遥控器固定为一种拨弹模式,可自行选择
//     if (rc_data[TEMP].rc.dial < -500)
//         shoot_cmd_send.load_mode = LOAD_BURSTFIRE;
//     else
//         shoot_cmd_send.load_mode = LOAD_STOP;
//     // 射频控制,固定每秒1发,后续可以根据左侧拨轮的值大小切换射频,
//     shoot_cmd_send.shoot_rate = 8;
// }
//
// /**
//  * @brief 输入为键鼠时模式和控制量设置
//  *
//  */
// static void MouseKeySet()
// {
//     chassis_cmd_send.vx = rc_data[TEMP].key[KEY_PRESS].w * 300 - rc_data[TEMP].key[KEY_PRESS].s * 300; // 系数待测
//     chassis_cmd_send.vy = rc_data[TEMP].key[KEY_PRESS].s * 300 - rc_data[TEMP].key[KEY_PRESS].d * 300;
//
//     gimbal_cmd_send.yaw += (float)rc_data[TEMP].mouse.x / 660 * 10; // 系数待测
//     gimbal_cmd_send.pitch += (float)rc_data[TEMP].mouse.y / 660 * 10;
//
//     switch (rc_data[TEMP].key_count[KEY_PRESS][Key_Z] % 3) // Z键设置弹速
//     {
//     case 0:
//         shoot_cmd_send.bullet_speed = 15;
//         break;
//     case 1:
//         shoot_cmd_send.bullet_speed = 18;
//         break;
//     default:
//         shoot_cmd_send.bullet_speed = 30;
//         break;
//     }
//     switch (rc_data[TEMP].key_count[KEY_PRESS][Key_E] % 4) // E键设置发射模式
//     {
//     case 0:
//         shoot_cmd_send.load_mode = LOAD_STOP;
//         break;
//     case 1:
//         shoot_cmd_send.load_mode = LOAD_1_BULLET;
//         break;
//     case 2:
//         shoot_cmd_send.load_mode = LOAD_3_BULLET;
//         break;
//     default:
//         shoot_cmd_send.load_mode = LOAD_BURSTFIRE;
//         break;
//     }
//     switch (rc_data[TEMP].key_count[KEY_PRESS][Key_R] % 2) // R键开关弹舱
//     {
//     case 0:
//         shoot_cmd_send.lid_mode = LID_OPEN;
//         break;
//     default:
//         shoot_cmd_send.lid_mode = LID_CLOSE;
//         break;
//     }
//     switch (rc_data[TEMP].key_count[KEY_PRESS][Key_F] % 2) // F键开关摩擦轮
//     {
//     case 0:
//         shoot_cmd_send.friction_mode = FRICTION_OFF;
//         break;
//     default:
//         shoot_cmd_send.friction_mode = FRICTION_ON;
//         break;
//     }
//     switch (rc_data[TEMP].key_count[KEY_PRESS][Key_C] % 4) // C键设置底盘速度
//     {
//     case 0:
//         chassis_cmd_send.chassis_speed_buff = 40;
//         break;
//     case 1:
//         chassis_cmd_send.chassis_speed_buff = 60;
//         break;
//     case 2:
//         chassis_cmd_send.chassis_speed_buff = 80;
//         break;
//     default:
//         chassis_cmd_send.chassis_speed_buff = 100;
//         break;
//     }
//     switch (rc_data[TEMP].key[KEY_PRESS].shift) // 待添加 按shift允许超功率 消耗缓冲能量
//     {
//     case 1:
//
//         break;
//
//     default:
//
//         break;
//     }
// }
/* ==================== 原 DT7 + 键鼠 控制代码结束 ==================== */

/**
 * @brief  右开关1[上]急停, 拨离[上]恢复运行
 *
 * @todo   后续修改为遥控器离线则电机停止(关闭遥控器急停),通过给遥控器模块添加daemon实现
 *
 */
static void EmergencyHandler()
{
    // 右开关1为[上],进入急停模式(每个控制周期都强制下发零力,防止被其他逻辑覆盖)
    if (fs_switch_is_up(rc_data[TEMP].rc.switch_right_1)) // 还需添加重要应用和模块离线的判断
    {
        if (robot_state != ROBOT_STOP)
        {
            LOGERROR("[CMD] emergency stop!");
        }
        robot_state = ROBOT_STOP;
        gimbal_cmd_send.gimbal_mode = GIMBAL_ZERO_FORCE;
        chassis_cmd_send.chassis_mode = CHASSIS_ZERO_FORCE;
        shoot_cmd_send.shoot_mode = SHOOT_OFF;
        shoot_cmd_send.friction_mode = FRICTION_OFF;
        shoot_cmd_send.load_mode = LOAD_STOP;
    }
    else // 开关拨离[上], 每轮明确允许发射, 避免上电后一直残留SHOOT_OFF
    {
        if (robot_state == ROBOT_STOP)
        {
            LOGINFO("[CMD] reinstate, robot ready");
        }
        robot_state = ROBOT_READY;
        shoot_cmd_send.shoot_mode = SHOOT_ON;
    }
}

/* ==================== 原 DT7(DBUS)急停逻辑,保留为注释 ==================== */
// /**
//  * @brief  紧急停止,包括遥控器左上侧拨轮打满/重要模块离线/双板通信失效等
//  *         停止的阈值'300'待修改成合适的值,或改为开关控制.
//  *
//  * @todo   后续修改为遥控器离线则电机停止(关闭遥控器急停),通过给遥控器模块添加daemon实现
//  *
//  */
// static void EmergencyHandler()
// {
//     // 拨轮的向下拨超过一半进入急停模式.注意向打时下拨轮是正
//     if (rc_data[TEMP].rc.dial > 300 || robot_state == ROBOT_STOP) // 还需添加重要应用和模块离线的判断
//     {
//         robot_state = ROBOT_STOP;
//         gimbal_cmd_send.gimbal_mode = GIMBAL_ZERO_FORCE;
//         chassis_cmd_send.chassis_mode = CHASSIS_ZERO_FORCE;
//         shoot_cmd_send.shoot_mode = SHOOT_OFF;
//         shoot_cmd_send.friction_mode = FRICTION_OFF;
//         shoot_cmd_send.load_mode = LOAD_STOP;
//         LOGERROR("[CMD] emergency stop!");
//     }
//     // 遥控器右侧开关为[上],恢复正常运行
//     if (switch_is_up(rc_data[TEMP].rc.switch_right))
//     {
//         robot_state = ROBOT_READY;
//         shoot_cmd_send.shoot_mode = SHOOT_ON;
//         LOGINFO("[CMD] reinstate, robot ready");
//     }
// }
/* ==================== 原 DT7 急停逻辑结束 ==================== */

/* 机器人核心控制任务,200Hz频率运行(必须高于视觉发送频率) */
void RobotCMDTask()
{
   // BMI088Acquire(bmi088_test,&bmi088_data) ;
    // 从其他应用获取回传数据
#ifdef ONE_BOARD
    SubGetMessage(chassis_feed_sub, (void *)&chassis_fetch_data);
#endif // ONE_BOARD
#ifdef GIMBAL_BOARD
    chassis_fetch_data = *(Chassis_Upload_Data_s *)CANCommGet(cmd_can_comm);
#endif // GIMBAL_BOARD
    const uint8_t shoot_feedback_updated = SubGetMessage(shoot_feed_sub, &shoot_fetch_data);
    if (SubGetMessage(gimbal_feed_sub, &gimbal_fetch_data) && !gimbal_pose_synced)
    {
        gimbal_cmd_send.yaw   = gimbal_fetch_data.gimbal_imu_data.YawTotalAngle;
        gimbal_cmd_send.pitch = gimbal_fetch_data.gimbal_imu_data.Pitch;
        gimbal_pose_synced = 1;
    }

    // 根据gimbal的反馈值计算云台和底盘正方向的夹角,不需要传参,通过static私有变量完成
    CalcOffsetAngle();
    // FS遥控器没有键鼠,统一由遥控器控制;左开关1[中]为视觉辅助模式(在RemoteControlSet内处理)
    RemoteControlSet();
    // [原DT7/键鼠模式选择]已切换为FS遥控,回退时注释上面的 RemoteControlSet(); 并取消下面注释
    // // 根据遥控器左侧开关,确定当前使用的控制模式为遥控器调试还是键鼠
    // if (switch_is_down(rc_data[TEMP].rc.switch_left)) // 遥控器左侧开关状态为[下],遥控器控制
    //     RemoteControlSet();
    // else if (switch_is_up(rc_data[TEMP].rc.switch_left)) // 遥控器左侧开关状态为[上],键盘控制
    //     MouseKeySet();

    EmergencyHandler(); // 处理模块离线和遥控器急停等紧急情况
    JAM_CHECK(HAL_GetTick(), shoot_feedback_updated); // CMD检查卡弹并生成执行指令

    // 设置视觉发送数据,还需增加加速度和角速度数据
    // VisionSetFlag(chassis_fetch_data.enemy_color,,chassis_fetch_data.bullet_speed)

    // 推送消息,双板通信,视觉通信等
    // 其他应用所需的控制数据在RemoteControlSet中完成设置
#ifdef ONE_BOARD
    PubPushMessage(chassis_cmd_pub, (void *)&chassis_cmd_send);
#endif // ONE_BOARD
#ifdef GIMBAL_BOARD
    CANCommSend(cmd_can_comm, (void *)&chassis_cmd_send);
#endif // GIMBAL_BOARD
    PubPushMessage(shoot_cmd_pub, (void *)&shoot_cmd_send);
    PubPushMessage(gimbal_cmd_pub, (void *)&gimbal_cmd_send);
}
