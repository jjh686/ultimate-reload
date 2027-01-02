#include "gimbal.h"
#include "robot_def.h"
#include "dji_motor.h"
#include "ins_task.h"
#include "message_center.h"
#include "general_def.h"
#include "bmi088.h"
#include "bsp_dwt.h"
#include "arm_math.h"
#include <math.h>

/* ==================== 重装云台参数结构体与状态枚举 ==================== */
typedef struct
{
    float angle_kp;     // 角度外环 Kp
    float speed_kp;     // 速度内环 Kp
    float speed_ki;     // 速度内环 Ki
    float speed_maxout; // 速度内环电压输出限幅 (counts, GM6020 电压模式最大 25000)
    float ff_cos;       // 重力前馈 cos(pitch) 系数 (counts)
    float ff_sin;       // 重力前馈 sin(pitch) 系数 (counts)
} PitchProfile_s;

typedef enum
{
    DOCK_IDLE = 0,       // 停止/卸力
    DOCK_MOVING_POS = 1, // 正向点动中 (CH5 VRA旋钮右拧)
    DOCK_MOVING_NEG = 2, // 反向点动中 (CH5 VRA旋钮左拧)
    DOCK_STALL_POS = 3,  // 正向顶死堵转, 已自动卸力锁存 (VRA回中或左拧即解锁)
    DOCK_STALL_NEG = 4,  // 反向顶死堵转, 已自动卸力锁存 (VRA回中或右拧即解锁)
} Dock_2006_State_e;

/* ==================== 电机与消息实例 ==================== */
static attitude_t *gimba_IMU_data;                // 云台IMU数据
static DJIMotorInstance *yaw_motor, *pitch_motor; // Yaw(ID2), Pitch(ID1), 统一 0x1FF 电压模式
static DJIMotorInstance *gimbal_2006;             // 结合机构 M2006(CAN2, ID4, 0x200)

static Publisher_t *gimbal_pub;
static Subscriber_t *gimbal_sub;
static Gimbal_Upload_Data_s gimbal_feedback_data;
static Gimbal_Ctrl_Cmd_s gimbal_cmd_recv;

/* ==================== 内部状态量 ==================== */
static float pitch_angle_fb;    // Pitch IMU 角度 (°)
static float pitch_rate_fb;     // Pitch IMU 角速度 (°/s)
static float yaw_rate_fb;       // Yaw   IMU 角速度 (°/s)

static float pitch_voltage_ff;  // Pitch 电压前馈 (重力补偿 counts)
static float pitch_speed_ff;    // Pitch 速度环前馈 (°/s, 目标角速度前馈提升遥控跟手度)
static float yaw_speed_ff;      // Yaw 速度环前馈 (°/s, 底盘旋转自稳补偿)
static float yaw_voltage_ff;    // Yaw 电压前馈 (BEMF 反电动势补偿 counts)

static float last_offset = 0.0f;
static float last_pitch_ref = 0.0f;
static uint8_t pitch_ref_inited = 0;
static float pitch_unlock_elapsed_s = 0.0f; // 解锁后软启动计时(0~0.25s 屏蔽速度/静摩擦前馈并斜坡释放重力前馈)
static uint32_t gimbal_dt_cnt = 0;

/* Pitch 空载<->重载过渡系数: 0.0=纯空载, 1.0=纯重载 */
static float pitch_load_alpha = 0.0f;
/* Pitch 重力前馈专用 1.3Hz 低通实测角(既不因 ref 跳变反推, 又能将 14Hz 结构模态衰减 10 倍) */
static float pitch_ff_angle_lpf = 0.0f;
static uint8_t pitch_ff_lpf_inited = 0;
static float pitch_fric_ff_state = 0.0f; // 静摩擦突破前馈状态(快升缓降, 消除停杆骤降卡顿后二次点头)

/* 结合 M2006 堵转检测与行程标定状态 */
static Dock_2006_State_e dock_state = DOCK_IDLE;
static uint8_t dock_zero_inited = 0;
static float dock_zero_rotor_deg = 0.0f;
static uint8_t dock_stall_counting = 0;
static uint32_t dock_stall_t0 = 0;
static uint8_t dock_pos_stop_valid = 0;
static uint8_t dock_neg_stop_valid = 0;

/* ==================== 在线调参变量 (EmberProbe 可直接修改并实时生效) ==================== */
/* Yaw 实装闭环初调参数 (电压模式 0x1FF, 已验证正负反馈正确, 需克服 ±5500 滑环/轴承静摩擦) */
volatile float dbg_yaw_akp       = 12.0f;    // 角度环 Kp
volatile float dbg_yaw_skp       = 60.0f;    // 速度环 Kp
volatile float dbg_yaw_ski       = 80.0f;    // 速度环 Ki (克服 ±5500 静摩擦消除静差)
volatile float dbg_yaw_smaxout   = 20000.0f; // 电压限幅 (稳后可放到 24000)
volatile float dbg_yaw_ff_gain   = 0.0f;     // 底盘跟随角速度前馈系数 (初测置0, 稳后可试 0.6~0.8)
volatile float dbg_yaw_bemf_ff   = 0.0f;     // 反电动势电压前馈 (counts / (°/s), 稳后可参考哨兵标定)

/* Pitch 连杆反面统一居中定版参数 (电压模式 0x1FF, 空/带载仅差~2100<静摩擦全宽, 一套参数通吃, 默认关闭切档防误切) */
volatile uint8_t dbg_pitch_auto_load   = 0;     // 0=反面统一参数通吃(推荐, 0误切); 1=启用自动双参数切换
volatile uint8_t dbg_pitch_load_mode   = 0;     // 0=默认统一参数集, 1=备用重载集
volatile float   dbg_pitch_vff_gain    = 1.00f; // Pitch 目标速度前馈系数(紧跟 ref 消除停杆拖尾, 0~1.2)
volatile float   dbg_pitch_fric_empty  = 700.0f;// 反面统一静摩擦突破前馈(counts, 起步快升/停杆0.08s缓降不卡顿)
volatile float   dbg_pitch_fric_loaded = 700.0f;// 反面统一静摩擦突破前馈(counts)
volatile float   dbg_bus_voltage_v     = 24.0f; // 母线电压(V), 供重力前馈归一化 (后续可接入裁判/超电电压)
volatile PitchProfile_s dbg_pitch_empty = {
    .angle_kp     = 16.0f,
    .speed_kp     = 35.0f,
    .speed_ki     = 120.0f,
    .speed_maxout = 18000.0f,
    .ff_cos       = PITCH_FF_EMPTY_COS,
    .ff_sin       = PITCH_FF_EMPTY_SIN,
};
volatile PitchProfile_s dbg_pitch_loaded = {
    .angle_kp     = 16.0f,
    .speed_kp     = 35.0f,
    .speed_ki     = 120.0f,
    .speed_maxout = 18000.0f,
    .ff_cos       = PITCH_FF_LOADED_COS,
    .ff_sin       = PITCH_FF_LOADED_SIN,
};

/* 结合 M2006 点动、堵转阈值与无遥控台架测试在线可调参数 */
volatile float    dbg_dock_speed_aps  = DOCK_2006_SPEED_APS;     // 点动转速 (°/s, 1800 = 300rpm转子)
volatile float    dbg_dock_stall_th   = DOCK_2006_STALL_CURR_TH; // 堵转电流阈值 (4500 ≈ 4.5A)
volatile uint8_t  dbg_dock_zero_reset = 0;                       // 置 1 清零行程原点并重新记录两端行程
volatile int8_t   dbg_dock_test_dir   = 0;                       // 无遥控台架点动: 1=正转, -1=反转, 0=停 (限时自动归0, 遥控解锁自动让位)
volatile uint16_t dbg_dock_test_ms    = 1000u;                   // 无遥控单次点动最长时长 (ms, 默认1000防飞车, 上限15000)

/* ==================== EmberProbe 观测曲线变量 ==================== */
volatile uint8_t  dbg_yaw_online;
volatile uint16_t dbg_yaw_ecd;
volatile float    dbg_yaw_ref, dbg_yaw_fb, dbg_yaw_err, dbg_yaw_spd_fb;
volatile float    dbg_yaw_out;
volatile int16_t  dbg_yaw_cur;
volatile uint8_t  dbg_yaw_temp;

volatile uint8_t  dbg_pitch_online;
volatile uint8_t  dbg_pitch_ecd_fault; // 1=编码器离开连杆正面安全窗[5850,6800], 已自动卸力防翻死点飞车
volatile uint16_t dbg_pitch_ecd;
volatile float    dbg_pitch_ref, dbg_pitch_fb, dbg_pitch_err, dbg_pitch_spd_fb;
volatile float    dbg_pitch_ff, dbg_pitch_out, dbg_pitch_load_alpha;
volatile int16_t  dbg_pitch_cur;
volatile uint8_t  dbg_pitch_temp;

volatile uint8_t  dbg_dock_online;
volatile uint8_t  dbg_dock_state;
volatile float    dbg_dock_out_deg;      // 相对零位的输出轴累计转角 (°)
volatile float    dbg_dock_pos_stop_deg; // 正向堵转端点输出轴角 (°)
volatile float    dbg_dock_neg_stop_deg; // 反向堵转端点输出轴角 (°)
volatile float    dbg_dock_stroke_deg;   // 实测正反两端总行程 (°)
volatile int16_t  dbg_dock_current;      // 2006 反馈电流 (原始值)
volatile float    dbg_dock_spd_fb;       // 2006 反馈转子角速度 (°/s)

/* ==================== 私有辅助函数 ==================== */
static inline float LerpFloat(float a, float b, float alpha)
{
    return a + (b - a) * alpha;
}

static void ClearMotorPids(DJIMotorInstance *motor)
{
    PIDClear(&motor->motor_controller.angle_PID);
    PIDClear(&motor->motor_controller.speed_PID);
    PIDClear(&motor->motor_controller.current_PID);
}

/**
 * @brief 自动识别 Pitch 空载 / 重载状态 (零额外硬件、不占遥控开关)
 *        原理: 空载偏后重需正电压(+600~+5600), 重载偏前重需负电压(-1600~-7700), 两者符号相反且差距大.
 *        规则A: 慢速稳态(fb<=4°)比较实际输出与两模型中值, 连续 0.35s 偏向另一侧即切档;
 *        规则B: 若开机/切换瞬间猜反导致拉不动(|err|>2° 且积分朝反向顶过 2500), 连续 0.25s 立即快切.
 */
static void PitchAutoLoadDetect(float dt, uint8_t active_ok)
{
    static float steady_confirm_s  = 0.0f;
    static float stuck_confirm_s   = 0.0f;
    static float switch_cooldown_s = 0.0f;

    if (!dbg_pitch_auto_load || !active_ok)
    {
        steady_confirm_s = 0.0f;
        stuck_confirm_s  = 0.0f;
        return;
    }

    if (switch_cooldown_s > 0.0f)
    {
        switch_cooldown_s -= dt;
        steady_confirm_s = 0.0f;
        stuck_confirm_s  = 0.0f;
        return;
    }

    float v_bus = dbg_bus_voltage_v;
    LIMIT_MIN_MAX(v_bus, 18.0f, 28.0f);
    const float u_24    = (pitch_motor->motor_controller.speed_PID.Output + pitch_voltage_ff) * (v_bus / 24.0f);
    const float iout    = pitch_motor->motor_controller.speed_PID.Iout;
    const float err     = gimbal_cmd_recv.pitch - pitch_angle_fb;
    const float abs_spd = fabsf(pitch_rate_fb);

    // 规则 B: 模式猜反/装卸瞬间掉落上浮 -> 0.12s 快速纠偏切档
    //         用方向门控替代 |spd|<8 限制, 刚下掉/刚上浮(2°~3°)立刻启动计时接住;
    //         正常推杆甩头时速度朝向 ref 且积分不顶高, 不会误触发.
    if (dbg_pitch_load_mode != 0u)
    {
        const uint8_t floating_up = (err > 2.0f && iout > 2200.0f && pitch_rate_fb < 5.0f);
        const uint8_t stuck_high  = (err > 0.8f && iout > 4500.0f && abs_spd < 8.0f);
        if (u_24 > -1800.0f && (floating_up || stuck_high))
        {
            stuck_confirm_s += dt;
            if (stuck_confirm_s >= 0.12f)
            {
                dbg_pitch_load_mode = 0u;
                switch_cooldown_s   = 1.2f;
                stuck_confirm_s     = 0.0f;
                steady_confirm_s    = 0.0f;
                return;
            }
        }
        else
        {
            stuck_confirm_s = 0.0f;
        }
    }
    else
    {
        const uint8_t sagging_down = (err < -2.0f && iout < -2200.0f && pitch_rate_fb > -5.0f);
        const uint8_t stuck_low    = (err < -0.8f && iout < -4500.0f && abs_spd < 8.0f);
        if (u_24 < -600.0f && (sagging_down || stuck_low))
        {
            stuck_confirm_s += dt;
            if (stuck_confirm_s >= 0.12f)
            {
                dbg_pitch_load_mode = 1u;
                switch_cooldown_s   = 1.2f;
                stuck_confirm_s     = 0.0f;
                steady_confirm_s    = 0.0f;
                return;
            }
        }
        else
        {
            stuck_confirm_s = 0.0f;
        }
    }

    // 规则 A: 慢速稳态(fb <= 4°, 此区间空/重载力矩差 3800~13300) -> 0.35s 平滑切档
    if (abs_spd < 12.0f && fabsf(err) < 4.0f && pitch_angle_fb <= 4.0f)
    {
        const float rad      = pitch_angle_fb * DEGREE_2_RAD;
        const float c        = arm_cos_f32(rad);
        const float s        = arm_sin_f32(rad);
        const float u_empty  = dbg_pitch_empty.ff_cos  * c + dbg_pitch_empty.ff_sin  * s;
        const float u_loaded = dbg_pitch_loaded.ff_cos * c + dbg_pitch_loaded.ff_sin * s;
        const float gap      = u_empty - u_loaded;
        if (gap > 2000.0f)
        {
            const float u_mid = 0.5f * (u_empty + u_loaded);
            float margin      = 0.20f * gap;
            if (margin < 600.0f)
                margin = 600.0f;

            if (dbg_pitch_load_mode != 0u && u_24 > (u_mid + margin))
            {
                steady_confirm_s += dt;
                if (steady_confirm_s >= 0.35f)
                {
                    dbg_pitch_load_mode = 0u;
                    switch_cooldown_s   = 1.2f;
                    steady_confirm_s    = 0.0f;
                }
            }
            else if (dbg_pitch_load_mode == 0u && u_24 < (u_mid - margin))
            {
                steady_confirm_s += dt;
                if (steady_confirm_s >= 0.35f)
                {
                    dbg_pitch_load_mode = 1u;
                    switch_cooldown_s   = 1.2f;
                    steady_confirm_s    = 0.0f;
                }
            }
            else
            {
                steady_confirm_s = 0.0f;
            }
        }
    }
    else
    {
        steady_confirm_s = 0.0f;
    }
}

/**
 * @brief 更新 Yaw/Pitch 在线整定参数、空载/重载平滑插值及重力/自稳前馈
 */
static void GimbalUpdateParamsAndFF(float dt, uint8_t active)
{
    // 1. 同步 Yaw 在线参数 (带安全钳位, 防止误输非法值)
    float y_akp = dbg_yaw_akp;
    float y_skp = dbg_yaw_skp;
    float y_ski = dbg_yaw_ski;
    float y_max = dbg_yaw_smaxout;
    LIMIT_MIN_MAX(y_akp, 0.0f, 50.0f);
    LIMIT_MIN_MAX(y_skp, 0.0f, 500.0f);
    LIMIT_MIN_MAX(y_ski, 0.0f, 1000.0f);
    LIMIT_MIN_MAX(y_max, 0.0f, 24000.0f);
    yaw_motor->motor_controller.angle_PID.Kp = y_akp;
    yaw_motor->motor_controller.speed_PID.Kp = y_skp;
    yaw_motor->motor_controller.speed_PID.Ki = y_ski;
    yaw_motor->motor_controller.speed_PID.MaxOut = y_max;

    // 2. Pitch 空载 <-> 重载平滑斜坡过渡
    const float prev_alpha = pitch_load_alpha;
    float target_alpha = (dbg_pitch_load_mode != 0u) ? 1.0f : 0.0f;
    float max_step = (PITCH_LOAD_BLEND_S > 0.0f) ? (dt / PITCH_LOAD_BLEND_S) : 1.0f;
    if (pitch_load_alpha < target_alpha)
    {
        pitch_load_alpha += max_step;
        if (pitch_load_alpha > target_alpha)
            pitch_load_alpha = target_alpha;
    }
    else if (pitch_load_alpha > target_alpha)
    {
        pitch_load_alpha -= max_step;
        if (pitch_load_alpha < target_alpha)
            pitch_load_alpha = target_alpha;
    }
    const float delta_alpha = pitch_load_alpha - prev_alpha;
    dbg_pitch_load_alpha = pitch_load_alpha;

    float p_akp  = LerpFloat(dbg_pitch_empty.angle_kp,     dbg_pitch_loaded.angle_kp,     pitch_load_alpha);
    float p_skp  = LerpFloat(dbg_pitch_empty.speed_kp,     dbg_pitch_loaded.speed_kp,     pitch_load_alpha);
    float p_ski  = LerpFloat(dbg_pitch_empty.speed_ki,     dbg_pitch_loaded.speed_ki,     pitch_load_alpha);
    float p_max  = LerpFloat(dbg_pitch_empty.speed_maxout, dbg_pitch_loaded.speed_maxout, pitch_load_alpha);
    float ff_cos = LerpFloat(dbg_pitch_empty.ff_cos,       dbg_pitch_loaded.ff_cos,       pitch_load_alpha);
    float ff_sin = LerpFloat(dbg_pitch_empty.ff_sin,       dbg_pitch_loaded.ff_sin,       pitch_load_alpha);

    LIMIT_MIN_MAX(p_akp, 0.0f, 50.0f);
    LIMIT_MIN_MAX(p_skp, 0.0f, 500.0f);
    LIMIT_MIN_MAX(p_ski, 0.0f, 1000.0f);
    LIMIT_MIN_MAX(p_max, 0.0f, 24000.0f);

    // 曲柄连杆低头区增益自适应调度: 反面 fb 从 +9.0° -> +16.0° 靠近底部时机械增力比上升,
    // 按传动比平滑将 speed_kp / angle_kp 降至 55% (speed_ki 降至 70%), 保持中段高刚度并压制低头共振
    float low_gain_scale = 1.0f;
    float low_ki_scale   = 1.0f;
    if (pitch_angle_fb > 9.0f)
    {
        float u = (pitch_angle_fb - 9.0f) / 7.0f;
        LIMIT_MIN_MAX(u, 0.0f, 1.0f);
        low_gain_scale = 1.0f - 0.45f * u; // 1.00 -> 0.55
        low_ki_scale   = 1.0f - 0.30f * u; // 1.00 -> 0.70
    }
    pitch_motor->motor_controller.angle_PID.Kp = p_akp * low_gain_scale;
    pitch_motor->motor_controller.speed_PID.Kp = p_skp * low_gain_scale;
    pitch_motor->motor_controller.speed_PID.Ki = p_ski * low_ki_scale;
    pitch_motor->motor_controller.speed_PID.MaxOut = p_max;

    // 3. 计算角偏移微分 (带 ±180° 跨零折算与真实 dt)
    float delta_offset = gimbal_cmd_recv.offset_angle - last_offset;
    if (delta_offset > 180.0f)
        delta_offset -= 360.0f;
    else if (delta_offset < -180.0f)
        delta_offset += 360.0f;
    last_offset = gimbal_cmd_recv.offset_angle;

    if (!active)
    {
        pitch_ff_angle_lpf     = pitch_angle_fb;
        pitch_ff_lpf_inited    = 1;
        last_pitch_ref         = gimbal_cmd_recv.pitch;
        pitch_ref_inited       = 1;
        pitch_unlock_elapsed_s = 0.0f;
        pitch_fric_ff_state    = 0.0f;
        pitch_speed_ff         = 0.0f;
        pitch_voltage_ff       = 0.0f;
        yaw_speed_ff           = 0.0f;
        yaw_voltage_ff         = 0.0f;
        return;
    }

    if (pitch_unlock_elapsed_s < 1.0f)
        pitch_unlock_elapsed_s += dt;
    const float unlock_ff_scale = (pitch_unlock_elapsed_s < 0.20f) ? (pitch_unlock_elapsed_s / 0.20f) : 1.0f;

    // 4. Pitch 目标角速度前馈 (°/s, 提升遥控跟手度; 解锁前 0.25s 屏蔽以防限位滑回引起冲击)
    float d_pitch_ref_dt = 0.0f;
    if (pitch_ref_inited)
        d_pitch_ref_dt = (gimbal_cmd_recv.pitch - last_pitch_ref) / dt;
    last_pitch_ref   = gimbal_cmd_recv.pitch;
    pitch_ref_inited = 1;
    if (pitch_unlock_elapsed_s < 0.25f)
    {
        pitch_speed_ff = 0.0f;
    }
    else
    {
        float p_vff_gain = dbg_pitch_vff_gain;
        LIMIT_MIN_MAX(p_vff_gain, 0.0f, 1.5f);
        pitch_speed_ff = p_vff_gain * d_pitch_ref_dt;
        LIMIT_MIN_MAX(pitch_speed_ff, -100.0f, 100.0f);
    }

    // 5. Pitch 重力前馈 + 平滑静摩擦突破前馈 (用 2Hz 低通实测角压制 14Hz 共振; 解锁前 0.20s 软启动无冲击)
    if (!pitch_ff_lpf_inited)
    {
        pitch_ff_angle_lpf  = pitch_angle_fb;
        pitch_ff_lpf_inited = 1;
    }
    else
    {
        const float lpf_alpha = dt / (0.08f + dt);
        pitch_ff_angle_lpf += lpf_alpha * (pitch_angle_fb - pitch_ff_angle_lpf);
    }
    float p_fric = LerpFloat(dbg_pitch_fric_empty, dbg_pitch_fric_loaded, pitch_load_alpha);
    LIMIT_MIN_MAX(p_fric, 0.0f, 3000.0f);
    const float u_fric_target = (pitch_unlock_elapsed_s < 0.25f) ? 0.0f : (p_fric * tanhf(d_pitch_ref_dt / 12.0f));
    if (fabsf(u_fric_target) >= fabsf(pitch_fric_ff_state) || (u_fric_target * pitch_fric_ff_state < 0.0f))
    {
        // 起步/加速/换向: 立即跟上突破静摩擦
        pitch_fric_ff_state = u_fric_target;
    }
    else
    {
        // 停杆/减速: 0.08s 指数平滑撤出, 避免骤降把云台刹卡在半路导致 0.4s 后二次补点头/抬头
        const float decay = dt / (0.08f + dt);
        pitch_fric_ff_state += decay * (u_fric_target - pitch_fric_ff_state);
        if (fabsf(pitch_fric_ff_state) < 5.0f && fabsf(u_fric_target) < 1.0f)
            pitch_fric_ff_state = 0.0f;
    }
    float u_fric = pitch_fric_ff_state;

    const uint16_t p_ecd = pitch_motor->measure.ecd;
    const uint8_t  p_near_bdc = (uint8_t)(DaemonIsOnline(pitch_motor->daemon) &&
                                          p_ecd >= PITCH_ECD_BRAKE_START &&
                                          p_ecd <= PITCH_ECD_SAFE_MAX);
    if (p_near_bdc)
    {
        // 靠近下死点(5631)时立刻切断向下速度/静摩擦前馈与正向积分累积, 防止过冲翻死点
        if (pitch_speed_ff > 0.0f)
            pitch_speed_ff = 0.0f;
        if (u_fric > 0.0f)
        {
            u_fric = 0.0f;
            pitch_fric_ff_state = 0.0f;
        }
        if (pitch_motor->motor_controller.speed_PID.Iout > 0.0f)
            pitch_motor->motor_controller.speed_PID.Iout = 0.0f;
    }

    float v_bus = dbg_bus_voltage_v;
    LIMIT_MIN_MAX(v_bus, 18.0f, 28.0f);
    const float p_rad   = pitch_ff_angle_lpf * DEGREE_2_RAD;
    const float p_cos   = arm_cos_f32(p_rad);
    const float p_sin   = arm_sin_f32(p_rad);
    const float v_scale = (24.0f / v_bus) * unlock_ff_scale;

    // 切载无扰交接 (Bumpless Transfer): 同步从速度环积分扣除切档前馈增量,
    // 保持 (Iout + pitch_voltage_ff) 总力矩连续无突跳, 消除装卸瞬间同向叠加甩头冲击
    if (delta_alpha != 0.0f)
    {
        const float delta_ff_load = delta_alpha *
            ((dbg_pitch_loaded.ff_cos - dbg_pitch_empty.ff_cos) * p_cos +
             (dbg_pitch_loaded.ff_sin - dbg_pitch_empty.ff_sin) * p_sin) * v_scale;
        float new_iout = pitch_motor->motor_controller.speed_PID.Iout - delta_ff_load;
        const float i_lim = pitch_motor->motor_controller.speed_PID.IntegralLimit;
        LIMIT_MIN_MAX(new_iout, -i_lim, i_lim);
        pitch_motor->motor_controller.speed_PID.Iout = new_iout;
    }

    pitch_voltage_ff = (ff_cos * p_cos + ff_sin * p_sin + u_fric) * v_scale;
    if (p_near_bdc)
    {
        // 编码器防死点刹车墙: 死点附近 d(fb)/d(ecd)->0 导致 IMU 失明, 直接用转子角速度做反向粘滞刹车 + 柔和回托
        float u_brake = 0.0f;
        if (pitch_motor->measure.speed_aps > 0.0f)
            u_brake -= 15.0f * pitch_motor->measure.speed_aps;
        if (p_ecd > (PITCH_ECD_BRAKE_START + 100u))
            u_brake -= 12.0f * (float)(p_ecd - (PITCH_ECD_BRAKE_START + 100u));
        LIMIT_MIN_MAX(u_brake, -8000.0f, 0.0f);
        pitch_voltage_ff += u_brake * unlock_ff_scale;
    }
    LIMIT_MIN_MAX(pitch_voltage_ff, -12000.0f, 12000.0f);

    // 5. Yaw 速度前馈(底盘自稳) + 电压前馈(反电动势补偿)
    float ff_gain = dbg_yaw_ff_gain;
    LIMIT_MIN_MAX(ff_gain, -2.0f, 2.0f);
    yaw_speed_ff = ff_gain * (delta_offset / dt);
    LIMIT_MIN_MAX(yaw_speed_ff, -400.0f, 400.0f);

    float bemf_gain = dbg_yaw_bemf_ff;
    LIMIT_MIN_MAX(bemf_gain, -30.0f, 30.0f);
    yaw_voltage_ff = bemf_gain * yaw_motor->measure.speed_aps;
    LIMIT_MIN_MAX(yaw_voltage_ff, -8000.0f, 8000.0f);
}

/**
 * @brief 结合机构 M2006 (CAN2, ID4): 手动点动 + 过流堵转自动卸力保护 + 行程标定观测
 */
static void Dock2006Update(uint32_t now)
{
    const uint8_t online = DaemonIsOnline(gimbal_2006->daemon);
    dbg_dock_online = online;

    // 首次上线或手动置位复位标志时, 锁定当前位置为行程零点
    if (online && (!dock_zero_inited || dbg_dock_zero_reset != 0u))
    {
        dock_zero_rotor_deg   = gimbal_2006->measure.total_angle;
        dock_zero_inited      = 1;
        dbg_dock_zero_reset   = 0;
        dock_pos_stop_valid   = 0;
        dock_neg_stop_valid   = 0;
        dbg_dock_pos_stop_deg = 0.0f;
        dbg_dock_neg_stop_deg = 0.0f;
        dbg_dock_stroke_deg   = 0.0f;
    }

    const float out_deg = dock_zero_inited
        ? (gimbal_2006->measure.total_angle - dock_zero_rotor_deg) / DOCK_2006_REDUCTION_RATIO
        : 0.0f;
    dbg_dock_out_deg = out_deg;
    dbg_dock_current = gimbal_2006->measure.real_current;
    dbg_dock_spd_fb  = gimbal_2006->measure.speed_aps;

    static int8_t   dock_test_last_dir = 0;
    static uint32_t dock_test_t0       = 0;
    int8_t dir = 0;
    if (gimbal_cmd_recv.gimbal_mode != GIMBAL_ZERO_FORCE)
    {
        // 遥控已解锁: 自动清零无遥控台架测试覆盖, 完全交回 VRA 旋钮
        dbg_dock_test_dir  = 0;
        dock_test_last_dir = 0;
        dir                = gimbal_cmd_recv.motor2006_dir;
    }
    else
    {
        // 无遥控/急停台架测试: 仅驱动结合 2006 (Yaw/Pitch 仍保持零力), 限时自动归 0 且保留全部堵转卸力保护
        int8_t test_dir = dbg_dock_test_dir;
        if (test_dir > 0)
            test_dir = 1;
        else if (test_dir < 0)
            test_dir = -1;

        if (test_dir == 0)
        {
            dock_test_last_dir = 0;
            dir                = 0;
        }
        else
        {
            if (test_dir != dock_test_last_dir)
            {
                dock_test_t0       = now;
                dock_test_last_dir = test_dir;
            }
            uint32_t max_ms = dbg_dock_test_ms;
            if (max_ms > 15000u)
                max_ms = 15000u;
            if (max_ms == 0u || (uint32_t)(now - dock_test_t0) >= max_ms)
            {
                dbg_dock_test_dir  = 0;
                dock_test_last_dir = 0;
                dir                = 0;
            }
            else
            {
                dir = test_dir;
            }
        }
    }

    // 急停或VRA旋钮回中: 停止卸力并自动解除堵转锁存
    if (dir == 0)
    {
        DJIMotorStop(gimbal_2006);
        DJIMotorSetRef(gimbal_2006, 0.0f);
        ClearMotorPids(gimbal_2006);
        dock_state          = DOCK_IDLE;
        dock_stall_counting = 0;
        dbg_dock_state      = (uint8_t)dock_state;
        return;
    }

    // 同方向已触发堵转锁存: 保持零力保护, 防止持续顶死烧坏 M2006 (拨回停止或反向即可解锁)
    if ((dir > 0 && dock_state == DOCK_STALL_POS) ||
        (dir < 0 && dock_state == DOCK_STALL_NEG))
    {
        DJIMotorStop(gimbal_2006);
        DJIMotorSetRef(gimbal_2006, 0.0f);
        dbg_dock_state = (uint8_t)dock_state;
        return;
    }

    // 切换运动方向时清空上次堵转计数和 PID 积分
    const Dock_2006_State_e target_state = (dir > 0) ? DOCK_MOVING_POS : DOCK_MOVING_NEG;
    if (dock_state != target_state)
    {
        ClearMotorPids(gimbal_2006);
        dock_state          = target_state;
        dock_stall_counting = 0;
    }

    // 过流 + 低速双条件堵转检测 (仅在电机在线时判定)
    float stall_th = dbg_dock_stall_th;
    LIMIT_MIN_MAX(stall_th, 1500.0f, 8500.0f);
    if (online &&
        fabsf((float)gimbal_2006->measure.real_current) >= stall_th &&
        fabsf(gimbal_2006->measure.speed_aps) <= DOCK_2006_STALL_SPD_APS)
    {
        if (!dock_stall_counting)
        {
            dock_stall_t0       = now;
            dock_stall_counting = 1;
        }
        else if ((uint32_t)(now - dock_stall_t0) >= DOCK_2006_STALL_TIME_MS)
        {
            // 确认顶死到位: 立即停机卸力并锁存该方向, 记录端点位置和总行程
            DJIMotorStop(gimbal_2006);
            DJIMotorSetRef(gimbal_2006, 0.0f);
            ClearMotorPids(gimbal_2006);
            dock_stall_counting = 0;
            if (dir > 0)
            {
                dock_state            = DOCK_STALL_POS;
                dbg_dock_pos_stop_deg = out_deg;
                dock_pos_stop_valid   = 1;
            }
            else
            {
                dock_state            = DOCK_STALL_NEG;
                dbg_dock_neg_stop_deg = out_deg;
                dock_neg_stop_valid   = 1;
            }
            if (dock_pos_stop_valid && dock_neg_stop_valid)
                dbg_dock_stroke_deg = fabsf(dbg_dock_pos_stop_deg - dbg_dock_neg_stop_deg);

            dbg_dock_state = (uint8_t)dock_state;
            return;
        }
    }
    else
    {
        dock_stall_counting = 0;
    }

    // 正常点动输出
    float speed_aps = dbg_dock_speed_aps;
    LIMIT_MIN_MAX(speed_aps, 0.0f, 6000.0f);
    DJIMotorEnable(gimbal_2006);
    DJIMotorOuterLoop(gimbal_2006, SPEED_LOOP);
    DJIMotorSetRef(gimbal_2006, (dir > 0) ? speed_aps : -speed_aps);
    dbg_dock_state = (uint8_t)dock_state;
}

/* ==================== 云台初始化与主任务 ==================== */
void GimbalInit()
{
    gimba_IMU_data = INS_Init(); // IMU先初始化, 获取姿态数据指针

    // YAW: GM6020 电压模式(0x1FF), 挂底盘CAN2↔滑环↔云台CAN1 共享总线, ID2 (反馈 0x206), 与 CANComm(0x311/0x312) 零冲突
    Motor_Init_Config_s yaw_config = {
        .can_init_config = {
            .can_handle = &hcan1,
            .tx_id = GIMBAL_YAW_MOTOR_ID,
        },
        .controller_param_init_config = {
            .angle_PID = {
                .Kp = 12.0f,
                .Ki = 0.0f,
                .Kd = 0.0f,
                .DeadBand = 0.3f,
                .Improve = PID_Trapezoid_Intergral | PID_Integral_Limit | PID_Derivative_On_Measurement,
                .IntegralLimit = 100.0f,
                .MaxOut = 400.0f, // 放宽外环限速至 400 °/s
            },
            .speed_PID = {
                .Kp = 60.0f,
                .Ki = 80.0f,
                .Kd = 0.0f,
                .Improve = PID_Trapezoid_Intergral | PID_Integral_Limit | PID_Derivative_On_Measurement,
                .IntegralLimit = 6000.0f, // 覆盖 ±5500 轴承/滑环静摩擦, 消除稳态静差
                .MaxOut = 20000.0f,
            },
            .other_angle_feedback_ptr = &gimba_IMU_data->YawTotalAngle,
            .other_speed_feedback_ptr = &INS_GyroDeg[Z], // 1kHz 实时角速度(°/s), 消除 200Hz 反馈滞后
            .speed_feedforward_ptr    = &yaw_speed_ff,   // 修复原工程误填 current_feedforward_ptr 导致的空指针解引用
            .current_feedforward_ptr  = &yaw_voltage_ff, // 电压模式 BEMF 前馈
        },
        .controller_setting_init_config = {
            .angle_feedback_source = OTHER_FEED,
            .speed_feedback_source = OTHER_FEED,
            .outer_loop_type = ANGLE_LOOP,
            .close_loop_type = ANGLE_LOOP | SPEED_LOOP,
            .motor_reverse_flag = MOTOR_DIRECTION_NORMAL,
            .feedforward_flag = CURRENT_AND_SPEED_FEEDFORWARD,
        },
        .motor_type = GM6020,
    };

    // PITCH: GM6020 电压模式(0x1FF), 实物 CAN2 ID1 (反馈 0x205)
    Motor_Init_Config_s pitch_config = {
        .can_init_config = {
            .can_handle = &hcan2,
            .tx_id = GIMBAL_PITCH_MOTOR_ID,
        },
        .controller_param_init_config = {
            .angle_PID = {
                .Kp = 16.0f,
                .Ki = 0.0f,
                .Kd = 0.0f,
                .DeadBand = 0.2f,
                .Improve = PID_Trapezoid_Intergral | PID_Integral_Limit | PID_Derivative_On_Measurement,
                .IntegralLimit = 100.0f,
                .MaxOut = 110.0f, // 限速 110 °/s (> 摇杆满杆 79 °/s), 保证跟手不拖尾
            },
            .speed_PID = {
                .Kp = 35.0f,
                .Ki = 120.0f,
                .Kd = 0.0f,
                .Improve = PID_Trapezoid_Intergral | PID_Integral_Limit | PID_Derivative_On_Measurement,
                .IntegralLimit = 6000.0f,
                .MaxOut = 18000.0f,
            },
            .other_angle_feedback_ptr = &gimba_IMU_data->Pitch, // 1kHz 实时 Pitch 角度(°)
            .other_speed_feedback_ptr = &INS_GyroDeg[X],        // 1kHz 实时 Pitch 角速度(°/s), 彻底消除 5ms 滞后震荡
            .speed_feedforward_ptr    = &pitch_speed_ff,        // 目标角速度前馈, 显著提升遥控跟手度
            .current_feedforward_ptr  = &pitch_voltage_ff,      // 电压模式重力补偿前馈
        },
        .controller_setting_init_config = {
            .angle_feedback_source = OTHER_FEED,
            .speed_feedback_source = OTHER_FEED,
            .outer_loop_type = ANGLE_LOOP,
            .close_loop_type = ANGLE_LOOP | SPEED_LOOP,
            .motor_reverse_flag = MOTOR_DIRECTION_NORMAL,
            .feedback_reverse_flag = FEEDBACK_DIRECTION_NORMAL, // 连杆反面工作区(抬头ecd减小4227->3456, 低头ecd增大4227->5519), 极性与正面相反
            .feedforward_flag = CURRENT_AND_SPEED_FEEDFORWARD,
        },
        .motor_type = GM6020,
    };

    // 结合机构 M2006 (C610): 实物 CAN2 ID4 (控 0x200, 反 0x204), 避开发射机构 1/2/3
    Motor_Init_Config_s motor2006_config = {
        .can_init_config = {
            .can_handle = &hcan2,
            .tx_id = GIMBAL_DOCK_2006_ID,
        },
        .controller_param_init_config = {
            .angle_PID = {
                .Kp = 10.0f,
                .Ki = 0.0f,
                .Kd = 0.0f,
                .DeadBand = 0.5f,
                .IntegralLimit = 100.0f,
                .Improve = PID_Trapezoid_Intergral | PID_Integral_Limit | PID_Derivative_On_Measurement,
                .MaxOut = 1800.0f, // 预留后续一键位置环限速 (°/s)
            },
            .speed_PID = {
                .Kp = 3.0f,
                .Ki = 0.2f,
                .Kd = 0.0f,
                .Improve = PID_Integral_Limit,
                .IntegralLimit = 3000.0f,
                .MaxOut = 6000.0f, // 电流环参考限幅 6A, 与堵转阈值配合防烧 2006
            },
            .current_PID = {
                .Kp = 0.7f,
                .Ki = 0.1f,
                .Kd = 0.0f,
                .Improve = PID_Integral_Limit,
                .IntegralLimit = 4000.0f,
                .MaxOut = 6000.0f,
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

    yaw_motor   = DJIMotorInit(&yaw_config);
    pitch_motor = DJIMotorInit(&pitch_config);
    gimbal_2006 = DJIMotorInit(&motor2006_config);

    // 上电默认全部停机卸力, 等 CMD 任务收到有效遥控状态后再使能
    DJIMotorStop(yaw_motor);
    DJIMotorStop(pitch_motor);
    DJIMotorStop(gimbal_2006);
    ClearMotorPids(yaw_motor);
    ClearMotorPids(pitch_motor);
    ClearMotorPids(gimbal_2006);

    DWT_GetDeltaT(&gimbal_dt_cnt);
    gimbal_pub = PubRegister("gimbal_feed", sizeof(Gimbal_Upload_Data_s));
    gimbal_sub = SubRegister("gimbal_cmd", sizeof(Gimbal_Ctrl_Cmd_s));
}

void GimbalTask()
{
    SubGetMessage(gimbal_sub, &gimbal_cmd_recv);

    float dt = DWT_GetDeltaT(&gimbal_dt_cnt);
    if (dt <= 0.0f || dt > 0.1f)
        dt = 0.005f; // RobotTask 默认 200Hz

    pitch_angle_fb = gimba_IMU_data->Pitch;
    pitch_rate_fb  = INS_GyroDeg[X];
    yaw_rate_fb    = INS_GyroDeg[Z];

    const uint8_t  pitch_online = DaemonIsOnline(pitch_motor->daemon);
    const uint16_t pitch_ecd    = pitch_motor->measure.ecd;
    const uint8_t  pitch_ecd_ok = (!pitch_online) ||
                                  (pitch_ecd >= PITCH_ECD_SAFE_MIN && pitch_ecd <= PITCH_ECD_SAFE_MAX);
    dbg_pitch_ecd_fault = (pitch_online && !pitch_ecd_ok) ? 1u : 0u;

    const uint8_t gimbal_active = (gimbal_cmd_recv.gimbal_mode != GIMBAL_ZERO_FORCE);
    PitchAutoLoadDetect(dt, (uint8_t)(gimbal_active && pitch_online && pitch_ecd_ok));
    GimbalUpdateParamsAndFF(dt, gimbal_active);
    if (!pitch_ecd_ok)
    {
        pitch_speed_ff   = 0.0f;
        pitch_voltage_ff = 0.0f;
    }

    switch (gimbal_cmd_recv.gimbal_mode)
    {
    case GIMBAL_ZERO_FORCE:
        DJIMotorStop(yaw_motor);
        DJIMotorStop(pitch_motor);
        ClearMotorPids(yaw_motor);
        ClearMotorPids(pitch_motor);
        break;
    case GIMBAL_GYRO_MODE:
    case GIMBAL_FREE_MODE:
        DJIMotorEnable(yaw_motor);
        DJIMotorChangeFeed(yaw_motor, ANGLE_LOOP, OTHER_FEED);
        DJIMotorChangeFeed(yaw_motor, SPEED_LOOP, OTHER_FEED);
        DJIMotorSetRef(yaw_motor, gimbal_cmd_recv.yaw);
        if (pitch_ecd_ok)
        {
            DJIMotorEnable(pitch_motor);
            DJIMotorChangeFeed(pitch_motor, ANGLE_LOOP, OTHER_FEED);
            DJIMotorChangeFeed(pitch_motor, SPEED_LOOP, OTHER_FEED);
            DJIMotorSetRef(pitch_motor, gimbal_cmd_recv.pitch);
        }
        else
        {
            DJIMotorStop(pitch_motor);
            ClearMotorPids(pitch_motor);
        }
        break;
    default:
        DJIMotorStop(yaw_motor);
        DJIMotorStop(pitch_motor);
        break;
    }

    // 结合机构 M2006 控制与堵转保护
    Dock2006Update(HAL_GetTick());

    // 更新 EmberProbe 观测变量
    dbg_yaw_online   = DaemonIsOnline(yaw_motor->daemon);
    dbg_yaw_ecd      = yaw_motor->measure.ecd;
    dbg_yaw_ref      = gimbal_cmd_recv.yaw;
    dbg_yaw_fb       = gimba_IMU_data->YawTotalAngle;
    dbg_yaw_err      = yaw_motor->motor_controller.angle_PID.Err;
    dbg_yaw_spd_fb   = yaw_rate_fb;
    dbg_yaw_out      = yaw_motor->motor_controller.speed_PID.Output + yaw_voltage_ff;
    dbg_yaw_cur      = yaw_motor->measure.real_current;
    dbg_yaw_temp     = yaw_motor->measure.temperature;

    dbg_pitch_online = DaemonIsOnline(pitch_motor->daemon);
    dbg_pitch_ecd    = pitch_motor->measure.ecd;
    dbg_pitch_ref    = gimbal_cmd_recv.pitch;
    dbg_pitch_fb     = pitch_angle_fb;
    dbg_pitch_err    = pitch_motor->motor_controller.angle_PID.Err;
    dbg_pitch_spd_fb = pitch_rate_fb;
    dbg_pitch_ff     = pitch_voltage_ff;
    dbg_pitch_out    = pitch_motor->motor_controller.speed_PID.Output + pitch_voltage_ff;
    dbg_pitch_cur    = pitch_motor->measure.real_current;
    dbg_pitch_temp   = pitch_motor->measure.temperature;

    // 回传 IMU 与 Yaw 单圈角度给 CMD (供底盘跟随与姿态同步使用)
    gimbal_feedback_data.gimbal_imu_data              = *gimba_IMU_data;
    gimbal_feedback_data.yaw_motor_single_round_angle = yaw_motor->measure.angle_single_round;
    PubPushMessage(gimbal_pub, (void *)&gimbal_feedback_data);
}
