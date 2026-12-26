/**
 * @file steering.h
 * @brief 舵轮底盘轮组定义
 *
 * @note  每个轮组 = 1个3508驱动轮(C620) + 1个6020舵向电机.
 *        底盘坐标系: x 指向正前方, y 指向正左方; 舵向角 0° 表示轮子朝正前方.
 */
#ifndef STEERING_H
#define STEERING_H

#include "dji_motor.h"

/* 舵轮轮组: 1个驱动轮 + 1个舵向电机 + 几何/标定参数 */
typedef struct
{
    DJIMotorInstance *drive; // 驱动轮(M3508/C620), 速度闭环, 输入单位: 转子rpm
    DJIMotorInstance *steer; // 舵向(GM6020), 角度闭环, 输入单位: total_angle(°)

    float pos_x;        // 轮心相对底盘旋转中心的位置(mm), 前正
    float pos_y;        // 轮心相对底盘旋转中心的位置(mm), 左正
    float steer_offset; // 舵向机械零位(°): 轮子朝正前方时舵向电机的 total_angle
    float steer_dir;    // 舵向角方向修正: +1/-1, 使"解算角增大"对应"轮子逆时针转"

    float angle_fb;  // 舵向当前角(°), 已扣零位并乘 steer_dir, 与解算角同一坐标系
    float angle_ref; // 舵向目标角(°), 底盘坐标系
    float drive_rpm; // 驱动轮目标转速(转子rpm), 正负由就近化与模块方向决定
} SwerveWheel_s;

#endif // !STEERING_H
