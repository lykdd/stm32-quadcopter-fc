#ifndef COM_PID_H
#define COM_PID_H

#include "main.h"

#define PID_PERIOD 0.006
#define PID_OUTER_LIMIT 150.0f   // 外环输出限幅（期望角速度 ±150°/s）
#define PID_D_FILTER_ALPHA 0.3f  // 微分项一阶低通系数（越大响应越快，越小越平滑）



// PID结构体
// kp ki kd需要在初始化时确定  目标值和测量值需要在计算时传递
typedef struct
{
    float kp;
    float ki;
    float kd;
    float period;   // 采样周期（秒）：6ms 姿态环填 0.006，24ms 定高填 0.024
    float err;     // 误差值
    float desire;   // 目标值
    float measure;  // 测量值
    float last_measure; // 上一次的测量值（微分用）
    float d_filtered;   // 低通滤波后的微分值
    float integral; // 积分累积
    float integral_max; // 积分限幅
    float output;   // 输出结果
    uint8_t d_inited;   // 微分状态是否已初始化
}PID_Struct;


// 单次PID计算
void Com_PID_Calc(PID_Struct *pid);


// 串级PID计算
void Com_PID_Calc_Chain(PID_Struct *out_pid, PID_Struct *in_pid);


int16_t Com_limit(int16_t speed, int16_t max_speed, int16_t min_speed);

#endif

