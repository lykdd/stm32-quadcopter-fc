#ifndef COM_PID_H
#define COM_PID_H

#include "main.h"

#define PID_PERIOD 0.006
#define PID_OUTER_LIMIT 150.0f   // 外环输出限幅（期望角速度 ±150°/s）



// PID结构体
// kp ki kd需要在初始化时确定  目标值和测量值需要在计算时传递
typedef struct
{
    float kp;
    float ki;
    float kd;
    float err;     // 误差值
    float desire;   // 目标值
    float measure;  // 测量值
    float last_err; // 上一次的误差
    float integral; // 积分累积
    float integral_max; // 积分限幅
    float output;   // 输出结果
}PID_Struct;


// 单次PID计算
void Com_PID_Calc(PID_Struct *pid);


// 串级PID计算
void Com_PID_Calc_Chain(PID_Struct *out_pid, PID_Struct *in_pid);


int16_t Com_limit(int16_t speed, int16_t max_speed, int16_t min_speed);

#endif

