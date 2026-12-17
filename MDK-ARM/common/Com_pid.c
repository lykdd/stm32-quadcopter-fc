#include "Com_pid.h"



// 单次PID计算
void Com_PID_Calc(PID_Struct *pid)
{
    // 采样周期：未设置时回退默认 6ms，避免除以 0
    float dt = pid->period;
    if (dt <= 0.0f)
    {
        dt = PID_PERIOD;
    }

    // 有了目标值和测量值  计算误差
    pid->err = pid->measure - pid->desire;

    // 计算积分误差
    pid->integral += pid->err;

    // 积分限幅，防止积分饱和
    if (pid->integral > pid->integral_max)
    {
        pid->integral = pid->integral_max;
    }
    else if (pid->integral < -pid->integral_max)
    {
        pid->integral = -pid->integral_max;
    }

    // 微分项：对测量值求导，避免目标值跳变造成微分冲击
    float der = 0.0f;
    if (pid->d_inited == 0)
    {
        // 首次计算：只记录测量值，微分从 0 开始，避免上电/复位后第一次跳变
        pid->last_measure = pid->measure;
        pid->d_filtered = 0.0f;
        pid->d_inited = 1;
    }
    else
    {
        der = pid->measure - pid->last_measure;
        pid->last_measure = pid->measure;

        // 一阶低通滤波，抑制微分会放大的高频噪声
        pid->d_filtered = PID_D_FILTER_ALPHA * der + (1.0f - PID_D_FILTER_ALPHA) * pid->d_filtered;
    }

    // 计算输出值
    pid->output = pid->kp * pid->err + (pid->ki * pid->integral * dt) + (pid->kd * pid->d_filtered) / dt;
}


// 串级PID计算
void Com_PID_Calc_Chain(PID_Struct *out_pid, PID_Struct *in_pid)
{
    // 先计算外环
    Com_PID_Calc(out_pid);

    // 外环输出限幅（期望角速度）
    if (out_pid->output > PID_OUTER_LIMIT)
    {
        out_pid->output = PID_OUTER_LIMIT;
    }
    else if (out_pid->output < -PID_OUTER_LIMIT)
    {
        out_pid->output = -PID_OUTER_LIMIT;
    }

    // 将外环的输出值作为内环的目标值
    in_pid->desire = out_pid->output;

    // 计算内环
    Com_PID_Calc(in_pid);
}



/**
 * @brief 电机速度限幅
 * 
 * @param speed 
 * @param max_speed 
 * @param min_speed 
 * @return int16_t 
 */
int16_t Com_limit(int16_t speed, int16_t max_speed, int16_t min_speed)
{
    if (speed > max_speed)
    {
        return max_speed;
    }
    else if (speed < min_speed)
    {
        return min_speed;
    }
    else
    {
        return speed;
    }
}
