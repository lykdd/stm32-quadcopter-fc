#ifndef __INT_MOTOR_H__
#define __INT_MOTOR_H__

#include "tim.h"
#include "Com_debug.h"

typedef struct
{
    TIM_HandleTypeDef *tim;
    uint16_t channel;
    uint16_t speed;
}Motor_Struct;


/**
 * @brief 设置电机转速
 * 
 * @param speed 传入比较值 最大时1000 默认值为200
 */
void Int_motor_set_speed(Motor_Struct *motot);


/**
 * @brief 启动电机
 * 
 * @param motot 电机结构体
 */
void Int_motor_start(Motor_Struct *motot);

#endif 
