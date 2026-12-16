#ifndef COM_CONFIG_H
#define COM_CONFIG_H

#include "main.h"


// I2C 单次传输超时（ms）：正常一次传输约 0.1~0.5ms，留约 10 倍余量
// 不能设太大：I2C 异常时会阻塞控制环，1 秒的阻塞足以导致失控
#define I2C_TIMEOUT_MS  5


// 表示当前连接状态的枚举
typedef enum
{
    REMOTE_CONNECTED = 0,
    REMOTE_DISCONNECTED = 1,
}Remote_State;

// 表示当前飞行状态的枚举
typedef enum
{
    FLIGHT_IDLE = 0,
    FLIGHT_NORMAL = 1,
    FLIGHT_FIX_HEIGHT,
    FLIGHT_FAIL,
}Flight_State;

typedef struct 
{
    int16_t thr;
    int16_t yaw;
    int16_t pit;
    int16_t rol;
    uint8_t shutdown;
    uint8_t fix_height;
}Remote_Data;


// 油门解锁状态
typedef enum
{
    FREE = 0,
    MAX,
    LEAVE_MAX,
    MIN,
    UNLOCK,
}Thr_State;


// 陀螺仪数据
typedef struct
{
    int16_t gyro_x;   // 向右飞为正  表示横滚角
    int16_t gyro_y;   // 向前飞为正  表示俯仰角
    int16_t gyro_z;   // 逆时针为正  表示偏航角
}Gyro_struct;

typedef struct
{
    int16_t accel_x;  // 朝前的加速度为正
    int16_t accel_y;  // 朝右的加速度为正
    int16_t accel_z;  // 朝上的加速度为正
}Accel_struct;


typedef struct 
{
    Gyro_struct gyro;
    Accel_struct accel;
}Gyro_Accel_struct;


// 结算得到的欧拉角
typedef struct
{
    float yaw;
    float pit;
    float rol;
}Euler_struct;


// 飞行参数：供 VOFA 可视化
typedef struct
{
    float roll_deg;             // 横滚角（度）
    float pitch_deg;            // 俯仰角（度）
    float yaw_deg;              // 偏航角（度）
    float gyro_x_dps;           // X 轴角速度（度/秒）
    float gyro_y_dps;           // Y 轴角速度（度/秒）
    float gyro_z_dps;           // Z 轴角速度（度/秒）
    float throttle;             // 遥控油门
    float motor_left_top;       // 左上电机速度
    float motor_left_bottom;    // 左下电机速度
    float motor_right_top;      // 右上电机速度
    float motor_right_bottom;   // 右下电机速度
    float pid_roll_output;      // 横滚内环输出
    float pid_pitch_output;     // 俯仰内环输出
    float pid_yaw_output;       // 偏航内环输出
    float roll_err_deg;         // 横滚外环角度误差（度）
    float pitch_err_deg;        // 俯仰外环角度误差（度）
    float yaw_err_deg;          // 偏航外环角度误差（度）
    float gyro_x_err_dps;       // X 内环角速度误差（度/秒）
    float gyro_y_err_dps;       // Y 内环角速度误差（度/秒）
    float gyro_z_err_dps;       // Z 内环角速度误差（度/秒）
}Flight_Params;

#endif

