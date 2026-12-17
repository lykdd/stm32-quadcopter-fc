#ifndef APP_FLIGHT_H
#define APP_FLIGHT_H

#include "Int_mpu6050.h"
#include "Com_debug.h"
#include "math.h"
#include "Com_imu.h"
#include "int_motor.h"
#include "Int_VL53L1X.h"


extern volatile Flight_Params flight_params;


void App_flight_init(void);
void App_flight_get_euler_angle(void);
void App_flight_pid_process(void);
void App_flight_control_motor(void);
void App_flight_fix_height_pid_process(void);
// 进入定高时复位测距滤波和高度 PID 状态
void App_flight_fix_height_filter_reset(void);
void App_update_flight_params(void);


#endif

