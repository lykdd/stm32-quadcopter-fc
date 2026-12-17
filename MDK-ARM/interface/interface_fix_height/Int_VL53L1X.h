#ifndef __INT_VL53L1X_H__
#define __INT_VL53L1X_H__


#include "vl53l1_platform.h"
#include "VL53L1X_api.h"
#include "VL53L1X_calibration.h"
#include "FreeRTOS.h"
#include "task.h"


void Int_VL53L1X_Init(void);
uint16_t Int_VL53L1X_GetDistance(void);
// 读取带有效性检查的距离值：返回 1 表示有效，0 表示 I2C 失败/状态异常/超量程
uint8_t Int_VL53L1X_GetDistanceChecked(uint16_t *distance);



#endif

