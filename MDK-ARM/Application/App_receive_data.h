#ifndef _APP_RECEIVE_DATA_H_
#define _APP_RECEIVE_DATA_H_


#include "Int_SI24R1.h"
#include "Com_config.h"
#include "Int_VL53L1X.h"

// 定义帧头校验的值
#define FRAME_HEAD_CHECK_1 'l'
#define FRAME_HEAD_CHECK_2 'y'
#define FRAME_HEAD_CHECK_3 'k'

// 最大重试次数：通信任务周期 6ms => 50 次 = 300ms 容错
// 电机噪声会造成短时丢包，阈值太小会频繁误判失联
#define MAX_RETRY_TIMES 50


uint8_t App_receive_data(void);
void App_process_remote_state(uint8_t res);
void App_process_flight_state(void);


#endif
