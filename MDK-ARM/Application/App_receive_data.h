#ifndef _APP_RECEIVE_DATA_H_
#define _APP_RECEIVE_DATA_H_


#include "Int_SI24R1.h"
#include "Com_config.h"
#include "Int_VL53L1X.h"

// 定义帧头校验的值
#define FRAME_HEAD_CHECK_1 'l'
#define FRAME_HEAD_CHECK_2 'y'
#define FRAME_HEAD_CHECK_3 'k'

// 链路状态判定（基于时间，不依赖遥控器发送周期）
#define LINK_LOST_TIMEOUT_MS    300   // 超过 300ms 没有有效帧 => 断联
#define LINK_RECOVER_FRAMES     3     // 恢复需要收到 3 帧
#define LINK_RECOVER_WINDOW_MS  100   // 这 3 帧必须在 100ms 内收齐


// 接收状态码（0 = 有效，非 0 = 失败）
typedef enum
{
    RX_OK = 0,        // 有效帧
    RX_NO_PACKET,     // 射频没有收到包
    RX_HEAD_ERR,      // 帧头错误
    RX_SUM_ERR,       // 累加和错误
} Rx_Status;

// 接收统计
typedef struct
{
    uint32_t ok;         // 有效帧
    uint32_t no_packet;  // 没收到
    uint32_t head_err;   // 帧头错
    uint32_t sum_err;    // 校验错
} Rx_Stats;

extern Rx_Stats rx_stats;


Rx_Status App_receive_data(void);
void App_process_remote_state(uint8_t res);
void App_process_flight_state(void);


#endif
