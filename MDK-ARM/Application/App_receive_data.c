#include "App_receive_data.h"
#include "App_flight.h"

Remote_Data remote_data = {.thr = 0, .pit = 500, .rol = 500, .yaw = 500, .fix_height = 0, .shutdown = 0};

uint8_t rx_buff[TX_PLOAD_WIDTH] = {0};

extern Remote_State remote_state;
extern Flight_State flight_state;
extern uint16_t fix_height;

Thr_State thr_state = FREE;
uint32_t max_enter_time = 0;
uint32_t min_enter_time = 0;

// 接收统计
Rx_Stats rx_stats = {0};

/**
 * @brief 接收遥控器数据  =>  解析为结构体
 *
 * @return Rx_Status RX_OK: 有效帧；其他: 对应的失败原因
 */
Rx_Status App_receive_data(void)
{
    // 1. 从射频 FIFO 取包
    if (Int_SI24R1_RxPacket(rx_buff) != 0)
    {
        rx_stats.no_packet++;
        return RX_NO_PACKET;
    }

    // 2. 帧头校验
    if (rx_buff[0] != FRAME_HEAD_CHECK_1 ||
        rx_buff[1] != FRAME_HEAD_CHECK_2 ||
        rx_buff[2] != FRAME_HEAD_CHECK_3)
    {
        rx_stats.head_err++;
        return RX_HEAD_ERR;
    }

    // 3. 累加和校验
    uint32_t sum = 0;
    for (uint8_t i = 0; i < 13; i++)
    {
        sum += rx_buff[i];
    }

    uint32_t sum_receive = ((uint32_t)rx_buff[13] << 24) |
                           ((uint32_t)rx_buff[14] << 16) |
                           ((uint32_t)rx_buff[15] << 8)  |
                           ((uint32_t)rx_buff[16]);

    if (sum != sum_receive)
    {
        rx_stats.sum_err++;
        return RX_SUM_ERR;
    }

    // 4. 保存数据
    remote_data.thr = (rx_buff[3] << 8) | rx_buff[4];
    remote_data.yaw = (rx_buff[5] << 8) | rx_buff[6];
    remote_data.pit = (rx_buff[7] << 8) | rx_buff[8];
    remote_data.rol = (rx_buff[9] << 8) | rx_buff[10];
    remote_data.shutdown = rx_buff[11];
    remote_data.fix_height = rx_buff[12];

    //debug_printf(":%d,%d,%d,%d,%d,%d\n", remote_data.thr, remote_data.yaw, remote_data.pit, remote_data.rol, remote_data.shutdown, remote_data.fix_height);
    rx_stats.ok++;
    return RX_OK;
}

/**
 * @brief 处理遥控器与飞行器的连接状态
 *
 * @param res 上一次接收数据的返回值
 */
void App_process_remote_state(uint8_t res)
{
    // 记录上一次有效帧的时刻
    static uint32_t last_valid_tick = 0;
    // 记录开始恢复连接的时刻
    static uint32_t recover_start   = 0;
    // 记录恢复连接过程中接收到的有效帧数
    static uint8_t  recover_cnt     = 0;

    uint32_t now = xTaskGetTickCount();

    if (res == 0)
    {
        // 收到有效帧，刷新最后有效时间
        last_valid_tick = now;
        // 如果当前状态是断联状态，则继续尝试恢复连接
        if (remote_state == REMOTE_DISCONNECTED)
        {
            // 还没开始计数，或上一个恢复窗口已超过 100ms
            // 则从这里重新开一个窗口，本帧算作第 1 帧
            if (recover_cnt == 0 || (now - recover_start) > LINK_RECOVER_WINDOW_MS)
            {
                recover_start = now;
                recover_cnt = 1;
            }
            else
            {
                // 还在当前恢复窗口内 => 累加本窗口的有效帧数
                recover_cnt++;
            }
            // 当这一次的有效帧数达到3帧 => 认为恢复连接成功
            if (recover_cnt >= LINK_RECOVER_FRAMES)
            {
                remote_state = REMOTE_CONNECTED;
                recover_cnt = 0;
            }
        }
        else
        {
            recover_cnt = 0;
        }
    }
    else
    {
        // 超过超时时间没有有效帧才判定断联
        if (remote_state == REMOTE_CONNECTED &&
            (now - last_valid_tick) > LINK_LOST_TIMEOUT_MS)
        {
            remote_state = REMOTE_DISCONNECTED;
            recover_cnt = 0;
        }
    }
}


/**
 * @brief 处理解锁状态
 * 
 * @return uint8_t 0: 解锁成功  1: 解锁失败
 */
static uint8_t App_process_unlock(void)
{
    // 链路断开时不允许解锁，并复位解锁流程 => 防止用断链前的旧数据误解锁
    if (remote_state == REMOTE_DISCONNECTED)
    {
        thr_state = FREE;
        return 1;
    }

    // 解锁完成最终状态是油门为0
    switch (thr_state)
    {
    case FREE:
        if (remote_data.thr >= 900)
        {
            // 进入MAX状态
            thr_state = MAX;
            max_enter_time = xTaskGetTickCount();
        }
        break;
    
    case MAX:
        // 记录油门到最大值的持续时间
        if (remote_data.thr < 900)
        {
            if ((xTaskGetTickCount() - max_enter_time) >= 1000)
            {
                // 油门最大时间持续超过1s  进入LEAVE_MAX状态
                thr_state = LEAVE_MAX;
            }
            else
            {
                // 否则回到FREE状态
                thr_state = FREE;
            }
        }
        break;

    case LEAVE_MAX:
        if (remote_data.thr <= 100)
        {
            // 油门回到0 进入MIN状态
            thr_state = MIN;
            min_enter_time = xTaskGetTickCount();
        }
        break;
    
    case MIN:
        if (xTaskGetTickCount() - min_enter_time <= 1000)
        {
            if (remote_data.thr >= 100)
            {
                thr_state = FREE;
            }

        }
        else
        {
            thr_state = UNLOCK;
        }
        break;
    
    case UNLOCK:
        
        break;

    default:
        break;
    }

    if (thr_state == UNLOCK)
    {
        return 0;
    }

    return 1;
}

/**
 * @brief 处理飞行器的飞行状态
 * 
 */
void App_process_flight_state(void)
{
    switch (flight_state)
    {
        case FLIGHT_IDLE:
            if (App_process_unlock() == 0)
            {
                flight_state = FLIGHT_NORMAL;
                thr_state = FREE;
            }
            break;

        case FLIGHT_NORMAL:
            if (remote_data.fix_height == 1)
            {
                // 进入定高时记录当前高度作为 PID 目标
                // 先读距离再切状态，避免 flight_task 同时读 VL53
                // 只有测距有效才进入定高，避免把坏数据当目标高度
                uint16_t distance = 0;
                if (Int_VL53L1X_GetDistanceChecked(&distance) != 0)
                {
                    // 记录按下定高键时的高度，作为这次定高的目标
                    fix_height = distance;
                    // 复位上一次定高残留的测距滤波和高度 PID 状态
                    App_flight_fix_height_filter_reset();
                    // 切到定高状态
                    flight_state = FLIGHT_FIX_HEIGHT;
                }
                // 清按键标志，防止同一帧重复触发
                remote_data.fix_height = 0;
            }
            if (remote_state == REMOTE_DISCONNECTED)
            {
                flight_state = FLIGHT_FAIL;
            }
            break;

        case FLIGHT_FIX_HEIGHT:
            if (remote_data.fix_height == 1)
            {
                // 再按一次定高键：退出定高，只切换状态，不再记录高度
                flight_state = FLIGHT_NORMAL;
                // 清按键标志
                remote_data.fix_height = 0;
            }
            if (remote_state == REMOTE_DISCONNECTED)
            {
                flight_state = FLIGHT_FAIL;
            }
            break;

        case FLIGHT_FAIL:
            // 处理失联故障 缓慢停止电机
            // 等待故障处理完成  一直等待处理完成，不会超时
            ulTaskNotifyTake(pdTRUE, portMAX_DELAY);

            flight_state = FLIGHT_IDLE;
            break;
        
        default:
            break;

    }
}
