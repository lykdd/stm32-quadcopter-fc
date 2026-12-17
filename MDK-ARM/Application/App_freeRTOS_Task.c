#include "App_freeRTOS_Task.h"

//内存管理  C�?言�?的结构体通常保存在堆�? 不会�?动垃圾回�? => 始终使用同一�?结构�? 不断�?�?使用


//LED结构体
LED_Struct left_top_led = {.port = LED1_GPIO_Port, .pin = LED1_Pin};
LED_Struct left_bottom_led = {.port = LED4_GPIO_Port, .pin = LED4_Pin};
LED_Struct right_top_led = {.port = LED2_GPIO_Port, .pin = LED2_Pin};
LED_Struct right_bottom_led = {.port = LED3_GPIO_Port, .pin = LED3_Pin};


// 栈溢出钩子：记录任务名、点亮底部两灯并停机
volatile const char *stack_overflow_task = 0;

void vApplicationStackOverflowHook(TaskHandle_t xTask, char *pcTaskName)
{
    // 任务句柄暂不使用
    (void)xTask;
    // 记录溢出的任务名
    stack_overflow_task = pcTaskName;

    // 底部两灯常亮，提示栈溢出
    Int_led_on(&left_bottom_led);
    Int_led_on(&right_bottom_led);

    // 停机保留现场
    for (;;)
    {
    }
}

//表示当前连接状态
Remote_State remote_state = REMOTE_DISCONNECTED;

//表示当前的�?��?�状�?
Flight_State flight_state = FLIGHT_IDLE;

// 扩展获取接收的遥控数据
extern Remote_Data remote_data;

// 按下定高是飞行器的高度
uint16_t fix_height = 0;


// 电源管理任务
void power_task(void *args);
// 最小推荐填�?128 => 128*4 = 512B
#define POWER_TASK_STACK_SIZE 128
// 任务优先�? => 数值越�? 优先级越�?  => 最�?4  => 不推荐使用最小优先级0
#define POWER_TASK_PRIORITY 4
TaskHandle_t power_task_handle;
//定义任务的周�?
#define POWER_TASK_PERIOD 10000

// 飞�?�控制任�?
void flight_task(void *args);
#define FLIGHT_TASK_STACK_SIZE 192
#define FLIGHT_TASK_PRIORITY 3
TaskHandle_t flight_task_handle;
#define FLIGHT_TASK_PERIOD 6

// 通�??任务
void com_task(void *args);
#define COM_TASK_STACK_SIZE 128
#define COM_TASK_PRIORITY 2
TaskHandle_t com_task_handle;
#define COM_TASK_PERIOD 6

// LED任务
void led_task(void *args);
#define LED_TASK_STACK_SIZE 128
#define LED_TASK_PRIORITY 1
TaskHandle_t led_task_handle;
#define LED_TASK_PERIOD 100

// 遥测任务
void telemetry_task(void *args);
#define TELEMETRY_TASK_STACK_SIZE 128
#define TELEMETRY_TASK_PRIORITY 0
TaskHandle_t telemetry_task_handle;
#define TELEMETRY_TASK_PERIOD 20

// 各任务高水位线（单位：字，1 字 = 4 字节）
volatile UBaseType_t hw_power  = 0;
volatile UBaseType_t hw_flight = 0;
volatile UBaseType_t hw_com    = 0;
volatile UBaseType_t hw_led    = 0;

// 飞控任务周期测量（DWT 周期计数器，72MHz 下 72000 cycle = 1ms）
volatile uint32_t flight_period_min = 0xFFFFFFFF;
volatile uint32_t flight_period_max = 0;
volatile uint32_t flight_period_sum = 0;
volatile uint32_t flight_period_avg = 0;
volatile uint16_t flight_period_cnt = 0;

// 采样各任务高水位线，供调试器查看
void App_sample_stack_usage(void)
{
    // 电源任务剩余栈
    hw_power  = uxTaskGetStackHighWaterMark(power_task_handle);
    // 飞控任务剩余栈
    hw_flight = uxTaskGetStackHighWaterMark(flight_task_handle);
    // 通信任务剩余栈
    hw_com    = uxTaskGetStackHighWaterMark(com_task_handle);
    // LED 任务剩余栈
    hw_led    = uxTaskGetStackHighWaterMark(led_task_handle);
}


/**
 * @brief �?动freeRTOS操作系统
 *
 */
void App_freeRTOS_start(void)
{
    // 1. 创建电源管理任务
    xTaskCreate(power_task, "power_task", POWER_TASK_STACK_SIZE, NULL, POWER_TASK_PRIORITY, &power_task_handle);

    //2.创建飞�?�控制任�?
    xTaskCreate(flight_task, "flight_task", FLIGHT_TASK_STACK_SIZE, NULL, FLIGHT_TASK_PRIORITY, &flight_task_handle);

    //3.创建LED任务
    xTaskCreate(led_task, "led_task", LED_TASK_STACK_SIZE, NULL, LED_TASK_PRIORITY, &led_task_handle);

    //4. 创建通�??任务
    xTaskCreate(com_task, "com_task", COM_TASK_STACK_SIZE, NULL, COM_TASK_PRIORITY, &com_task_handle);

    // 创建遥测任务
    xTaskCreate(telemetry_task, "telemetry_task", TELEMETRY_TASK_STACK_SIZE, NULL, TELEMETRY_TASK_PRIORITY, &telemetry_task_handle);

    // 5. �?动调度器
    vTaskStartScheduler();
}

void power_task(void *args)
{
    // 获取当前的基准时�?
    TickType_t xLastWakeTime = xTaskGetTickCount();
    while (1)
    {
        // �?10s执�?�一�?  =>  �?动电�?  避免�?动关�?
        //vTaskDelayUntil(&xLastWakeTime, POWER_TASK_PERIOD);

        // �?动电�?
        //Int_IP5305T_start();

        // 使用直接任务通知的接收方式实现10s处理一次
        uint32_t res = ulTaskNotifyTake(pdTRUE, POWER_TASK_PERIOD);
        if (res != 0)
        {
            // 收到关机指令
            Int_IP5305T_shutdown();
        }
        else
        {
            // 不需要关机  =>  正常执行启动
            Int_IP5305T_start();
        }
    }
}


void flight_task(void *args)
{
    uint8_t count = 0;
    TickType_t xLastWakeTime = xTaskGetTickCount();
    App_flight_init();

    // 使能 DWT 周期计数器，用于测量飞控任务实际周期
    CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;
    DWT->CYCCNT = 0;
    DWT->CTRL |= DWT_CTRL_CYCCNTENA_Msk;

    uint32_t last_cycle = DWT->CYCCNT;
    Flight_State last_state = flight_state;

    while (1)
    {
        // 测量本拍与上一拍的周期（单位：CPU cycle）
        uint32_t now_cycle = DWT->CYCCNT;
        uint32_t dt_cycle = now_cycle - last_cycle;
        last_cycle = now_cycle;

        // 刚进入 NORMAL 时重新开始采样，只统计正常飞行负载下的周期
        uint8_t just_entered_normal = 0;
        if (flight_state == FLIGHT_NORMAL && last_state != FLIGHT_NORMAL)
        {
            flight_period_min = 0xFFFFFFFF;
            flight_period_max = 0;
            flight_period_sum = 0;
            flight_period_avg = 0;
            flight_period_cnt = 0;
            just_entered_normal = 1;
        }
        last_state = flight_state;

        if (flight_state == FLIGHT_NORMAL && flight_period_cnt < 1000)
        {
            // 进入 NORMAL 后的第一拍间隔包含切换前的残留时间，跳过
            if (just_entered_normal == 0)
            {
                if (dt_cycle < flight_period_min)
                {
                    flight_period_min = dt_cycle;
                }
                if (dt_cycle > flight_period_max)
                {
                    flight_period_max = dt_cycle;
                }
                flight_period_sum += dt_cycle;
            }
            flight_period_cnt++;
            if (flight_period_cnt >= 1000)
            {
                // 跳过第一拍，实际有效样本 999 个
                flight_period_avg = flight_period_sum / 999;
            }
        }

        // 1. 获取三轴加速度和三轴角速度
        App_flight_get_euler_angle();

        // 2. 进行PID控制
        App_flight_pid_process();

        // 3. 判断是否需要固定高度
        if (flight_state == FLIGHT_FIX_HEIGHT)
        {
            count++;
            if (count >= 4)
            {
                App_flight_fix_height_pid_process();
                count = 0;
            }
        }

        // 根据PID计算的结果对电机进行控制
        App_flight_control_motor();

        // 打印得到激光测距仪的值
        //uint16_t distance = Int_VL53L1X_GetDistance();
        //debug_printf("distance: %d\r\n", distance);

        vTaskDelayUntil(&xLastWakeTime, FLIGHT_TASK_PERIOD);
    }
}


void led_task(void *args)
{
    TickType_t xLastWakeTime = xTaskGetTickCount();
    uint8_t count = 0;
    while (1)
    {
        count++;
        //前两�?�?表示连接状�?
        // 1. 判断当前的连接状�?
        if(remote_state == REMOTE_CONNECTED)
        {
            //点亮前两�?�?
            Int_led_on(&left_top_led);
            Int_led_on(&right_top_led);
        }
        else if(remote_state == REMOTE_DISCONNECTED)
        {
            //关闭前两�?�?
            Int_led_off(&left_top_led);
            Int_led_off(&right_top_led);
        }
        
        //后两�?�?表示飞�?�状�?
        //2.判断当前的�?��?�状�?
        if(flight_state == FLIGHT_IDLE)
        {
            //�?慢闪  500ms�? 500ms�?
            if(count % 5 == 0)
            {
                //表示�?�?5�?  1�?100ms 一�?500ms
                Int_led_toggle(&left_bottom_led);
                Int_led_toggle(&right_bottom_led);
            }

        }
        else if(flight_state == FLIGHT_NORMAL)
        {
            //�?�?�?  200ms�? 200ms�?
            if(count % 2 == 0)
            {
                //表示�?�?2�?  1�?100ms 一�?200ms
                Int_led_toggle(&left_bottom_led);
                Int_led_toggle(&right_bottom_led);
            }
        }
        else if(flight_state == FLIGHT_FIX_HEIGHT)
        {
            //后两灯常亮
            Int_led_on(&left_bottom_led);
            Int_led_on(&right_bottom_led);
        }
        else if(flight_state == FLIGHT_FAIL)
        {
            //后两灯灭
            Int_led_off(&left_bottom_led);
            Int_led_off(&right_bottom_led);
        }

        //重置count
        if(count == 10)
        {
            // 每秒采样一次
            App_sample_stack_usage();
            count = 0;
        }

        vTaskDelayUntil(&xLastWakeTime, LED_TASK_PERIOD);
    }
}


uint8_t com_data[TX_PLOAD_WIDTH + 1] = {0};
void com_task(void *args)
{
    TickType_t xLastWakeTime = xTaskGetTickCount();
    while (1)
    {
        // 1. 接收数据
        uint8_t res = App_receive_data();

        // 2. 根据接收到的数据，进行相应的处理
        App_process_remote_state(res);

        // 3. 处理关机命令
        if (remote_data.shutdown == 1)
        {
            // 使用freertos直接任务通知 => 通知电源任务 => 执行关机
            xTaskNotifyGive(power_task_handle);
        }

        // 4. 处理飞机的飞行状态
        App_process_flight_state();

        // 接收数据的时间间隔�?�等于发送数�?的时间间�?
        vTaskDelayUntil(&xLastWakeTime, COM_TASK_PERIOD);
    }
}


void telemetry_task(void *args)
{
    TickType_t xLastWakeTime = xTaskGetTickCount();
    // 发送缓冲：20 个 float + JustFloat 帧尾
    static float frame[20];
    static uint8_t tx_buf[20 * sizeof(float) + 4];

    while (1)
    {
        // 读取飞行参数
        frame[0]  = flight_params.roll_deg;
        frame[1]  = flight_params.pitch_deg;
        frame[2]  = flight_params.yaw_deg;
        frame[3]  = flight_params.gyro_x_dps;
        frame[4]  = flight_params.gyro_y_dps;
        frame[5]  = flight_params.gyro_z_dps;
        frame[6]  = flight_params.throttle;
        frame[7]  = flight_params.motor_left_top;
        frame[8]  = flight_params.motor_left_bottom;
        frame[9]  = flight_params.motor_right_top;
        frame[10] = flight_params.motor_right_bottom;
        frame[11] = flight_params.pid_roll_output;
        frame[12] = flight_params.pid_pitch_output;
        frame[13] = flight_params.pid_yaw_output;
        frame[14] = flight_params.roll_err_deg;
        frame[15] = flight_params.pitch_err_deg;
        frame[16] = flight_params.yaw_err_deg;
        frame[17] = flight_params.gyro_x_err_dps;
        frame[18] = flight_params.gyro_y_err_dps;
        frame[19] = flight_params.gyro_z_err_dps;

        // 打包成二进制帧
        memcpy(tx_buf, frame, sizeof(frame));
        // JustFloat 帧尾
        uint32_t n = sizeof(frame);
        tx_buf[n + 0] = 0x00;
        tx_buf[n + 1] = 0x00;
        tx_buf[n + 2] = 0x80;
        tx_buf[n + 3] = 0x7F;

        // 一次性发送，避免逐字节阻塞
        HAL_UART_Transmit(&huart2, tx_buf, sizeof(tx_buf), 50);

        vTaskDelayUntil(&xLastWakeTime, TELEMETRY_TASK_PERIOD);
    }
}

