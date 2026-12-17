#include "App_flight.h"
#include "Com_filter.h"
#include "Com_pid.h"

extern Remote_Data remote_data;
extern Flight_State flight_state;
extern uint16_t fix_height;
extern TaskHandle_t com_task_handle;

Motor_Struct left_top_motor = {.tim = &htim3, .channel = TIM_CHANNEL_1,.speed = 0};
Motor_Struct left_bottom_motor = {.tim = &htim4, .channel = TIM_CHANNEL_4,.speed = 0};
Motor_Struct right_top_motor = {.tim = &htim2, .channel = TIM_CHANNEL_2,.speed = 0};
Motor_Struct right_bottom_motor = {.tim = &htim1, .channel = TIM_CHANNEL_3,.speed = 0};


Gyro_Accel_struct gyro_accel_data = {0};
Euler_struct euler_angle = {0};

// 飞行参数：供遥测发送
volatile Flight_Params flight_params = {0};

Gyro_struct last_gyro = {0};
float gyro_z_sum = 0;

// 俯仰角PID结构体
// 注：微分已改为对测量值求导并低通滤波，参数仍保持基线值，统一调参时再调
PID_Struct pit_pid = {.kp = -7.00, .ki = 0.00, .kd = 0.00, .period = 0.006f};
// Y轴角速度结构体 对应俯仰角内环
PID_Struct gyro_y_pid = {.kp = 3.50, .ki = 1.00, .kd = 0.50, .integral_max = 16000.0f, .period = 0.006f};

// 横滚角PID结构体
PID_Struct rol_pid = {.kp = -7.00, .ki = 0.00, .kd = 0.00, .period = 0.006f};
// X轴角速度结构体 对应横滚角内环
PID_Struct gyro_x_pid = {.kp = 3.50, .ki = 1.00, .kd = 0.50, .integral_max = 16000.0f, .period = 0.006f};

// 偏航角PID结构体
PID_Struct yaw_pid = {.kp = -3.00, .ki = 0.00, .kd = 0.00, .period = 0.006f};
// Z轴角速度结构体 对应偏航角内环
PID_Struct gyro_z_pid = {.kp = -6.00, .ki = 0.00, .kd = 0.00, .period = 0.006f};

// 定高PID结构体（每 4 个 6ms 周期调用一次 => 24ms）
PID_Struct height_pid = {.kp = -0.80, .ki = 0.00, .kd = -0.20, .period = 0.024f};

// 偏航内环输出限幅，避免抢光俯仰/横滚余量
#define YAW_OUTPUT_LIMIT 150.0f


/**
 * @brief 飞控任务初始化: MPU6050初始化 和启动电机
 * 
 */
void App_flight_init(void)
{
    Int_MPU6050_Init();

    // 临时测试：测量 1000 次读取耗时（已注释）
    // MPU_Test_ReadSpeed();

    // 启动电机
    Int_motor_start(&left_top_motor);
    Int_motor_start(&left_bottom_motor);
    Int_motor_start(&right_top_motor);
    Int_motor_start(&right_bottom_motor);

    // 初始化激光测距仪
    Int_VL53L1X_Init();

}


/**
 * @brief 根据陀螺仪测量数据  计算欧拉角
 * 
 */
void App_flight_get_euler_angle(void)
{
    // 1. 使用MPU6050的硬件接口  得到六轴数据
    Int_MPU6050_Get_Data(&gyro_accel_data);

    // 对角速度进行低通滤波
    // 对准确性要求没那么高  但是一定要迅速
    gyro_accel_data.gyro.gyro_x = Common_Filter_LowPass(gyro_accel_data.gyro.gyro_x,last_gyro.gyro_x);
    gyro_accel_data.gyro.gyro_y = Common_Filter_LowPass(gyro_accel_data.gyro.gyro_y,last_gyro.gyro_y);
    gyro_accel_data.gyro.gyro_z = Common_Filter_LowPass(gyro_accel_data.gyro.gyro_z,last_gyro.gyro_z);

    last_gyro.gyro_x = gyro_accel_data.gyro.gyro_x;
    last_gyro.gyro_y = gyro_accel_data.gyro.gyro_y;
    last_gyro.gyro_z = gyro_accel_data.gyro.gyro_z;

    // 先打印角速度
    //debug_printf(":%d, %d, %d\n", gyro_accel_data.gyro.gyro_x, gyro_accel_data.gyro.gyro_y, gyro_accel_data.gyro.gyro_z);

    // 对波动比较大的加速度  使用更高级的滤波方式 卡尔曼滤波
    gyro_accel_data.accel.accel_x = Common_Filter_KalmanFilter(&kfs[0], gyro_accel_data.accel.accel_x);
    gyro_accel_data.accel.accel_y = Common_Filter_KalmanFilter(&kfs[1], gyro_accel_data.accel.accel_y);
    gyro_accel_data.accel.accel_z = Common_Filter_KalmanFilter(&kfs[2], gyro_accel_data.accel.accel_z);

    // 打印加速度
    //debug_printf(":%d, %d, %d\n", gyro_accel_data.accel.accel_x, gyro_accel_data.accel.accel_y, gyro_accel_data.accel.accel_z);    

    // 姿态解算 通过加速度和角速度来计算当前飞机倾斜的角度
    // 使用互补结算计算欧拉角  优先使用加速度解算
    //euler_angle.pit = atan2(gyro_accel_data.accel.accel_x, gyro_accel_data.accel.accel_z) / 3.14159 * 180;

    //euler_angle.rol = atan2(gyro_accel_data.accel.accel_y, gyro_accel_data.accel.accel_z) / 3.14159 * 180;

    // 偏航角只能有角速度积分算出
    //gyro_z_sum += (gyro_accel_data.gyro.gyro_z * 2000.0 / 32768.0) * 0.006;
    //euler_angle.yaw = gyro_z_sum;

    // 也可以使用移植的四元数姿态解算
    Common_IMU_GetEulerAngle(&gyro_accel_data, &euler_angle, 0.006);
    //debug_printf(":%.2f, %.2f, %.2f\n", euler_angle.pit, euler_angle.rol, euler_angle.yaw);
}



/**
 * @brief 根据欧拉角 计算出PID的目标值
 * 
 */
void App_flight_pid_process(void)
{
    // 未飞行时清零积分和 PID 状态，避免地面手扶导致积分饱和
    if (flight_state == FLIGHT_IDLE || flight_state == FLIGHT_FAIL)
    {
        pit_pid.integral = 0;    pit_pid.output = 0;    pit_pid.err = 0;
        pit_pid.d_filtered = 0;  pit_pid.last_measure = 0;  pit_pid.d_inited = 0;
        rol_pid.integral = 0;    rol_pid.output = 0;    rol_pid.err = 0;
        rol_pid.d_filtered = 0;  rol_pid.last_measure = 0;  rol_pid.d_inited = 0;
        yaw_pid.integral = 0;    yaw_pid.output = 0;    yaw_pid.err = 0;
        yaw_pid.d_filtered = 0;  yaw_pid.last_measure = 0;  yaw_pid.d_inited = 0;
        gyro_x_pid.integral = 0; gyro_x_pid.output = 0; gyro_x_pid.err = 0;
        gyro_x_pid.d_filtered = 0; gyro_x_pid.last_measure = 0; gyro_x_pid.d_inited = 0;
        gyro_y_pid.integral = 0; gyro_y_pid.output = 0; gyro_y_pid.err = 0;
        gyro_y_pid.d_filtered = 0; gyro_y_pid.last_measure = 0; gyro_y_pid.d_inited = 0;
        gyro_z_pid.integral = 0; gyro_z_pid.output = 0; gyro_z_pid.err = 0;
        gyro_z_pid.d_filtered = 0; gyro_z_pid.last_measure = 0; gyro_z_pid.d_inited = 0;
        return;
    }

    // 俯仰角
    // 需要赋值目标值和测量值
    // 外环的目标角度  如果是平稳飞行 值为0 如果需要遥控飞行 目标角度就是遥控器的值
    // 数值转换remote_data.pit 范围是0-1000  控制范围在±10°
    pit_pid.desire = (remote_data.pit - 500) / 50.0;
    pit_pid.measure = euler_angle.pit;

    gyro_y_pid.measure = (gyro_accel_data.gyro.gyro_y * 2000.0 / 32768.0);

    // 进行PID计算
    Com_PID_Calc_Chain(&pit_pid, &gyro_y_pid);

    //debug_printf(":%.2f, %.2f,\n", gyro_y_pid.err, gyro_y_pid.output);

    // 横滚角
    // 需要赋值目标值和测量值
    rol_pid.desire = (remote_data.rol - 500) / 50.0;
    // 外环的测量值
    rol_pid.measure = euler_angle.rol;
    // 内环的测量值
    gyro_x_pid.measure = (gyro_accel_data.gyro.gyro_x * 2000.0 / 32768.0);
    // 进行PID计算
    Com_PID_Calc_Chain(&rol_pid, &gyro_x_pid);

    // 偏航角
    // 需要赋值目标值和测量值
    yaw_pid.desire = (remote_data.yaw - 500) / 50.0;
    // 外环的测量值
    yaw_pid.measure = euler_angle.yaw;

    // 内环的测量值：先把原始计数换算成 °/s
    float yaw_rate = gyro_accel_data.gyro.gyro_z * 2000.0 / 32768.0;

    // 死区：0.5°/s 以下的角速度当作零偏/噪声，不参与控制
    if (yaw_rate > -0.5f && yaw_rate < 0.5f)
    {
        yaw_rate = 0.0f;
    }

    gyro_z_pid.measure = yaw_rate;

    // 进行PID计算
    Com_PID_Calc_Chain(&yaw_pid, &gyro_z_pid);

    // 偏航输出限幅
    if (gyro_z_pid.output > YAW_OUTPUT_LIMIT)
    {
        gyro_z_pid.output = YAW_OUTPUT_LIMIT;
    }
    else if (gyro_z_pid.output < -YAW_OUTPUT_LIMIT)
    {
        gyro_z_pid.output = -YAW_OUTPUT_LIMIT;
    }
}


/**
 * @brief 根据PID计算的值 控制电机
 * 
 */
void App_flight_control_motor(void)
{
    // 首先判断飞机当前的状态
    switch (flight_state)
    {
    case FLIGHT_IDLE:
        // 一旦进入加锁状态  所有的电机速度都为0
        left_top_motor.speed = 0;
        left_bottom_motor.speed = 0;
        right_top_motor.speed = 0;
        right_bottom_motor.speed = 0;
        break;

    case FLIGHT_NORMAL:
        // 俯仰角  向前飞有角速度 正误差 需要向后飞的反馈效果 前两个电机转的快 后两个转的慢
        left_top_motor.speed = remote_data.thr + gyro_y_pid.output - gyro_x_pid.output + gyro_z_pid.output;
        left_bottom_motor.speed = remote_data.thr - gyro_y_pid.output - gyro_x_pid.output - gyro_z_pid.output;
        right_top_motor.speed = remote_data.thr + gyro_y_pid.output + gyro_x_pid.output - gyro_z_pid.output;
        right_bottom_motor.speed = remote_data.thr - gyro_y_pid.output + gyro_x_pid.output + gyro_z_pid.output;       
        break;

    case FLIGHT_FIX_HEIGHT:
        left_top_motor.speed = remote_data.thr + gyro_y_pid.output - gyro_x_pid.output + gyro_z_pid.output + height_pid.output;
        left_bottom_motor.speed = remote_data.thr - gyro_y_pid.output - gyro_x_pid.output - gyro_z_pid.output + height_pid.output;
        right_top_motor.speed = remote_data.thr + gyro_y_pid.output + gyro_x_pid.output - gyro_z_pid.output + height_pid.output;
        right_bottom_motor.speed = remote_data.thr - gyro_y_pid.output + gyro_x_pid.output + gyro_z_pid.output + height_pid.output;        
        break;

    case FLIGHT_FAIL:
        // 进行故障处理  一直处理到满足条件为止 然后修改状态为IDLE
        // 6ms => 降低3点速度
        left_top_motor.speed -= 3;
        left_bottom_motor.speed -= 3;
        right_top_motor.speed -= 3;
        right_bottom_motor.speed -= 3;
        if (left_bottom_motor.speed <= 0 && left_top_motor.speed <= 0 && right_bottom_motor.speed <= 0 && right_top_motor.speed <= 0)
        {
            // 故障处理完成
            xTaskNotifyGive(com_task_handle);
        }

        break;
    }

    // 电机速度限幅
    left_top_motor.speed = Com_limit(left_top_motor.speed, 600, 0);
    left_bottom_motor.speed = Com_limit(left_bottom_motor.speed, 600, 0);
    right_top_motor.speed = Com_limit(right_top_motor.speed, 600, 0);
    right_bottom_motor.speed = Com_limit(right_bottom_motor.speed, 600, 0);

    // 安全限制  当油门设置为<50时 强制将速度设置为0
    if (remote_data.thr < 50)
    {
        left_top_motor.speed = 0;
        left_bottom_motor.speed = 0;
        right_top_motor.speed = 0;
        right_bottom_motor.speed = 0;
    }

    // 设置电机速度
    Int_motor_set_speed(&left_top_motor);
    Int_motor_set_speed(&left_bottom_motor);
    Int_motor_set_speed(&right_top_motor);
    Int_motor_set_speed(&right_bottom_motor);

    // 更新飞行参数，供遥测发送
    App_update_flight_params();
}


/**
 * @brief 更新飞行参数（姿态、角速度、油门、电机、内环输出）
 */
void App_update_flight_params(void)
{
    // 姿态角
    flight_params.roll_deg  = euler_angle.rol;
    flight_params.pitch_deg = euler_angle.pit;
    flight_params.yaw_deg   = euler_angle.yaw;

    // 角速度（原始计数换算成度/秒）
    flight_params.gyro_x_dps = gyro_accel_data.gyro.gyro_x * 2000.0f / 32768.0f;
    flight_params.gyro_y_dps = gyro_accel_data.gyro.gyro_y * 2000.0f / 32768.0f;
    flight_params.gyro_z_dps = gyro_accel_data.gyro.gyro_z * 2000.0f / 32768.0f;

    // 油门
    flight_params.throttle = remote_data.thr;

    // 电机速度
    flight_params.motor_left_top     = left_top_motor.speed;
    flight_params.motor_left_bottom  = left_bottom_motor.speed;
    flight_params.motor_right_top    = right_top_motor.speed;
    flight_params.motor_right_bottom = right_bottom_motor.speed;

    // 内环输出
    flight_params.pid_roll_output  = gyro_x_pid.output;
    flight_params.pid_pitch_output = gyro_y_pid.output;
    flight_params.pid_yaw_output   = gyro_z_pid.output;

    // 外环角度误差（测量 - 目标）
    flight_params.roll_err_deg  = rol_pid.err;
    flight_params.pitch_err_deg = pit_pid.err;
    flight_params.yaw_err_deg   = yaw_pid.err;

    // 内环角速度误差（测量 - 目标）
    flight_params.gyro_x_err_dps = gyro_x_pid.err;
    flight_params.gyro_y_err_dps = gyro_y_pid.err;
    flight_params.gyro_z_err_dps = gyro_z_pid.err;
}


// 定高测距滤波参数
#define HEIGHT_MEDIAN_SIZE   3      // 中值滤波窗口：连续保存 3 次有效测距
#define HEIGHT_FILTER_ALPHA  0.3f   // 一阶低通系数（24ms 周期，约 2.4Hz），越大跟随越快，越小越平滑

// 中值滤波环形缓冲区：保存最近 3 次有效测距值
static uint16_t height_buf[HEIGHT_MEDIAN_SIZE] = {0};
// 下一个数据写入的位置（0~2 循环）
static uint8_t height_buf_index = 0;
// 缓冲区里已有的有效值个数（最多 3 个）
static uint8_t height_buf_count = 0;
// 一阶低通滤波后的高度（mm）
static float height_filtered = 0.0f;
// 低通滤波是否已经用第一个值初始化
static uint8_t height_filter_inited = 0;


/**
 * @brief 进入定高时复位测距滤波器和高度 PID 状态
 *        避免上一次定高的滤波/微分残留造成跳变
 */
void App_flight_fix_height_filter_reset(void)
{
    // 复位测距滤波：从这次定高的第一个有效测距值重新开始
    height_buf_index = 0;
    height_buf_count = 0;
    height_filtered = 0.0f;
    height_filter_inited = 0;

    // 复位高度 PID 状态：积分、输出、微分都清零
    height_pid.integral = 0;
    height_pid.output = 0;
    height_pid.err = 0;
    height_pid.d_filtered = 0;
    height_pid.last_measure = 0;
    height_pid.d_inited = 0;   // 下次计算时微分从 0 开始，避免第一拍跳变
}


/**
 * @brief 固定高度PID处理
 *        测距先做 3 点中值滤波，再做一阶低通
 */
void App_flight_fix_height_pid_process(void)
{
    // 24ms一次
    uint16_t distance = 0;
    if (Int_VL53L1X_GetDistanceChecked(&distance) == 0)
    {
        // 测距无效：不更新测量值，也不调用 PID，输出保持上一次有效值
        return;
    }

    // 1. 把这次有效测距放进环形缓冲区
    height_buf[height_buf_index] = distance;
    // 写指针循环：0 -> 1 -> 2 -> 0，覆盖最旧的数据
    height_buf_index = (uint8_t)((height_buf_index + 1) % HEIGHT_MEDIAN_SIZE);
    // 记录缓冲区里已有几个有效值，最多 3 个
    if (height_buf_count < HEIGHT_MEDIAN_SIZE)
    {
        height_buf_count++;
    }

    // 2. 三点中值滤波：缓冲区没满 3 个时先用当前值；满了以后取中间值
    uint16_t median = distance;
    if (height_buf_count >= HEIGHT_MEDIAN_SIZE)
    {
        uint16_t a = height_buf[0];
        uint16_t b = height_buf[1];
        uint16_t c = height_buf[2];
        // 先找三个数里的最小值和最大值
        uint16_t mn = a;
        uint16_t mx = a;
        if (b < mn) mn = b;
        if (b > mx) mx = b;
        if (c < mn) mn = c;
        if (c > mx) mx = c;
        // 三数之和 - 最小值 - 最大值 = 中间值（去掉单次毛刺）
        median = (uint16_t)((uint32_t)a + b + c - mn - mx);
    }

    // 3. 一阶低通滤波：平滑随机噪声，避免 D 项抖动
    if (height_filter_inited == 0)
    {
        // 第一次直接用中值作为初值，避免从 0 慢慢爬上来
        height_filtered = (float)median;
        height_filter_inited = 1;
    }
    else
    {
        // 新滤波值 = 0.3 * 本次中值 + 0.7 * 上次滤波值
        height_filtered = HEIGHT_FILTER_ALPHA * (float)median +
                          (1.0f - HEIGHT_FILTER_ALPHA) * height_filtered;
    }

    // 4. 填写目标值和测量值
    // 目标高度 fix_height 是进入定高时记录的，保持固定
    // 测量值用滤波后的高度
    height_pid.desire = (float)fix_height;
    height_pid.measure = height_filtered;

    // 进行高度 PID 计算（period = 0.024s）
    Com_PID_Calc(&height_pid);
}

