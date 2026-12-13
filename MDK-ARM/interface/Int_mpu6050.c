#include "Int_mpu6050.h"


// 储存偏移量
int32_t acc_x_offset = 0;
int32_t acc_y_offset = 0;
int32_t acc_z_offset = 0;
int32_t gyro_x_offset = 0;
int32_t gyro_y_offset = 0;
int32_t gyro_z_offset = 0;

/**
 * @brief 写MPU6050寄存器
 * 
 * @param reg 寄存器地址
 * @param data 寄存器的值
 */
void Int_MPU_6050_Write_Reg(uint8_t reg, uint8_t data)
{
    HAL_I2C_Mem_Write(&hi2c1,MPU6050_ADDR_WRITE, reg,I2C_MEMADD_SIZE_8BIT, &data, 1, I2C_TIMEOUT_MS);
}


void Int_MPU6050_Read_Reg(uint8_t reg, uint8_t *data)
{
    HAL_I2C_Mem_Read(&hi2c1, MPU6050_ADDR_READ, reg, I2C_MEMADD_SIZE_8BIT, data, 1, I2C_TIMEOUT_MS);
}


/**
 * @brief 计算零偏校准
 * 
 */
void MPU6050_calculate_offset(void)
{
    // 1. 等待飞机停稳
    // 判断飞机停稳的标准  前后两次加速度的差值小于400 连续100次
    Accel_struct current_accel = {0};
    Accel_struct last_accel = {0};
    uint8_t count = 0;
    Int_MPU6050_Get_Acc(&last_accel);

    while (count < 100)
    {
        Int_MPU6050_Get_Acc(&current_accel);
        if (abs(current_accel.accel_x - last_accel.accel_x) < 400 && abs(current_accel.accel_y - last_accel.accel_y) < 400 && abs(current_accel.accel_z - last_accel.accel_z) < 400)
        {
            count++;
        }
        else
        {
            count = 0;
        }
        last_accel = current_accel;
        vTaskDelay(6);
    }

    // 2. 飞机平稳 开始零偏校准
    Gyro_Accel_struct gyro_accel_data = {0};
    int32_t acc_x_sum = 0;
    int32_t acc_y_sum = 0;
    int32_t acc_z_sum = 0;
    int32_t gyro_x_sum = 0;
    int32_t gyro_y_sum = 0;
    int32_t gyro_z_sum = 0;
    for (uint8_t i = 0; i < 100; i++)
    {
        // 重新读取加速度和角速度
        Int_MPU6050_Get_Data(&gyro_accel_data);
        acc_x_sum += gyro_accel_data.accel.accel_x;
        acc_y_sum += gyro_accel_data.accel.accel_y;
        acc_z_sum += (gyro_accel_data.accel.accel_z - 16384);
        gyro_x_sum += gyro_accel_data.gyro.gyro_x;
        gyro_y_sum += gyro_accel_data.gyro.gyro_y;
        gyro_z_sum += gyro_accel_data.gyro.gyro_z;

        // 每次测量数据需要添加延时 多次测量取平均值才有意义
        vTaskDelay(6);
    }
    acc_x_offset = acc_x_sum / 100;
    acc_y_offset = acc_y_sum / 100;
    acc_z_offset = acc_z_sum / 100;
    gyro_x_offset = gyro_x_sum / 100;
    gyro_y_offset = gyro_y_sum / 100;
    gyro_z_offset = gyro_z_sum / 100;
}


/**
 * @brief 只重新校准陀螺仪零偏（不碰加速度零点）
 *        读到的 gyro 已经减过旧零偏，所以把均值补回零偏里即可
 */
void MPU6050_calibrate_gyro(void)
{
    Gyro_Accel_struct d;
    int32_t sum_x = 0, sum_y = 0, sum_z = 0;
    uint16_t n = 0;

    // 500 个有效样本，约 4 秒
    for (uint16_t i = 0; i < 520; i++)
    {
        Int_MPU6050_Get_Data(&d);

        // 丢掉前20个（刚启动不稳定）和明显在动的样本
        if (i >= 20 &&
            abs(d.gyro.gyro_x) < 200 &&
            abs(d.gyro.gyro_y) < 200 &&
            abs(d.gyro.gyro_z) < 200)
        {
            sum_x += d.gyro.gyro_x;
            sum_y += d.gyro.gyro_y;
            sum_z += d.gyro.gyro_z;
            n++;
        }

        vTaskDelay(6);
    }

    // 有效样本太少就不更新，避免把噪声写进零偏
    if (n > 400)
    {
        gyro_x_offset += sum_x / n;
        gyro_y_offset += sum_y / n;
        gyro_z_offset += sum_z / n;
    }
}


/**
 * @brief 初始化MPU6050
 * 
 */
void Int_MPU6050_Init(void)
{
    // 1. 重启芯片  重置MPU_6050所有寄存器的值
    Int_MPU_6050_Write_Reg(0x6B, 0x80);
    // 重置完成之后 0x6B寄存器的值为0x40 表示进入低功耗模式是
    uint8_t data = 0;
    while (data != 0x40)
    {
        Int_MPU6050_Read_Reg(0x6B, &data);
    }
    // 唤醒MPU_6050  使其进入正常工作模式
    Int_MPU_6050_Write_Reg(0x6B, 0x00);

    // 2. 选择合适的量程
    // 角速度量程为±2000°/s
    Int_MPU_6050_Write_Reg(0x1B, 3 << 3);
    // 加速度量程为±2g
    Int_MPU_6050_Write_Reg(0x1C, 0);

    // 3. 关闭中断使能
    Int_MPU_6050_Write_Reg(0x38, 0x00);

    // 4. 用户配置寄存器
    Int_MPU_6050_Write_Reg(0x6A, 0x00);

    // 5. 配置采样率  设置采样分频为2  即采样率为500hz
    Int_MPU_6050_Write_Reg(0x19, 0x01);

    // 6. 设置低通滤波的值为184Hz 188Hz
    Int_MPU_6050_Write_Reg(0x1A, 0x01);

    // 7. 配置使用的系统时钟为添加PLL的X轴陀螺仪
    Int_MPU_6050_Write_Reg(0x6B, 0x01);

    // 8. 使用加速度传感器和角速度传感器
    Int_MPU_6050_Write_Reg(0x6C, 0x00);

    // 9. 进行零偏校准
    MPU6050_calculate_offset();

    // 10. 再对陀螺仪做一次更充分的零偏校准（不影响加速度零点）
    MPU6050_calibrate_gyro();
}


/**
 * @brief 读取三轴角速度
 * 
 * @param gyro
 */
void Int_MPU6050_Get_Gyro(Gyro_struct *gyro)
{
    // 存储角速度的寄存器地址从0x43开始 高8位在前 XYZ的顺序
    uint8_t hight = 0;
    uint8_t low = 0;
    Int_MPU6050_Read_Reg(MPU_GYRO_XOUTH_REG, &hight);
    Int_MPU6050_Read_Reg(MPU_GYRO_XOUTL_REG, &low);
    gyro->gyro_x = ((hight << 8) | low) - gyro_x_offset;

    Int_MPU6050_Read_Reg(MPU_GYRO_YOUTH_REG, &hight);
    Int_MPU6050_Read_Reg(MPU_GYRO_YOUTL_REG, &low);
    gyro->gyro_y = ((hight << 8) | low) - gyro_y_offset;

    Int_MPU6050_Read_Reg(MPU_GYRO_ZOUTH_REG, &hight);
    Int_MPU6050_Read_Reg(MPU_GYRO_ZOUTL_REG, &low);
    gyro->gyro_z = ((hight << 8) | low) - gyro_z_offset;
}


/**
 * @brief 读取三轴加速度
 * 
 * @param acc 
 */
void Int_MPU6050_Get_Acc(Accel_struct *acc)
{
    uint8_t hight = 0;
    uint8_t low = 0;
    Int_MPU6050_Read_Reg(MPU_ACCEL_XOUTH_REG, &hight);
    Int_MPU6050_Read_Reg(MPU_ACCEL_XOUTL_REG, &low);
    acc->accel_x = ((hight << 8) | low) - acc_x_offset;

    Int_MPU6050_Read_Reg(MPU_ACCEL_YOUTH_REG, &hight);
    Int_MPU6050_Read_Reg(MPU_ACCEL_YOUTL_REG, &low);
    acc->accel_y = ((hight << 8) | low) - acc_y_offset;

    Int_MPU6050_Read_Reg(MPU_ACCEL_ZOUTH_REG, &hight);
    Int_MPU6050_Read_Reg(MPU_ACCEL_ZOUTL_REG, &low);
    acc->accel_z = ((hight << 8) | low) -  acc_z_offset;
}


/**
 * @brief 读取三轴加速度和角速度   加速度抖动比较严重  需要零偏校准   z轴值不为0
 * 
 * @param data 
 */
void Int_MPU6050_Get_Data(Gyro_Accel_struct *data)
{
    Int_MPU6050_Get_Gyro(&data->gyro);
    Int_MPU6050_Get_Acc(&data->accel);
}

