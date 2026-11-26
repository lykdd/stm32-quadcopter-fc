#include "App_flight.h"
#include "Com_filter.h"


Gyro_Accel_struct gyro_accel_data = {0};
Euler_struct euler_angle = {0};

Gyro_struct last_gyro = {0};
float gyro_z_sum = 0;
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
    debug_printf(":%.2f, %.2f, %.2f\n", euler_angle.pit, euler_angle.rol, euler_angle.yaw);
}



