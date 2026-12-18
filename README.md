# STM32 Quadcopter Flight Controller

基于 STM32F103C8T6 + FreeRTOS 的四轴飞行器飞控程序。

项目从外设驱动开始，逐步完成 MPU6050 姿态解算、串级 PID 姿态控制、SI24R1 无线遥控、VL53L1X 定高、PWM 电机控制和 VOFA+ 遥测，并围绕通信、任务调度、底层和姿态/定高控制做了一轮优化。

- 项目优化记录（CSDN）：https://blog.csdn.net/2601_97283062/article/details/170150682

## 功能

- 姿态感知：MPU6050 六轴数据读取、陀螺零偏校准、低通/卡尔曼滤波、四元数姿态融合、yaw ±180° 回绕
- 姿态控制：角度外环 + 角速度内环串级 PID，外环/偏航输出限幅、积分限幅、微分项对测量值求导 + 一阶低通滤波
- 定高控制：VL53L1X 测距，按下定高键记录当前高度为目标，测距有效性检查、3 点中值 + 一阶低通滤波、无效测距保持上一有效输出
- 遥控通信：SI24R1 2.4GHz 收发，17 字节数据帧，帧头 + 校验和，连接状态迟滞判定，丢包/错误统计
- 电机控制：TIM1~TIM4 四路 18kHz PWM，遥控油门 <50 时安全关断，失联时缓慢降低电机速度
- 电源与指示：IP5305T 电源管理，四个 LED 指示连接状态和飞行状态
- 遥测调试：20 通道 JustFloat 二进制帧，50Hz 经 UART2 发送到 VOFA+

## 硬件平台

- MCU：STM32F103C8T6，72MHz
- 姿态传感器：MPU6050
- 测距传感器：VL53L1X
- 无线模块：SI24R1
- 电源管理：IP5305T
- 遥控端：独立 MCU 程序，采集摇杆/按键后通过 SI24R1 发送

### 引脚分配

| 外设 | 引脚 | 说明 |
|---|---|---|
| I2C1 | PB6 / PB7 | MPU6050，400kHz |
| I2C2 | PB10 / PB11 | VL53L1X，400kHz |
| SPI1 | PA4 / PA5 / PA6 / PA7 / PA8 | SI24R1：CSN / SCK / MISO / MOSI / CE |
| USART2 | PA2 / PA3 | 调试打印与 VOFA+ 遥测，115200 |
| TIM3_CH1 | PB4 | 左上电机 PWM |
| TIM4_CH4 | PB9 | 左下电机 PWM |
| TIM2_CH2 | PA1 | 右上电机 PWM |
| TIM1_CH3 | PA10 | 右下电机 PWM |
| LED1~LED4 | PA11 / PA12 / PB15 / PB14 | 左上 / 右上 / 右下 / 左下 |
| VL53 XSHUT | PB12 | VL53L1X 使能 |
| POWER_KEY | PB2 | IP5305T 电源控制 |
| SWD | PA13 / PA14 | ST-Link 下载调试 |

PWM 频率：72MHz / (3+1) / (999+1) = 18kHz；电机速度范围 0~600。

## FreeRTOS 任务

| 任务 | 优先级 | 周期 | 分配栈 | 主要工作 |
|---|---|---|---|---|
| power_task | 4 | 10s（任务通知） | 128 字 | IP5305T 电源保持/关机 |
| flight_task | 3 | 6ms | 192 字 | MPU6050 读取、姿态解算、串级 PID、高度 PID、电机混控 |
| com_task | 2 | 6ms | 128 字 | SI24R1 接收、连接状态判定、飞行状态切换、解锁检测 |
| led_task | 1 | 100ms | 128 字 | LED 状态指示、每秒采样任务栈高水位线 |
| telemetry_task | 0 | 20ms (50Hz) | 128 字 | 打包 20 通道 JustFloat 帧经 UART2 发送 |

- FreeRTOS tick：1000Hz，heap：12KB
- 打开 `configCHECK_FOR_STACK_OVERFLOW=2`，实现栈溢出钩子（底部两灯常亮并停机）
- `I2C_TIMEOUT_MS=5`，避免 I2C 异常阻塞 6ms 控制环

## 飞行状态

```
IDLE --(解锁流程)--> NORMAL <--(定高键)--> FIX_HEIGHT
NORMAL / FIX_HEIGHT --(遥控失联 >300ms)--> FAIL --(电机降速到0)--> IDLE
```

- 解锁：油门推到最大 ≥900 保持 1 秒，再拉回 ≤100 保持 1 秒
- 定高：在 NORMAL 状态按定高键进入并记录当前高度，再按一次退出
- 失联：300ms 没有有效帧判定断联；100ms 内收到 3 帧有效数据恢复连接
- 遥控油门 <50 时四个电机强制为 0

## 遥测（VOFA+）

- 协议：JustFloat，端口 115200，8N1
- 频率：50Hz，20 个 float/帧，84 字节/帧（约 4.2KB/s）
- 发送方式：`flight_task` 更新 `Flight_Params`，低优先级 `telemetry_task` 负责组帧发送，不阻塞控制环

通道顺序：

| 通道 | 内容 |
|---|---|
| I0/I1/I2 | roll / pitch / yaw（°） |
| I3/I4/I5 | gyro_x / gyro_y / gyro_z（°/s） |
| I6 | throttle |
| I7~I10 | 左上 / 左下 / 右上 / 右下电机速度 |
| I11~I13 | 横滚 / 俯仰 / 偏航内环输出 |
| I14~I16 | 横滚 / 俯仰 / 偏航外环角度误差（°） |
| I17~I19 | X / Y / Z 内环角速度误差（°/s） |

## 关键优化与实测数据

以下数据包含台架/飞行实测数据和理论计算，测试条件见各项说明。

### 通信

- SI24R1 初始化增加 500ms 超时，失败时打印 STATUS 并继续启动
- 失联判定改为时间型迟滞：300ms 无有效帧断开，100ms 内 3 帧有效数据恢复
- 接收返回 RX_OK / RX_NO_PACKET / RX_HEAD_ERR / RX_SUM_ERR 四态并累计 `rx_stats`
- 飞行中统计 35.8s（com_task 6ms 轮询，共 5967 次）：收到 5241 帧，有效帧 5195 帧，帧头错误 46 帧，校验和错误 0 帧，无新帧轮询 726 次；有效帧率约 145 帧/s，异常帧比例 0.88%

### 任务与调度

- I2C 超时由 1000ms 改为 5ms
- 栈溢出检测 + 高水位线采样（Keil Watch 读取，1 字 = 4 字节）：

| 任务 | 分配栈（字/字节） | 高水位（字） | 已用（字/字节） | 使用率 | 剩余（字节） |
|---|---|---|---|---|---|
| power_task | 128 / 512B | 104 | 24 / 96B | 18.8% | 416B |
| flight_task | 192 / 768B | 98 | 94 / 376B | 49.0% | 392B |
| com_task | 128 / 512B | 62 | 66 / 264B | 51.6% | 248B |
| led_task | 128 / 512B | 100 | 28 / 112B | 21.9% | 400B |

- 控制周期抖动（拆桨台架，FLIGHT_NORMAL，DWT->CYCCNT 72MHz 采样 999 个周期）：
  - 平均 432000 cycles = 6.000ms
  - 最小 431994 cycles，最大 432006 cycles
  - 最大偏差 ±6 cycles（约 ±0.083µs），峰峰值抖动 12 cycles（约 0.167µs）

### 姿态传感器

- yaw 积分后回绕限制在 ±180°
- MPU6050 三轴读取由 12 次单字节 I2C 事务改为一次 14 字节突发读：
  - 1000 次读取总耗时：1245ms → 397ms
  - 单次读取：1.245ms → 0.397ms，降低约 68%，加速约 3.1 倍
  - 6ms 控制周期内 I2C 占用约 21% → 7%

### 姿态控制

- 外环输出限幅 ±150°/s；偏航内环输出限幅 ±150
- 横滚/俯仰内环增加积分项：`ki=1.0`、`integral_max=16000`，I 项最大输出约 ±96；IDLE/FAIL 清零积分
- 微分项由对误差求导改为对测量值求导，并加一阶低通（α=0.3）：
  - 消除打杆时目标跳变引起的微分冲击（按 5° 打杆理论峰值约 2916 → 0）
  - 减小陀螺噪声放大，电机输出更平顺
- `PID_Struct` 增加 `period` 字段，姿态环 6ms、定高 24ms 分别设置，修正定高周期错配

### 定高

- 进入定高时记录当前高度作为 PID 目标，退出时不覆盖
- `Int_VL53L1X_GetDistanceChecked` 用 `VL53L1X_GetResult` 检查 I2C 返回、RangeStatus 和 1~4000mm 范围
- 补充实现 `VL53L1_ReadMulti`（HAL_I2C_Mem_Read 16 位寄存器地址）
- 测距 3 点中值 + 一阶低通（α=0.3，24ms 周期约 2.4Hz），无效测距跳过更新、保持上次有效输出

## 项目结构

```
Core/                               CubeMX 生成的启动/外设初始化
Drivers/                            STM32 HAL、CMSIS
MDK-ARM/
  Application/                      任务、飞行控制、接收解析
  common/                           PID、IMU、滤波、调试、公共配置
  interface/                        电机、MPU6050、SI24R1、VL53L1X 驱动
  freeRTOS/                         FreeRTOS 内核与配置
  P01_flight_hal.uvprojx            Keil 工程文件
P01_flight_hal.ioc                  STM32CubeMX 工程配置
```

## 开发环境

- STM32CubeMX：外设配置
- Keil MDK (ARMCC V5)：编译、下载、调试
- VS Code：编辑代码
- FreeRTOS + STM32 HAL 库
- ST-Link：下载与调试（虚拟串口可用于 VOFA+）
- VOFA+：JustFloat 遥测可视化

`.vscode/c_cpp_properties.json` 里包含本机 Keil 路径（`D:/Keil5/ARM/ARMCC/include`），在其他电脑上做 VS Code 语法提示时需要改成自己的 Keil 路径；只用 Keil 编译不受影响。

## 编译与烧录

1. 用 Keil MDK 打开 `MDK-ARM/P01_flight_hal.uvprojx`
2. 编译工程（当前 0 Error / 0 Warning）
3. 通过 ST-Link 下载到 STM32F103C8T6
4. 使用 VOFA+：UART2（PA2 TX / GND）接 USB-TTL 或 ST-Link 虚拟串口，115200，JustFloat 协议
5. 首次飞行前确认遥控器已校准、飞机放平上电，并使用满电电池

## 注意事项

- 调试/调参时拆掉螺旋桨，低空测试并做好防护
- 电机速度上限为 600，遥控油门为 0~1000；低电量会导致悬停所需油门接近上限，建议满电飞行
- 当前定高 PID 参数（`height_pid`）还未进行实飞调参，定高输出限幅、VL53 初始化超时等属于后续待办
- 遥控器端需要与飞控端保持相同的 SI24R1 地址（`0x0A 0x02 0x07 0x0E 0x01`）和信道（40）

## 后续计划

- 定高实飞调参并补充高度遥测通道
- 定高输出限幅、VL53 初始化超时
- 油门 <50 时清零姿态 PID 积分
- 混控饱和时等比缩放修正量
- 偏航杆映射改为控制目标航向变化速度

## 第三方代码

`Drivers/` 下为 STM32 HAL/CMSIS，`MDK-ARM/freeRTOS/` 为 FreeRTOS，`MDK-ARM/interface/interface_fix_height/` 包含 ST VL53L1X Ultra Lite Driver，各组件遵循其原始许可证。
