# STM32F103C8T6 上电回中与 MPU6050 姿态显示

## 引脚分配

| 模块 | STM32F103C8T6 引脚 |
|---|---|
| OLED SCL | PB5 |
| OLED SDA | PB6 |
| MPU6050 SCL | PB9 |
| MPU6050 SDA | PB8 |
| 张大头 TTL RX | PA2 / USART2_TX |
| 张大头 TTL TX | PA3 / USART2_RX |

所有模块必须与 STM32 共地。OLED 和 MPU6050 使用两套互不干扰的软件 I2C。
PA9/PA10 留给 STM32 系统 BootLoader 的 USART1 串口下载。

## 工程目录

- `App/monitor_display.*`：OLED 界面；
- `BSP/MPU6050/`：软件 I2C、MPU6050 驱动和姿态解算；
- `BSP/ZDT_Stepper/`：USART2、张大头命令和上电回中状态机；
- `System/Timebase.*`：TIM2 产生 1 ms 时基；
- `User/main.c`：只负责初始化和周期调度。

原 OLED 文件已整理到 `BSP/OLED`。旧版 `Hardware/MPU6050` 和
`Hardware/MyI2C` 文件保留作对照，但已从 Keil 编译组中移除。

## 上电过程

1. OLED 初始化；
2. 初始化 USART2，完全不访问 MPU6050；
3. 等待 600 ms 后停止、使能并触发单圈就近回零；
4. 固定等待 4 s 后把当前位置清为通信坐标 0；
5. 确认回中状态进入 `READY`；
6. 水管保持水平后再等待 1 s，使供电和机械振动稳定；
7. 恢复软件 I2C 总线并最多尝试 5 次初始化 MPU6050；
8. 初始化成功后标定陀螺仪零偏；
9. OLED 持续显示 Pitch、Roll、Yaw 和回中状态。

张大头命令帧：

| 动作 | 帧 |
|---|---|
| 立即停止 | `01 FE 98 00 6B` |
| 使能 | `01 F3 AB 01 00 6B` |
| 单圈就近回零 | `01 9A 00 00 6B` |
| 当前位置清零 | `01 0A 6D 6B` |

驱动器必须已经在机械水平位置完成并保存过 `Set O`，且地址为 1、波特率
115200、校验字节为 0x6B、回零模式为单圈就近。程序不会在每次上电时重新
保存原点。

## OLED 内容

- `P`：Pitch，俯仰角；
- `R`：Roll，横滚角；
- `Y`：Yaw，航向角；
- 第 4 行：`HOME:WAIT/MOVING/READY/FAULT`。

MPU6050 没有磁力计，Yaw 由陀螺仪积分得到，长时间运行会漂移；Pitch 和 Roll
由加速度计修正，静止时更稳定。模块安装方向变化后，如果需要将某个轴作为水管
角度，可在 `imu_attitude.c` 中交换 Pitch/Roll 或修改陀螺仪轴符号。

## 首次测试

1. MPU6050 上电后保持静止约 1~2 s，否则零偏标定会错误；
2. 先卸下连杆或把回零速度调低，确认回零方向和机械行程；
3. Keil Watch 可观察：
   - `g_mpu_online`：正常为 1；
   - `g_mpu_init_status`：正常为 7；
   - `g_mpu_init_attempts`：初始化尝试次数，正常为 1；
   - `g_mpu_device_address`：通常为 `0x68`；
   - `g_mpu_device_id`：MPU6050通常为`0x68`，当前兼容模块实测为`0x70`；
   - `g_system_phase`：0=回中，1=MPU初始化，2=正常运行，3=回中故障；
   - `g_home_state`：最终为 7；
   - `g_home_ready`：最终为 1；
   - `g_pitch_deg/g_roll_deg/g_yaw_deg`：实时角度；
   - `g_imu_read_error_count`：正常应保持 0。

如果回中动作超过 4 s，增大
`BSP/ZDT_Stepper/zdt_config.h` 中的 `ZDT_HOME_FIXED_WAIT_MS`。

MPU6050 初始化状态码：

| 状态码 | 含义 |
|---:|---|
| 0 | 尚未开始 |
| 1 | 软件 I2C 总线已初始化 |
| 2 | 地址 0x68/0x69 均无 ACK |
| 3 | 有 ACK，但 WHO_AM_I 不是 MPU6050 |
| 4 | 软复位寄存器写入失败 |
| 5 | 唤醒寄存器写入失败 |
| 6 | 采样率、量程或滤波配置写入失败 |
| 7 | 初始化成功 |

当前模块实测 `WHO_AM_I=0x70`，说明它不是传统 `ID=0x68` 的 MPU6050，
而是基础六轴寄存器兼容的 MPU6500 类芯片。本工程已经同时接受 `0x68` 和
`0x70`，所使用的加速度、角速度、量程和电源管理寄存器均属于基础兼容部分。
