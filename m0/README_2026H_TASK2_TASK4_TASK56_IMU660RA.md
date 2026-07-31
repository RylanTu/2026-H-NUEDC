# 2026 H题：第二至第六题底盘菜单版（IMU660RA方向控制）

本工程保留第二题、第三题占位和第四题底盘功能，并新增第五、六题
低速循迹一圈、通过A后可调距离和软停车。第二、四、五、六题均使用
12路红外循迹、双轮速度PI和IMU660RA Z轴角速度辅助。

## 1. 按键与任务

| 按键 | 引脚 | 功能 |
|---|---|---|
| K1 | PB1 | 选择上一题 |
| K2 | PB10 | 选择下一题 |
| K3 | PB11 | 启动当前任务 |
| K4 | PB14 | 立即停车并复位 |

- 蜂鸣器：扩展板PA7，低电平有效；每次任务启动和停车时鸣响一次。
- 第二题：12路灰度循迹 + IMU660RA角速度辅助，运行超过17 s后，
  检测到至少3路黑色立即停车。
- 第三题：只保留OLED页面，不执行任何电机或机构动作。
- 第四题：软起动后沿黑线顺时针循迹；平均编码器距离到达1500 mm
  且IMU连续检测到右转时确认已通过B，锁存AB时间，再巡航800 ms
  并进入500 ms软停车。
- 第五题：240 mm/s软起动循迹一圈，通过A后继续可调距离再软停车。
- 第六题：底盘路线与第五题相同，使用独立速度和A后距离参数。

本次新增内容只负责第五、六问的底盘循迹与停车。第五问钢球中心点控制
和第六问任意指定位置控制应由摆杆控制模块接入，不在电机驱动状态机内
重复实现。

## 2. IMU接线和安装方向

逐飞IMU660RA底层驱动当前使用软件IIC：

| IMU660RA | MSPM0G3507 |
|---|---|
| SCL | PA1 |
| SDA | PA0 |
| GND | GND |
| VCC | 扩展板对应电源 |
| CS | 不连接 |

注意：IIC模式下底层驱动已禁止操作CS宏对应的PB19，避免与左电机
AIN2冲突。

当前照片中的IMU水平安装，X轴与小车前进方向相反，相当于模块在车体
平面内旋转180°：

```c
#define H2026_IMU_MOUNT_X_SIGN (-1.0f)
#define H2026_IMU_MOUNT_Y_SIGN (-1.0f)
#define H2026_IMU_MOUNT_Z_SIGN ( 1.0f)
```

方向控制只使用Z轴。当前已按“左转时原始Z轴为正”配置：

```c
#define H2026_IMU_RIGHT_TURN_SIGN (-1.0f)
```

程序中的角速度统一为“右转为正”。架空车辆后，用手将车头向右旋转，
OLED的 `G` 应显示正数；如果显示负数，只把该宏改成 `+1.0f`。

## 3. 控制结构

第二题采用串级控制：

1. 12路灰度PI计算原始差速修正 `line_correction`；
2. 将原始修正转换成目标右转角速度；
3. IMU660RA读取实际Z轴角速度；
4. 角速度P环计算附加修正；
5. 灰度修正与IMU修正相加后送入左右轮速度PI。

核心关系：

```c
target_rate = H2026_IMU_RATE_REF_GAIN * line_correction;
rate_error  = target_rate - measured_rate;
imu_output  = H2026_IMU_RATE_KP * rate_error;
final_correction = line_correction + imu_output;
```

作用：

- 入弯实际角速度不足时，继续提高外轮/降低内轮速度，减轻外侧探头扫线；
- 出弯目标角速度减小时，抑制车身残余旋转，减轻左右震荡；
- IMU异常时自动退回原12路灰度控制，不会使用无效角速度。

本工程没有使用yaw积分角，也没有启用原IMU演示程序的5 ms PIT和完整
姿态融合。IMU只在原10 ms控制任务内读取一次Z轴角速度，既用于第二、
四、五、六题循迹反馈，也用于第四题B点确认，减少对编码器和OLED的影响。

## 4. 上电与OLED

上电后小车必须保持静止约1 s，用于IMU零偏标定：

```c
#define H2026_IMU_CALIBRATE_SETTLE_MS   500U
#define H2026_IMU_CALIBRATE_SAMPLES     100U
#define H2026_IMU_CALIBRATE_INTERVAL_MS   5U
```

第二题OLED含义：

| 显示 | 含义 |
|---|---|
| `I:OK` | IMU初始化成功 |
| `I:ER` | IMU通信或自检失败，退回纯灰度控制 |
| `E` | 灰度滤波误差 |
| `G` | 实际角速度，右转为正，单位°/s |
| `B` | 当前黑色探头总数，17 s后达到3路即触发终点停车 |
| `U` | IMU附加修正，单位mm/s |
| `L/R` | 左右轮实测速度 |

OLED仍采用整页连续IIC发送和50 ms刷新请求，不在控制中断内刷新屏幕。

第五、六题OLED中：`T`为当前总时间，`A`为锁存的通过A时间，`C`为
当前基础速度，`D`为累计编码器距离，`P`为通过A后的前移距离，`B`为
当前最长连续黑色探头数。未通过A时，`A`显示`--.--`。

## 5. 蜂鸣器提示

扩展板原理图中的蜂鸣器控制脚为PA7，低电平有效。程序使用独立的
`h2026_buzzer.c/.h`管理蜂鸣器：

```c
#define H2026_BUZZER_PIN             (A7)
#define H2026_BUZZER_ACTIVE_LEVEL    0U
#define H2026_BUZZER_BEEP_TIME_MS    150U
```

以下事件均鸣响一次：

- 第二至第六题任意菜单页面按K3启动；
- 第二题检测A线后正常停车；
- 第二题丢线或安全超时进入故障停车；
- 第四题确认通过B并完成B后软停车，或第四题故障停车；
- 第五、六题完成A后软停车，或30 s未通过A等故障停车；
- 任意页面按K4立即停车。

鸣响由现有10 ms控制任务非阻塞计时，不调用`system_delay_ms()`，不会
阻塞灰度、IMU、编码器速度闭环或OLED刷新。上电初始化时PA7先输出
高电平，避免低电平有效蜂鸣器误响。

## 6. A点终点停车逻辑

启动时仍使用连续6路黑色判断是否已经离开起点A线；该条件只用于防止
起步时把A线误判为终点。

运行过程中不再使用编码器5000 mm门限。任务计时达到17.80 s后进入
`ARMED`状态，从下一次10 ms控制周期开始判断：

```c
task2_elapsed_ms >= 17800
&& huidu12_black_count >= 3
```

连续满足3个控制周期后立即短刹停车，不要求3个黑色探头相邻。
相关宏为：

```c
#define H2026_FINISH_ARM_TIME_MS            17800U
#define H2026_FINISH_LINE_MIN_BLACK             3U
#define H2026_FINISH_LINE_CONFIRM_TICKS         3U
#define H2026_FINISH_OVERRUN_TICKS              0U
```

## 7. IMU参数和调试顺序

参数均位于 `project/code/h2026_config.h`：

```c
#define H2026_IMU_RATE_FILTER_ALPHA          0.35f
#define H2026_IMU_RATE_REF_GAIN              0.45f
#define H2026_IMU_RATE_KP                     0.80f
#define H2026_IMU_RATE_ERROR_DEADBAND_DPS     1.50f
#define H2026_IMU_CORRECTION_LIMIT           50.0f
#define H2026_IMU_FINAL_CORRECTION_LIMIT     205.0f
```

建议顺序：

1. 架空并手动转动车身，先确认右转时 `G>0`、左转时 `G<0`。
2. 静止时观察 `G`，应在0附近小幅变化；偏差很大时检查上电标定期间是否晃动。
3. 保持原灰度参数和速度不变，以 `RATE_KP=0.80` 落地测试。
4. 入弯仍扫线且 `U`方向正确：每次把 `RATE_KP` 增加0.10。
5. 入弯实际角速度目标仍偏小：把 `RATE_REF_GAIN` 每次增加0.05。
6. 出弯出现快速左右抖动：减小 `RATE_KP`；若反馈明显滞后，可将
   `FILTER_ALPHA`从0.35增加到0.45。
7. `U`频繁达到±50且仍转向不足，最后再小幅增加
   `IMU_CORRECTION_LIMIT`和`FINAL_CORRECTION_LIMIT`。

如果加入IMU后入弯和出弯同时明显变差，首先检查 `G`的转向符号，不要
直接继续增大增益。

## 8. 第四题通过B点与停车逻辑

第四题不再按固定7 s定时直行，也不会在B点立即停车。状态机如下：

1. `LEAVE`：从A点软起动；探头仍压着A横线时两轮同速，离开A线后
   接入12路灰度+IMU循迹。
2. `TO-B`：保持241 mm/s基础速度循迹，以平均编码器距离接近B。
3. 当距离达到1500 mm后，若IMU连续3个10 ms周期检测到右转角速度
   大于8 deg/s，锁存当前时间为AB通过时间。
4. `B-RUN`：确认B点后，继续以巡航速度循迹一段可调时间。
5. `BRAKE`：上述时间结束后才开始软停车；从减速位置重新计距，
   在约60 mm、最长500 ms内逐步把基础速度降到0，随后短刹并鸣响。
6. 8 s仍未确认通过B则进入 `FAULT` 并停车。IMU初始化失败时自动
   退化为编码器距离连续确认，便于保底运行。

相关参数均在 `project/code/h2026_config.h`：

```c
#define H2026_TASK4_CRUISE_SPEED_MM_S       241.0f
#define H2026_TASK4_SOFT_START_TIME_MS      1000U
#define H2026_TASK4_B_DISTANCE_MM          1500.0f
#define H2026_TASK4_B_YAW_RATE_MIN_DPS        8.0f
#define H2026_TASK4_B_CONFIRM_TICKS             3U
#define H2026_TASK4_AFTER_B_RUN_TIME_MS       800U
#define H2026_TASK4_SOFT_STOP_TIME_MS         500U
#define H2026_TASK4_SOFT_STOP_DISTANCE_MM      60.0f
#define H2026_TASK4_B_PASS_TIMEOUT_MS        8000U
```

调试时先架空车确认OLED的 `G` 在手动右转时为正，再落地测试。若AB
距离显示与实际B点不一致，只调 `B_DISTANCE_MM`；若距离正确但进入
右弯后迟迟不确认，先检查 `G` 正负，再把 `B_YAW_RATE_MIN_DPS`
从8逐步降到6，不要直接取消IMU确认。

想让车辆确认B点后在弯道内多行驶一段，只修改：

```c
#define H2026_TASK4_AFTER_B_RUN_TIME_MS  800U
```

该参数单位为毫秒，建议每次增加100U。以241 mm/s估算，每增加
100 ms约增加24 mm的巡航距离。它只决定“何时开始软停车”，不会改变
后面的500 ms软停车斜坡。软停车距离保护由
`H2026_TASK4_SOFT_STOP_DISTANCE_MM`单独控制。

OLED第四题页面中，`T`是任务总时间，`B`是锁存的AB通过时间（未确认
前显示`--.--`），`CMD`是当前软起动/软停车基础速度，`D`是平均编码器
距离，`G`是右转为正的角速度，`L/R`是左右轮实测速度。

## 9. 第五、六题循迹与A后停车

第五、六题共用 `h2026_task56.c/.h`，菜单仍分别显示 `T5`、`T6`。
运行状态依次为：

1. `LEAVE`：从A横线软起动并释放起点；
2. `RUN`：以对应题目的巡航速度进行12路灰度+IMU循迹；
3. 编码器距离达到5500 mm后进入 `ARMED`，开始寻找终点A横线；
4. 连续4路以上黑色并确认3个周期后，锁存通过A的整圈时间；
5. `A-RUN`：继续循迹指定距离，保证小车实际驶过A位置；
6. `BRAKE`：从减速位置重新计时、计距完成软停车，最后短刹鸣响。

主要参数：

```c
#define H2026_TASK5_CRUISE_SPEED_MM_S        240.0f
#define H2026_TASK6_CRUISE_SPEED_MM_S        240.0f
#define H2026_TASK56_SOFT_START_TIME_MS      1000U
#define H2026_TASK56_FINISH_ARM_DISTANCE_MM  5500.0f
#define H2026_TASK56_A_LINE_MIN_BLACK_RUN       4U
#define H2026_TASK56_A_LINE_CONFIRM_TICKS       3U
#define H2026_TASK5_AFTER_A_RUN_DISTANCE_MM    80.0f
#define H2026_TASK6_AFTER_A_RUN_DISTANCE_MM    80.0f
#define H2026_TASK56_SOFT_STOP_TIME_MS         500U
#define H2026_TASK56_SOFT_STOP_DISTANCE_MM      60.0f
```

如果通过A时间超过30 s，先把对应题目的 `CRUISE_SPEED_MM_S` 每次增加
5～10 mm/s。如果循迹稳定且时间余量较大，可以每次降低5 mm/s观察钢球
稳定性。最终停车位置只调对应题目的
`H2026_TASK5_AFTER_A_RUN_DISTANCE_MM`或
`H2026_TASK6_AFTER_A_RUN_DISTANCE_MM`，建议每次变化10 mm；软停车参数
暂时保持不变。

## 10. 代码结构

| 文件 | 职责 |
|---|---|
| `h2026_buzzer.c/.h` | PA7低有效蜂鸣器和10 ms非阻塞鸣响计时 |
| `imu_yaw_control.c/.h` | IMU初始化、零偏标定、10 ms采样和角速度P环 |
| `line_follow.c/.h` | 灰度PI及IMU修正合成，支持第四至第六题可变速度 |
| `h2026_app.c/.h` | 10 ms统一调度和任务菜单 |
| `h2026_task2.c/.h` | 第二题状态机和A线停车 |
| `h2026_task4.c/.h` | 第四题B点判定、AB时间锁存、B后定时巡航和软停车 |
| `h2026_task56.c/.h` | 第五/六题一圈循迹、A线判定、A后前移和软停车 |
| `h2026_ui.c/.h` | 第二至第六题OLED页面 |

打开Keil工程后请执行一次 `Rebuild All`。
