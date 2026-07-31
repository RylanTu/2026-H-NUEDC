# MaixCAM 车载平衡滚球视觉程序

本项目面向以下硬件和目标：

- MaixCAM 一代，GC4653 摄像头。
- 镜头从凹槽上方约 18 cm 俯拍，画面横轴与 25 cm 摆杆平行。
- 第六题可在触摸菜单第一项 `TARGET POS MM` 设置 -120~+120 mm
  任意目标。Maix 发送请求，F103 确认后再作为最终目标。
- STM32F407ZGT6 负责闭环控制。
- 视觉检测和串口结果输出目标为 60 Hz 以上，摄像头请求帧率为 80 fps。
- 无线图传为 H.264 RTSP，默认 640 x 480、24 fps。
- MaixCAM 本机触摸屏可实时修改扫描线、边缘对比度、钢球宽度、跟踪及标定参数。

## 1. 程序结构

- `main.py`：推荐入口。检测、菜单、配置、UART 和 RTSP 已全部内置，MaixVision 只运行这一个文件即可。
- `main_modular.py`：模块化入口，供修改源代码或二次开发。
- `ball_detector.py`：一维对比度边缘配对、时序跟踪和位置换算；保留旧色块检测器供对照。
- `ui_menu.py`：MaixCAM 本机实时调参菜单。
- `protocol.py`：串口打包、CRC 和目标位置接收。
- `config_store.py`：参数加载、约束和掉电保存。
- `default_config.json`：默认参数。
- `stm32/vision_protocol.c/.h`：STM32 端逐字节解包及目标位置帧生成。

程序采用灰度检测通道，只读取管道中心扫描线。算法寻找“亮管道→暗钢球”和“暗钢球→亮管道”这一负一正两个最强边缘，以两边缘中点作为钢球位置。扫描线通过 `to_bytes(copy=False)` 一次零拷贝读取，避免逐像素跨语言调用。图传使用第二个 NV21 摄像头通道，由硬件编码器独立生成 RTSP。

## 2. 接线

MaixCAM 和 STM32F407 都使用 3.3 V TTL：

| MaixCAM | STM32F407 |
|---|---|
| A19 / UART1_TX | 所选 USART 的 RX |
| A18 / UART1_RX | 所选 USART 的 TX |
| GND | GND |

不要向 MaixCAM IO 输入 5 V。STM32 具体 USART 及引脚由你的底板决定，CubeMX 中配置为：

- 115200 baud
- 8 data bits
- no parity
- 1 stop bit
- RX 中断或 DMA 循环接收

## 3. 部署运行

### MaixVision 直接运行

MaixVision 的快速运行模式只会把当前打开的脚本复制到板端 `/tmp/maixpy_run/main.py`，不会自动复制相邻的 Python 模块。因此请使用当前版本的单文件 `main.py`：

1. 用 MaixVision 连接 MaixCAM。
2. 在电脑端打开本目录的 `main.py`。
3. 直接点击“运行”。
4. 不需要在 `/usr`、`/root` 或 `/tmp/maixpy_run` 中手动寻找上传位置。
5. 确认屏幕出现实时图像、检测帧率和 RTSP 地址。

现场调整后的参数保存在板端：

`/maixapp/share/ball_balance_config.json`

因此即使用 MaixVision 临时运行脚本，保存后的参数也不会依赖 `/tmp/maixpy_run`。

也可以在本目录执行 `maixtool deploy`，或用 `maixtool release` 生成可安装应用包。`app.yaml` 已准备好。

若 2.4.12.4 是系统镜像版本而不是 MaixPy 版本，首次运行时请记录完整日志。程序依赖灰度相机通道、`add_channel`、RTSP、触摸屏和 UART1 等当前 MaixPy API。

## 4. 首次现场标定

安装要求：

- 摄像头和摆杆必须刚性连接，不能在小车振动时产生相对位移。
- 调整 M12 镜头焦距，使钢球轮廓和 1 mm 刻度清晰。
- 使用恒流白色 LED 加柔光片，避免裸 LED 在钢球上形成过强小光斑。
- 灯光固定后再锁定 ISP。

启动程序后：

1. 点右上角 `MENU`。
2. 调整 `BOX CENTER Y`，让长白框中心线穿过钢球中心；该值同时就是实际扫描线纵坐标。
3. 调整 `BOX LEFT/RIGHT`，使长白框只覆盖白色管道内部并避开两端黑色背景；两者同时限定实际搜索范围。
4. 用 `BOX HALF H` 调整长白框显示高度，该参数不增加检测计算量。
5. 调整 `BALL W MIN/MAX`，覆盖钢球在画面中的边缘间距；当前现场图建议 16 到 44 像素。
6. `EDGE MIN` 是丢球安全门限。钢球存在时第三行 `S` 应明显大于该值；无球时应小于该值。
7. 灯光稳定后点 `ISP AUTO`，按钮变为 `ISP LOCK`，此时曝光和白平衡被锁定。
8. 点 `SAVE` 保存参数。下次启动自动加载 `ball_config.json`。

`STEP x1/x5/x10` 用于切换增减步长。`DEFAULT` 需要连续点两次才会恢复默认值，恢复后仍需点 `SAVE`。

### 三点位置标定

依次执行：

1. 将球放到 -12 cm 刻度，菜单选到 `CAL LEFT`，点 `CAPTURE`。
2. 将球放到中心 O，选 `CAL CENTER`，点 `CAPTURE`。
3. 将球放到 +12 cm 刻度，选 `CAL RIGHT`，点 `CAPTURE`。
4. 点 `SAVE`。

程序左右两段分别线性映射，可以补偿相机轻微透视误差。X 正方向与赛题图 3 一致。

## 5. 触摸菜单参数

主要参数含义：

| 参数 | 含义 |
|---|---|
| `BOX CENTER Y` | 长白框中心和实际扫描线纵坐标 |
| `BOX HALF H` | 长白框显示高度的一半 |
| `SCAN HALF H` | 0 为单行最快；1 到 4 为多行中值，抗污点更强但更慢 |
| `BOX LEFT/RIGHT` | 长白框左右边界，同时限定实际搜索范围 |
| `SCAN X STEP` | 横向采样间隔，默认 2 |
| `EDGE GAP` | 计算左右像素差时的间隔 |
| `SMOOTH R` | 扫描线一维平滑半径 |
| `BALL W MIN/MAX` | 左右边缘允许的最小/最大距离 |
| `BALL W EXPECT` | 钢球典型像素直径，用于边缘配对评分 |
| `EDGE MIN` | 两侧边缘最低对比度，低于它输出无效标志 |
| `TRACK GATE` | 相邻帧允许移动的最大像素距离 |
| `FILTER ALPHA/BETA` | 位置与速度滤波系数 |
| `CAL LEFT/CENTER/RIGHT` | -12 cm、0 cm、+12 cm 的像素位置 |

调参时识别不会暂停。水平细线是实际扫描线，粗白框是配对后的左右边缘范围。

状态栏第三行显示 `EDGE L/R/MID/S/PAIR/G/B`：左右边缘、中心位置、较弱一侧的边缘强度、参与评分的边缘对数量、是否被跟踪门限拒绝，以及检测路径。`B2` 为零拷贝 NumPy 向量化路径，`B1` 为零拷贝字节缓冲区的 Python 循环路径，`B0` 为逐像素兼容路径。

## 6. 串口协议

所有多字节数值均为小端序，CRC 为 CRC-16/CCITT-FALSE：

- polynomial：`0x1021`
- initial value：`0xFFFF`
- CRC 覆盖除末尾 CRC 外的整个帧

### MaixCAM 到 STM32：检测结果，18 字节

| 偏移 | 长度 | 字段 |
|---:|---:|---|
| 0 | 2 | 帧头 `AA 55` |
| 2 | 1 | 版本 `01` |
| 3 | 1 | 类型 `01` |
| 4 | 2 | 序号 `uint16` |
| 6 | 1 | 状态标志 |
| 7 | 2 | 球位置，`int16`，单位 0.1 mm |
| 9 | 2 | 控制误差，`int16`，单位 0.1 mm |
| 11 | 2 | 球速度，`int16`，单位 0.1 mm/s |
| 13 | 1 | 置信度 0 到 100 |
| 14 | 2 | 检测帧率，`uint16`，单位 0.1 fps |
| 16 | 2 | CRC16 |

误差定义：

`error = setpoint - measured_position`

状态标志：

| 位 | 含义 |
|---:|---|
| 0 | 本帧实际检测到钢球，PID 只应在此位有效时使用测量值 |
| 1 | 跟踪器仍有状态；丢失短时间内可能仅为预测 |
| 2 | 本机菜单打开 |
| 3 | RTSP 启动成功 |
| 4 | 曝光和白平衡已锁定 |
| 5 | 参数已修改但尚未保存 |

STM32 不应在 `VALID=0` 时继续使用误差做正常 PID。建议连续 50 到 100 ms 无有效帧即进入安全输出，并记录丢球故障。

### STM32 到 MaixCAM：目标位置，10 字节

| 偏移 | 长度 | 字段 |
|---:|---:|---|
| 0 | 2 | 帧头 `AA 55` |
| 2 | 1 | 版本 `01` |
| 3 | 1 | 类型 `10` |
| 4 | 2 | 序号 `uint16` |
| 6 | 2 | 目标位置，`int16`，单位 0.1 mm |
| 8 | 2 | CRC16 |

使用 `vision_build_setpoint_frame()` 生成此帧。目标位置会被限制在 -120 mm 到 +120 mm。

STM32 HAL 接收框架示例：

```c
static vision_parser_t vision_parser;
static vision_result_t vision_result;
static uint8_t vision_rx_byte;

void vision_start(void)
{
    vision_parser_init(&vision_parser);
    HAL_UART_Receive_IT(&huart1, &vision_rx_byte, 1);
}

void HAL_UART_RxCpltCallback(UART_HandleTypeDef *huart)
{
    if (huart == &huart1) {
        if (vision_parser_push_byte(
                &vision_parser,
                vision_rx_byte,
                &vision_result)) {
            if (vision_result_is_valid(&vision_result)) {
                float error_mm = vision_error_mm(&vision_result);
                /* 将 error_mm 送入控制器 */
            }
        }
        HAL_UART_Receive_IT(&huart1, &vision_rx_byte, 1);
    }
}
```

## 7. RTSP 图传和录像

MaixCAM 与 Windows/Jetson 连接到同一局域网。屏幕底部会显示完整地址，默认格式为：

`rtsp://MAIXCAM_IP:8554/live`

Windows 可用 VLC 打开“媒体 - 打开网络串流”。推荐使用 FFmpeg 在接收端完整录像：

```text
ffmpeg -rtsp_transport tcp -i rtsp://MAIXCAM_IP:8554/live -c copy -movflags +faststart ball_test.mp4
```

Jetson 同样可使用 FFmpeg。低延迟预览可使用：

```text
ffplay -rtsp_transport udp -fflags nobuffer -flags low_delay -framedrop rtsp://MAIXCAM_IP:8554/live
```

正式测试建议用 TCP 录像，减少无线丢包造成的视频缺失。比赛前应确认电脑剩余空间、录像文件可播放，并为每次测试使用不同文件名。

## 8. 帧率与实机优化

屏幕显示的 `DET` 是按 0.5 秒时间窗口统计的主循环实际检测频率，不是摄像头声明值。本机屏幕仅以 5 fps 更新，触摸屏以 40 Hz 轮询；RTSP 仍保持 24 fps。

若同时图传时低于 60 fps，依次处理：

1. 保持 `SCAN HALF H = 0`，使用单行检测。
2. 将 `SCAN X STEP` 保持为 2；仍不足时可尝试 3。
3. 收紧 `SCAN X MIN/MAX`，只覆盖钢球有效运动区间。
4. 保持本机显示刷新率为 5 fps。
5. 将 RTSP bitrate 从 2 Mbps 降到 1.5 Mbps。
6. 对比关闭 RTSP 后的帧率，判断瓶颈在识别还是编码/无线通道。

80 fps 模式可能相对 30 fps 图像产生几像素位置偏移，所以三点标定必须在最终使用的 80 fps 模式下完成。若 80 fps 出现条纹或异常，可把检测帧率改为 60，但不要在 30 fps 模式下标定后直接切换。

### 当前固件兼容说明

- 屏幕适配枚举使用 `image.Fit.FIT_FILL`，兼容实机中没有 `image.FIT_FILL` 快捷别名的固件。
- 识别通道和图传摄像头通道使用相同的传感器采集帧率；RTSP 编码器再将输出限制为 24 fps。
- 图传通道在摄像头预热前创建，避免运行一段时间后再切换传感器模式。
- 若图传通道仍无法建立，程序会打印 `RTSP camera channel disabled`，但不会因此关闭视觉检测、菜单和 UART。

## 9. 还需要的实机数据

当前默认阈值和 ROI 是安全起点，不是最终比赛参数。最终需要一段固定机位原始视频，至少包含：

- 钢球位于 -12 cm、中心、+12 cm。
- 钢球快速往返。
- LED 打开后的最终现场光照。
- 小车静止和小车行驶振动两种情况。

拿到视频后应统计静态误差、动态丢检率、最大连续丢帧、检测帧率及端到端控制延迟，再冻结比赛参数。
