#ifndef H2026_CONFIG_H
#define H2026_CONFIG_H

#include "zf_common_headfile.h"

/*
 * 2026 H题第二至第六项底盘统一配置文件。
 *
 * 第二题：12路灰度位置外环 + IMU660RA角速度内环，顺时针循迹一圈。
 * 第三题：当前只保留OLED菜单入口，不执行任何机构动作。
 * 第四题：12路灰度顺时针循迹，通过B点后再前进一小段并软停车。
 * 第五/六题：较低速度顺时针循迹一圈，通过A后可调距离并软停车。
 *
 * 调车时优先修改本文件中的宏，不要直接修改各模块 .c 文件。
 * 所有时间参数均以毫秒或10 ms控制周期为单位，宏注释中会明确说明。
 */

/*============================== 运行模式 ==============================*/
#define H2026_MODE_COMPETITION_MENU      0U  /* 正常模式：OLED选择第二至第六题 */
#define H2026_MODE_HUIDU12_DEBUG         1U  /* 灰度调试：电机保持停止，OLED显示12路状态 */

#ifndef H2026_APP_MODE
#define H2026_APP_MODE                   H2026_MODE_COMPETITION_MENU
#endif

/*============================== 调度周期 ==============================*/
#define H2026_CONTROL_PIT                PIT_TIM_G6
#define H2026_CONTROL_PERIOD_MS          10U
#define H2026_UI_REFRESH_TICKS            5U  /* 5×10 ms=50 ms请求刷新一次OLED */

/*============================== 按键配置 ==============================*/
/*
 * 四个独立按键均为“一端接GPIO、另一端接GND”：
 * K1=PB1，K2=PB10，K3=PB11，K4=PB14。
 * GPIO使用内部上拉，松开为高电平、按下为低电平。
 *
 * 菜单功能分配：
 * K1：选择上一项；K2：选择下一项；
 * K3：启动当前任务；K4：立即停车并复位到等待状态。
 */
#define H2026_KEY1_PIN                   (B1)
#define H2026_KEY2_PIN                   (B10)
#define H2026_KEY3_PIN                   (B11)
#define H2026_KEY4_PIN                   (B14)
#define H2026_KEY_ACTIVE_LEVEL           0U
#define H2026_KEY_DEBOUNCE_TICKS         3U   /* 30 ms消抖 */

/*============================ 蜂鸣器配置 ==============================*/
/*
 * 扩展板原理图：蜂鸣器控制端接PA7，低电平有效。
 * 每次任务启动、正常停车、故障停车或K4停车时鸣响一次。
 * 鸣响采用10 ms非阻塞计时，不影响实时控制和OLED刷新。
 */
#define H2026_BUZZER_PIN                 (A7)
#define H2026_BUZZER_ACTIVE_LEVEL        0U
#define H2026_BUZZER_BEEP_TIME_MS        150U

/*============================== OLED配置 ==============================*/
#define H2026_OLED_FLIP                  0U   /* 屏幕倒置时改成1U */

/*============================= TB6612电机 =============================*/
/* motor 1=左轮，motor 2=右轮。 */
/*
 * VOFA wiring used on this car: UART2 PA23/PA24.
 * PA23/PA24 are free in this chassis project.
 */
#define H2026_VOFA_UART_INDEX            UART_2
#define H2026_VOFA_UART_REGS             UART2
#define H2026_VOFA_UART_IRQ              UART2_INT_IRQn
#define H2026_VOFA_UART_TX_PIN           UART2_TX_A23
#define H2026_VOFA_UART_RX_PIN           UART2_RX_A24
#define H2026_VOFA_BAUDRATE              115200U
#define H2026_VOFA_SEND_PERIOD_MS        50U

/* M0 UART3 B2/B3 <-> F103 USART3 PB11/PB10, 115200 8N1. */
#define H2026_BALANCE_UART_INDEX          UART_3
#define H2026_BALANCE_UART_IRQ            UART3_INT_IRQn
#define H2026_BALANCE_UART_TX_PIN          UART3_TX_B2
#define H2026_BALANCE_UART_RX_PIN          UART3_RX_B3
#define H2026_BALANCE_UART_BAUDRATE        115200U
#define H2026_BALANCE_SEND_PERIOD_MS       20U

#define H2026_MOTOR_LEFT_ID              1U
#define H2026_MOTOR_RIGHT_ID             2U

#define H2026_MOTOR_AIN1_PIN             (B17)
#define H2026_MOTOR_AIN2_PIN             (B19)
#define H2026_MOTOR_BIN1_PIN             (A16)
#define H2026_MOTOR_BIN2_PIN             (B24)
#define H2026_MOTOR1_PWM_CH              PWM_TIM_G0_CH0_A12
#define H2026_MOTOR2_PWM_CH              PWM_TIM_G0_CH1_A13

#define H2026_MOTOR_PWM_FREQ             10000U
#define H2026_MOTOR_PWM_DUTY_MAX         10000

/*
 * 编码器仍采用“一根A相计数”的方案：
 * PA26=左轮编码器A相，PA25=右轮编码器A相。
 */
#define H2026_LEFT_ENCODER_A_PIN         (A26)
#define H2026_RIGHT_ENCODER_A_PIN        (A25)
#define H2026_ENCODER_PULSES_PER_REV     364U
#define H2026_WHEEL_DIAMETER_MM          65.0f

/* 左右轮增量式PI。现阶段先沿用已经验证过的参数。 */
#define H2026_MOTOR_SPEED_KP             0.5f
#define H2026_MOTOR_SPEED_KI             0.4f

/*============================ 12路灰度引脚 ============================*/
/*
 * 从车头看，S1到S12必须按“从左到右”排列。
 * 当前模块逻辑：检测到黑线时数字输出为1；若实测相反，只改BLACK_LEVEL。
 */
#define H2026_HUIDU12_SENSOR_COUNT       12U
#define H2026_HUIDU12_S1_PIN             (B5)
#define H2026_HUIDU12_S2_PIN             (B15)
#define H2026_HUIDU12_S3_PIN             (A10)
#define H2026_HUIDU12_S4_PIN             (B16)
#define H2026_HUIDU12_S5_PIN             (A11)
#define H2026_HUIDU12_S6_PIN             (B12)
#define H2026_HUIDU12_S7_PIN             (B13)
#define H2026_HUIDU12_S8_PIN             (B25)
#define H2026_HUIDU12_S9_PIN             (B18)
#define H2026_HUIDU12_S10_PIN            (B21)
#define H2026_HUIDU12_S11_PIN            (B22)
#define H2026_HUIDU12_S12_PIN            (A30)
#define H2026_HUIDU12_BLACK_LEVEL        1U

/*
 * 正常1.8 cm轨迹只会覆盖少量探头。
 * 黑色探头过多时由任务层优先判断为A点横向启停线。
 */
#define H2026_HUIDU12_MAX_TRACK_BLACK    8U

/*============================ 12路循迹参数 ============================*/
/* 速度单位均为mm/s。 */
#define H2026_TRACK_BASE_SPEED           350.0f
#define H2026_TRACK_MIN_WHEEL_SPEED       40.0f
#define H2026_TRACK_MAX_WHEEL_SPEED      520.0f
#define H2026_TRACK_CURVE_MIN_BASE       250.0f
#define H2026_TRACK_CURVE_SLOW_GAIN        0.06f
/*
 * 第四至第六题低于第二题基础速度运行时，弯道公共速度最低保留
 * 指令速度的75%；第二题仍固定使用CURVE_MIN_BASE，不受此宏影响。
 */
#define H2026_TRACK_LOW_SPEED_CURVE_RATIO   0.75f

/* 灰度位置外环使用PI计算差速；左右轮自身仍使用独立速度PI。 */
#define H2026_LINE_KP                      0.19f
#define H2026_LINE_KI                      0.003f
#define H2026_LINE_KD                      0.0028f
#define H2026_LINE_INTEGRAL_LIMIT         60.0f
#define H2026_LINE_FILTER_ALPHA            0.50f
#define H2026_LINE_D_FILTER_ALPHA          0.25f
#define H2026_LINE_D_OUTPUT_LIMIT          20.0f
#define H2026_LINE_MAX_CORRECTION         160.0f
/*
 * 修正量变化速度限制的预留参数。
 * 当前line_follow.c没有启用变化速度限制，修改下面三项不会改变车辆动作。
 * 保留定义仅便于以后重新加入限速器时调试，当前循迹不要调整它们。
 */
#define H2026_LINE_CORRECTION_BUILD_STEP      18.0f
#define H2026_LINE_CORRECTION_RELEASE_STEP    12.0f
#define H2026_LINE_CORRECTION_REVERSE_STEP     8.0f
/*
 * 若车偏左时反而继续向左转，只需把1.0f与-1.0f互换，
 * 不要交换12路灰度顺序，也不要交换电机PWM引脚。
 */
#define H2026_LINE_STEERING_SIGN          -1.0f

/* 丢线时先按最后一次偏差方向向前搜线，超时后刹车。 */
#define H2026_LINE_LOST_SEARCH_TICKS     400U
#define H2026_LINE_LOST_INNER_SPEED       40.0f
#define H2026_LINE_LOST_OUTER_SPEED      165.0f

/*========================= IMU660RA方向控制参数 =======================*/
/*
 * 第二题使用“灰度位置外环 + Z轴角速度内环”：
 *
 * 1. 灰度PI先给出原始差速修正量；
 * 2. 原始修正量换算成期望右转角速度；
 * 3. IMU测量实际右转角速度；
 * 4. 角速度P环补偿转向建立不足，并在出弯时抑制残余旋转。
 *
 * IMU辅助第二、四、五、六题循迹，第四题还用右转角速度确认B点。
 */
#define H2026_IMU_YAW_CONTROL_ENABLE          1U

/*
 * 当前安装方向：IMU的X轴与小车前进方向相反。
 * 照片中模块保持水平，相当于绕Z轴旋转180°，因此：
 *   车体X = -传感器X，车体Y = -传感器Y，车体Z = +传感器Z。
 *
 * 当前方向控制只使用Z轴；仍保留X/Y宏，便于以后加入姿态功能。
 */
#define H2026_IMU_MOUNT_X_SIGN              (-1.0f)
#define H2026_IMU_MOUNT_Y_SIGN              (-1.0f)
#define H2026_IMU_MOUNT_Z_SIGN              ( 1.0f)

/*
 * 已知安装下左转时车体Z轴角速度为正，而line_follow.c中的正修正量
 * 表示右转，所以乘-1后统一为“右转角速度为正”。
 *
 * 架空车辆手动右转时，OLED的G值应为正；若实测为负，只改成+1.0f。
 */
#define H2026_IMU_RIGHT_TURN_SIGN            (-1.0f)

/* 上电保持小车静止完成零偏标定：500 ms等待 + 100次×5 ms采样。 */
#define H2026_IMU_CALIBRATE_SETTLE_MS        500U
#define H2026_IMU_CALIBRATE_SAMPLES          100U
#define H2026_IMU_CALIBRATE_INTERVAL_MS        5U

/*
 * Z轴角速度一阶低通系数。数值越大响应越快、噪声越明显。
 * 当前循迹周期10 ms，建议调节范围0.25~0.60。
 */
#define H2026_IMU_RATE_FILTER_ALPHA            0.35f

/*
 * 灰度修正量(mm/s)到目标角速度(deg/s)的换算增益。
 * 初值0.45约等于轮距250 mm时的差速运动学换算结果。
 */
#define H2026_IMU_RATE_REF_GAIN                0.45f

/*
 * 角速度P环：
 * - 入弯实际角速度不足时产生同向附加修正；
 * - 出弯目标角速度归零时产生反向阻尼修正。
 *
 * 初次试车只逐步调整RATE_KP，建议每次变化0.10。
 */
#define H2026_IMU_RATE_KP                       0.80f
#define H2026_IMU_RATE_ERROR_DEADBAND_DPS       1.50f
#define H2026_IMU_CORRECTION_LIMIT              50.0f

/*
 * 灰度原始修正最大160 mm/s；加入IMU后最终修正允许达到205 mm/s，
 * 使弯道实际角速度不足时外轮还能继续增速。当前最小轮速40 mm/s。
 */
#define H2026_IMU_FINAL_CORRECTION_LIMIT       205.0f

/*============================= 第二题参数 =============================*/
/*
 * 启动时仍用“连续6路黑色”判断车辆是否已经离开起点A线。
 * 该条件只负责起点释放，不再用于回到A点后的终点停车。
 */
#define H2026_START_LINE_MIN_RUN           6U
#define H2026_START_LINE_RELEASE_TICKS     5U

/*
 * 回到A点的终点判断：
 * 1. 任务计时必须先超过17 s；
 * 2. 12路中只要有3路或更多检测到黑色，就立即判断为终点线；
 * 3. 使用黑色探头“总数”，不要求三个探头彼此连续。
 *
 * 17 s之前完全不执行终点停车判断，避免普通轨迹误触发。
 */
#define H2026_FINISH_ARM_TIME_MS        17800U
#define H2026_FINISH_LINE_MIN_BLACK         3U
#define H2026_FINISH_LINE_CONFIRM_TICKS     3U

/*
 * 检测到终点线后继续前进的控制周期数。
 * 默认立即短刹；若车辆指定测试点停在线前方，可逐步增加该值。
 */
#define H2026_FINISH_OVERRUN_TICKS         0U

/* 只作冲出场地保护，不代替第二题20 s评分要求。 */
#define H2026_TASK2_SAFETY_TIMEOUT_MS   30000U

/*============================= 第四题参数 =============================*/
/*
 * 第四题状态流程：
 * 1. 从A点软起动，始终使用12路灰度+IMU顺时针循迹；
 * 2. 平均编码器距离到达1500 mm后，等待IMU连续检测到右转；
 * 3. 右转确认后锁存A到B用时，判定小车已经通过B位置；
 * 4. 保持巡航速度继续循迹一段可调时间；
 * 5. 再进入500 ms软停车斜坡，最后短刹。
 *
 * AB时间必须不大于8 s，因此8 s仍未确认B点就故障停车。
 * 如果IMU初始化失败，程序自动退化为“编码器距离连续确认”。
 */
#define H2026_TASK4_CRUISE_SPEED_MM_S       241.0f
#define H2026_TASK4_SOFT_START_TIME_MS      1000U

/* A到B理论直线距离；实车应依据轮径和编码器误差小幅标定。 */
#define H2026_TASK4_B_DISTANCE_MM          1500.0f

/*
 * 程序中的IMU角速度已经统一为“右转为正”。
 * 编码器到达B距离后，连续3个控制周期大于8 deg/s才确认通过B，
 * 可避免距离误差造成尚未真正进入B点右弯就提前停车。
 */
#define H2026_TASK4_B_YAW_RATE_MIN_DPS        8.0f
#define H2026_TASK4_B_CONFIRM_TICKS             3U

/*
 * 确认通过B后，先保持巡航速度继续循迹500 ms，再开始软停车。
 * 想让小车进入B点弯道后多行驶一段，只修改下面这个时间。
 * 例如：800U约比500U多行驶241×0.3≈72 mm。
 */
#define H2026_TASK4_AFTER_B_RUN_TIME_MS       800U

/*
 * 软停车阶段从“开始减速的位置”重新计算距离。
 * 软停车时间和距离任一先达到设定值都会短刹，距离条件作为惯性
 * 和参数异常保护，不会把B后匀速行驶的距离计算在内。
 */
#define H2026_TASK4_SOFT_STOP_TIME_MS         500U
#define H2026_TASK4_SOFT_STOP_DISTANCE_MM      60.0f

#define H2026_TASK4_B_PASS_TIMEOUT_MS        8000U
#define H2026_TASK4_SAFETY_MARGIN_MS         1000U
#define H2026_TASK4_SAFETY_TIMEOUT_MS        \
    (H2026_TASK4_B_PASS_TIMEOUT_MS +         \
     H2026_TASK4_AFTER_B_RUN_TIME_MS +       \
     H2026_TASK4_SOFT_STOP_TIME_MS +         \
     H2026_TASK4_SAFETY_MARGIN_MS)

/*=========================== 第五/六题参数 ===========================*/
/*
 * 第五、六问底盘路线相同，均从A点顺时针循迹一圈并通过A位置。
 * 两题分别保留速度和A后停车距离宏，后续可以独立调车。
 *
 * 赛道理论周长约6142 mm。240 mm/s比第二题明显更慢，结合弯道
 * 降速和软起动，预计通过A用时约26~28 s，仍满足30 s要求。
 */
#define H2026_TASK5_CRUISE_SPEED_MM_S        240.0f
#define H2026_TASK6_CRUISE_SPEED_MM_S        240.0f
#define H2026_TASK56_SOFT_START_TIME_MS      1000U

/*
 * 编码器达到5500 mm后才允许识别终点A横线，防止起点重复触发，
 * 并减少DA半圆弯道上探头覆盖变宽造成的误判。
 * A横线要求至少连续4路黑色并连续确认3个10 ms周期。
 */
#define H2026_TASK56_FINISH_ARM_DISTANCE_MM  5500.0f
#define H2026_TASK56_A_LINE_MIN_BLACK_RUN       4U
#define H2026_TASK56_A_LINE_CONFIRM_TICKS       3U

/*
 * 确认驶过A线后，继续按巡航速度循迹指定距离，再进入软停车。
 * 单位为mm；想改变最终停车位置，只调整对应题目的这一项。
 */
#define H2026_TASK5_AFTER_A_RUN_DISTANCE_MM    80.0f
#define H2026_TASK6_AFTER_A_RUN_DISTANCE_MM    80.0f

/*
 * 从开始减速的位置重新计时、计距。时间和距离任一先达到设定值
 * 都会短刹，避免低速尾段拖行或编码器异常导致不能停车。
 */
#define H2026_TASK56_SOFT_STOP_TIME_MS         500U
#define H2026_TASK56_SOFT_STOP_DISTANCE_MM      60.0f

/* 30 s前必须确认通过A；后续只留给A后前移和软停车。 */
#define H2026_TASK56_A_PASS_TIMEOUT_MS       30000U
#define H2026_TASK56_SAFETY_TIMEOUT_MS       33000U

#endif
