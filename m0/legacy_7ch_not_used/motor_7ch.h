#ifndef MOTOR_H
#define MOTOR_H

#define PI 3.14f

#define MOTOR_BIANMAQI 364
#define MOTOR_WHEEL_D 65

#define DC_MOTOR_AIN1_PIN       (B17)
#define DC_MOTOR_AIN2_PIN       (B19)
#define DC_MOTOR_BIN1_PIN       (A16)
#define DC_MOTOR_BIN2_PIN       (B24)

#define MOTOR1_PWM_CH           PWM_TIM_G0_CH0_A12
#define MOTOR2_PWM_CH           PWM_TIM_G0_CH1_A13

#define MOTOR_PWM_FREQ          10000
#define MOTOR_PWM_DUTY_MAX      10000

#define ENCODER_1A_PIN          (A25)
#define ENCODER_1B_PIN          (A14)
#define ENCODER_2A_PIN          (A26)
#define ENCODER_2B_PIN          (A27)

#define MOTOR_PID_PIT           PIT_TIM_G6
#define MOTOR_PID_PERIOD_MS     10

/*===========================================================================
 * 循迹速度等级宏定义 (单位: mm/s)
 * 速度计算: speed = encoder_count / 364 * PI * 65 * 100
 * 建议范围: 30~500 mm/s
 *===========================================================================*/
#define TRACK_SPEED_SHARP_TURN     300     /* 急转弯内侧轮(最慢)，大幅偏离时 */
#define TRACK_SPEED_SLOW_TURN      40      /* 缓转弯内侧轮，小幅偏离时 */
#define TRACK_SPEED_BASE           60      /* 直行基准速度，居中时使用 */
#define TRACK_SPEED_MED_TURN       80      /* 缓转弯外侧轮，小幅偏离时加快 */
#define TRACK_SPEED_FAST_TURN      120     /* 急转弯外侧轮(最快)，大幅偏离时加快 */

/* 初始目标速度 (上电后PID起点，单位: mm/s) */
#define TRACK_SPEED_INIT           50

/* PID 控制参数 */
#define PID_KP                     0.5f    /* 比例系数 */
#define PID_KI                     0.4f    /* 积分系数 */

/*===========================================================================
 * 直角转弯参数宏定义 (单位: PID周期, 10ms/周期)
 *===========================================================================*/

/* 直角转弯检测阈值 */
#define CORNER_DETECT_CONFIRM_TICKS     2   /* 检测确认周期数 */
#define CORNER_BLACK_COUNT_THRESHOLD    3   /* 触发转弯的最少黑线传感器数 */

/* 直角转弯各阶段时长 */
#define CORNER_ADVANCE_TICKS           110  /* 推进阶段: 直行越过弯道入口 */
#define CORNER_TURN_MIN_TICKS           55  /* 转弯阶段: 最短持续时间 */
#define CORNER_TURN_FALLBACK_TICKS      70  /* 转弯阶段: 回退触发时长 */
#define CORNER_TURN_TIMEOUT_TICKS      150  /* 转弯阶段: 超时保护 */
#define CORNER_REACQUIRE_TICKS          3   /* 重新捕获: 中心线确认周期 */
#define CORNER_EXIT_TICKS               8   /* 退出阶段: 稳定直行周期 */
#define CORNER_LOCKOUT_TICKS           30   /* 锁定周期: 防止重复触发 */

/* 直角转弯速度 (单位: mm/s) */
#define CORNER_SPEED_ADVANCE        TRACK_SPEED_BASE        /* 推进阶段速度 */
#define CORNER_SPEED_TURN           TRACK_SPEED_SLOW_TURN   /* 转弯阶段速度 */

/*===========================================================================
 * 直角转弯电机方向配置
 * 左转: 左电机正转 + 右电机反转 = 原地左转(逆时针)
 * 右转: 左电机反转 + 右电机正转 = 原地右转(顺时针)
 * 若实际转向与预期相反，交换对应宏的值(1<->2)即可
 *===========================================================================*/
#define CORNER_TURN_LEFT_M1_DIR         1   /* 左转: 左电机 1=正转 2=反转 */
#define CORNER_TURN_LEFT_M2_DIR         2   /* 左转: 右电机 1=正转 2=反转 */
#define CORNER_TURN_RIGHT_M1_DIR        2   /* 右转: 左电机 1=正转 2=反转 */
#define CORNER_TURN_RIGHT_M2_DIR        1   /* 右转: 右电机 1=正转 2=反转 */

#include "zf_common_headfile.h"
#include "huidu.h"

void motor_init(uint8_t motor_id);
void motor_set_duty(uint8_t motor_id, uint32_t duty);
void motor_set_direction(uint8_t motor_id, uint8_t direction);
void key_encoder_init(void);
void motor_pid_timer_init(void);

#endif

