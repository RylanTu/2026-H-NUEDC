#ifndef MOTOR_H
#define MOTOR_H

#include "zf_common_headfile.h"

/*
 * 电机与编码器底层。
 *
 * motor 1固定为左轮，motor 2固定为右轮。
 * 本模块只完成方向/PWM、A相脉冲计数、速度计算和双轮速度PI，
 * 不包含灰度判断或比赛任务状态机。
 */

extern volatile float speed_1;
extern volatile float speed_2;
extern volatile float target_speed_1;
extern volatile float target_speed_2;

void motor_init(void);
void motor_set_duty(uint8_t motor_id, uint32_t duty);
void motor_set_direction(uint8_t motor_id, uint8_t direction);
void motor_set_forward(void);
void motor_set_target_speed(float left_speed, float right_speed);
void motor_set_enabled(uint8_t enabled);
void motor_stop_all(void);

void motor_reset_distance(void);
float motor_get_average_distance_mm(void);

/* 由10 ms总控制定时器调用，不在本模块内部重复创建PIT。 */
void motor_speed_control_update(void);

#endif
