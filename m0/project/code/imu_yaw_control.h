#ifndef IMU_YAW_CONTROL_H
#define IMU_YAW_CONTROL_H

#include "zf_common_headfile.h"

/*
 * IMU660RA轻量级Z轴角速度控制模块。
 *
 * 本模块不运行欧拉角/四元数姿态解算，也不创建额外定时器：
 * - 初始化阶段完成陀螺仪零偏标定；
 * - 由H题现有10 ms控制任务读取一次Z轴角速度；
 * - 将灰度差速修正转换为目标角速度并执行P反馈。
 */

typedef enum {
    IMU_YAW_STATUS_DISABLED = 0,
    IMU_YAW_STATUS_READY,
    IMU_YAW_STATUS_ERROR
} imu_yaw_status_t;

extern volatile float imu_yaw_rate_dps;
extern volatile float imu_yaw_target_rate_dps;
extern volatile float imu_yaw_rate_error_dps;
extern volatile float imu_yaw_correction;
extern volatile float imu_yaw_bias_dps;

/* 返回0表示初始化成功或功能关闭；返回1表示IMU通信/自检失败。 */
uint8_t imu_yaw_control_init(void);

/* 每10 ms调用一次，只负责采样与滤波，不直接修改电机。 */
void imu_yaw_control_sample_10ms(void);

/* 清除本次转向控制输出，保留IMU零偏和实时滤波数据。 */
void imu_yaw_control_reset_output(void);

/*
 * 输入灰度PI产生的修正量，返回叠加IMU角速度反馈后的最终修正量。
 * 输入和返回值单位均为mm/s，正值统一表示右转。
 */
float imu_yaw_control_apply(float line_correction);

imu_yaw_status_t imu_yaw_control_get_status(void);
uint8_t imu_yaw_control_is_ready(void);

#endif
