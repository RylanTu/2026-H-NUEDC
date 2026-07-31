#ifndef __IMU_ATTITUDE_H
#define __IMU_ATTITUDE_H

#include <stdbool.h>
#include <stdint.h>

typedef struct
{
	float pitch_deg;
	float roll_deg;
	float yaw_deg;
	float roll_rate_dps;
	float pitch_rate_dps;
	float yaw_rate_dps;
} IMU_Attitude_t;

/*
 * 初始化并进行静止陀螺仪零偏标定。
 * 标定期间必须保持 MPU6050 和机械结构静止。
 */
bool IMU_AttitudeInit(void);
bool IMU_AttitudeUpdate(float dt_seconds);
const IMU_Attitude_t *IMU_AttitudeGet(void);
void IMU_AttitudeZeroYaw(void);
uint16_t IMU_AttitudeGetReadErrorCount(void);

#endif
