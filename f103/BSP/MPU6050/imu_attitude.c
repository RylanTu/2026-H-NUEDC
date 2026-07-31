#include "imu_attitude.h"

#include <math.h>

#include "Delay.h"
#include "mpu6050_driver.h"

#define IMU_CALIBRATION_SAMPLES        400U
#define IMU_GYRO_LSB_PER_DPS           65.5f
#define IMU_COMPLEMENTARY_ALPHA        0.98f
#define IMU_RAD_TO_DEG                 57.2957795f

static IMU_Attitude_t s_attitude;
static float s_gyro_bias_x = 0.0f;
static uint16_t s_read_error_count = 0U;
static bool s_initialized = false;

static float IMU_AccelRollDeg(const MPU6050_RawData_t *raw)
{
	return atan2f((float)raw->accel_y,
				  (float)raw->accel_z) * IMU_RAD_TO_DEG;
}

bool IMU_AttitudeInit(void)
{
	MPU6050_RawData_t raw;
	int32_t sum_x = 0;
	uint16_t sample;

	s_initialized = false;
	s_read_error_count = 0U;
	if (!MPU6050_DriverInit())
	{
		return false;
	}

	for (sample = 0U; sample < IMU_CALIBRATION_SAMPLES; ++sample)
	{
		if (!MPU6050_ReadRaw(&raw))
		{
			++s_read_error_count;
			return false;
		}
		sum_x += raw.gyro_x;
		Delay_ms(2U);
	}

	s_gyro_bias_x = (float)sum_x / (float)IMU_CALIBRATION_SAMPLES;

	if (!MPU6050_ReadRaw(&raw))
	{
		return false;
	}

	s_attitude.roll_deg = IMU_AccelRollDeg(&raw);
	s_attitude.pitch_deg = 0.0f;
	s_attitude.yaw_deg = 0.0f;
	s_attitude.roll_rate_dps = 0.0f;
	s_attitude.pitch_rate_dps = 0.0f;
	s_attitude.yaw_rate_dps = 0.0f;
	s_initialized = true;
	return true;
}

bool IMU_AttitudeUpdate(float dt_seconds)
{
	MPU6050_RawData_t raw;
	float gyro_x_dps;
	float accel_roll;

	if ((!s_initialized) || (dt_seconds <= 0.0f))
	{
		return false;
	}

	/* 防止暂停调试后用一个异常大的 dt 积分。 */
	if (dt_seconds > 0.1f)
	{
		dt_seconds = 0.1f;
	}

	if (!MPU6050_ReadRaw(&raw))
	{
		++s_read_error_count;
		return false;
	}

	gyro_x_dps = ((float)raw.gyro_x - s_gyro_bias_x) /
				 IMU_GYRO_LSB_PER_DPS;
	s_attitude.roll_rate_dps = gyro_x_dps;
	s_attitude.pitch_rate_dps = 0.0f;
	s_attitude.yaw_rate_dps = 0.0f;

	accel_roll = IMU_AccelRollDeg(&raw);

	s_attitude.roll_deg =
		IMU_COMPLEMENTARY_ALPHA *
			(s_attitude.roll_deg + gyro_x_dps * dt_seconds) +
		(1.0f - IMU_COMPLEMENTARY_ALPHA) * accel_roll;

	s_attitude.pitch_deg = 0.0f;
	s_attitude.yaw_deg = 0.0f;

	/*
	 * MPU6050 没有磁力计，Yaw 只能由 Z 轴角速度积分，会缓慢漂移。
	 * Pitch/Roll 有重力方向修正，静止时更稳定。
	 */
	/* Pitch and Yaw are intentionally not computed in the R-only build. */

	return true;
}

const IMU_Attitude_t *IMU_AttitudeGet(void)
{
	return &s_attitude;
}

void IMU_AttitudeZeroYaw(void)
{
	s_attitude.yaw_deg = 0.0f;
}

uint16_t IMU_AttitudeGetReadErrorCount(void)
{
	return s_read_error_count;
}
