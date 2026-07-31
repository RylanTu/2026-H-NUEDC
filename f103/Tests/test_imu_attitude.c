#include <math.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>

#include "mpu6050_driver.h"
#include "imu_attitude.h"

static MPU6050_RawData_t s_raw;

#define CHECK(x) do { if (!(x)) { \
	fprintf(stderr, "line %d failed: %s\n", __LINE__, #x); exit(1); \
} } while (0)

bool MPU6050_DriverInit(void)
{
	return true;
}

bool MPU6050_ReadRaw(MPU6050_RawData_t *raw)
{
	*raw = s_raw;
	return true;
}

void Delay_ms(uint32_t delay_ms)
{
	(void)delay_ms;
}

int main(void)
{
	const IMU_Attitude_t *attitude;

	/* 水平静止：Z 轴约为 1 g，三个陀螺仪轴为 0。 */
	s_raw.accel_z = 16384;
	CHECK(IMU_AttitudeInit());
	attitude = IMU_AttitudeGet();
	CHECK(fabsf(attitude->pitch_deg) < 0.01f);
	CHECK(fabsf(attitude->roll_deg) < 0.01f);

	/* ±500 dps 配置下 655 LSB 约等于 10 dps，积分 0.1 s 约 1 度。 */
	s_raw.gyro_z = 655;
	CHECK(IMU_AttitudeUpdate(0.1f));
	CHECK(fabsf(IMU_AttitudeGet()->yaw_deg - 1.0f) < 0.05f);

	IMU_AttitudeZeroYaw();
	CHECK(fabsf(IMU_AttitudeGet()->yaw_deg) < 0.001f);
	puts("MPU6050 attitude tests passed");
	return 0;
}
