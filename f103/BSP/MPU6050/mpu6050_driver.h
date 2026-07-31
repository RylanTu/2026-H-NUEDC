#ifndef __MPU6050_DRIVER_H
#define __MPU6050_DRIVER_H

#include <stdbool.h>
#include <stdint.h>

typedef struct
{
	int16_t accel_x;
	int16_t accel_y;
	int16_t accel_z;
	int16_t temperature;
	int16_t gyro_x;
	int16_t gyro_y;
	int16_t gyro_z;
} MPU6050_RawData_t;

typedef enum
{
	MPU6050_INIT_NOT_STARTED = 0,
	MPU6050_INIT_BUS_READY,
	MPU6050_INIT_NO_ACK,
	MPU6050_INIT_BAD_DEVICE_ID,
	MPU6050_INIT_RESET_WRITE_FAILED,
	MPU6050_INIT_WAKE_WRITE_FAILED,
	MPU6050_INIT_CONFIG_WRITE_FAILED,
	MPU6050_INIT_READY
} MPU6050_InitStatus_t;

bool MPU6050_DriverInit(void);
bool MPU6050_ReadRaw(MPU6050_RawData_t *raw);
bool MPU6050_IsOnline(void);
uint8_t MPU6050_GetAddress(void);
uint8_t MPU6050_GetDeviceID(void);
MPU6050_InitStatus_t MPU6050_GetInitStatus(void);
uint8_t MPU6050_GetInitAttemptCount(void);

#endif
