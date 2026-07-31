#include "mpu6050_driver.h"

#include "Delay.h"
#include "mpu6050_regs.h"
#include "mpu6050_soft_i2c.h"

#define MPU6050_ADDRESS_AD0_LOW       0x68U
#define MPU6050_ADDRESS_AD0_HIGH      0x69U
#define MPU6050_WHO_AM_I_6050         0x68U
#define MPU6050_WHO_AM_I_6500         0x70U
#define MPU6050_INIT_MAX_ATTEMPTS     5U
#define MPU6050_RETRY_DELAY_MS        200U

static uint8_t s_device_address = MPU6050_ADDRESS_AD0_LOW;
static uint8_t s_device_id = 0U;
static bool s_online = false;
static MPU6050_InitStatus_t s_init_status = MPU6050_INIT_NOT_STARTED;
static uint8_t s_init_attempt_count = 0U;

static int16_t MPU6050_CombineSigned(uint8_t high, uint8_t low)
{
	return (int16_t)(((uint16_t)high << 8U) | (uint16_t)low);
}

static bool MPU6050_ReadByte(uint8_t address, uint8_t reg, uint8_t *value)
{
	return MPU_I2C_ReadRegisters(address, reg, value, 1U);
}

static bool MPU6050_Probe(uint8_t address, bool *device_responded)
{
	uint8_t id = 0U;

	if (!MPU6050_ReadByte(address, MPU6050_REG_WHO_AM_I, &id))
	{
		return false;
	}

	*device_responded = true;
	s_device_address = address;
	s_device_id = id;

	/*
	 * 0x68：MPU6050/MPU6000 系列；
	 * 0x70：MPU6500 系列。用户当前模块实测返回 0x70。
	 * 本工程只使用两者兼容的基础六轴寄存器，不使用 DMP 专用功能。
	 */
	if ((id != MPU6050_WHO_AM_I_6050) &&
		(id != MPU6050_WHO_AM_I_6500))
	{
		return false;
	}

	return true;
}

static bool MPU6050_WriteConfig(uint8_t reg, uint8_t value)
{
	return MPU_I2C_WriteRegister(s_device_address, reg, value);
}

bool MPU6050_DriverInit(void)
{
	bool ok;
	bool device_responded;
	uint8_t attempt;

	s_online = false;
	s_device_id = 0U;
	s_device_address = MPU6050_ADDRESS_AD0_LOW;
	s_init_status = MPU6050_INIT_NOT_STARTED;
	s_init_attempt_count = 0U;

	for (attempt = 1U; attempt <= MPU6050_INIT_MAX_ATTEMPTS; ++attempt)
	{
		s_init_attempt_count = attempt;
		device_responded = false;

		/* 每次重试都重新释放并恢复一次 I2C 总线。 */
		MPU_I2C_Init();
		s_init_status = MPU6050_INIT_BUS_READY;
		Delay_ms(50U);

		if (!MPU6050_Probe(MPU6050_ADDRESS_AD0_LOW,
						   &device_responded) &&
			!MPU6050_Probe(MPU6050_ADDRESS_AD0_HIGH,
						   &device_responded))
		{
			s_init_status = device_responded ?
				MPU6050_INIT_BAD_DEVICE_ID : MPU6050_INIT_NO_ACK;
			Delay_ms(MPU6050_RETRY_DELAY_MS);
			continue;
		}

		/* 先软复位，再按 100 Hz、低噪声配置重新启动。 */
		if (!MPU6050_WriteConfig(MPU6050_REG_PWR_MGMT_1, 0x80U))
		{
			s_init_status = MPU6050_INIT_RESET_WRITE_FAILED;
			Delay_ms(MPU6050_RETRY_DELAY_MS);
			continue;
		}
		Delay_ms(200U);

		if (!MPU6050_WriteConfig(MPU6050_REG_PWR_MGMT_1, 0x01U))
		{
			s_init_status = MPU6050_INIT_WAKE_WRITE_FAILED;
			Delay_ms(MPU6050_RETRY_DELAY_MS);
			continue;
		}

		ok = MPU6050_WriteConfig(MPU6050_REG_PWR_MGMT_2, 0x00U);
		ok = MPU6050_WriteConfig(MPU6050_REG_CONFIG, 0x03U) && ok;
		ok = MPU6050_WriteConfig(MPU6050_REG_SMPLRT_DIV, 0x09U) && ok;
		ok = MPU6050_WriteConfig(MPU6050_REG_GYRO_CONFIG, 0x08U) && ok;
		ok = MPU6050_WriteConfig(MPU6050_REG_ACCEL_CONFIG, 0x00U) && ok;
		if (!ok)
		{
			s_init_status = MPU6050_INIT_CONFIG_WRITE_FAILED;
			Delay_ms(MPU6050_RETRY_DELAY_MS);
			continue;
		}

		Delay_ms(50U);
		s_online = true;
		s_init_status = MPU6050_INIT_READY;
		return true;
	}

	return false;
}

bool MPU6050_ReadRaw(MPU6050_RawData_t *raw)
{
	uint8_t data[14];

	if ((!s_online) || (raw == 0))
	{
		return false;
	}

	/* 一次连续读取 14 字节，避免逐寄存器读取造成六轴数据不同步。 */
	if (!MPU_I2C_ReadRegisters(s_device_address,
							   MPU6050_REG_ACCEL_XOUT_H,
							   data,
							   (uint8_t)sizeof(data)))
	{
		return false;
	}

	raw->accel_x = MPU6050_CombineSigned(data[0], data[1]);
	raw->accel_y = MPU6050_CombineSigned(data[2], data[3]);
	raw->accel_z = MPU6050_CombineSigned(data[4], data[5]);
	raw->temperature = MPU6050_CombineSigned(data[6], data[7]);
	raw->gyro_x = MPU6050_CombineSigned(data[8], data[9]);
	raw->gyro_y = MPU6050_CombineSigned(data[10], data[11]);
	raw->gyro_z = MPU6050_CombineSigned(data[12], data[13]);

	return true;
}

bool MPU6050_IsOnline(void)
{
	return s_online;
}

uint8_t MPU6050_GetAddress(void)
{
	return s_device_address;
}

uint8_t MPU6050_GetDeviceID(void)
{
	return s_device_id;
}

MPU6050_InitStatus_t MPU6050_GetInitStatus(void)
{
	return s_init_status;
}

uint8_t MPU6050_GetInitAttemptCount(void)
{
	return s_init_attempt_count;
}
