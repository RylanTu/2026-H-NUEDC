#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "mpu6050_driver.h"
#include "mpu6050_regs.h"

static uint8_t s_bus_init_count;
static uint8_t s_ack_after_attempt;
static uint8_t s_test_device_id;
static bool s_always_no_ack;

#define CHECK(x) do { if (!(x)) { \
	fprintf(stderr, "line %d failed: %s\n", __LINE__, #x); exit(1); \
} } while (0)

void MPU_I2C_Init(void)
{
	++s_bus_init_count;
}

void MPU_I2C_RecoverBus(void)
{
}

bool MPU_I2C_WriteRegister(uint8_t device_address_7bit,
						   uint8_t register_address,
						   uint8_t data)
{
	(void)register_address;
	(void)data;
	return (!s_always_no_ack &&
			s_bus_init_count >= s_ack_after_attempt &&
			device_address_7bit == 0x68U);
}

bool MPU_I2C_ReadRegisters(uint8_t device_address_7bit,
						  uint8_t start_register,
						  uint8_t *data,
						  uint8_t length)
{
	if (s_always_no_ack ||
		s_bus_init_count < s_ack_after_attempt ||
		device_address_7bit != 0x68U)
	{
		return false;
	}

	if ((start_register == MPU6050_REG_WHO_AM_I) && (length == 1U))
	{
		data[0] = s_test_device_id;
		return true;
	}

	if ((start_register == MPU6050_REG_ACCEL_XOUT_H) && (length == 14U))
	{
		memset(data, 0, length);
		return true;
	}

	return false;
}

void Delay_ms(uint32_t delay_ms)
{
	(void)delay_ms;
}

static void TestRetryThenSuccess(void)
{
	MPU6050_RawData_t raw;

	s_bus_init_count = 0U;
	s_ack_after_attempt = 3U;
	s_test_device_id = 0x68U;
	s_always_no_ack = false;
	CHECK(MPU6050_DriverInit());
	CHECK(MPU6050_GetInitStatus() == MPU6050_INIT_READY);
	CHECK(MPU6050_GetInitAttemptCount() == 3U);
	CHECK(MPU6050_GetAddress() == 0x68U);
	CHECK(MPU6050_GetDeviceID() == 0x68U);
	CHECK(MPU6050_ReadRaw(&raw));
}

static void TestMPU6500CompatibleID(void)
{
	s_bus_init_count = 0U;
	s_ack_after_attempt = 1U;
	s_test_device_id = 0x70U;
	s_always_no_ack = false;
	CHECK(MPU6050_DriverInit());
	CHECK(MPU6050_GetInitStatus() == MPU6050_INIT_READY);
	CHECK(MPU6050_GetInitAttemptCount() == 1U);
	CHECK(MPU6050_GetDeviceID() == 0x70U);
}

static void TestAllAttemptsNoAck(void)
{
	s_bus_init_count = 0U;
	s_ack_after_attempt = 1U;
	s_test_device_id = 0x68U;
	s_always_no_ack = true;
	CHECK(!MPU6050_DriverInit());
	CHECK(MPU6050_GetInitStatus() == MPU6050_INIT_NO_ACK);
	CHECK(MPU6050_GetInitAttemptCount() == 5U);
	CHECK(!MPU6050_IsOnline());
}

int main(void)
{
	TestRetryThenSuccess();
	TestMPU6500CompatibleID();
	TestAllAttemptsNoAck();
	puts("MPU6050 driver retry tests passed");
	return 0;
}
