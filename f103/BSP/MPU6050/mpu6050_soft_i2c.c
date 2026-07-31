#include "mpu6050_soft_i2c.h"

#include "Delay.h"
#include "stm32f10x_gpio.h"
#include "stm32f10x_rcc.h"

#define MPU_I2C_PORT        GPIOB
#define MPU_I2C_SCL_PIN     GPIO_Pin_9
#define MPU_I2C_SDA_PIN     GPIO_Pin_8

static void MPU_I2C_Delay(void)
{
	/*
	 * 使用原例程已经验证过的 10 us 延时。
	 * 降低软件 I2C 速度，可提高长导线、模块自带上拉和电机干扰下的可靠性。
	 */
	Delay_us(10U);
}

static void MPU_I2C_WriteSCL(uint8_t high)
{
	GPIO_WriteBit(MPU_I2C_PORT, MPU_I2C_SCL_PIN,
				  high ? Bit_SET : Bit_RESET);
	MPU_I2C_Delay();
}

static void MPU_I2C_WriteSDA(uint8_t high)
{
	GPIO_WriteBit(MPU_I2C_PORT, MPU_I2C_SDA_PIN,
				  high ? Bit_SET : Bit_RESET);
	MPU_I2C_Delay();
}

static uint8_t MPU_I2C_ReadSDA(void)
{
	return (uint8_t)GPIO_ReadInputDataBit(MPU_I2C_PORT,
										 MPU_I2C_SDA_PIN);
}

static void MPU_I2C_Start(void)
{
	MPU_I2C_WriteSDA(1U);
	MPU_I2C_WriteSCL(1U);
	MPU_I2C_WriteSDA(0U);
	MPU_I2C_WriteSCL(0U);
}

static void MPU_I2C_Stop(void)
{
	MPU_I2C_WriteSDA(0U);
	MPU_I2C_WriteSCL(1U);
	MPU_I2C_WriteSDA(1U);
}

static bool MPU_I2C_WriteByte(uint8_t value)
{
	uint8_t bit;
	bool acknowledged;

	for (bit = 0U; bit < 8U; ++bit)
	{
		MPU_I2C_WriteSDA((uint8_t)((value & 0x80U) != 0U));
		MPU_I2C_WriteSCL(1U);
		MPU_I2C_WriteSCL(0U);
		value <<= 1U;
	}

	/* 释放 SDA，由从机在第 9 个时钟拉低表示 ACK。 */
	MPU_I2C_WriteSDA(1U);
	MPU_I2C_WriteSCL(1U);
	acknowledged = (MPU_I2C_ReadSDA() == 0U);
	MPU_I2C_WriteSCL(0U);

	return acknowledged;
}

static uint8_t MPU_I2C_ReadByte(bool send_ack)
{
	uint8_t bit;
	uint8_t value = 0U;

	MPU_I2C_WriteSDA(1U);
	for (bit = 0U; bit < 8U; ++bit)
	{
		value <<= 1U;
		MPU_I2C_WriteSCL(1U);
		if (MPU_I2C_ReadSDA() != 0U)
		{
			value |= 0x01U;
		}
		MPU_I2C_WriteSCL(0U);
	}

	/* ACK=0 表示还要继续读；最后一个字节发送 NACK=1。 */
	MPU_I2C_WriteSDA(send_ack ? 0U : 1U);
	MPU_I2C_WriteSCL(1U);
	MPU_I2C_WriteSCL(0U);
	MPU_I2C_WriteSDA(1U);

	return value;
}

void MPU_I2C_Init(void)
{
	GPIO_InitTypeDef gpio;

	RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOB, ENABLE);

	gpio.GPIO_Pin = MPU_I2C_SCL_PIN | MPU_I2C_SDA_PIN;
	gpio.GPIO_Speed = GPIO_Speed_50MHz;
	gpio.GPIO_Mode = GPIO_Mode_Out_OD;
	GPIO_Init(MPU_I2C_PORT, &gpio);

	MPU_I2C_WriteSDA(1U);
	MPU_I2C_WriteSCL(1U);
	MPU_I2C_RecoverBus();
}

void MPU_I2C_RecoverBus(void)
{
	uint8_t pulse;

	/* 若从机在复位过程中卡住 SDA，补 9 个时钟后产生 STOP。 */
	MPU_I2C_WriteSDA(1U);
	for (pulse = 0U; pulse < 9U; ++pulse)
	{
		if (MPU_I2C_ReadSDA() != 0U)
		{
			break;
		}
		MPU_I2C_WriteSCL(0U);
		MPU_I2C_WriteSCL(1U);
	}
	MPU_I2C_Stop();
}

bool MPU_I2C_WriteRegister(uint8_t device_address_7bit,
						   uint8_t register_address,
						   uint8_t data)
{
	bool ok;

	MPU_I2C_Start();
	ok = MPU_I2C_WriteByte((uint8_t)(device_address_7bit << 1U));
	ok = MPU_I2C_WriteByte(register_address) && ok;
	ok = MPU_I2C_WriteByte(data) && ok;
	MPU_I2C_Stop();

	return ok;
}

bool MPU_I2C_ReadRegisters(uint8_t device_address_7bit,
						  uint8_t start_register,
						  uint8_t *data,
						  uint8_t length)
{
	uint8_t index;
	bool ok;

	if ((data == 0) || (length == 0U))
	{
		return false;
	}

	MPU_I2C_Start();
	ok = MPU_I2C_WriteByte((uint8_t)(device_address_7bit << 1U));
	ok = MPU_I2C_WriteByte(start_register) && ok;
	if (!ok)
	{
		MPU_I2C_Stop();
		return false;
	}

	MPU_I2C_Start();
	if (!MPU_I2C_WriteByte((uint8_t)((device_address_7bit << 1U) | 0x01U)))
	{
		MPU_I2C_Stop();
		return false;
	}

	for (index = 0U; index < length; ++index)
	{
		data[index] = MPU_I2C_ReadByte(index < (uint8_t)(length - 1U));
	}
	MPU_I2C_Stop();

	return true;
}
