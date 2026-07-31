#ifndef __MPU6050_SOFT_I2C_H
#define __MPU6050_SOFT_I2C_H

#include <stdbool.h>
#include <stdint.h>

/*
 * MPU6050 专用软件 I2C：
 *   PB9 -> SCL
 *   PB8 -> SDA
 */
void MPU_I2C_Init(void);
void MPU_I2C_RecoverBus(void);

bool MPU_I2C_WriteRegister(uint8_t device_address_7bit,
						   uint8_t register_address,
						   uint8_t data);
bool MPU_I2C_ReadRegisters(uint8_t device_address_7bit,
						  uint8_t start_register,
						  uint8_t *data,
						  uint8_t length);

#endif
