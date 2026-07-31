#include "zdt_motor.h"

#include <stdint.h>

#include "zdt_config.h"
#include "zdt_uart2.h"

void ZDT_MotorInit(void)
{
	ZDT_UART2_Init();
}

bool ZDT_MotorStopNow(void)
{
	const uint8_t frame[] = {
		ZDT_MOTOR_ADDRESS, 0xFEU, 0x98U, 0x00U, ZDT_FRAME_END
	};
	return ZDT_UART2_Send(frame, (uint16_t)sizeof(frame));
}

bool ZDT_MotorEnable(bool enable)
{
	const uint8_t frame[] = {
		ZDT_MOTOR_ADDRESS, 0xF3U, 0xABU,
		enable ? 0x01U : 0x00U, 0x00U, ZDT_FRAME_END
	};
	return ZDT_UART2_Send(frame, (uint16_t)sizeof(frame));
}

bool ZDT_MotorTriggerNearestHome(void)
{
	const uint8_t frame[] = {
		ZDT_MOTOR_ADDRESS, 0x9AU, 0x00U, 0x00U, ZDT_FRAME_END
	};
	return ZDT_UART2_Send(frame, (uint16_t)sizeof(frame));
}

bool ZDT_MotorResetPositionZero(void)
{
	const uint8_t frame[] = {
		ZDT_MOTOR_ADDRESS, 0x0AU, 0x6DU, ZDT_FRAME_END
	};
	return ZDT_UART2_Send(frame, (uint16_t)sizeof(frame));
}

bool ZDT_MotorJogRPM(float signed_rpm)
{
	uint16_t speed;
	uint8_t direction;
	uint8_t frame[8];

	if (signed_rpm >= 0.0f)
	{
		direction = 0x00U;
	}
	else
	{
		direction = 0x01U;
		signed_rpm = -signed_rpm;
	}

	if (signed_rpm > (float)ZDT_JOG_MAX_RPM)
	{
		signed_rpm = (float)ZDT_JOG_MAX_RPM;
	}
	speed = (uint16_t)(signed_rpm + 0.5f);

	frame[0] = ZDT_MOTOR_ADDRESS;
	frame[1] = 0xF6U;
	frame[2] = direction;
	frame[3] = (uint8_t)(speed >> 8);
	frame[4] = (uint8_t)(speed & 0xFFU);
	frame[5] = ZDT_JOG_ACCELERATION;
	frame[6] = 0x00U;
	frame[7] = ZDT_FRAME_END;
	return ZDT_UART2_Send(frame, (uint16_t)sizeof(frame));
}
