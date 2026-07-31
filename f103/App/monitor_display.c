#include "monitor_display.h"

#include <stdint.h>

#include "OLED.h"

static void MonitorDisplay_ShowAngle(uint8_t line,
									char axis,
									float angle_deg)
{
	int32_t tenths;
	uint32_t absolute_tenths;

	/* 四舍五入到 0.1 度，显示格式示例：P:+012.3 */
	if (angle_deg >= 0.0f)
	{
		tenths = (int32_t)(angle_deg * 10.0f + 0.5f);
	}
	else
	{
		tenths = (int32_t)(angle_deg * 10.0f - 0.5f);
	}

	if (tenths > 9999)
	{
		tenths = 9999;
	}
	else if (tenths < -9999)
	{
		tenths = -9999;
	}

	absolute_tenths = (tenths < 0) ?
					  (uint32_t)(-tenths) : (uint32_t)tenths;

	OLED_ShowChar(line, 1U, axis);
	OLED_ShowChar(line, 2U, ':');
	OLED_ShowChar(line, 3U, (tenths < 0) ? '-' : '+');
	OLED_ShowNum(line, 4U, absolute_tenths / 10U, 3U);
	OLED_ShowChar(line, 7U, '.');
	OLED_ShowNum(line, 8U, absolute_tenths % 10U, 1U);
	OLED_ShowString(line, 9U, " DEG    ");
}

static char *MonitorDisplay_HomeText(ZDT_AutoHomeState_t state)
{
	switch (state)
	{
		case ZDT_HOME_STARTUP_WAIT:
			return "HOME:WAIT       ";
		case ZDT_HOME_STOP_SENT:
		case ZDT_HOME_ENABLE_SENT:
			return "HOME:START      ";
		case ZDT_HOME_RETURNING:
			return "HOME:MOVING     ";
		case ZDT_HOME_ZERO_SENT:
		case ZDT_HOME_FINAL_ENABLE_SENT:
			return "HOME:ZERO       ";
		case ZDT_HOME_READY:
			return "HOME:READY      ";
		case ZDT_HOME_FAULT:
			return "HOME:FAULT      ";
		case ZDT_HOME_IDLE:
		default:
			return "HOME:IDLE       ";
	}
}

static char *MonitorDisplay_MPUErrorText(MPU6050_InitStatus_t status)
{
	switch (status)
	{
		case MPU6050_INIT_NO_ACK:
			return "ERR:NO I2C ACK  ";
		case MPU6050_INIT_BAD_DEVICE_ID:
			return "ERR:WHOAMI ID   ";
		case MPU6050_INIT_RESET_WRITE_FAILED:
			return "ERR:RESET WRITE ";
		case MPU6050_INIT_WAKE_WRITE_FAILED:
			return "ERR:WAKE WRITE  ";
		case MPU6050_INIT_CONFIG_WRITE_FAILED:
			return "ERR:CONFIG WRITE";
		case MPU6050_INIT_NOT_STARTED:
		case MPU6050_INIT_BUS_READY:
		case MPU6050_INIT_READY:
		default:
			return "ERR:INIT UNKNOWN";
	}
}

static void MonitorDisplay_ShowSteps(uint8_t line,
									 char *label,
									 int32_t steps)
{
	uint32_t absolute_steps;

	if (steps > 99999)
	{
		steps = 99999;
	}
	else if (steps < -99999)
	{
		steps = -99999;
	}
	absolute_steps =
		(steps < 0) ? (uint32_t)(-steps) : (uint32_t)steps;
	OLED_ShowString(line, 1U, label);
	OLED_ShowChar(line, 5U, (steps < 0) ? '-' : '+');
	OLED_ShowNum(line, 6U, absolute_steps, 5U);
	OLED_ShowString(line, 11U, " STP  ");
}

void MonitorDisplay_Init(void)
{
	OLED_Init();
	OLED_Clear();
	OLED_ShowString(1U, 1U, "SYSTEM START    ");
	OLED_ShowString(2U, 1U, "MOTOR STOPPED   ");
	OLED_ShowString(3U, 1U, "IMU WAIT 5 SEC  ");
	OLED_ShowString(4U, 1U, "HOME:IDLE       ");
}

void MonitorDisplay_ShowImuWait(uint32_t remaining_ms)
{
	uint32_t remaining_seconds = (remaining_ms + 999U) / 1000U;

	OLED_ShowString(1U, 1U, "IMU SETTLE 5SEC ");
	OLED_ShowString(2U, 1U, "STEPPER STOPPED ");
	OLED_ShowString(3U, 1U, "CAL IN:00 SEC   ");
	OLED_ShowNum(3U, 8U, remaining_seconds, 2U);
	OLED_ShowString(4U, 1U, "IMU:R ONLY      ");
}

void MonitorDisplay_ShowHomeWait(ZDT_AutoHomeState_t home_state)
{
	if (home_state == ZDT_HOME_FAULT)
	{
		OLED_ShowString(1U, 1U, "STEPPER FAULT   ");
		OLED_ShowString(2U, 1U, "MPU NOT STARTED ");
		OLED_ShowString(3U, 1U, "CHECK UART/MENU ");
	}
	else
	{
		OLED_ShowString(1U, 1U, "STEPPER HOMING  ");
		OLED_ShowString(2U, 1U, "MPU INIT LATER  ");
		OLED_ShowString(3U, 1U, "WAIT HOME READY ");
	}

	OLED_ShowString(4U, 1U, MonitorDisplay_HomeText(home_state));
}

void MonitorDisplay_ShowCalibration(void)
{
	OLED_ShowString(1U, 1U, "MPU CALIBRATING ");
	OLED_ShowString(2U, 1U, "KEEP IT STILL   ");
	OLED_ShowString(3U, 1U, "PLEASE WAIT...  ");
	OLED_ShowString(4U, 1U, "IMU:R ONLY      ");
}

void MonitorDisplay_ShowRollCenter(const IMU_Attitude_t *attitude,
								   int32_t step_position)
{
	if (attitude != 0)
	{
		MonitorDisplay_ShowAngle(1U, 'R', attitude->roll_deg);
	}
	MonitorDisplay_ShowSteps(2U, "POS:", step_position);
	OLED_ShowString(3U, 1U, "TARGET:R=0.0 DEG");
	OLED_ShowString(4U, 1U, "HOME:R CONTROL  ");
}

void MonitorDisplay_Update(bool imu_online,
						   const IMU_Attitude_t *attitude,
						   ZDT_AutoHomeState_t home_state,
						   int32_t step_position,
						   int32_t start_to_center_steps)
{
	if (imu_online && (attitude != 0))
	{
		MonitorDisplay_ShowAngle(1U, 'R', attitude->roll_deg);
		MonitorDisplay_ShowSteps(2U, "POS:", step_position);
		MonitorDisplay_ShowSteps(3U, "HOM:", start_to_center_steps);
	}
	else
	{
		OLED_ShowString(1U, 1U, "MPU6050:FAULT   ");
		OLED_ShowString(2U, 1U,
						MonitorDisplay_MPUErrorText(
							MPU6050_GetInitStatus()));
		OLED_ShowString(3U, 1U, "CODE:00 ID:00   ");
		OLED_ShowHexNum(3U, 6U,
						(uint32_t)MPU6050_GetInitStatus(), 2U);
		OLED_ShowHexNum(3U, 12U,
						(uint32_t)MPU6050_GetDeviceID(), 2U);
	}

	OLED_ShowString(4U, 1U, MonitorDisplay_HomeText(home_state));
}
