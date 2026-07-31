#include <math.h>
#include <stdbool.h>
#include <stdint.h>

#include "Timebase.h"
#include "balance_app.h"
#include "imu_attitude.h"
#include "monitor_display.h"
#include "mpu6050_driver.h"
#include "serial_links.h"
#include "zdt_auto_home.h"
#include "zdt_motor.h"

#define IMU_SETTLE_DELAY_MS            5000U
#define IMU_UPDATE_PERIOD_MS             10U
#define OLED_UPDATE_PERIOD_MS           100U
#define ROLL_HOME_TOLERANCE_DEG           0.10f
#define ROLL_HOME_RATE_TOLERANCE_DPS      0.30f
#define ROLL_HOME_STABLE_TIME_MS         500U

typedef enum
{
	SYSTEM_PHASE_IMU_SETTLE = 0,
	SYSTEM_PHASE_MPU_INIT,
	SYSTEM_PHASE_ROLL_HOME,
	SYSTEM_PHASE_RUNNING,
	SYSTEM_PHASE_IMU_FAULT
} SystemPhase_t;

/* Keil Watch variables. Only the R axis is retained for motion control. */
volatile uint8_t g_mpu_online = 0U;
volatile uint8_t g_mpu_init_status = MPU6050_INIT_NOT_STARTED;
volatile uint8_t g_mpu_init_attempts = 0U;
volatile uint8_t g_mpu_device_address = 0U;
volatile uint8_t g_mpu_device_id = 0U;
volatile uint8_t g_system_phase = SYSTEM_PHASE_IMU_SETTLE;
volatile uint8_t g_home_state = ZDT_HOME_IDLE;
volatile uint8_t g_home_ready = 0U;
volatile uint16_t g_imu_read_error_count = 0U;
volatile float g_roll_deg = 0.0f;
volatile int32_t g_step_position = 0;
volatile int32_t g_start_to_center_steps = 0;
volatile int32_t g_min_position_steps = 0;
volatile int32_t g_max_position_steps = 0;
volatile uint8_t g_mechanical_limit_active = 0U;
volatile uint8_t g_motor_direction_identified = 0U;
volatile uint8_t g_startup_recovery_active = 0U;
volatile uint8_t g_vision_control_started = 0U;
volatile float g_rpm_to_roll_sign = 0.0f;

static void UpdateWatchValues(bool imu_online,
							  const IMU_Attitude_t *attitude)
{
	const BalanceAppSnapshot_t *snapshot = BalanceApp_GetSnapshot();

	g_mpu_online = imu_online ? 1U : 0U;
	g_mpu_init_status = (uint8_t)MPU6050_GetInitStatus();
	g_mpu_init_attempts = MPU6050_GetInitAttemptCount();
	g_mpu_device_address = MPU6050_GetAddress();
	g_mpu_device_id = MPU6050_GetDeviceID();
	g_imu_read_error_count = IMU_AttitudeGetReadErrorCount();
	if (imu_online && (attitude != 0))
	{
		g_roll_deg = attitude->roll_deg;
	}
	g_step_position = snapshot->step_position;
	g_start_to_center_steps = snapshot->start_to_center_steps;
	g_min_position_steps = snapshot->min_position_steps;
	g_max_position_steps = snapshot->max_position_steps;
	g_mechanical_limit_active = snapshot->mechanical_limit_active;
	g_motor_direction_identified =
		snapshot->motor_direction_identified;
	g_startup_recovery_active =
		snapshot->startup_recovery_active;
	g_vision_control_started =
		snapshot->vision_control_started;
	g_rpm_to_roll_sign = snapshot->rpm_to_roll_sign;
}

int main(void)
{
	bool imu_online;
	uint32_t now_ms;
	uint32_t phase_started_ms;
	uint32_t last_imu_ms;
	uint32_t last_oled_ms;
	uint32_t home_stable_since_ms;
	const IMU_Attitude_t *attitude;
	const BalanceAppSnapshot_t *snapshot;

	Timebase_Init();
	MonitorDisplay_Init();

	/*
	 * Power-on motion is inhibited while the IMU settles. Camera and M0
	 * UARTs may start immediately, but neither is allowed to gate R homing.
	 */
	SerialLinks_Init();
	ZDT_MotorInit();
	(void)ZDT_MotorStopNow();

	g_system_phase = SYSTEM_PHASE_IMU_SETTLE;
	now_ms = Timebase_Millis();
	phase_started_ms = now_ms;
	last_oled_ms = now_ms - OLED_UPDATE_PERIOD_MS;
	while ((uint32_t)(now_ms - phase_started_ms) <
		   IMU_SETTLE_DELAY_MS)
	{
		uint32_t elapsed_ms;
		uint32_t remaining_ms;

		now_ms = Timebase_Millis();
		elapsed_ms = (uint32_t)(now_ms - phase_started_ms);
		remaining_ms =
			(elapsed_ms < IMU_SETTLE_DELAY_MS) ?
			(IMU_SETTLE_DELAY_MS - elapsed_ms) : 0U;
		if ((uint32_t)(now_ms - last_oled_ms) >=
			OLED_UPDATE_PERIOD_MS)
		{
			last_oled_ms = now_ms;
			MonitorDisplay_ShowImuWait(remaining_ms);
		}
	}

	/*
	 * Calibration begins five seconds after power-on. The mechanism must
	 * remain still during IMU_AttitudeInit().
	 */
	g_system_phase = SYSTEM_PHASE_MPU_INIT;
	MonitorDisplay_ShowCalibration();
	imu_online = IMU_AttitudeInit();
	attitude = IMU_AttitudeGet();

	if (!imu_online)
	{
		g_system_phase = SYSTEM_PHASE_IMU_FAULT;
		g_home_state = ZDT_HOME_FAULT;
		(void)ZDT_MotorStopNow();
		while (1)
		{
			now_ms = Timebase_Millis();
			UpdateWatchValues(false, attitude);
			if ((uint32_t)(now_ms - last_oled_ms) >=
				OLED_UPDATE_PERIOD_MS)
			{
				last_oled_ms = now_ms;
				MonitorDisplay_Update(false,
									  attitude,
									  ZDT_HOME_FAULT,
									  0,
									  0);
			}
		}
	}

	/*
	 * Clear traffic accumulated during the blocking IMU calibration, then
	 * use the absolute R angle directly. Initial R is not memorized as zero.
	 */
	SerialLinks_Init();
	now_ms = Timebase_Millis();
	(void)ZDT_MotorEnable(true);
	BalanceApp_Init(now_ms, 0.0f);
	last_imu_ms = now_ms;
	last_oled_ms = now_ms - OLED_UPDATE_PERIOD_MS;
	home_stable_since_ms = 0U;
	g_system_phase = SYSTEM_PHASE_ROLL_HOME;
	g_home_state = ZDT_HOME_RETURNING;

	while (g_home_ready == 0U)
	{
		now_ms = Timebase_Millis();
		if ((uint32_t)(now_ms - last_imu_ms) >= IMU_UPDATE_PERIOD_MS)
		{
			uint32_t elapsed_ms =
				(uint32_t)(now_ms - last_imu_ms);
			last_imu_ms = now_ms;
			imu_online =
				IMU_AttitudeUpdate((float)elapsed_ms * 0.001f);
			attitude = IMU_AttitudeGet();
		}

		BalanceApp_Service(now_ms, imu_online, attitude);
		UpdateWatchValues(imu_online, attitude);
		snapshot = BalanceApp_GetSnapshot();

		/*
		 * A valid camera position takes priority over the unfinished R=0
		 * homing loop. Do not mark the current step position as the true
		 * center unless the angle-stability condition below is satisfied.
		 */
		if (snapshot->vision_control_started != 0U)
		{
			g_home_ready = 1U;
			g_home_state = ZDT_HOME_READY;
			break;
		}

		if (imu_online &&
			(fabsf(attitude->roll_deg) <=
			 ROLL_HOME_TOLERANCE_DEG) &&
			(fabsf(attitude->roll_rate_dps) <=
			 ROLL_HOME_RATE_TOLERANCE_DPS))
		{
			if (home_stable_since_ms == 0U)
			{
				home_stable_since_ms = now_ms;
			}
			else if ((uint32_t)(now_ms - home_stable_since_ms) >=
					 ROLL_HOME_STABLE_TIME_MS)
			{
				BalanceApp_MarkCentered();
				snapshot = BalanceApp_GetSnapshot();
				g_step_position = snapshot->step_position;
				g_start_to_center_steps =
					snapshot->start_to_center_steps;
				g_home_ready = 1U;
				g_home_state = ZDT_HOME_READY;
				break;
			}
		}
		else
		{
			home_stable_since_ms = 0U;
		}

		if ((uint32_t)(now_ms - last_oled_ms) >=
			OLED_UPDATE_PERIOD_MS)
		{
			last_oled_ms = now_ms;
			if (imu_online)
			{
				MonitorDisplay_ShowRollCenter(
					attitude,
					BalanceApp_GetSnapshot()->step_position);
			}
			else
			{
				MonitorDisplay_Update(false,
									  attitude,
									  ZDT_HOME_RETURNING,
									  BalanceApp_GetSnapshot()->
										step_position,
									  BalanceApp_GetSnapshot()->
										start_to_center_steps);
			}
		}
	}

	g_system_phase = SYSTEM_PHASE_RUNNING;
	last_oled_ms = now_ms - OLED_UPDATE_PERIOD_MS;
	while (1)
	{
		now_ms = Timebase_Millis();
		if ((uint32_t)(now_ms - last_imu_ms) >= IMU_UPDATE_PERIOD_MS)
		{
			uint32_t elapsed_ms =
				(uint32_t)(now_ms - last_imu_ms);
			last_imu_ms = now_ms;
			imu_online =
				IMU_AttitudeUpdate((float)elapsed_ms * 0.001f);
			attitude = IMU_AttitudeGet();
		}

		BalanceApp_Service(now_ms, imu_online, attitude);
		UpdateWatchValues(imu_online, attitude);

		if ((uint32_t)(now_ms - last_oled_ms) >=
			OLED_UPDATE_PERIOD_MS)
		{
			snapshot = BalanceApp_GetSnapshot();
			last_oled_ms = now_ms;
			MonitorDisplay_Update(imu_online,
								  attitude,
								  ZDT_HOME_READY,
								  snapshot->step_position,
								  snapshot->start_to_center_steps);
		}
	}
}
