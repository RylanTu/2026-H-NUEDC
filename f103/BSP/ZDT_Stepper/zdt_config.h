#ifndef __ZDT_CONFIG_H
#define __ZDT_CONFIG_H

#include <stdint.h>

#define ZDT_MOTOR_ADDRESS               1U
#define ZDT_UART_BAUDRATE               115200U
#define ZDT_FRAME_END                   0x6BU
#define ZDT_JOG_ACCELERATION            20U
#define ZDT_JOG_MAX_RPM                 100U

/*
 * X42S Emm firmware is configured for a 1.8-degree motor at 16
 * microsteps: 200 * 16 = 3200 command steps per motor revolution.
 * The power-on motor position is software position zero. The position at
 * which R reaches 0 degrees is recorded separately as the center position.
 */
#define ZDT_COMMAND_STEPS_PER_REVOLUTION 3200U
#define ZDT_MAX_TRAVEL_DEGREES            90U
#define ZDT_MAX_POSITION_STEPS \
	((int32_t)((ZDT_COMMAND_STEPS_PER_REVOLUTION * \
				ZDT_MAX_TRAVEL_DEGREES) / 360U))
#define ZDT_MIN_POSITION_STEPS (-ZDT_MAX_POSITION_STEPS)

#define ZDT_STARTUP_DELAY_MS            600U
#define ZDT_COMMAND_GAP_MS              20U
#define ZDT_HOME_FIXED_WAIT_MS         4000U
#define ZDT_UART_TX_TIMEOUT_MS                2U

#endif
