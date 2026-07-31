#ifndef __ZDT_MOTOR_H
#define __ZDT_MOTOR_H

#include <stdbool.h>

void ZDT_MotorInit(void);
bool ZDT_MotorStopNow(void);
bool ZDT_MotorEnable(bool enable);
bool ZDT_MotorTriggerNearestHome(void);
bool ZDT_MotorResetPositionZero(void);
/*
 * Signed speed command for Emm firmware:
 * positive = CW/direction byte 0, negative = CCW/direction byte 1.
 */
bool ZDT_MotorJogRPM(float signed_rpm);

#endif
