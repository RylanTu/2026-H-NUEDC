#ifndef __MONITOR_DISPLAY_H
#define __MONITOR_DISPLAY_H

#include <stdbool.h>
#include <stdint.h>

#include "imu_attitude.h"
#include "mpu6050_driver.h"
#include "zdt_auto_home.h"

void MonitorDisplay_Init(void);
void MonitorDisplay_ShowImuWait(uint32_t remaining_ms);
void MonitorDisplay_ShowHomeWait(ZDT_AutoHomeState_t home_state);
void MonitorDisplay_ShowCalibration(void);
void MonitorDisplay_ShowRollCenter(const IMU_Attitude_t *attitude,
								   int32_t step_position);
void MonitorDisplay_Update(bool imu_online,
						   const IMU_Attitude_t *attitude,
						   ZDT_AutoHomeState_t home_state,
						   int32_t step_position,
						   int32_t start_to_center_steps);

#endif
