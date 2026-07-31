#ifndef __IMU660RA_H__
#define __IMU660RA_H__

#include "zf_common_headfile.h"
#include "imu660ra_attitude.h"
#include "imu660ra_attitude_demo.h"
#include "oled.h"

// 取消注释以将 OLED 显示上下翻转
#define IMU660RA_OLED_FLIP

uint8 IMU660RA_Init(void);
void  IMU660RA_Display(void);

#endif
