#ifndef LINE_FOLLOW_H
#define LINE_FOLLOW_H

#include "zf_common_headfile.h"

extern volatile float line_follow_error;
extern volatile float line_follow_integral;
extern volatile float line_follow_derivative;
extern volatile float line_follow_d_output;
/* Gray PID correction after steering sign, speed scaling and limiting. */
extern volatile float line_follow_pid_correction;
/* Final correction after adding the IMU yaw-rate loop. */
extern volatile float line_follow_correction;
extern volatile uint8_t line_follow_faulted;

void line_follow_init(void);
void line_follow_reset(void);
void line_follow_step(void);
void line_follow_step_with_base_speed(float commanded_base_speed);
void line_follow_drive_straight(void);
void line_follow_drive_straight_with_speed(float commanded_speed);
void line_follow_stop(void);

#endif
