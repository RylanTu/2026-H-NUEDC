#ifndef BALANCE_CONTROL_H
#define BALANCE_CONTROL_H

#include <stdbool.h>
#include <stdint.h>

#include "h2026_link_protocol.h"

typedef struct
{
    float position_kp;
    float position_ki;
    float velocity_kd;
    float angle_kp;
    float angle_ki;
    float rate_kd;
    float vehicle_ff;
    float max_ball_accel_mm_s2;
    float max_angle_deg;
    float max_motor_rpm;
    float angle_deadband_deg;
    float target_mm;
    float motor_sign;
} BalanceConfig_t;

typedef struct
{
    float dt_seconds;
    float position_mm;
    float velocity_mm_s;
    float roll_deg;
    float roll_rate_dps;
    float vehicle_accel_mm_s2;
    bool vision_valid;
    bool imu_valid;
    bool control_active;
    /* 0.0: keep the level target, 1.0: full ball-position control. */
    float control_blend;
} BalanceInput_t;

typedef struct
{
    float position_error_mm;
    float ball_accel_command_mm_s2;
    float roll_command_deg;
    float motor_rpm;
    bool degraded;
} BalanceOutput_t;

typedef struct
{
    BalanceConfig_t config;
    float position_integral;
    float angle_integral;
    BalanceOutput_t output;
} BalanceController_t;

void BalanceController_Init(BalanceController_t *controller);
void BalanceController_Reset(BalanceController_t *controller);
void BalanceController_SetTarget(BalanceController_t *controller,
                                 float target_mm);
bool BalanceController_SetParameter(BalanceController_t *controller,
                                    uint8_t parameter_id,
                                    float value);
void BalanceController_Step(BalanceController_t *controller,
                            const BalanceInput_t *input);
const BalanceOutput_t *BalanceController_GetOutput(
    const BalanceController_t *controller);

#endif
