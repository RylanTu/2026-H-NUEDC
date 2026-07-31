#ifndef BALANCE_APP_H
#define BALANCE_APP_H

#include <stdbool.h>
#include <stdint.h>

#include "balance_control.h"
#include "imu_attitude.h"

typedef struct
{
    uint8_t selected_task;
    uint8_t task_state;
    uint16_t status_flags;
    float ball_position_mm;
    float ball_velocity_mm_s;
    float target_mm;
    float relative_roll_deg;
    float roll_command_deg;
    float motor_rpm;
    float vehicle_accel_mm_s2;
    uint16_t vision_age_ms;
    /* All positions use the power-on motor position as step zero. */
    int32_t step_position;
    int32_t start_to_center_steps;
    int32_t min_position_steps;
    int32_t max_position_steps;
    uint8_t mechanical_limit_active;
    uint8_t motor_direction_identified;
    uint8_t startup_recovery_active;
    uint8_t vision_control_started;
    float vision_control_blend;
    float rpm_to_roll_sign;
} BalanceAppSnapshot_t;

void BalanceApp_Init(uint32_t now_ms, float initial_roll_deg);
void BalanceApp_Service(uint32_t now_ms,
                        bool imu_online,
                        const IMU_Attitude_t *attitude);
const BalanceAppSnapshot_t *BalanceApp_GetSnapshot(void);
const BalanceController_t *BalanceApp_GetController(void);
void BalanceApp_MarkCentered(void);

#endif
