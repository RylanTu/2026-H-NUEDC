#include <assert.h>
#include <math.h>
#include <stdio.h>
#include <string.h>

#include "balance_control.h"

static void test_positive_ball_error_rolls_ball_right(void)
{
    BalanceController_t controller;
    BalanceInput_t input;
    const BalanceOutput_t *output;

    BalanceController_Init(&controller);
    BalanceController_SetTarget(&controller, 50.0f);
    memset(&input, 0, sizeof(input));
    input.dt_seconds = 0.01f;
    input.vision_valid = true;
    input.imu_valid = true;
    input.control_active = true;
    input.control_blend = 1.0f;
    BalanceController_Step(&controller, &input);
    output = BalanceController_GetOutput(&controller);

    assert(output->roll_command_deg > 0.0f);
    assert(output->motor_rpm < 0.0f);
}

static void test_vehicle_feedforward_precedes_motion(void)
{
    BalanceController_t controller;
    BalanceInput_t input;
    const BalanceOutput_t *output;

    BalanceController_Init(&controller);
    memset(&input, 0, sizeof(input));
    input.dt_seconds = 0.01f;
    input.vision_valid = true;
    input.imu_valid = true;
    input.control_active = true;
    input.control_blend = 1.0f;
    input.vehicle_accel_mm_s2 = 1000.0f;
    BalanceController_Step(&controller, &input);
    output = BalanceController_GetOutput(&controller);
    assert(output->roll_command_deg > 5.0f);
}

static void test_vision_loss_keeps_angle_loop_alive(void)
{
    BalanceController_t controller;
    BalanceInput_t input;
    const BalanceOutput_t *output;

    BalanceController_Init(&controller);
    memset(&input, 0, sizeof(input));
    input.dt_seconds = 0.01f;
    input.imu_valid = true;
    input.control_active = true;
    input.vision_valid = false;
    input.roll_deg = 2.0f;
    BalanceController_Step(&controller, &input);
    output = BalanceController_GetOutput(&controller);
    assert(output->degraded);
    assert(fabsf(output->roll_command_deg) < 0.001f);
    assert(output->motor_rpm > 0.0f);
}

int main(void)
{
    test_positive_ball_error_rolls_ball_right();
    test_vehicle_feedforward_precedes_motion();
    test_vision_loss_keeps_angle_loop_alive();
    puts("balance controller tests passed");
    return 0;
}
