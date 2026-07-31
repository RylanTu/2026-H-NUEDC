#include "balance_control.h"

#include <math.h>
#include <string.h>

#define BALANCE_GRAVITY_MM_S2       9810.0f
#define BALANCE_SPHERE_FACTOR       1.4f
#define BALANCE_RAD_TO_DEG          57.2957795f
#define BALANCE_INTEGRAL_LIMIT      250.0f
#define BALANCE_ANGLE_INTEGRAL_LIMIT  5.0f
#define BALANCE_TARGET_LIMIT_MM     120.0f
#define BALANCE_OUTPUT_LIMITS_ENABLE  1U
#define BALANCE_HARD_ROLL_LIMIT_DEG   3.7f
#define BALANCE_DEFAULT_MAX_ANGLE_DEG 3.0f
#define BALANCE_MIN_EFFECTIVE_RPM      5.0f

static float Clamp(float value, float low, float high)
{
    if (value < low)
    {
        return low;
    }
    if (value > high)
    {
        return high;
    }
    return value;
}

static bool InRange(float value, float low, float high)
{
    return (value >= low) && (value <= high);
}

void BalanceController_Init(BalanceController_t *controller)
{
    if (controller == 0)
    {
        return;
    }
    memset(controller, 0, sizeof(*controller));
    controller->config.position_kp = 10.0f;
    controller->config.position_ki = 0.10f;
    controller->config.velocity_kd = 4.0f;
    controller->config.angle_kp = 12.0f;
    controller->config.angle_ki = 0.80f;
    controller->config.rate_kd = 0.80f;
    controller->config.vehicle_ff = 1.0f;
    controller->config.max_ball_accel_mm_s2 = 900.0f;
    controller->config.max_angle_deg =
        BALANCE_DEFAULT_MAX_ANGLE_DEG;
    controller->config.max_motor_rpm = 35.0f;
    controller->config.angle_deadband_deg = 0.08f;
    controller->config.target_mm = 0.0f;
    controller->config.motor_sign = 1.0f;
}

void BalanceController_Reset(BalanceController_t *controller)
{
    if (controller == 0)
    {
        return;
    }
    controller->position_integral = 0.0f;
    controller->angle_integral = 0.0f;
    memset(&controller->output, 0, sizeof(controller->output));
}

void BalanceController_SetTarget(BalanceController_t *controller,
                                 float target_mm)
{
    float clamped;

    if (controller == 0)
    {
        return;
    }
#if BALANCE_OUTPUT_LIMITS_ENABLE
    clamped = Clamp(target_mm,
                    -BALANCE_TARGET_LIMIT_MM,
                    BALANCE_TARGET_LIMIT_MM);
#else
    clamped = target_mm;
#endif
    if (fabsf(clamped - controller->config.target_mm) > 0.05f)
    {
        controller->position_integral = 0.0f;
    }
    controller->config.target_mm = clamped;
}

bool BalanceController_SetParameter(BalanceController_t *controller,
                                    uint8_t parameter_id,
                                    float value)
{
    if (controller == 0)
    {
        return false;
    }

    switch ((h2026_parameter_id_t)parameter_id)
    {
        case H2026_PARAM_POS_KP:
            if (!InRange(value, 0.0f, 100.0f)) return false;
            controller->config.position_kp = value;
            break;
        case H2026_PARAM_POS_KI:
            if (!InRange(value, 0.0f, 20.0f)) return false;
            controller->config.position_ki = value;
            break;
        case H2026_PARAM_VEL_KD:
            if (!InRange(value, 0.0f, 30.0f)) return false;
            controller->config.velocity_kd = value;
            break;
        case H2026_PARAM_ANGLE_KP:
            if (!InRange(value, 0.0f, 100.0f)) return false;
            controller->config.angle_kp = value;
            break;
        case H2026_PARAM_ANGLE_KI:
            if (!InRange(value, 0.0f, 20.0f)) return false;
            controller->config.angle_ki = value;
            controller->angle_integral = 0.0f;
            break;
        case H2026_PARAM_RATE_KD:
            if (!InRange(value, 0.0f, 20.0f)) return false;
            controller->config.rate_kd = value;
            break;
        case H2026_PARAM_VEHICLE_FF:
            if (!InRange(value, -3.0f, 3.0f)) return false;
            controller->config.vehicle_ff = value;
            break;
        case H2026_PARAM_MAX_ACCEL:
            if (!InRange(value, 50.0f, 3000.0f)) return false;
            controller->config.max_ball_accel_mm_s2 = value;
            break;
        case H2026_PARAM_MAX_ANGLE:
            if (!InRange(value, 0.5f,
                         BALANCE_HARD_ROLL_LIMIT_DEG)) return false;
            controller->config.max_angle_deg = value;
            break;
        case H2026_PARAM_MAX_RPM:
            if (!InRange(value, 1.0f, 100.0f)) return false;
            controller->config.max_motor_rpm = value;
            break;
        case H2026_PARAM_ANGLE_DEADBAND:
            if (!InRange(value, 0.0f, 1.0f)) return false;
            controller->config.angle_deadband_deg = value;
            break;
        case H2026_PARAM_TARGET_MM:
            BalanceController_SetTarget(controller, value);
            break;
        case H2026_PARAM_MOTOR_SIGN:
            if ((value != -1.0f) && (value != 1.0f)) return false;
            controller->config.motor_sign = value;
            break;
        default:
            return false;
    }
    return true;
}

void BalanceController_Step(BalanceController_t *controller,
                            const BalanceInput_t *input)
{
    float ball_accel;
    float angle_error;
    float angle_effort;
    float control_blend;
    float dt;

    if ((controller == 0) || (input == 0))
    {
        return;
    }

    memset(&controller->output, 0, sizeof(controller->output));
    controller->output.degraded = !input->imu_valid ||
                                  (input->control_active &&
                                   !input->vision_valid);

    if (!input->imu_valid)
    {
        controller->position_integral = 0.0f;
        controller->angle_integral = 0.0f;
        return;
    }

    dt = Clamp(input->dt_seconds, 0.001f, 0.050f);
    control_blend = Clamp(input->control_blend, 0.0f, 1.0f);
    if (input->control_active && input->vision_valid)
    {
        controller->output.position_error_mm =
            controller->config.target_mm - input->position_mm;
        controller->position_integral +=
            controller->output.position_error_mm * dt * control_blend;
#if BALANCE_OUTPUT_LIMITS_ENABLE
        controller->position_integral =
            Clamp(controller->position_integral,
                  -BALANCE_INTEGRAL_LIMIT,
                  BALANCE_INTEGRAL_LIMIT);
#endif
        ball_accel =
            controller->config.position_kp *
                controller->output.position_error_mm +
            controller->config.position_ki *
                controller->position_integral -
            controller->config.velocity_kd * input->velocity_mm_s;
#if BALANCE_OUTPUT_LIMITS_ENABLE
        ball_accel =
            Clamp(ball_accel,
                  -controller->config.max_ball_accel_mm_s2,
                  controller->config.max_ball_accel_mm_s2);
#endif
        controller->output.ball_accel_command_mm_s2 = ball_accel;
        /* Ball-position loop direction confirmed by the assembled machine. */
        controller->output.roll_command_deg =
            (BALANCE_SPHERE_FACTOR * ball_accel +
             controller->config.vehicle_ff *
                 input->vehicle_accel_mm_s2) /
            BALANCE_GRAVITY_MM_S2 * BALANCE_RAD_TO_DEG;
        /* Avoid a full-scale angle step on the first camera frame. */
        controller->output.roll_command_deg *= control_blend;
#if BALANCE_OUTPUT_LIMITS_ENABLE
        controller->output.roll_command_deg =
            Clamp(controller->output.roll_command_deg,
                  -controller->config.max_angle_deg,
                  controller->config.max_angle_deg);
        controller->output.roll_command_deg =
            Clamp(controller->output.roll_command_deg,
                  -BALANCE_HARD_ROLL_LIMIT_DEG,
                  BALANCE_HARD_ROLL_LIMIT_DEG);
#endif
    }
    else
    {
        controller->position_integral *= 0.95f;
        controller->output.roll_command_deg = 0.0f;
    }

    angle_error = controller->output.roll_command_deg - input->roll_deg;
    controller->angle_integral += angle_error * dt;
    controller->angle_integral =
        Clamp(controller->angle_integral,
              -BALANCE_ANGLE_INTEGRAL_LIMIT,
              BALANCE_ANGLE_INTEGRAL_LIMIT);
    angle_effort =
        controller->config.angle_kp * angle_error +
        controller->config.angle_ki * controller->angle_integral -
        controller->config.rate_kd * input->roll_rate_dps;
    if ((fabsf(angle_error) <=
         controller->config.angle_deadband_deg) &&
        (fabsf(input->roll_rate_dps) < 0.30f))
    {
        controller->angle_integral *= 0.80f;
        angle_effort = 0.0f;
    }

    controller->output.motor_rpm =
        controller->config.motor_sign * angle_effort;
#if BALANCE_OUTPUT_LIMITS_ENABLE
    controller->output.motor_rpm =
        Clamp(controller->output.motor_rpm,
              -controller->config.max_motor_rpm,
              controller->config.max_motor_rpm);
#endif
    /*
     * X42S accepts integer RPM and the loaded linkage has static friction.
     * Once outside the angle deadband, guarantee enough speed to start;
     * inside the deadband the command remains exactly zero.
     */
    if (fabsf(angle_error) >
        controller->config.angle_deadband_deg)
    {
        if (fabsf(controller->output.motor_rpm) <
            BALANCE_MIN_EFFECTIVE_RPM)
        {
            float direction =
                controller->config.motor_sign * angle_error;
            controller->output.motor_rpm =
                (direction >= 0.0f) ?
                BALANCE_MIN_EFFECTIVE_RPM :
                -BALANCE_MIN_EFFECTIVE_RPM;
        }
    }
}

const BalanceOutput_t *BalanceController_GetOutput(
    const BalanceController_t *controller)
{
    return (controller != 0) ? &controller->output : 0;
}
