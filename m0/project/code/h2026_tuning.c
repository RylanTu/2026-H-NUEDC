#include "h2026_tuning.h"

#include <string.h>

#include "h2026_config.h"

volatile h2026_tuning_t h2026_tuning;

static uint8_t value_in_range(float value, float minimum, float maximum)
{
    return ((value >= minimum) && (value <= maximum)) ? 1U : 0U;
}

static uint8_t value_to_uint32(float value,
                               uint32_t minimum,
                               uint32_t maximum,
                               uint32_t *result)
{
    uint32_t integer_value;

    if ((result == NULL) ||
        !value_in_range(value, (float)minimum, (float)maximum)) {
        return 0U;
    }
    integer_value = (uint32_t)value;
    if (value != (float)integer_value) {
        return 0U;
    }
    *result = integer_value;
    return 1U;
}

void h2026_tuning_restore_defaults(void)
{
    uint32_t primask = interrupt_global_disable();

    h2026_tuning.base_speed = H2026_TRACK_BASE_SPEED;
    h2026_tuning.min_wheel_speed = H2026_TRACK_MIN_WHEEL_SPEED;
    h2026_tuning.max_wheel_speed = H2026_TRACK_MAX_WHEEL_SPEED;
    h2026_tuning.curve_min_base = H2026_TRACK_CURVE_MIN_BASE;
    h2026_tuning.curve_slow_gain = H2026_TRACK_CURVE_SLOW_GAIN;
    h2026_tuning.low_speed_curve_ratio =
        H2026_TRACK_LOW_SPEED_CURVE_RATIO;

    h2026_tuning.line_kp = H2026_LINE_KP;
    h2026_tuning.line_ki = H2026_LINE_KI;
    h2026_tuning.line_kd = H2026_LINE_KD;
    h2026_tuning.integral_limit = H2026_LINE_INTEGRAL_LIMIT;
    h2026_tuning.line_filter_alpha = H2026_LINE_FILTER_ALPHA;
    h2026_tuning.derivative_filter_alpha =
        H2026_LINE_D_FILTER_ALPHA;
    h2026_tuning.derivative_output_limit =
        H2026_LINE_D_OUTPUT_LIMIT;
    h2026_tuning.max_correction = H2026_LINE_MAX_CORRECTION;
    h2026_tuning.lost_inner_speed = H2026_LINE_LOST_INNER_SPEED;
    h2026_tuning.lost_outer_speed = H2026_LINE_LOST_OUTER_SPEED;
    h2026_tuning.motor_speed_kp = H2026_MOTOR_SPEED_KP;
    h2026_tuning.motor_speed_ki = H2026_MOTOR_SPEED_KI;

    h2026_tuning.imu_filter_alpha = H2026_IMU_RATE_FILTER_ALPHA;
    h2026_tuning.imu_ref_gain = H2026_IMU_RATE_REF_GAIN;
    h2026_tuning.imu_rate_kp = H2026_IMU_RATE_KP;
    h2026_tuning.imu_deadband_dps =
        H2026_IMU_RATE_ERROR_DEADBAND_DPS;
    h2026_tuning.imu_correction_limit =
        H2026_IMU_CORRECTION_LIMIT;
    h2026_tuning.imu_final_correction_limit =
        H2026_IMU_FINAL_CORRECTION_LIMIT;

    h2026_tuning.task2_finish_arm_ms = H2026_FINISH_ARM_TIME_MS;

    h2026_tuning.task4_cruise_speed =
        H2026_TASK4_CRUISE_SPEED_MM_S;
    h2026_tuning.task4_soft_start_ms =
        H2026_TASK4_SOFT_START_TIME_MS;
    h2026_tuning.task4_b_distance_mm =
        H2026_TASK4_B_DISTANCE_MM;
    h2026_tuning.task4_b_yaw_rate_dps =
        H2026_TASK4_B_YAW_RATE_MIN_DPS;
    h2026_tuning.task4_after_b_ms =
        H2026_TASK4_AFTER_B_RUN_TIME_MS;
    h2026_tuning.task4_soft_stop_ms =
        H2026_TASK4_SOFT_STOP_TIME_MS;
    h2026_tuning.task4_soft_stop_distance_mm =
        H2026_TASK4_SOFT_STOP_DISTANCE_MM;

    h2026_tuning.task5_cruise_speed =
        H2026_TASK5_CRUISE_SPEED_MM_S;
    h2026_tuning.task6_cruise_speed =
        H2026_TASK6_CRUISE_SPEED_MM_S;
    h2026_tuning.task56_soft_start_ms =
        H2026_TASK56_SOFT_START_TIME_MS;
    h2026_tuning.task56_finish_arm_distance_mm =
        H2026_TASK56_FINISH_ARM_DISTANCE_MM;
    h2026_tuning.task5_after_a_distance_mm =
        H2026_TASK5_AFTER_A_RUN_DISTANCE_MM;
    h2026_tuning.task6_after_a_distance_mm =
        H2026_TASK6_AFTER_A_RUN_DISTANCE_MM;
    h2026_tuning.task56_soft_stop_ms =
        H2026_TASK56_SOFT_STOP_TIME_MS;
    h2026_tuning.task56_soft_stop_distance_mm =
        H2026_TASK56_SOFT_STOP_DISTANCE_MM;

    interrupt_global_enable(primask);
}

void h2026_tuning_init(void)
{
    h2026_tuning_restore_defaults();
}

uint8_t h2026_tuning_set_parameter(const char *name, float value)
{
    uint32_t integer_value;

    if (name == NULL) {
        return 0U;
    }

#define SET_FLOAT(command, field, minimum, maximum)                       \
    if ((strcmp(name, command) == 0) &&                                   \
        value_in_range(value, minimum, maximum)) {                        \
        h2026_tuning.field = value;                                       \
        return 1U;                                                        \
    }
#define SET_UINT(command, field, minimum, maximum)                        \
    if ((strcmp(name, command) == 0) &&                                   \
        value_to_uint32(value, minimum, maximum, &integer_value)) {       \
        h2026_tuning.field = integer_value;                               \
        return 1U;                                                        \
    }

    if ((strcmp(name, "BASE") == 0) &&
        value_in_range(value, 50.0f, h2026_tuning.max_wheel_speed) &&
        (value >= h2026_tuning.curve_min_base)) {
        h2026_tuning.base_speed = value;
        return 1U;
    }
    if ((strcmp(name, "MINW") == 0) &&
        value_in_range(value, 0.0f, h2026_tuning.max_wheel_speed)) {
        h2026_tuning.min_wheel_speed = value;
        return 1U;
    }
    if ((strcmp(name, "MAXW") == 0) &&
        value_in_range(value, h2026_tuning.base_speed, 800.0f) &&
        (value >= h2026_tuning.min_wheel_speed)) {
        h2026_tuning.max_wheel_speed = value;
        return 1U;
    }
    if ((strcmp(name, "CMIN") == 0) &&
        value_in_range(value, 0.0f, h2026_tuning.base_speed)) {
        h2026_tuning.curve_min_base = value;
        return 1U;
    }
    SET_FLOAT("CURVE", curve_slow_gain, 0.0f, 1.0f)
    SET_FLOAT("LRATIO", low_speed_curve_ratio, 0.20f, 1.0f)

    SET_FLOAT("KP", line_kp, 0.0f, 2.0f)
    SET_FLOAT("KI", line_ki, 0.0f, 1.0f)
    SET_FLOAT("KD", line_kd, 0.0f, 0.1f)
    SET_FLOAT("IMAX", integral_limit, 0.0f, 1000.0f)
    SET_FLOAT("FALPHA", line_filter_alpha, 0.01f, 1.0f)
    SET_FLOAT("DALPHA", derivative_filter_alpha, 0.01f, 1.0f)
    SET_FLOAT("DLIMIT", derivative_output_limit, 0.0f, 300.0f)
    SET_FLOAT("MAXCORR", max_correction, 0.0f, 500.0f)
    SET_FLOAT("LOSTI", lost_inner_speed, 0.0f, 400.0f)
    SET_FLOAT("LOSTO", lost_outer_speed, 0.0f, 600.0f)
    SET_FLOAT("SPKP", motor_speed_kp, 0.0f, 10.0f)
    SET_FLOAT("SPKI", motor_speed_ki, 0.0f, 10.0f)

    SET_FLOAT("IALPHA", imu_filter_alpha, 0.01f, 1.0f)
    SET_FLOAT("IREF", imu_ref_gain, 0.0f, 2.0f)
    SET_FLOAT("IKP", imu_rate_kp, 0.0f, 5.0f)
    SET_FLOAT("IDEAD", imu_deadband_dps, 0.0f, 30.0f)
    SET_FLOAT("ILIMIT", imu_correction_limit, 0.0f, 300.0f)
    SET_FLOAT("FINAL", imu_final_correction_limit, 0.0f, 500.0f)

    SET_UINT("T2ARM", task2_finish_arm_ms, 1000U, 29000U)

    if ((strcmp(name, "T4SPD") == 0) &&
        value_in_range(value, 50.0f, h2026_tuning.max_wheel_speed)) {
        h2026_tuning.task4_cruise_speed = value;
        return 1U;
    }
    SET_UINT("T4START", task4_soft_start_ms, 0U, 5000U)
    SET_FLOAT("BDIST", task4_b_distance_mm, 100.0f, 5000.0f)
    SET_FLOAT("BYAW", task4_b_yaw_rate_dps, 0.0f, 100.0f)
    SET_UINT("BAFTER", task4_after_b_ms, 0U, 5000U)
    SET_UINT("T4STOP", task4_soft_stop_ms, 10U, 5000U)
    SET_FLOAT("T4SDIST", task4_soft_stop_distance_mm, 1.0f, 1000.0f)

    if ((strcmp(name, "T5SPD") == 0) &&
        value_in_range(value, 50.0f, h2026_tuning.max_wheel_speed)) {
        h2026_tuning.task5_cruise_speed = value;
        return 1U;
    }
    if ((strcmp(name, "T6SPD") == 0) &&
        value_in_range(value, 50.0f, h2026_tuning.max_wheel_speed)) {
        h2026_tuning.task6_cruise_speed = value;
        return 1U;
    }
    SET_UINT("T56START", task56_soft_start_ms, 0U, 5000U)
    SET_FLOAT("AARM", task56_finish_arm_distance_mm, 500.0f, 10000.0f)
    SET_FLOAT("T5AFTER", task5_after_a_distance_mm, 0.0f, 1000.0f)
    SET_FLOAT("T6AFTER", task6_after_a_distance_mm, 0.0f, 1000.0f)
    SET_UINT("T56STOP", task56_soft_stop_ms, 10U, 5000U)
    SET_FLOAT("T56SDIST", task56_soft_stop_distance_mm, 1.0f, 1000.0f)

#undef SET_UINT
#undef SET_FLOAT
    return 0U;
}
