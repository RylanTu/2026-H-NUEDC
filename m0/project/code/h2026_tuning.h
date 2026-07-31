#ifndef H2026_TUNING_H
#define H2026_TUNING_H

#include "zf_common_headfile.h"

/*
 * Runtime parameters changed by VOFA from the main loop and consumed by the
 * 10 ms controller. Each field is a naturally aligned 32-bit value.
 */
typedef struct {
    float base_speed;
    float min_wheel_speed;
    float max_wheel_speed;
    float curve_min_base;
    float curve_slow_gain;
    float low_speed_curve_ratio;

    float line_kp;
    float line_ki;
    float line_kd;
    float integral_limit;
    float line_filter_alpha;
    float derivative_filter_alpha;
    float derivative_output_limit;
    float max_correction;
    float lost_inner_speed;
    float lost_outer_speed;
    float motor_speed_kp;
    float motor_speed_ki;

    float imu_filter_alpha;
    float imu_ref_gain;
    float imu_rate_kp;
    float imu_deadband_dps;
    float imu_correction_limit;
    float imu_final_correction_limit;

    uint32_t task2_finish_arm_ms;

    float task4_cruise_speed;
    uint32_t task4_soft_start_ms;
    float task4_b_distance_mm;
    float task4_b_yaw_rate_dps;
    uint32_t task4_after_b_ms;
    uint32_t task4_soft_stop_ms;
    float task4_soft_stop_distance_mm;

    float task5_cruise_speed;
    float task6_cruise_speed;
    uint32_t task56_soft_start_ms;
    float task56_finish_arm_distance_mm;
    float task5_after_a_distance_mm;
    float task6_after_a_distance_mm;
    uint32_t task56_soft_stop_ms;
    float task56_soft_stop_distance_mm;
} h2026_tuning_t;

extern volatile h2026_tuning_t h2026_tuning;

void h2026_tuning_init(void);
void h2026_tuning_restore_defaults(void);
uint8_t h2026_tuning_set_parameter(const char *name, float value);

#endif
