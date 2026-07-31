#include "line_follow.h"

#include "h2026_config.h"
#include "h2026_tuning.h"
#include "huidu12.h"
#include "imu_yaw_control.h"
#include "motor.h"

volatile float line_follow_error = 0.0f;
volatile float line_follow_integral = 0.0f;
volatile float line_follow_derivative = 0.0f;
volatile float line_follow_d_output = 0.0f;
volatile float line_follow_pid_correction = 0.0f;
volatile float line_follow_correction = 0.0f;
volatile uint8_t line_follow_faulted = 0U;

static float filtered_error = 0.0f;
static float previous_error = 0.0f;
static float filtered_derivative = 0.0f;
static float last_valid_error = 0.0f;
static uint16_t lost_line_ticks = 0U;
static uint8_t filter_initialized = 0U;
static uint8_t derivative_initialized = 0U;

static float clamp_float(float value, float minimum, float maximum)
{
    if (value < minimum) {
        return minimum;
    }
    if (value > maximum) {
        return maximum;
    }
    return value;
}

static float abs_float(float value)
{
    return (value >= 0.0f) ? value : -value;
}

static void set_forward_speed_with_minimum(float left_speed,
                                           float right_speed,
                                           float minimum_speed)
{
    left_speed = clamp_float(left_speed,
                             minimum_speed,
                             h2026_tuning.max_wheel_speed);
    right_speed = clamp_float(right_speed,
                              minimum_speed,
                              h2026_tuning.max_wheel_speed);

    motor_set_forward();
    motor_set_target_speed(left_speed, right_speed);
    motor_set_enabled(1U);
}

static void set_forward_speed(float left_speed, float right_speed)
{
    set_forward_speed_with_minimum(left_speed,
                                   right_speed,
                                   h2026_tuning.min_wheel_speed);
}

void line_follow_init(void)
{
    line_follow_reset();
}

void line_follow_reset(void)
{
    line_follow_error = 0.0f;
    line_follow_integral = 0.0f;
    line_follow_derivative = 0.0f;
    line_follow_d_output = 0.0f;
    line_follow_pid_correction = 0.0f;
    line_follow_correction = 0.0f;
    line_follow_faulted = 0U;

    filtered_error = 0.0f;
    previous_error = 0.0f;
    filtered_derivative = 0.0f;
    last_valid_error = 0.0f;
    lost_line_ticks = 0U;
    filter_initialized = 0U;
    derivative_initialized = 0U;
    imu_yaw_control_reset_output();
}

void line_follow_drive_straight(void)
{
    line_follow_drive_straight_with_speed(h2026_tuning.base_speed);
}

void line_follow_drive_straight_with_speed(float commanded_speed)
{
    /*
     * A点横向启停线会使普通加权误差失效。
     * 穿过该区域时保持两轮同速向前，避免被当作丢线。
     * 第四至第六题软起动需要允许0~40 mm/s目标，因此不强制最小轮速。
     */
    commanded_speed =
        clamp_float(commanded_speed, 0.0f,
                    h2026_tuning.max_wheel_speed);
    line_follow_derivative = 0.0f;
    line_follow_d_output = 0.0f;
    line_follow_pid_correction = 0.0f;
    line_follow_correction = 0.0f;
    filtered_derivative = 0.0f;
    derivative_initialized = 0U;
    imu_yaw_control_reset_output();
    set_forward_speed_with_minimum(commanded_speed,
                                   commanded_speed,
                                   0.0f);
}

static void handle_lost_line(void)
{
    float search_direction;

    line_follow_integral = 0.0f;
    line_follow_derivative = 0.0f;
    line_follow_d_output = 0.0f;
    line_follow_pid_correction = 0.0f;
    line_follow_correction = 0.0f;
    filtered_derivative = 0.0f;
    derivative_initialized = 0U;
    imu_yaw_control_reset_output();

    if (lost_line_ticks < 0xFFFFU) {
        lost_line_ticks++;
    }

    if (lost_line_ticks <= H2026_LINE_LOST_SEARCH_TICKS) {
        /*
         * 正常循迹使用：
         * correction = STEERING_SIGN × error
         *
         * 丢线找线必须使用同样的方向判断，
         * 否则STEERING_SIGN=-1时找线方向会完全相反。
         */
        search_direction =
            H2026_LINE_STEERING_SIGN * last_valid_error;

        if (search_direction > 0.0f) {
            /* 与正常控制的正修正一致：左轮快、右轮慢。 */
            set_forward_speed(h2026_tuning.lost_outer_speed,
                              h2026_tuning.lost_inner_speed);
        } else if (search_direction < 0.0f) {
            /* 与正常控制的负修正一致：左轮慢、右轮快。 */
            set_forward_speed(h2026_tuning.lost_inner_speed,
                              h2026_tuning.lost_outer_speed);
        } else {
            set_forward_speed(h2026_tuning.curve_min_base,
                              h2026_tuning.curve_min_base);
        }
        return;
    }

    line_follow_faulted = 1U;
    motor_stop_all();
}

void line_follow_step(void)
{
    line_follow_step_with_base_speed(h2026_tuning.base_speed);
}

void line_follow_step_with_base_speed(float commanded_base_speed)
{
    float base_speed;
    float correction;
    float correction_scale;
    float curve_minimum;
    float raw_derivative;
    uint8_t error_crossed_center;

    commanded_base_speed =
        clamp_float(commanded_base_speed,
                    0.0f,
                    h2026_tuning.max_wheel_speed);

    /*
     * 软起动初段和软停车末段低于最小有效循迹速度时不做差速，
     * 避免数字探头跳变被放大；达到最小轮速后再接入完整闭环。
     */
    if (commanded_base_speed < h2026_tuning.min_wheel_speed) {
        line_follow_derivative = 0.0f;
        line_follow_d_output = 0.0f;
        line_follow_pid_correction = 0.0f;
        line_follow_correction = 0.0f;
        filtered_derivative = 0.0f;
        derivative_initialized = 0U;
        imu_yaw_control_reset_output();
        set_forward_speed_with_minimum(commanded_base_speed,
                                       commanded_base_speed,
                                       0.0f);
        return;
    }

    if (huidu12_line_valid == 0U) {
        handle_lost_line();
        return;
    }

    if (filter_initialized == 0U) {
        filtered_error = huidu12_raw_error;
        previous_error = huidu12_raw_error;
        filter_initialized = 1U;
    } else {
        filtered_error +=
            h2026_tuning.line_filter_alpha *
            (huidu12_raw_error - filtered_error);
    }

    /*
     * Differentiate the filtered position error, not the raw digital-sensor
     * steps. The first valid sample after reset/lost-line only establishes
     * a baseline, preventing a derivative kick.
     */
    if (derivative_initialized == 0U) {
        raw_derivative = 0.0f;
        filtered_derivative = 0.0f;
        error_crossed_center = 0U;
    } else {
        raw_derivative =
            (filtered_error - previous_error) *
            (1000.0f / (float)H2026_CONTROL_PERIOD_MS);
        filtered_derivative +=
            h2026_tuning.derivative_filter_alpha *
            (raw_derivative - filtered_derivative);
        error_crossed_center =
            ((filtered_error * previous_error) < 0.0f) ? 1U : 0U;
    }

    /*
     * 偏差穿越中线时衰减旧积分，减轻出弯后反向摆动。
     * 控制周期为10 ms，因此积分增量乘以0.01 s。
     */
    if (error_crossed_center != 0U) {
        line_follow_integral *= 0.5f;
    }

    line_follow_integral += filtered_error * 0.01f;
    line_follow_integral =
        clamp_float(line_follow_integral,
                    -h2026_tuning.integral_limit,
                     h2026_tuning.integral_limit);

    line_follow_derivative = filtered_derivative;
    line_follow_d_output =
        clamp_float(h2026_tuning.line_kd * filtered_derivative,
                    -h2026_tuning.derivative_output_limit,
                     h2026_tuning.derivative_output_limit);

    previous_error = filtered_error;
    derivative_initialized = 1U;
    last_valid_error = filtered_error;
    lost_line_ticks = 0U;
    line_follow_faulted = 0U;

    correction =
        H2026_LINE_STEERING_SIGN *
        (h2026_tuning.line_kp * filtered_error +
         h2026_tuning.line_ki * line_follow_integral +
         line_follow_d_output);

    /*
     * 第二题commanded_base_speed等于原基础速度，比例为1，行为不变。
     * 第四至第六题速度较低时同比缩放差速，保持近似相同转弯曲率。
     */
    correction_scale =
        clamp_float(commanded_base_speed / h2026_tuning.base_speed,
                    0.0f,
                    1.0f);
    correction *= correction_scale;
    correction =
        clamp_float(correction,
                    -h2026_tuning.max_correction * correction_scale,
                     h2026_tuning.max_correction * correction_scale);
    line_follow_pid_correction = correction;

    /*
     * 灰度PI决定期望转向，IMU660RA角速度P环负责让车身实际转向
     * 及时跟上，并在出弯时抑制仍未消失的旋转角速度。
     */
    correction = imu_yaw_control_apply(correction);
    correction =
        clamp_float(correction,
                    -h2026_tuning.imu_final_correction_limit *
                         correction_scale,
                     h2026_tuning.imu_final_correction_limit *
                         correction_scale);

    /* 偏差越大时适当降低公共速度，再叠加左右差速。 */
    base_speed =
        commanded_base_speed -
        h2026_tuning.curve_slow_gain *
        abs_float(filtered_error) *
        correction_scale;

    if (commanded_base_speed >= h2026_tuning.base_speed) {
        curve_minimum = h2026_tuning.curve_min_base;
    } else {
        curve_minimum =
            commanded_base_speed *
            h2026_tuning.low_speed_curve_ratio;
        curve_minimum =
            clamp_float(curve_minimum,
                        h2026_tuning.min_wheel_speed,
                        commanded_base_speed);
    }

    base_speed =
        clamp_float(base_speed,
                    curve_minimum,
                    commanded_base_speed);

    line_follow_error = filtered_error;
    line_follow_correction = correction;

    set_forward_speed(base_speed + correction,
                      base_speed - correction);
}

void line_follow_stop(void)
{
    line_follow_derivative = 0.0f;
    line_follow_d_output = 0.0f;
    line_follow_pid_correction = 0.0f;
    line_follow_correction = 0.0f;
    filtered_derivative = 0.0f;
    derivative_initialized = 0U;
    imu_yaw_control_reset_output();
    motor_stop_all();
}
