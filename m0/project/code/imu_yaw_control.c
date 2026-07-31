#include "imu_yaw_control.h"

#include "h2026_config.h"
#include "h2026_tuning.h"
#include "zf_device_imu660ra.h"

volatile float imu_yaw_rate_dps = 0.0f;
volatile float imu_yaw_target_rate_dps = 0.0f;
volatile float imu_yaw_rate_error_dps = 0.0f;
volatile float imu_yaw_correction = 0.0f;
volatile float imu_yaw_bias_dps = 0.0f;

static volatile imu_yaw_status_t imu_yaw_status =
    IMU_YAW_STATUS_DISABLED;
static uint8_t rate_filter_initialized = 0U;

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

/*
 * 将传感器原始Z轴角速度统一为“右转为正”。
 *
 * X轴反向不会改变绕Z轴旋转本身；当前模块是水平安装并绕Z轴旋转180°，
 * 所以Z轴安装符号保持+1。RIGHT_TURN_SIGN用于统一车辆转向正方向。
 */
static float read_right_turn_rate_dps(void)
{
    float sensor_z_dps;
    float body_z_dps;

    imu660ra_get_gyro();
    sensor_z_dps = imu660ra_gyro_transition(imu660ra_gyro_z);
    body_z_dps = H2026_IMU_MOUNT_Z_SIGN * sensor_z_dps;

    return H2026_IMU_RIGHT_TURN_SIGN * body_z_dps;
}

uint8_t imu_yaw_control_init(void)
{
    uint16_t sample_index;
    float bias_sum = 0.0f;

    imu_yaw_status = IMU_YAW_STATUS_DISABLED;
    imu_yaw_rate_dps = 0.0f;
    imu_yaw_bias_dps = 0.0f;
    rate_filter_initialized = 0U;
    imu_yaw_control_reset_output();

#if H2026_IMU_YAW_CONTROL_ENABLE == 0U
    return 0U;
#else
    /*
     * 只初始化逐飞底层IMU驱动。
     * 不调用原IMU660RA_Init()，避免其重新初始化OLED并启动5 ms PIT。
     */
    if (imu660ra_init() != 0U) {
        imu_yaw_status = IMU_YAW_STATUS_ERROR;
        return 1U;
    }

    system_delay_ms(H2026_IMU_CALIBRATE_SETTLE_MS);

    for (sample_index = 0U;
         sample_index < H2026_IMU_CALIBRATE_SAMPLES;
         sample_index++) {
        bias_sum += read_right_turn_rate_dps();
        system_delay_ms(H2026_IMU_CALIBRATE_INTERVAL_MS);
    }

    if (H2026_IMU_CALIBRATE_SAMPLES != 0U) {
        imu_yaw_bias_dps =
            bias_sum / (float)H2026_IMU_CALIBRATE_SAMPLES;
    }

    imu_yaw_status = IMU_YAW_STATUS_READY;
    return 0U;
#endif
}

void imu_yaw_control_sample_10ms(void)
{
    float calibrated_rate;

    if (imu_yaw_status != IMU_YAW_STATUS_READY) {
        imu_yaw_rate_dps = 0.0f;
        return;
    }

    calibrated_rate =
        read_right_turn_rate_dps() - imu_yaw_bias_dps;

    if (rate_filter_initialized == 0U) {
        imu_yaw_rate_dps = calibrated_rate;
        rate_filter_initialized = 1U;
    } else {
        imu_yaw_rate_dps +=
            h2026_tuning.imu_filter_alpha *
            (calibrated_rate - imu_yaw_rate_dps);
    }
}

void imu_yaw_control_reset_output(void)
{
    imu_yaw_target_rate_dps = 0.0f;
    imu_yaw_rate_error_dps = 0.0f;
    imu_yaw_correction = 0.0f;
}

float imu_yaw_control_apply(float line_correction)
{
    float effective_error;

    if (imu_yaw_status != IMU_YAW_STATUS_READY) {
        imu_yaw_control_reset_output();
        return line_correction;
    }

    imu_yaw_target_rate_dps =
        h2026_tuning.imu_ref_gain * line_correction;
    imu_yaw_rate_error_dps =
        imu_yaw_target_rate_dps - imu_yaw_rate_dps;

    /*
     * 小误差死区抑制静止零偏和地面振动引起的左右轮高频抖动。
     * 超出死区后扣除死区宽度，使输出在边界处连续。
     */
    if (abs_float(imu_yaw_rate_error_dps) <=
        h2026_tuning.imu_deadband_dps) {
        effective_error = 0.0f;
    } else if (imu_yaw_rate_error_dps > 0.0f) {
        effective_error =
            imu_yaw_rate_error_dps -
            h2026_tuning.imu_deadband_dps;
    } else {
        effective_error =
            imu_yaw_rate_error_dps +
            h2026_tuning.imu_deadband_dps;
    }

    imu_yaw_correction =
        h2026_tuning.imu_rate_kp * effective_error;
    imu_yaw_correction =
        clamp_float(imu_yaw_correction,
                    -h2026_tuning.imu_correction_limit,
                     h2026_tuning.imu_correction_limit);

    return line_correction + imu_yaw_correction;
}

imu_yaw_status_t imu_yaw_control_get_status(void)
{
    return imu_yaw_status;
}

uint8_t imu_yaw_control_is_ready(void)
{
    return (imu_yaw_status == IMU_YAW_STATUS_READY) ? 1U : 0U;
}
