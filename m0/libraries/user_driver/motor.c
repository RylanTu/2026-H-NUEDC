#include "motor.h"

#include "h2026_config.h"
#include "h2026_tuning.h"

#define H2026_PI 3.1415926f

/* 当前10 ms测速窗口内的A相上升沿数量。 */
static volatile uint32_t left_period_count = 0U;
static volatile uint32_t right_period_count = 0U;

/* 从任务启动开始累计的脉冲数，只用于终点识别窗口。 */
static volatile uint32_t left_total_count = 0U;
static volatile uint32_t right_total_count = 0U;

volatile float speed_1 = 0.0f;
volatile float speed_2 = 0.0f;
volatile float target_speed_1 = 0.0f;
volatile float target_speed_2 = 0.0f;

static int32_t pwm_1_duty = 0;
static int32_t pwm_2_duty = 0;
static float last_error_1 = 0.0f;
static float last_error_2 = 0.0f;
static volatile uint8_t motor_enabled = 0U;

static void left_encoder_callback(uint32_t flag, void *ptr)
{
    (void)flag;
    (void)ptr;
    left_period_count++;
}

static void right_encoder_callback(uint32_t flag, void *ptr)
{
    (void)flag;
    (void)ptr;
    right_period_count++;
}

static int32_t limit_duty(int32_t duty)
{
    if (duty > H2026_MOTOR_PWM_DUTY_MAX) {
        return H2026_MOTOR_PWM_DUTY_MAX;
    }
    if (duty < 0) {
        return 0;
    }
    return duty;
}

static void reset_pi_state(void)
{
    pwm_1_duty = 0;
    pwm_2_duty = 0;
    last_error_1 = 0.0f;
    last_error_2 = 0.0f;
}

void motor_set_duty(uint8_t motor_id, uint32_t duty)
{
    duty = (uint32_t)limit_duty((int32_t)duty);

    if (motor_id == H2026_MOTOR_LEFT_ID) {
        pwm_set_duty(H2026_MOTOR1_PWM_CH, duty);
    } else if (motor_id == H2026_MOTOR_RIGHT_ID) {
        pwm_set_duty(H2026_MOTOR2_PWM_CH, duty);
    }
}

void motor_set_direction(uint8_t motor_id, uint8_t direction)
{
    /*
     * direction=0：TB6612短刹（IN1=IN2=1）
     * direction=1：前进
     * direction=2：后退
     */
    if (motor_id == H2026_MOTOR_LEFT_ID) {
        if (direction == 0U) {
            gpio_high(H2026_MOTOR_AIN1_PIN);
            gpio_high(H2026_MOTOR_AIN2_PIN);
        } else if (direction == 1U) {
            gpio_low(H2026_MOTOR_AIN1_PIN);
            gpio_high(H2026_MOTOR_AIN2_PIN);
        } else {
            gpio_high(H2026_MOTOR_AIN1_PIN);
            gpio_low(H2026_MOTOR_AIN2_PIN);
        }
    } else if (motor_id == H2026_MOTOR_RIGHT_ID) {
        if (direction == 0U) {
            gpio_high(H2026_MOTOR_BIN1_PIN);
            gpio_high(H2026_MOTOR_BIN2_PIN);
        } else if (direction == 1U) {
            gpio_low(H2026_MOTOR_BIN1_PIN);
            gpio_high(H2026_MOTOR_BIN2_PIN);
        } else {
            gpio_high(H2026_MOTOR_BIN1_PIN);
            gpio_low(H2026_MOTOR_BIN2_PIN);
        }
    }
}

void motor_set_forward(void)
{
    motor_set_direction(H2026_MOTOR_LEFT_ID, 1U);
    motor_set_direction(H2026_MOTOR_RIGHT_ID, 1U);
}

void motor_set_target_speed(float left_speed, float right_speed)
{
    target_speed_1 = left_speed;
    target_speed_2 = right_speed;
}

void motor_set_enabled(uint8_t enabled)
{
    if (enabled != 0U) {
        motor_enabled = 1U;
        return;
    }

    motor_enabled = 0U;
    target_speed_1 = 0.0f;
    target_speed_2 = 0.0f;
    reset_pi_state();
    motor_set_duty(H2026_MOTOR_LEFT_ID, 0U);
    motor_set_duty(H2026_MOTOR_RIGHT_ID, 0U);
    motor_set_direction(H2026_MOTOR_LEFT_ID, 0U);
    motor_set_direction(H2026_MOTOR_RIGHT_ID, 0U);
}

void motor_stop_all(void)
{
    motor_set_enabled(0U);
}

void motor_init(void)
{
    gpio_init(H2026_MOTOR_AIN1_PIN, GPO, GPIO_HIGH, GPO_PUSH_PULL);
    gpio_init(H2026_MOTOR_AIN2_PIN, GPO, GPIO_HIGH, GPO_PUSH_PULL);
    gpio_init(H2026_MOTOR_BIN1_PIN, GPO, GPIO_HIGH, GPO_PUSH_PULL);
    gpio_init(H2026_MOTOR_BIN2_PIN, GPO, GPIO_HIGH, GPO_PUSH_PULL);

    pwm_init(H2026_MOTOR1_PWM_CH, H2026_MOTOR_PWM_FREQ, 0U);
    pwm_init(H2026_MOTOR2_PWM_CH, H2026_MOTOR_PWM_FREQ, 0U);

    /*
     * 只使用A相上升沿计数。GROUP1_IRQHandler由逐飞EXTI框架
     * 把PA25/PA26中断分发到下面两个回调。
     */
    exti_init(H2026_LEFT_ENCODER_A_PIN,
              EXTI_TRIGGER_RISING,
              left_encoder_callback,
              NULL);
    exti_init(H2026_RIGHT_ENCODER_A_PIN,
              EXTI_TRIGGER_RISING,
              right_encoder_callback,
              NULL);

    motor_reset_distance();
    motor_stop_all();
}

void motor_reset_distance(void)
{
    uint32 primask;

    primask = interrupt_global_disable();
    left_period_count = 0U;
    right_period_count = 0U;
    left_total_count = 0U;
    right_total_count = 0U;
    interrupt_global_enable(primask);

    speed_1 = 0.0f;
    speed_2 = 0.0f;
    reset_pi_state();
}

float motor_get_average_distance_mm(void)
{
    float average_count;
    float millimeter_per_count;

    average_count =
        ((float)left_total_count + (float)right_total_count) * 0.5f;
    millimeter_per_count =
        H2026_PI * H2026_WHEEL_DIAMETER_MM /
        (float)H2026_ENCODER_PULSES_PER_REV;

    return average_count * millimeter_per_count;
}

static void capture_encoder_counts(uint32_t *left_count,
                                   uint32_t *right_count)
{
    uint32 primask;

    /*
     * 读取和清零构成一个临界区，避免恰好在两条语句之间到来的
     * 编码器脉冲被清掉。
     */
    primask = interrupt_global_disable();
    *left_count = left_period_count;
    *right_count = right_period_count;
    left_period_count = 0U;
    right_period_count = 0U;
    interrupt_global_enable(primask);

    left_total_count += *left_count;
    right_total_count += *right_count;
}

static void update_measured_speed(uint32_t left_count,
                                  uint32_t right_count)
{
    float speed_scale;

    speed_scale =
        H2026_PI * H2026_WHEEL_DIAMETER_MM *
        (1000.0f / (float)H2026_CONTROL_PERIOD_MS) /
        (float)H2026_ENCODER_PULSES_PER_REV;

    speed_1 = (float)left_count * speed_scale;
    speed_2 = (float)right_count * speed_scale;
}

static void update_speed_pi(void)
{
    float error_1;
    float error_2;

    error_1 = target_speed_1 - speed_1;
    error_2 = target_speed_2 - speed_2;

    /* 增量式PI：ΔPWM=Kp×(e-e_last)+Ki×e。 */
    pwm_1_duty +=
        (int32_t)(h2026_tuning.motor_speed_kp *
                      (error_1 - last_error_1) +
                  h2026_tuning.motor_speed_ki * error_1);
    pwm_2_duty +=
        (int32_t)(h2026_tuning.motor_speed_kp *
                      (error_2 - last_error_2) +
                  h2026_tuning.motor_speed_ki * error_2);

    last_error_1 = error_1;
    last_error_2 = error_2;
    pwm_1_duty = limit_duty(pwm_1_duty);
    pwm_2_duty = limit_duty(pwm_2_duty);

    motor_set_duty(H2026_MOTOR_LEFT_ID, (uint32_t)pwm_1_duty);
    motor_set_duty(H2026_MOTOR_RIGHT_ID, (uint32_t)pwm_2_duty);
}

void motor_speed_control_update(void)
{
    uint32_t left_count;
    uint32_t right_count;

    capture_encoder_counts(&left_count, &right_count);
    update_measured_speed(left_count, right_count);

    if (motor_enabled == 0U) {
        motor_set_duty(H2026_MOTOR_LEFT_ID, 0U);
        motor_set_duty(H2026_MOTOR_RIGHT_ID, 0U);
        return;
    }

    update_speed_pi();
}
