#include "motor.h"

void motor_init(uint8_t motor_id)
{
    if (motor_id == 1) {
        gpio_init(DC_MOTOR_AIN1_PIN, GPO, 0, GPO_PUSH_PULL);
        gpio_init(DC_MOTOR_AIN2_PIN, GPO, 0, GPO_PUSH_PULL);
        gpio_high(DC_MOTOR_AIN1_PIN);
        gpio_high(DC_MOTOR_AIN2_PIN);
        pwm_init(MOTOR1_PWM_CH, MOTOR_PWM_FREQ, 0);
    }
    else if (motor_id == 2) {
        gpio_init(DC_MOTOR_BIN1_PIN, GPO, 0, GPO_PUSH_PULL);
        gpio_init(DC_MOTOR_BIN2_PIN, GPO, 0, GPO_PUSH_PULL);
        gpio_high(DC_MOTOR_BIN1_PIN);
        gpio_high(DC_MOTOR_BIN2_PIN);
        pwm_init(MOTOR2_PWM_CH, MOTOR_PWM_FREQ, 0);
    }

    key_encoder_init();
}

int limit_duty(int duty)
{
    if (duty > MOTOR_PWM_DUTY_MAX) {
        duty = MOTOR_PWM_DUTY_MAX;
    }
    if (duty < 0) {
        duty = 0;
    }
    return duty;
}

void motor_set_duty(uint8_t motor_id, uint32_t duty)
{
    duty = (uint32_t)limit_duty((int)duty);
    if (motor_id == 1) {
        pwm_set_duty(MOTOR1_PWM_CH, duty);
    }
    else if (motor_id == 2) {
        pwm_set_duty(MOTOR2_PWM_CH, duty);
    }
}

void motor_set_direction(uint8_t motor_id, uint8_t direction)
{
    if (motor_id == 1) {
        if (direction == 0) {
            gpio_high(DC_MOTOR_AIN1_PIN);
            gpio_high(DC_MOTOR_AIN2_PIN);
        }
        else if (direction == 1) {
            gpio_low(DC_MOTOR_AIN1_PIN);
            gpio_high(DC_MOTOR_AIN2_PIN);
        }
        else if (direction == 2) {
            gpio_high(DC_MOTOR_AIN1_PIN);
            gpio_low(DC_MOTOR_AIN2_PIN);
        }
    }
    else if (motor_id == 2) {
        if (direction == 0) {
            gpio_high(DC_MOTOR_BIN1_PIN);
            gpio_high(DC_MOTOR_BIN2_PIN);
        }
        else if (direction == 1) {
            gpio_low(DC_MOTOR_BIN1_PIN);
            gpio_high(DC_MOTOR_BIN2_PIN);
        }
        else if (direction == 2) {
            gpio_high(DC_MOTOR_BIN1_PIN);
            gpio_low(DC_MOTOR_BIN2_PIN);
        }
    }
}

extern uint32_t counter_1_A;
float speed_1 = 0;

extern uint32_t counter_2_A;
float speed_2 = 0;

void calculate_speed(uint8_t motor_id)
{
    if (motor_id == 1) {
        speed_1 = (float)counter_2_A / MOTOR_BIANMAQI * PI * MOTOR_WHEEL_D * 100;
        counter_2_A = 0;
    }
    if (motor_id == 2) {
        speed_2 = (float)counter_1_A / MOTOR_BIANMAQI * PI * MOTOR_WHEEL_D * 100;
        counter_1_A = 0;
    }
}

float kp = PID_KP;
float ki = PID_KI;

int PWM_1_duty = 0;
float target_speed_1 = TRACK_SPEED_INIT;
float last_error_1 = 0;
float current_error_1 = 0;

int PWM_2_duty = 0;
float target_speed_2 = TRACK_SPEED_INIT;
float last_error_2 = 0;
float current_error_2 = 0;

void DC_MOTOR_PID(uint8_t motor_id)
{
    float error;
    if (motor_id == 1) {
        error = target_speed_1 - speed_1;
        current_error_1 = error;
        PWM_1_duty += (int)(kp * (current_error_1 - last_error_1) + ki * current_error_1);
        last_error_1 = current_error_1;
        PWM_1_duty = limit_duty(PWM_1_duty);
        motor_set_duty(motor_id, (uint32_t)PWM_1_duty);
    }
    if (motor_id == 2) {
        error = target_speed_2 - speed_2;
        current_error_2 = error;
        PWM_2_duty += (int)(kp * (current_error_2 - last_error_2) + ki * current_error_2);
        last_error_2 = current_error_2;
        PWM_2_duty = limit_duty(PWM_2_duty);
        motor_set_duty(motor_id, (uint32_t)PWM_2_duty);
    }
}

static void motor_pid_callback(uint32_t flag, void *ptr)
{
    (void)flag;
    (void)ptr;
    adjust_motor();
    calculate_speed(1);
    DC_MOTOR_PID(1);
    calculate_speed(2);
    DC_MOTOR_PID(2);
}

void motor_pid_timer_init(void)
{
    pit_ms_init(MOTOR_PID_PIT, MOTOR_PID_PERIOD_MS, motor_pid_callback, NULL);
}

