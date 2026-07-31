#include "key.h"

int status = 0;

uint8_t get_key_state(uint32_t key)
{
    return gpio_get_level((gpio_pin_enum)key);
}

uint32_t counter_1_A = 0;
uint32_t counter_2_A = 0;

static void encoder_1_callback(uint32_t flag, void *ptr)
{
    (void)flag;
    (void)ptr;
    counter_1_A++;
}

static void encoder_2_callback(uint32_t flag, void *ptr)
{
    (void)flag;
    (void)ptr;
    counter_2_A++;
}

static void key9_callback(uint32_t flag, void *ptr)
{
    (void)flag;
    (void)ptr;
    status = (status + 1) % 3;
}

static void key10_callback(uint32_t flag, void *ptr)
{
    (void)flag;
    (void)ptr;
    status = (status + 3 - 1) % 3;
}

void key_encoder_init(void)
{
    exti_init((gpio_pin_enum)KEY9_PIN,  EXTI_TRIGGER_FALLING, key9_callback,  NULL);
    exti_init((gpio_pin_enum)KEY10_PIN, EXTI_TRIGGER_FALLING, key10_callback, NULL);
    exti_init((gpio_pin_enum)A25,       EXTI_TRIGGER_RISING,  encoder_1_callback, NULL);
    exti_init((gpio_pin_enum)A26,       EXTI_TRIGGER_RISING,  encoder_2_callback, NULL);
}