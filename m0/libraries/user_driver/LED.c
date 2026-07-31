#include "LED.h"
#include "zf_driver_delay.h"

#define LED_PIN (A14)

void LED_Init(void)
{
    gpio_init(LED_PIN, GPO, GPIO_LOW, GPO_PUSH_PULL);
}

void LED_Open(void)
{
    gpio_high(LED_PIN);
}

void LED_Close(void)
{
    gpio_low(LED_PIN);
}

void LED_Flash(void)
{
    gpio_high(LED_PIN);
    system_delay_ms(500);
    gpio_low(LED_PIN);
    system_delay_ms(500);
}