#ifndef __LED_H
#define __LED_H

#include "zf_driver_gpio.h"

void LED_Init(void);
void LED_Open(void);
void LED_Close(void);
void LED_Flash(void);

#endif