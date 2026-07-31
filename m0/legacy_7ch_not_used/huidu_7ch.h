#ifndef HUIDU_H
#define HUIDU_H

#include "zf_common_headfile.h"
#include "motor.h"

#define HUIDU_L2_PIN        (B5)
#define HUIDU_L12_PIN       (B15)
#define HUIDU_L1_PIN        (A10)
#define HUIDU_M_PIN         (B16)
#define HUIDU_R1_PIN        (A11)
#define HUIDU_R12_PIN       (B12)
#define HUIDU_R2_PIN        (B13)

extern uint8_t huidu_value[7];

void huidu_init(void);
void huidu_get_value(void);
void adjust_motor(void);

#endif