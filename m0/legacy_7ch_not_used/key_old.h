#ifndef KEY_H
#define KEY_H

#include "zf_common_headfile.h"

#define KEY9_PIN            (B6)
#define KEY10_PIN           (B7)

extern int status;

uint8_t get_key_state(uint32_t key);

#endif