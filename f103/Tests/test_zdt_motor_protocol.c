#include <assert.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>

#include "zdt_motor.h"

static uint8_t s_frame[16];
static uint16_t s_length;

void ZDT_UART2_Init(void)
{
}

bool ZDT_UART2_Send(const uint8_t *data, uint16_t length)
{
    assert(length <= sizeof(s_frame));
    memcpy(s_frame, data, length);
    s_length = length;
    return true;
}

int main(void)
{
    const uint8_t expected_positive[] = {
        0x01U, 0xF6U, 0x00U, 0x00U, 0x19U, 0x14U, 0x00U, 0x6BU
    };
    const uint8_t expected_negative[] = {
        0x01U, 0xF6U, 0x01U, 0x00U, 0x0CU, 0x14U, 0x00U, 0x6BU
    };
    const uint8_t expected_nearest_home[] = {
        0x01U, 0x9AU, 0x00U, 0x00U, 0x6BU
    };

    assert(ZDT_MotorJogRPM(25.0f));
    assert(s_length == sizeof(expected_positive));
    assert(memcmp(s_frame, expected_positive, s_length) == 0);

    assert(ZDT_MotorJogRPM(-12.0f));
    assert(s_length == sizeof(expected_negative));
    assert(memcmp(s_frame, expected_negative, s_length) == 0);

    assert(ZDT_MotorTriggerNearestHome());
    assert(s_length == sizeof(expected_nearest_home));
    assert(memcmp(s_frame, expected_nearest_home, s_length) == 0);

    puts("ZDT Emm jog protocol tests passed");
    return 0;
}
