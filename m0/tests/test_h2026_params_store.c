#include <assert.h>
#include <stdio.h>
#include <string.h>

#include "h2026_balance_link.h"
#include "h2026_link_protocol.h"
#include "h2026_params_store.h"
#include "h2026_tuning.h"
#include "zf_driver_flash.h"

volatile h2026_tuning_t h2026_tuning;

static uint32 s_flash[2][FLASH_DATA_BUFFER_SIZE];
static uint8 s_flash_written[2];
static uint8 s_flash_write_fail;
static uint8 s_balance_online;
static float s_last_balance_value[H2026_PARAM_MOTOR_SIGN + 1U];

uint32 interrupt_global_disable(void)
{
    return 0U;
}

void interrupt_global_enable(uint32 primask)
{
    (void)primask;
}

void h2026_tuning_restore_defaults(void)
{
    memset((void *)&h2026_tuning, 0, sizeof(h2026_tuning));
    h2026_tuning.base_speed = 350.0f;
}

uint8 flash_write_page(uint32 sector_num,
                       uint32 page_num,
                       const uint32 *buffer,
                       uint16 length)
{
    assert(sector_num == 5U);
    assert(page_num < 2U);
    assert(length <= FLASH_DATA_BUFFER_SIZE);
    if (s_flash_write_fail != 0U) return 1U;
    memset(s_flash[page_num], 0xFF, sizeof(s_flash[page_num]));
    memcpy(s_flash[page_num], buffer, (size_t)length * sizeof(uint32));
    s_flash_written[page_num] = 1U;
    return 0U;
}

void flash_read_page(uint32 sector_num,
                     uint32 page_num,
                     uint32 *buffer,
                     uint16 length)
{
    assert(sector_num == 5U);
    assert(page_num < 2U);
    assert(length <= FLASH_DATA_BUFFER_SIZE);
    if (s_flash_written[page_num] == 0U) {
        memset(buffer, 0xFF, (size_t)length * sizeof(uint32));
    } else {
        memcpy(buffer,
               s_flash[page_num],
               (size_t)length * sizeof(uint32));
    }
}

uint8_t h2026_balance_link_is_online(uint32_t uptime_ms)
{
    (void)uptime_ms;
    return s_balance_online;
}

uint8_t h2026_balance_link_send_parameter(uint8_t parameter_id,
                                          float value)
{
    assert(parameter_id <= H2026_PARAM_MOTOR_SIGN);
    s_last_balance_value[parameter_id] = value;
    return 1U;
}

static void ReplayWholeBalanceProfile(void)
{
    uint32_t now_ms;

    s_balance_online = 1U;
    for (now_ms = 0U; now_ms <= 400U; now_ms += 30U) {
        h2026_params_store_service(now_ms);
    }
}

int main(void)
{
    h2026_tuning_restore_defaults();
    h2026_params_store_init();
    assert(h2026_params_store_has_saved_profile() == 0U);
    assert(h2026_params_store_get_status() ==
           H2026_PARAMS_STATUS_DEFAULTS);

    h2026_tuning.base_speed = 400.0f;
    h2026_params_store_mark_dirty();
    assert(h2026_params_store_set_balance_parameter(
               H2026_PARAM_MAX_RPM, 20.0f) != 0U);
    assert(h2026_params_store_is_dirty() != 0U);
    assert(h2026_params_store_save() != 0U);
    assert(h2026_params_store_get_sequence() == 1U);
    assert(h2026_params_store_is_dirty() == 0U);

    h2026_tuning.base_speed = 250.0f;
    assert(h2026_params_store_set_balance_parameter(
               H2026_PARAM_MAX_RPM, 30.0f) != 0U);
    assert(h2026_params_store_load() != 0U);
    assert(h2026_tuning.base_speed == 400.0f);
    ReplayWholeBalanceProfile();
    assert(s_last_balance_value[H2026_PARAM_MAX_RPM] == 20.0f);

    h2026_tuning.base_speed = 410.0f;
    h2026_params_store_mark_dirty();
    assert(h2026_params_store_save() != 0U);
    assert(h2026_params_store_get_sequence() == 2U);

    /* Corrupt the newest B slot; the previous A slot must still load. */
    s_flash[1][2] ^= 0x00000001UL;
    h2026_tuning_restore_defaults();
    h2026_params_store_init();
    assert(h2026_params_store_get_sequence() == 1U);
    assert(h2026_tuning.base_speed == 400.0f);

    s_flash_write_fail = 1U;
    h2026_tuning.base_speed = 420.0f;
    h2026_params_store_mark_dirty();
    assert(h2026_params_store_save() == 0U);
    assert(h2026_params_store_get_status() ==
           H2026_PARAMS_STATUS_SAVE_FAILED);
    assert(h2026_params_store_is_dirty() != 0U);

    puts("H2026 parameter persistence tests passed");
    return 0;
}
