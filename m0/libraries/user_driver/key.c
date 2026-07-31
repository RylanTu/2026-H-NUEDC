#include "key.h"

#include "h2026_config.h"

typedef struct {
    uint8_t stable_level;
    uint8_t debounce_ticks;
} key_filter_t;

#define BOARD_KEY_COUNT 4U

/* K1～K4的顺序必须与board_key_event_bits保持一致。 */
static const gpio_pin_enum board_key_pins[BOARD_KEY_COUNT] = {
    H2026_KEY1_PIN,
    H2026_KEY2_PIN,
    H2026_KEY3_PIN,
    H2026_KEY4_PIN
};

static const uint8_t board_key_event_bits[BOARD_KEY_COUNT] = {
    BOARD_KEY_EVENT_K1,
    BOARD_KEY_EVENT_K2,
    BOARD_KEY_EVENT_K3,
    BOARD_KEY_EVENT_K4
};

static key_filter_t board_key_filters[BOARD_KEY_COUNT];

static uint8_t update_one_key(gpio_pin_enum pin, key_filter_t *filter)
{
    uint8_t raw_level;

    raw_level = (uint8_t)gpio_get_level(pin);
    if (raw_level == filter->stable_level) {
        filter->debounce_ticks = 0U;
        return 0U;
    }

    if (filter->debounce_ticks < H2026_KEY_DEBOUNCE_TICKS) {
        filter->debounce_ticks++;
    }

    if (filter->debounce_ticks < H2026_KEY_DEBOUNCE_TICKS) {
        return 0U;
    }

    filter->stable_level = raw_level;
    filter->debounce_ticks = 0U;

    /* 只在稳定状态从“松开”变化为“按下”时产生一次事件。 */
    return (raw_level == H2026_KEY_ACTIVE_LEVEL) ? 1U : 0U;
}

void board_key_init(void)
{
    uint8_t index;

    for (index = 0U; index < BOARD_KEY_COUNT; index++) {
        /*
         * 按键另一端接GND，因此必须启用内部上拉。
         * 松开读取为1，按下读取为0。
         */
        gpio_init(board_key_pins[index], GPI, GPIO_HIGH, GPI_PULL_UP);

        board_key_filters[index].stable_level =
            (uint8_t)gpio_get_level(board_key_pins[index]);
        board_key_filters[index].debounce_ticks = 0U;
    }
}

uint8_t board_key_scan_10ms(void)
{
    uint8_t event = BOARD_KEY_EVENT_NONE;
    uint8_t index;

    for (index = 0U; index < BOARD_KEY_COUNT; index++) {
        if (update_one_key(board_key_pins[index],
                           &board_key_filters[index]) != 0U) {
            event |= board_key_event_bits[index];
        }
    }

    return event;
}
