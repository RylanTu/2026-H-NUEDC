#include "h2026_buzzer.h"

#include "h2026_config.h"

static volatile uint16_t buzzer_remaining_ticks = 0U;

static void buzzer_set_active(uint8_t active)
{
    uint8_t output_level;

    if (active != 0U) {
        output_level = H2026_BUZZER_ACTIVE_LEVEL;
    } else {
        output_level =
            (H2026_BUZZER_ACTIVE_LEVEL == 0U) ? 1U : 0U;
    }

    gpio_set_level(H2026_BUZZER_PIN, output_level);
}

void h2026_buzzer_init(void)
{
    uint8_t inactive_level;

    inactive_level =
        (H2026_BUZZER_ACTIVE_LEVEL == 0U) ? 1U : 0U;

    /*
     * 原理图中蜂鸣器控制脚为PA7，并由用户确认低电平有效。
     * 初始化时先输出高电平，防止上电或初始化期间误鸣。
     */
    gpio_init(H2026_BUZZER_PIN,
              GPO,
              inactive_level,
              GPO_PUSH_PULL);
    buzzer_remaining_ticks = 0U;
}

void h2026_buzzer_beep_once(void)
{
#if H2026_BUZZER_BEEP_TIME_MS == 0U
    h2026_buzzer_stop();
#else
    /*
     * 向上取整成10 ms控制周期，确保实际鸣响时间不会短于配置值。
     * 再次触发时从头计时，但不会使用阻塞式system_delay_ms()。
     */
    buzzer_remaining_ticks =
        (uint16_t)((H2026_BUZZER_BEEP_TIME_MS +
                    H2026_CONTROL_PERIOD_MS - 1U) /
                   H2026_CONTROL_PERIOD_MS);
    buzzer_set_active(1U);
#endif
}

void h2026_buzzer_tick_10ms(void)
{
    if (buzzer_remaining_ticks == 0U) {
        return;
    }

    buzzer_remaining_ticks--;
    if (buzzer_remaining_ticks == 0U) {
        buzzer_set_active(0U);
    }
}

void h2026_buzzer_stop(void)
{
    buzzer_remaining_ticks = 0U;
    buzzer_set_active(0U);
}

uint8_t h2026_buzzer_is_active(void)
{
    return (buzzer_remaining_ticks != 0U) ? 1U : 0U;
}
