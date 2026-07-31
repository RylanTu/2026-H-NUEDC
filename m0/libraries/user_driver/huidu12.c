#include "huidu12.h"

/* 归一化后的状态：1=黑线，0=白底。 */
volatile uint8_t huidu12_value[H2026_HUIDU12_SENSOR_COUNT] = {0U};
volatile uint8_t huidu12_black_count = 0U;
volatile uint8_t huidu12_max_black_run = 0U;
volatile uint8_t huidu12_line_valid = 0U;
volatile float huidu12_raw_error = 0.0f;

/* 数组顺序必须与车头看过去的S1~S12物理顺序一致。 */
static const gpio_pin_enum huidu12_pins[H2026_HUIDU12_SENSOR_COUNT] = {
    H2026_HUIDU12_S1_PIN,
    H2026_HUIDU12_S2_PIN,
    H2026_HUIDU12_S3_PIN,
    H2026_HUIDU12_S4_PIN,
    H2026_HUIDU12_S5_PIN,
    H2026_HUIDU12_S6_PIN,
    H2026_HUIDU12_S7_PIN,
    H2026_HUIDU12_S8_PIN,
    H2026_HUIDU12_S9_PIN,
    H2026_HUIDU12_S10_PIN,
    H2026_HUIDU12_S11_PIN,
    H2026_HUIDU12_S12_PIN
};

/*
 * 相邻探头权重相差100；偶数路模块的几何中心位于S6与S7之间。
 * 负误差表示黑线在传感器左侧，正误差表示黑线在右侧。
 */
static const int16_t huidu12_weights[H2026_HUIDU12_SENSOR_COUNT] = {
    -780, -600, -440, -290, -150, -50,
      50,  150,  290,  440,  600, 780
};

void huidu12_init(void)
{
    uint8_t index;

    for (index = 0U; index < H2026_HUIDU12_SENSOR_COUNT; index++) {
        gpio_init(huidu12_pins[index], GPI, GPIO_LOW, GPI_FLOATING_IN);
        huidu12_value[index] = 0U;
    }

    huidu12_black_count = 0U;
    huidu12_max_black_run = 0U;
    huidu12_line_valid = 0U;
    huidu12_raw_error = 0.0f;
}

void huidu12_update(void)
{
    uint8_t index;
    uint8_t level;
    uint8_t current_run = 0U;
    int32_t weighted_sum = 0;

    huidu12_black_count = 0U;
    huidu12_max_black_run = 0U;

    for (index = 0U; index < H2026_HUIDU12_SENSOR_COUNT; index++) {
        level = (uint8_t)gpio_get_level(huidu12_pins[index]);
        huidu12_value[index] =
            (level == H2026_HUIDU12_BLACK_LEVEL) ? 1U : 0U;

        if (huidu12_value[index] != 0U) {
            huidu12_black_count++;
            current_run++;
            weighted_sum += huidu12_weights[index];
            if (current_run > huidu12_max_black_run) {
                huidu12_max_black_run = current_run;
            }
        } else {
            current_run = 0U;
        }
    }

    if ((huidu12_black_count == 0U) ||
        (huidu12_black_count > H2026_HUIDU12_MAX_TRACK_BLACK)) {
        huidu12_line_valid = 0U;
        huidu12_raw_error = 0.0f;
        return;
    }

    huidu12_raw_error =
        (float)weighted_sum / (float)huidu12_black_count;
    huidu12_line_valid = 1U;
}

uint8_t huidu12_is_start_line(void)
{
    /*
     * 使用“最长连续黑色探头数”，比单纯统计黑色总数更不容易把
     * 零散干扰或弯道边缘误判为A点横向启停线。
     */
    return (huidu12_max_black_run >= H2026_START_LINE_MIN_RUN) ? 1U : 0U;
}
