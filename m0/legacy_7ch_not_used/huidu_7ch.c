#include "huidu.h"

uint8_t huidu_value[] = {0, 0, 0, 0, 0, 0, 0};

void huidu_init(void)
{
    gpio_init(HUIDU_L2_PIN,  GPI, 0, GPI_FLOATING_IN);
    gpio_init(HUIDU_L12_PIN, GPI, 0, GPI_FLOATING_IN);
    gpio_init(HUIDU_L1_PIN,  GPI, 0, GPI_FLOATING_IN);
    gpio_init(HUIDU_M_PIN,   GPI, 0, GPI_FLOATING_IN);
    gpio_init(HUIDU_R1_PIN,  GPI, 0, GPI_FLOATING_IN);
    gpio_init(HUIDU_R12_PIN, GPI, 0, GPI_FLOATING_IN);
    gpio_init(HUIDU_R2_PIN,  GPI, 0, GPI_FLOATING_IN);
}

void huidu_get_value(void)
{
    huidu_value[0] = gpio_get_level(HUIDU_L2_PIN);
    huidu_value[1] = gpio_get_level(HUIDU_L12_PIN);
    huidu_value[2] = gpio_get_level(HUIDU_L1_PIN);
    huidu_value[3] = gpio_get_level(HUIDU_M_PIN);
    huidu_value[4] = gpio_get_level(HUIDU_R1_PIN);
    huidu_value[5] = gpio_get_level(HUIDU_R12_PIN);
    huidu_value[6] = gpio_get_level(HUIDU_R2_PIN);
}

extern float target_speed_1;
extern float target_speed_2;

float target_speed_5[] = {
    TRACK_SPEED_SHARP_TURN,
    TRACK_SPEED_SLOW_TURN,
    TRACK_SPEED_BASE,
    TRACK_SPEED_MED_TURN,
    TRACK_SPEED_FAST_TURN
};

/*===========================================================================
 * Ö±½Ç×ªÍä×´Ì¬»ú
 *===========================================================================*/
typedef enum {
    CORNER_STATE_IDLE = 0,
    CORNER_STATE_ADVANCE,
    CORNER_STATE_TURN_LEFT,
    CORNER_STATE_TURN_RIGHT,
    CORNER_STATE_EXIT,
    CORNER_STATE_FAILED
} corner_state_t;

static corner_state_t corner_state = CORNER_STATE_IDLE;
static uint16_t corner_state_ticks = 0;
static uint16_t corner_lockout_ticks = 0;
static uint8_t corner_confirm_ticks = 0;
static uint8_t reacquire_ticks = 0;
static uint8_t center_has_left_line = 0;

static uint8_t get_black_count(void)
{
    uint8_t i;
    uint8_t count = 0;
    for (i = 0; i < 7; i++) {
        count += huidu_value[i];
    }
    return count;
}

static uint8_t is_left_corner(uint8_t black_count)
{
    uint8_t left_area_count;
    left_area_count = huidu_value[0] + huidu_value[1] + huidu_value[2] + huidu_value[3];
    if (left_area_count >= CORNER_BLACK_COUNT_THRESHOLD) {
        return 1;
    }
    return 0;
}

static uint8_t is_right_corner(uint8_t black_count)
{
    uint8_t right_area_count;
    right_area_count = huidu_value[3] + huidu_value[4] + huidu_value[5] + huidu_value[6];
    if (right_area_count >= CORNER_BLACK_COUNT_THRESHOLD) {
        return 1;
    }
    return 0;
}

static uint8_t handle_corner(void)
{
    uint8_t black_count = get_black_count();
    uint8_t narrow_center_line;
    uint8_t is_left;
    uint8_t is_right;

    if (corner_state == CORNER_STATE_IDLE) {
        if (corner_lockout_ticks > 0) {
            corner_lockout_ticks--;
            return 0;
        }

        is_left  = is_left_corner(black_count);
        is_right = is_right_corner(black_count);

        if (is_left || is_right) {
            corner_confirm_ticks++;
            motor_set_direction(1, 1);
            motor_set_direction(2, 1);
            target_speed_1 = CORNER_SPEED_ADVANCE;
            target_speed_2 = CORNER_SPEED_ADVANCE;
            if (corner_confirm_ticks >= CORNER_DETECT_CONFIRM_TICKS) {
                corner_state = CORNER_STATE_ADVANCE;
                corner_state_ticks = 0;
                corner_confirm_ticks = 0;
                if (is_left && !is_right) {
                    corner_state = CORNER_STATE_ADVANCE;
                } else if (!is_left && is_right) {
                    corner_state = CORNER_STATE_ADVANCE;
                }
            }
            return 1;
        }
        corner_confirm_ticks = 0;
        return 0;
    }

    if (corner_state == CORNER_STATE_ADVANCE) {
        motor_set_direction(1, 1);
        motor_set_direction(2, 1);
        target_speed_1 = CORNER_SPEED_ADVANCE;
        target_speed_2 = CORNER_SPEED_ADVANCE;
        corner_state_ticks++;
        if (corner_state_ticks >= CORNER_ADVANCE_TICKS) {
            is_left  = is_left_corner(black_count);
            is_right = is_right_corner(black_count);
            if (is_left && !is_right) {
                corner_state = CORNER_STATE_TURN_LEFT;
            } else if (!is_left && is_right) {
                corner_state = CORNER_STATE_TURN_RIGHT;
            } else {
                corner_state = CORNER_STATE_TURN_LEFT;
            }
            corner_state_ticks = 0;
            reacquire_ticks = 0;
            center_has_left_line = 0;
        }
        return 1;
    }

    if (corner_state == CORNER_STATE_TURN_LEFT) {
        motor_set_direction(1, CORNER_TURN_LEFT_M1_DIR);
        motor_set_direction(2, CORNER_TURN_LEFT_M2_DIR);
        target_speed_1 = CORNER_SPEED_TURN;
        target_speed_2 = CORNER_SPEED_TURN;
        corner_state_ticks++;
        if (huidu_value[3] == 0) {
            center_has_left_line = 1;
        }
        narrow_center_line = (huidu_value[3] == 1) && (black_count <= 3);
        if ((corner_state_ticks >= CORNER_TURN_MIN_TICKS) &&
            narrow_center_line &&
            (center_has_left_line ||
             (corner_state_ticks >= CORNER_TURN_FALLBACK_TICKS))) {
            reacquire_ticks++;
        } else {
            reacquire_ticks = 0;
        }
        if (reacquire_ticks >= CORNER_REACQUIRE_TICKS) {
            corner_state = CORNER_STATE_EXIT;
            corner_state_ticks = 0;
            motor_set_direction(1, 1);
            motor_set_direction(2, 1);
        } else if (corner_state_ticks >= CORNER_TURN_TIMEOUT_TICKS) {
            corner_state = CORNER_STATE_FAILED;
        }
        return 1;
    }

    if (corner_state == CORNER_STATE_TURN_RIGHT) {
        motor_set_direction(1, CORNER_TURN_RIGHT_M1_DIR);
        motor_set_direction(2, CORNER_TURN_RIGHT_M2_DIR);
        target_speed_1 = CORNER_SPEED_TURN;
        target_speed_2 = CORNER_SPEED_TURN;
        corner_state_ticks++;
        if (huidu_value[3] == 0) {
            center_has_left_line = 1;
        }
        narrow_center_line = (huidu_value[3] == 1) && (black_count <= 3);
        if ((corner_state_ticks >= CORNER_TURN_MIN_TICKS) &&
            narrow_center_line &&
            (center_has_left_line ||
             (corner_state_ticks >= CORNER_TURN_FALLBACK_TICKS))) {
            reacquire_ticks++;
        } else {
            reacquire_ticks = 0;
        }
        if (reacquire_ticks >= CORNER_REACQUIRE_TICKS) {
            corner_state = CORNER_STATE_EXIT;
            corner_state_ticks = 0;
            motor_set_direction(1, 1);
            motor_set_direction(2, 1);
        } else if (corner_state_ticks >= CORNER_TURN_TIMEOUT_TICKS) {
            corner_state = CORNER_STATE_FAILED;
        }
        return 1;
    }

    if (corner_state == CORNER_STATE_EXIT) {
        motor_set_direction(1, 1);
        motor_set_direction(2, 1);
        target_speed_1 = CORNER_SPEED_ADVANCE;
        target_speed_2 = CORNER_SPEED_ADVANCE;
        corner_state_ticks++;
        if (corner_state_ticks >= CORNER_EXIT_TICKS) {
            corner_state = CORNER_STATE_IDLE;
            corner_state_ticks = 0;
            corner_lockout_ticks = CORNER_LOCKOUT_TICKS;
        }
        return 1;
    }

    target_speed_1 = 0;
    target_speed_2 = 0;
    motor_set_direction(1, 0);
    motor_set_direction(2, 0);
    return 1;
}

void adjust_motor(void)
{
    huidu_get_value();
    if (handle_corner()) {
        return;
    }

    if (huidu_value[0] == 0 && huidu_value[1] == 0 && huidu_value[2] == 0 &&
        huidu_value[3] == 0 && huidu_value[4] == 0 && huidu_value[5] == 0 &&
        huidu_value[6] == 0)
    {
        motor_set_direction(1, 1);
        motor_set_direction(2, 1);
        float min_speed = target_speed_1 < target_speed_2 ? target_speed_1 : target_speed_2;
        target_speed_1 = min_speed;
        target_speed_2 = min_speed;
    }
    else if (huidu_value[0] == 1 && huidu_value[1] == 1 && huidu_value[2] == 1 &&
             huidu_value[3] == 1 && huidu_value[4] == 1 && huidu_value[5] == 1 &&
             huidu_value[6] == 1)
    {
        motor_set_direction(1, 1);
        motor_set_direction(2, 1);
        target_speed_1 = target_speed_5[2];
        target_speed_2 = target_speed_5[2];
    }
    else if (huidu_value[0] == 0 && huidu_value[1] == 0 && huidu_value[2] == 0 &&
             huidu_value[3] == 1 && huidu_value[4] == 0 && huidu_value[5] == 0 &&
             huidu_value[6] == 0)
    {
        motor_set_direction(1, 1);
        motor_set_direction(2, 1);
        float min_speed = target_speed_1 < target_speed_2 ? target_speed_1 : target_speed_2;
        target_speed_1 = min_speed;
        target_speed_2 = min_speed;
    }
    else if (huidu_value[1] == 0 && huidu_value[2] == 1)
    {
        target_speed_1 = target_speed_5[2];
        target_speed_2 = target_speed_5[3];
    }
    else if (huidu_value[1] == 1 && huidu_value[2] == 1)
    {
        target_speed_1 = target_speed_5[1];
        target_speed_2 = target_speed_5[3];
    }
    else if (huidu_value[0] == 0 && huidu_value[1] == 1)
    {
        target_speed_1 = target_speed_5[0];
        target_speed_2 = target_speed_5[3];
    }
    else if (huidu_value[0] == 1)
    {
        target_speed_1 = target_speed_5[0];
        target_speed_2 = target_speed_5[4];
    }
    else if (huidu_value[5] == 0 && huidu_value[4] == 1)
    {
        target_speed_1 = target_speed_5[3];
        target_speed_2 = target_speed_5[2];
    }
    else if (huidu_value[5] == 1 && huidu_value[4] == 1)
    {
        target_speed_1 = target_speed_5[3];
        target_speed_2 = target_speed_5[1];
    }
    else if (huidu_value[6] == 0 && huidu_value[5] == 1)
    {
        target_speed_1 = target_speed_5[3];
        target_speed_2 = target_speed_5[0];
    }
    else if (huidu_value[6] == 1)
    {
        target_speed_1 = target_speed_5[4];
        target_speed_2 = target_speed_5[0];
    }
}

