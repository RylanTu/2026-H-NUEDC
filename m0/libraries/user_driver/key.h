#ifndef BOARD_KEY_H
#define BOARD_KEY_H

#include "zf_common_headfile.h"

typedef enum {
    BOARD_KEY_EVENT_NONE  = 0x00U,
    BOARD_KEY_EVENT_K1    = 0x01U,
    BOARD_KEY_EVENT_K2    = 0x02U,
    BOARD_KEY_EVENT_K3    = 0x04U,
    BOARD_KEY_EVENT_K4    = 0x08U,

    /* 菜单/任务功能别名，任务层不直接依赖具体GPIO。 */
    BOARD_KEY_EVENT_PREVIOUS = BOARD_KEY_EVENT_K1,
    BOARD_KEY_EVENT_NEXT     = BOARD_KEY_EVENT_K2,
    BOARD_KEY_EVENT_START = BOARD_KEY_EVENT_K3,
    BOARD_KEY_EVENT_RESET = BOARD_KEY_EVENT_K4
} board_key_event_t;

void board_key_init(void);

/*
 * 每10 ms调用一次。
 * 返回值是事件位组合，只在某个按键“确认按下”的瞬间置位一次。
 */
uint8_t board_key_scan_10ms(void);

#endif
