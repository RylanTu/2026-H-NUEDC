#ifndef H2026_APP_H
#define H2026_APP_H

#include "zf_common_headfile.h"

typedef enum {
    H2026_MENU_TASK2 = 2,
    H2026_MENU_TASK3 = 3,
    H2026_MENU_TASK4 = 4,
    H2026_MENU_TASK5 = 5,
    H2026_MENU_TASK6 = 6
} h2026_menu_task_t;

void h2026_app_init(void);
void h2026_app_start_scheduler(void);

h2026_menu_task_t h2026_app_get_selected_task(void);
uint8_t h2026_app_take_ui_request(void);
uint8_t h2026_app_is_active(void);
uint32_t h2026_app_get_uptime_ms(void);

/*
 * VOFA calls these from the main loop. Requests are consumed inside the
 * 10 ms controller so task transitions and motor changes remain serialized.
 */
void h2026_app_request_select_task(uint8_t task_number);
void h2026_app_request_start(void);
void h2026_app_request_stop(void);
void h2026_app_request_controller_reset(void);
void h2026_app_notify_task3_done(void);
uint8_t h2026_app_task3_is_done(void);

#endif
