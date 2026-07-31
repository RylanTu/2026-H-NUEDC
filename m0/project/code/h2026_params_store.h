#ifndef H2026_PARAMS_STORE_H
#define H2026_PARAMS_STORE_H

#include <stdint.h>

typedef enum {
    H2026_PARAMS_STATUS_DEFAULTS = 0,
    H2026_PARAMS_STATUS_LOADED,
    H2026_PARAMS_STATUS_SAVED,
    H2026_PARAMS_STATUS_LOAD_FAILED,
    H2026_PARAMS_STATUS_SAVE_FAILED
} h2026_params_status_t;

/*
 * Initialize after SYSCFG_DL_init() and h2026_tuning_init(). A valid,
 * CRC-checked profile replaces the compile-time defaults.
 */
void h2026_params_store_init(void);

/*
 * Flash operations are deliberately explicit. The VOFA layer only calls
 * save/load while the vehicle state machine is stopped.
 */
uint8_t h2026_params_store_save(void);
uint8_t h2026_params_store_load(void);
void h2026_params_store_restore_defaults(void);

/* Mark a successfully changed M0 tuning parameter as not yet saved. */
void h2026_params_store_mark_dirty(void);

/*
 * Cache one persistent F103 balance parameter. Runtime target position and
 * action commands are intentionally not accepted here.
 */
uint8_t h2026_params_store_set_balance_parameter(uint8_t parameter_id,
                                                  float value);

/*
 * Replay the saved F103 balance profile one item at a time whenever the F103
 * link comes online. This avoids a burst of back-to-back UART frames.
 */
void h2026_params_store_service(uint32_t uptime_ms);

h2026_params_status_t h2026_params_store_get_status(void);
uint8_t h2026_params_store_is_dirty(void);
uint8_t h2026_params_store_has_saved_profile(void);
uint32_t h2026_params_store_get_sequence(void);

#endif
