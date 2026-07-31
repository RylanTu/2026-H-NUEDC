#ifndef VOFA_CORE_H
#define VOFA_CORE_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#ifndef VOFA_CORE_RX_BUFFER_SIZE
#define VOFA_CORE_RX_BUFFER_SIZE 128U
#endif

#ifndef VOFA_CORE_TX_BUFFER_SIZE
#define VOFA_CORE_TX_BUFFER_SIZE 512U
#endif

#ifndef VOFA_CORE_COMMAND_MAX_LEN
#define VOFA_CORE_COMMAND_MAX_LEN 48U
#endif

typedef void (*vofa_core_command_handler_t)(
    const char *name, float value, void *user_context);
typedef void (*vofa_core_tx_notify_t)(void *user_context);

typedef struct {
    uint32_t rx_dropped_bytes;
    uint32_t tx_dropped_frames;
    uint32_t invalid_commands;
} vofa_core_stats_t;

typedef struct {
    volatile uint8_t rx_buffer[VOFA_CORE_RX_BUFFER_SIZE];
    volatile uint16_t rx_head;
    volatile uint16_t rx_tail;

    volatile uint8_t tx_buffer[VOFA_CORE_TX_BUFFER_SIZE];
    volatile uint16_t tx_head;
    volatile uint16_t tx_tail;

    char command[VOFA_CORE_COMMAND_MAX_LEN];
    uint16_t command_length;
    bool discard_command;

    vofa_core_command_handler_t command_handler;
    vofa_core_tx_notify_t tx_notify;
    void *user_context;

    volatile uint32_t rx_dropped_bytes;
    volatile uint32_t tx_dropped_frames;
    volatile uint32_t invalid_commands;
} vofa_core_t;

void vofa_core_init(
    vofa_core_t *context,
    vofa_core_command_handler_t command_handler,
    vofa_core_tx_notify_t tx_notify,
    void *user_context);
void vofa_core_rx_byte(vofa_core_t *context, uint8_t byte);
void vofa_core_process(vofa_core_t *context);
bool vofa_core_send_justfloat(
    vofa_core_t *context, const float *channels, size_t channel_count);
bool vofa_core_tx_read_byte(vofa_core_t *context, uint8_t *byte);
bool vofa_core_tx_pending(const vofa_core_t *context);
void vofa_core_get_stats(
    const vofa_core_t *context, vofa_core_stats_t *stats);
void vofa_core_reset_stats(vofa_core_t *context);

#endif
