#include "vofa_core.h"

#include <stdlib.h>
#include <string.h>

#define VOFA_FLOAT_BYTES 4U
#define VOFA_JUSTFLOAT_TRAILER_BYTES 4U

_Static_assert(sizeof(float) == VOFA_FLOAT_BYTES,
               "VOFA JustFloat requires a 32-bit float");
_Static_assert(VOFA_CORE_RX_BUFFER_SIZE >= 2U,
               "VOFA RX buffer must contain at least two bytes");
_Static_assert(VOFA_CORE_TX_BUFFER_SIZE >= 5U,
               "VOFA TX buffer must fit data and a trailer");
_Static_assert(VOFA_CORE_COMMAND_MAX_LEN >= 4U,
               "VOFA command buffer is too small");

static uint16_t ring_next(uint16_t index, uint16_t size)
{
    index++;
    return index >= size ? 0U : index;
}

static size_t tx_free_bytes(const vofa_core_t *context)
{
    uint16_t head = context->tx_head;
    uint16_t tail = context->tx_tail;

    if (head >= tail) {
        return VOFA_CORE_TX_BUFFER_SIZE - (size_t)(head - tail) - 1U;
    }
    return (size_t)(tail - head - 1U);
}

static uint16_t tx_write(
    vofa_core_t *context, uint16_t index, uint8_t byte)
{
    context->tx_buffer[index] = byte;
    return ring_next(index, (uint16_t)VOFA_CORE_TX_BUFFER_SIZE);
}

static uint16_t tx_write_float(
    vofa_core_t *context, uint16_t index, float value)
{
    uint32_t bits;

    memcpy(&bits, &value, sizeof(bits));
    index = tx_write(context, index, (uint8_t)bits);
    index = tx_write(context, index, (uint8_t)(bits >> 8U));
    index = tx_write(context, index, (uint8_t)(bits >> 16U));
    return tx_write(context, index, (uint8_t)(bits >> 24U));
}

static char uppercase_char(char value)
{
    if (value >= 'a' && value <= 'z') {
        return (char)(value - 'a' + 'A');
    }
    return value;
}

static void dispatch_command(vofa_core_t *context)
{
    char *equals;
    char *end;
    float value;
    size_t index;

    context->command[context->command_length] = '\0';
    for (index = 0U; context->command[index] != '\0'; index++) {
        context->command[index] = uppercase_char(context->command[index]);
    }

    equals = strchr(context->command, '=');
    if (equals == NULL || equals == context->command) {
        context->invalid_commands++;
        return;
    }
    *equals = '\0';
    value = strtof(equals + 1, &end);
    if (end == equals + 1 || *end != '\0') {
        context->invalid_commands++;
        return;
    }

    if (context->command_handler != NULL) {
        context->command_handler(
            context->command, value, context->user_context);
    }
}

void vofa_core_init(
    vofa_core_t *context,
    vofa_core_command_handler_t command_handler,
    vofa_core_tx_notify_t tx_notify,
    void *user_context)
{
    if (context == NULL) {
        return;
    }

    memset(context, 0, sizeof(*context));
    context->command_handler = command_handler;
    context->tx_notify = tx_notify;
    context->user_context = user_context;
}

void vofa_core_rx_byte(vofa_core_t *context, uint8_t byte)
{
    uint16_t next;

    if (context == NULL) {
        return;
    }

    next = ring_next(
        context->rx_head, (uint16_t)VOFA_CORE_RX_BUFFER_SIZE);
    if (next == context->rx_tail) {
        context->rx_dropped_bytes++;
        return;
    }
    context->rx_buffer[context->rx_head] = byte;
    context->rx_head = next;
}

void vofa_core_process(vofa_core_t *context)
{
    if (context == NULL) {
        return;
    }

    while (context->rx_tail != context->rx_head) {
        uint8_t byte = context->rx_buffer[context->rx_tail];
        context->rx_tail = ring_next(
            context->rx_tail, (uint16_t)VOFA_CORE_RX_BUFFER_SIZE);

        if (byte == '!' || byte == '\n' || byte == '\r') {
            if (context->command_length > 0U &&
                !context->discard_command) {
                dispatch_command(context);
            }
            context->command_length = 0U;
            context->discard_command = false;
            continue;
        }
        if (context->discard_command || byte < 32U || byte > 126U) {
            continue;
        }
        if (context->command_length <
            VOFA_CORE_COMMAND_MAX_LEN - 1U) {
            context->command[context->command_length++] = (char)byte;
        } else {
            context->command_length = 0U;
            context->discard_command = true;
            context->invalid_commands++;
        }
    }
}

bool vofa_core_send_justfloat(
    vofa_core_t *context, const float *channels, size_t channel_count)
{
    size_t frame_bytes;
    size_t channel;
    uint16_t head;

    if (context == NULL || channels == NULL || channel_count == 0U ||
        channel_count > (SIZE_MAX / VOFA_FLOAT_BYTES) - 1U) {
        return false;
    }

    frame_bytes =
        channel_count * VOFA_FLOAT_BYTES + VOFA_JUSTFLOAT_TRAILER_BYTES;
    if (frame_bytes > VOFA_CORE_TX_BUFFER_SIZE - 1U ||
        tx_free_bytes(context) < frame_bytes) {
        context->tx_dropped_frames++;
        return false;
    }

    head = context->tx_head;
    for (channel = 0U; channel < channel_count; channel++) {
        head = tx_write_float(context, head, channels[channel]);
    }
    head = tx_write(context, head, 0x00U);
    head = tx_write(context, head, 0x00U);
    head = tx_write(context, head, 0x80U);
    head = tx_write(context, head, 0x7FU);
    context->tx_head = head;

    if (context->tx_notify != NULL) {
        context->tx_notify(context->user_context);
    }
    return true;
}

bool vofa_core_tx_read_byte(vofa_core_t *context, uint8_t *byte)
{
    if (context == NULL || byte == NULL ||
        context->tx_tail == context->tx_head) {
        return false;
    }

    *byte = context->tx_buffer[context->tx_tail];
    context->tx_tail = ring_next(
        context->tx_tail, (uint16_t)VOFA_CORE_TX_BUFFER_SIZE);
    return true;
}

bool vofa_core_tx_pending(const vofa_core_t *context)
{
    return context != NULL && context->tx_tail != context->tx_head;
}

void vofa_core_get_stats(
    const vofa_core_t *context, vofa_core_stats_t *stats)
{
    if (context == NULL || stats == NULL) {
        return;
    }

    stats->rx_dropped_bytes = context->rx_dropped_bytes;
    stats->tx_dropped_frames = context->tx_dropped_frames;
    stats->invalid_commands = context->invalid_commands;
}

void vofa_core_reset_stats(vofa_core_t *context)
{
    if (context == NULL) {
        return;
    }

    context->rx_dropped_bytes = 0U;
    context->tx_dropped_frames = 0U;
    context->invalid_commands = 0U;
}
