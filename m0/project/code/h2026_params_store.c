#include "h2026_params_store.h"

#include <stddef.h>
#include <string.h>

#include "h2026_balance_link.h"
#include "h2026_link_protocol.h"
#include "h2026_tuning.h"
#include "zf_driver_flash.h"

#define H2026_PARAMS_MAGIC               0x48323650UL /* "H26P" */
#define H2026_PARAMS_VERSION             4UL
#define H2026_PARAMS_VERSION_3           3UL
#define H2026_PARAMS_PREVIOUS_VERSION    2UL
#define H2026_PARAMS_LEGACY_VERSION      1UL
#define H2026_PARAMS_COMMIT              0xA55AC33CUL

/*
 * The Seekfree driver reserves 0x16000 onward for data. Use its final
 * section so this profile cannot collide with an example using section 0.
 * Page 0 and page 1 form an A/B pair: the old valid page is kept until the
 * new page has been programmed and verified.
 */
#define H2026_PARAMS_FLASH_SECTION       5U
#define H2026_PARAMS_REPLAY_PERIOD_MS   30U
#define H2026_PARAMS_NO_SLOT           0xFFU
#define H2026_BALANCE_HARD_MAX_ANGLE   3.7f
#define H2026_BALANCE_DEFAULT_MAX_ANGLE 3.0f

typedef struct {
    float position_kp;
    float position_ki;
    float velocity_kd;
    float angle_kp;
    float rate_kd;
    float vehicle_ff;
    float max_accel;
    float max_angle;
    float max_rpm;
    float angle_deadband;
    /* Version 4: angle_ki. Versions 1-3 stored motor_sign here. */
    float angle_ki;
} h2026_balance_profile_t;

typedef struct {
    h2026_tuning_t chassis;
    h2026_balance_profile_t balance;
} h2026_params_payload_t;

typedef struct {
    uint32_t magic;
    uint32_t version;
    uint32_t sequence;
    uint32_t payload_size;
    h2026_params_payload_t payload;
    uint32_t crc32;
    uint32_t commit;
} h2026_params_record_t;

#define H2026_PARAMS_RECORD_WORDS \
    ((uint16_t)(sizeof(h2026_params_record_t) / sizeof(uint32_t)))

_Static_assert((sizeof(h2026_params_record_t) % sizeof(uint32_t)) == 0U,
               "parameter record must be word aligned");
/*
 * zf_driver_flash stores each 32-bit data word at an 8-byte ECC stride.
 * Keep one complete record inside one physical 1 KiB page.
 */
_Static_assert(H2026_PARAMS_RECORD_WORDS <= (FLASH_PAGE_SIZE / 8U),
               "parameter record does not fit one flash page");

static h2026_balance_profile_t s_balance_profile;
static uint8_t s_active_slot = H2026_PARAMS_NO_SLOT;
static uint8_t s_dirty;
static uint8_t s_has_saved_profile;
static uint8_t s_balance_was_online;
static uint8_t s_balance_replay_index;
static uint32_t s_sequence;
static uint32_t s_last_replay_ms;
static h2026_params_status_t s_status;

static const uint8_t s_balance_parameter_ids[] = {
    H2026_PARAM_POS_KP,
    H2026_PARAM_POS_KI,
    H2026_PARAM_VEL_KD,
    H2026_PARAM_ANGLE_KP,
    H2026_PARAM_RATE_KD,
    H2026_PARAM_VEHICLE_FF,
    H2026_PARAM_MAX_ACCEL,
    H2026_PARAM_MAX_ANGLE,
    H2026_PARAM_MAX_RPM,
    H2026_PARAM_ANGLE_DEADBAND,
    H2026_PARAM_ANGLE_KI
};

static uint32_t ParamsCrc32(const uint8_t *data, size_t length)
{
    uint32_t crc = 0xFFFFFFFFUL;
    size_t index;
    uint8_t bit;

    for (index = 0U; index < length; ++index) {
        crc ^= data[index];
        for (bit = 0U; bit < 8U; ++bit) {
            if ((crc & 1UL) != 0UL) {
                crc = (crc >> 1U) ^ 0xEDB88320UL;
            } else {
                crc >>= 1U;
            }
        }
    }
    return crc ^ 0xFFFFFFFFUL;
}

static uint8_t ValueInRange(float value, float minimum, float maximum)
{
    return ((value >= minimum) && (value <= maximum)) ? 1U : 0U;
}

static void BalanceProfileDefaults(void)
{
    s_balance_profile.position_kp = 10.0f;
    s_balance_profile.position_ki = 0.10f;
    s_balance_profile.velocity_kd = 4.0f;
    s_balance_profile.angle_kp = 12.0f;
    s_balance_profile.angle_ki = 0.80f;
    s_balance_profile.rate_kd = 0.80f;
    s_balance_profile.vehicle_ff = 1.0f;
    s_balance_profile.max_accel = 900.0f;
    s_balance_profile.max_angle =
        H2026_BALANCE_DEFAULT_MAX_ANGLE;
    s_balance_profile.max_rpm = 35.0f;
    s_balance_profile.angle_deadband = 0.08f;
}

static uint8_t BalanceProfileIsValid(
    const h2026_balance_profile_t *profile,
    uint32_t stored_version)
{
    if (profile == NULL) return 0U;
    if (!ValueInRange(profile->position_kp, 0.0f, 100.0f)) return 0U;
    if (!ValueInRange(profile->position_ki, 0.0f, 20.0f)) return 0U;
    if (!ValueInRange(profile->velocity_kd, 0.0f, 30.0f)) return 0U;
    if (!ValueInRange(profile->angle_kp, 0.0f, 100.0f)) return 0U;
    if (!ValueInRange(profile->rate_kd, 0.0f, 20.0f)) return 0U;
    if (!ValueInRange(profile->vehicle_ff, -3.0f, 3.0f)) return 0U;
    if (!ValueInRange(profile->max_accel, 50.0f, 3000.0f)) return 0U;
    if (!ValueInRange(profile->max_angle, 0.5f, 10.0f)) return 0U;
    if (!ValueInRange(profile->max_rpm, 1.0f, 100.0f)) return 0U;
    if (!ValueInRange(profile->angle_deadband, 0.0f, 1.0f)) return 0U;
    if (stored_version == H2026_PARAMS_VERSION) {
        if (!ValueInRange(profile->angle_ki, 0.0f, 20.0f)) return 0U;
    } else if ((profile->angle_ki != -1.0f) &&
               (profile->angle_ki != 1.0f)) {
        return 0U;
    }
    return 1U;
}

static float BalanceProfileValue(uint8_t parameter_id)
{
    switch ((h2026_parameter_id_t)parameter_id) {
        case H2026_PARAM_POS_KP:
            return s_balance_profile.position_kp;
        case H2026_PARAM_POS_KI:
            return s_balance_profile.position_ki;
        case H2026_PARAM_VEL_KD:
            return s_balance_profile.velocity_kd;
        case H2026_PARAM_ANGLE_KP:
            return s_balance_profile.angle_kp;
        case H2026_PARAM_RATE_KD:
            return s_balance_profile.rate_kd;
        case H2026_PARAM_VEHICLE_FF:
            return s_balance_profile.vehicle_ff;
        case H2026_PARAM_MAX_ACCEL:
            return s_balance_profile.max_accel;
        case H2026_PARAM_MAX_ANGLE:
            return s_balance_profile.max_angle;
        case H2026_PARAM_MAX_RPM:
            return s_balance_profile.max_rpm;
        case H2026_PARAM_ANGLE_DEADBAND:
            return s_balance_profile.angle_deadband;
        case H2026_PARAM_ANGLE_KI:
            return s_balance_profile.angle_ki;
        default:
            return 0.0f;
    }
}

static uint8_t RecordIsValid(const h2026_params_record_t *record)
{
    uint32_t expected_crc;

    if (record == NULL ||
        record->magic != H2026_PARAMS_MAGIC ||
        ((record->version != H2026_PARAMS_VERSION) &&
         (record->version != H2026_PARAMS_VERSION_3) &&
         (record->version != H2026_PARAMS_PREVIOUS_VERSION) &&
         (record->version != H2026_PARAMS_LEGACY_VERSION)) ||
        record->payload_size != sizeof(record->payload) ||
        record->commit != H2026_PARAMS_COMMIT ||
        !BalanceProfileIsValid(&record->payload.balance,
                               record->version)) {
        return 0U;
    }

    expected_crc = ParamsCrc32(
        (const uint8_t *)record,
        offsetof(h2026_params_record_t, crc32));
    return (expected_crc == record->crc32) ? 1U : 0U;
}

static void ReadSlot(uint8_t slot, h2026_params_record_t *record)
{
    memset(record, 0, sizeof(*record));
    flash_read_page(H2026_PARAMS_FLASH_SECTION,
                    slot,
                    (uint32 *)record,
                    H2026_PARAMS_RECORD_WORDS);
}

static uint8_t SequenceIsNewer(uint32_t left, uint32_t right)
{
    return ((int32_t)(left - right) > 0) ? 1U : 0U;
}

static uint8_t FindLatestRecord(h2026_params_record_t *latest,
                                uint8_t *latest_slot)
{
    h2026_params_record_t slot0;
    h2026_params_record_t slot1;
    uint8_t valid0;
    uint8_t valid1;

    ReadSlot(0U, &slot0);
    ReadSlot(1U, &slot1);
    valid0 = RecordIsValid(&slot0);
    valid1 = RecordIsValid(&slot1);

    if ((valid0 == 0U) && (valid1 == 0U)) {
        return 0U;
    }
    if ((valid1 != 0U) &&
        ((valid0 == 0U) ||
         SequenceIsNewer(slot1.sequence, slot0.sequence))) {
        *latest = slot1;
        *latest_slot = 1U;
    } else {
        *latest = slot0;
        *latest_slot = 0U;
    }
    return 1U;
}

static void ApplyPayload(const h2026_params_payload_t *payload,
                         uint32_t stored_version)
{
    uint32_t primask;

    primask = interrupt_global_disable();
    memcpy((void *)&h2026_tuning,
           &payload->chassis,
           sizeof(payload->chassis));
    interrupt_global_enable(primask);
    s_balance_profile = payload->balance;
    if (s_balance_profile.max_angle >
        H2026_BALANCE_HARD_MAX_ANGLE) {
        s_balance_profile.max_angle =
            H2026_BALANCE_HARD_MAX_ANGLE;
    }
    /*
     * Versions 1-3 stored motor_sign in the final float. Version 4 reuses
     * that word for angle Ki, keeping the flash record layout compatible.
     */
    if (stored_version != H2026_PARAMS_VERSION) {
        s_balance_profile.angle_ki = 0.80f;
        if (s_balance_profile.max_angle >
            H2026_BALANCE_DEFAULT_MAX_ANGLE) {
            s_balance_profile.max_angle =
                H2026_BALANCE_DEFAULT_MAX_ANGLE;
        }
    }
    s_balance_replay_index = 0U;
}

static void SnapshotPayload(h2026_params_payload_t *payload)
{
    uint32_t primask;

    primask = interrupt_global_disable();
    memcpy(&payload->chassis,
           (const void *)&h2026_tuning,
           sizeof(payload->chassis));
    interrupt_global_enable(primask);
    payload->balance = s_balance_profile;
}

void h2026_params_store_init(void)
{
    h2026_params_record_t record;
    uint8_t slot;

    BalanceProfileDefaults();
    s_active_slot = H2026_PARAMS_NO_SLOT;
    s_dirty = 0U;
    s_has_saved_profile = 0U;
    s_balance_was_online = 0U;
    s_balance_replay_index = 0U;
    s_sequence = 0U;
    s_last_replay_ms = 0U;
    s_status = H2026_PARAMS_STATUS_DEFAULTS;

    if (FindLatestRecord(&record, &slot) != 0U) {
        ApplyPayload(
            &record.payload,
            record.version);
        s_active_slot = slot;
        s_sequence = record.sequence;
        s_has_saved_profile = 1U;
        s_dirty =
            (record.version != H2026_PARAMS_VERSION) ? 1U : 0U;
        s_status = H2026_PARAMS_STATUS_LOADED;
    }
}

uint8_t h2026_params_store_save(void)
{
    h2026_params_record_t record;
    h2026_params_record_t verify;
    uint8_t target_slot;

    memset(&record, 0, sizeof(record));
    record.magic = H2026_PARAMS_MAGIC;
    record.version = H2026_PARAMS_VERSION;
    record.sequence = s_sequence + 1U;
    record.payload_size = sizeof(record.payload);
    SnapshotPayload(&record.payload);
    record.crc32 = ParamsCrc32(
        (const uint8_t *)&record,
        offsetof(h2026_params_record_t, crc32));
    record.commit = H2026_PARAMS_COMMIT;

    target_slot = (s_active_slot == 0U) ? 1U : 0U;
    if (flash_write_page(H2026_PARAMS_FLASH_SECTION,
                         target_slot,
                         (const uint32 *)&record,
                         H2026_PARAMS_RECORD_WORDS) != 0U) {
        s_status = H2026_PARAMS_STATUS_SAVE_FAILED;
        return 0U;
    }

    ReadSlot(target_slot, &verify);
    if ((RecordIsValid(&verify) == 0U) ||
        (verify.sequence != record.sequence)) {
        s_status = H2026_PARAMS_STATUS_SAVE_FAILED;
        return 0U;
    }

    s_active_slot = target_slot;
    s_sequence = record.sequence;
    s_dirty = 0U;
    s_has_saved_profile = 1U;
    s_status = H2026_PARAMS_STATUS_SAVED;
    return 1U;
}

uint8_t h2026_params_store_load(void)
{
    h2026_params_record_t record;
    uint8_t slot;

    if (FindLatestRecord(&record, &slot) == 0U) {
        s_status = H2026_PARAMS_STATUS_LOAD_FAILED;
        return 0U;
    }

    ApplyPayload(
        &record.payload,
        record.version);
    s_active_slot = slot;
    s_sequence = record.sequence;
    s_dirty =
        (record.version != H2026_PARAMS_VERSION) ? 1U : 0U;
    s_has_saved_profile = 1U;
    s_status = H2026_PARAMS_STATUS_LOADED;
    return 1U;
}

void h2026_params_store_restore_defaults(void)
{
    h2026_tuning_restore_defaults();
    BalanceProfileDefaults();
    s_balance_replay_index = 0U;
    s_dirty = 1U;
    s_status = H2026_PARAMS_STATUS_DEFAULTS;
}

void h2026_params_store_mark_dirty(void)
{
    s_dirty = 1U;
}

uint8_t h2026_params_store_set_balance_parameter(uint8_t parameter_id,
                                                  float value)
{
    switch ((h2026_parameter_id_t)parameter_id) {
        case H2026_PARAM_POS_KP:
            if (!ValueInRange(value, 0.0f, 100.0f)) return 0U;
            s_balance_profile.position_kp = value;
            break;
        case H2026_PARAM_POS_KI:
            if (!ValueInRange(value, 0.0f, 20.0f)) return 0U;
            s_balance_profile.position_ki = value;
            break;
        case H2026_PARAM_VEL_KD:
            if (!ValueInRange(value, 0.0f, 30.0f)) return 0U;
            s_balance_profile.velocity_kd = value;
            break;
        case H2026_PARAM_ANGLE_KP:
            if (!ValueInRange(value, 0.0f, 100.0f)) return 0U;
            s_balance_profile.angle_kp = value;
            break;
        case H2026_PARAM_RATE_KD:
            if (!ValueInRange(value, 0.0f, 20.0f)) return 0U;
            s_balance_profile.rate_kd = value;
            break;
        case H2026_PARAM_VEHICLE_FF:
            if (!ValueInRange(value, -3.0f, 3.0f)) return 0U;
            s_balance_profile.vehicle_ff = value;
            break;
        case H2026_PARAM_MAX_ACCEL:
            if (!ValueInRange(value, 50.0f, 3000.0f)) return 0U;
            s_balance_profile.max_accel = value;
            break;
        case H2026_PARAM_MAX_ANGLE:
            if (!ValueInRange(value, 0.5f,
                              H2026_BALANCE_HARD_MAX_ANGLE)) return 0U;
            s_balance_profile.max_angle = value;
            break;
        case H2026_PARAM_MAX_RPM:
            if (!ValueInRange(value, 1.0f, 100.0f)) return 0U;
            s_balance_profile.max_rpm = value;
            break;
        case H2026_PARAM_ANGLE_DEADBAND:
            if (!ValueInRange(value, 0.0f, 1.0f)) return 0U;
            s_balance_profile.angle_deadband = value;
            break;
        case H2026_PARAM_ANGLE_KI:
            if (!ValueInRange(value, 0.0f, 20.0f)) return 0U;
            s_balance_profile.angle_ki = value;
            break;
        default:
            return 0U;
    }
    s_dirty = 1U;
    return 1U;
}

void h2026_params_store_service(uint32_t uptime_ms)
{
    uint8_t online = h2026_balance_link_is_online(uptime_ms);
    uint8_t parameter_id;

    if (online == 0U) {
        s_balance_was_online = 0U;
        return;
    }
    if (s_balance_was_online == 0U) {
        s_balance_was_online = 1U;
        s_balance_replay_index = 0U;
        s_last_replay_ms =
            uptime_ms - H2026_PARAMS_REPLAY_PERIOD_MS;
    }
    if (s_balance_replay_index >=
        (uint8_t)(sizeof(s_balance_parameter_ids) /
                  sizeof(s_balance_parameter_ids[0]))) {
        return;
    }
    if ((uint32_t)(uptime_ms - s_last_replay_ms) <
        H2026_PARAMS_REPLAY_PERIOD_MS) {
        return;
    }

    parameter_id = s_balance_parameter_ids[s_balance_replay_index];
    if (h2026_balance_link_send_parameter(
            parameter_id,
            BalanceProfileValue(parameter_id)) != 0U) {
        s_balance_replay_index++;
        s_last_replay_ms = uptime_ms;
    }
}

h2026_params_status_t h2026_params_store_get_status(void)
{
    return s_status;
}

uint8_t h2026_params_store_is_dirty(void)
{
    return s_dirty;
}

uint8_t h2026_params_store_has_saved_profile(void)
{
    return s_has_saved_profile;
}

uint32_t h2026_params_store_get_sequence(void)
{
    return s_sequence;
}
