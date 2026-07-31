#include "balance_app.h"

#include <math.h>
#include <string.h>

#include "Timebase.h"
#include "h2026_link_protocol.h"
#include "serial_links.h"
#include "vision_protocol.h"
#include "zdt_config.h"
#include "zdt_motor.h"
#include "zdt_uart2.h"

#define BALANCE_CONTROL_PERIOD_MS       10U
#define STEPPER_COMMAND_PERIOD_MS       20U
#define STATUS_SEND_PERIOD_MS           20U
#define SETPOINT_SEND_PERIOD_MS        200U
#define VISION_TIMEOUT_MS              120U
#define VISION_CONTROL_RAMP_MS        1500U
#define M0_TIMEOUT_MS                 1000U
#define M0_RX_BUDGET_BYTES             128U
#define CAMERA_RX_BUDGET_BYTES         128U
#define STEPPER_RX_BUDGET_BYTES         32U
#define TASK3_STABLE_TIME_MS           150U
#define TASK3_POSITION_TOLERANCE_MM      8.0f
#define TASK3_SPEED_TOLERANCE_MM_S      25.0f
#define MOTOR_RPM_SLEW_PER_COMMAND        5.0f
#define ROLL_LOWEST_DEG                   3.7f
#define ROLL_HIGHEST_DEG                 -3.7f
#define ROLL_LIMIT_BRAKE_MARGIN_DEG        0.05f
#define MOTOR_DIRECTION_OBSERVE_RPM        4.0f
#define MOTOR_DIRECTION_PROBE_MAX_RPM      6.0f
#define MOTOR_DIRECTION_OBSERVE_DEG        0.06f
#define MOTOR_DIRECTION_OBSERVE_MIN_MS    20U
#define MOTOR_DIRECTION_OBSERVE_MAX_MS   500U
#define STARTUP_RECOVERY_RPM              10.0f

typedef enum
{
    TASK3_IDLE = 0,
    TASK3_STABILIZE_ZERO,
    TASK3_GOTO_POSITIVE,
    TASK3_GOTO_NEGATIVE,
    TASK3_DONE
} Task3State_t;

static BalanceController_t s_controller;
static BalanceAppSnapshot_t s_snapshot;
static vision_parser_t s_vision_parser;
static vision_result_t s_vision;
static h2026_link_parser_t s_m0_parser;

static uint32_t s_last_control_ms;
static uint32_t s_last_stepper_ms;
static uint32_t s_last_status_ms;
static uint32_t s_last_setpoint_ms;
static uint32_t s_last_vision_ms;
static uint32_t s_last_m0_ms;
static uint32_t s_task3_stable_since_ms;
static uint16_t s_status_sequence;
static uint16_t s_setpoint_sequence;
static uint16_t s_stepper_fail_count;
static uint16_t s_stepper_ack_count;
static uint16_t s_stepper_error_reply_count;
static float s_applied_motor_rpm;
static float s_step_fraction;
static int32_t s_step_position;
static int32_t s_start_to_center_steps;
static bool s_centered;
static bool s_mechanical_limit_active;
static bool s_motor_direction_identified;
static bool s_startup_recovery_active;
static bool s_vision_control_started;
static uint32_t s_vision_control_started_ms;
static float s_vision_control_blend;
static uint32_t s_direction_observe_started_ms;
static float s_direction_observe_roll_deg;
static float s_direction_observe_rpm;
static float s_rpm_to_roll_sign;
static float s_vehicle_accel_mm_s2;
static float s_task6_target_mm;
static uint8_t s_selected_task;
static uint8_t s_motion_active;
static uint8_t s_previous_task3_active;
static Task3State_t s_task3_state;

static int16_t ScaleToI16(float value, float scale)
{
    float scaled = value * scale;

    if (scaled > 32767.0f) return 32767;
    if (scaled < -32768.0f) return -32768;
    return (int16_t)(scaled + ((scaled >= 0.0f) ? 0.5f : -0.5f));
}

static float Slew(float current, float target, float step)
{
    if (target > current + step) return current + step;
    if (target < current - step) return current - step;
    return target;
}

static float QuantizeMotorRPM(float rpm)
{
    /*
     * X42S speed commands contain an integer RPM. Truncate toward zero so
     * the transmitted speed never exceeds the travel-bound calculation.
     */
    if (rpm > 0.0f)
    {
        return floorf(rpm);
    }
    if (rpm < 0.0f)
    {
        return -floorf(-rpm);
    }
    return 0.0f;
}

static void BalanceApp_IntegrateStepPosition(uint32_t elapsed_ms)
{
    float total_steps =
        s_step_fraction +
        s_applied_motor_rpm *
        (float)ZDT_COMMAND_STEPS_PER_REVOLUTION *
        (float)elapsed_ms / 60000.0f;
    int32_t whole_steps = (int32_t)total_steps;

    s_step_position += whole_steps;
    s_step_fraction = total_steps - (float)whole_steps;
    if (s_step_position > ZDT_MAX_POSITION_STEPS)
    {
        s_step_position = ZDT_MAX_POSITION_STEPS;
        s_step_fraction = 0.0f;
    }
    else if (s_step_position < ZDT_MIN_POSITION_STEPS)
    {
        s_step_position = ZDT_MIN_POSITION_STEPS;
        s_step_fraction = 0.0f;
    }
}

static void BalanceApp_ObserveMotorDirection(uint32_t now_ms,
                                             bool imu_online,
                                             float roll_deg)
{
    float roll_delta;

    if (s_motor_direction_identified || !imu_online ||
        (fabsf(s_applied_motor_rpm) <
         MOTOR_DIRECTION_OBSERVE_RPM))
    {
        s_direction_observe_started_ms = 0U;
        return;
    }

    if ((s_direction_observe_started_ms == 0U) ||
        ((s_direction_observe_rpm * s_applied_motor_rpm) <= 0.0f))
    {
        s_direction_observe_started_ms = now_ms;
        s_direction_observe_roll_deg = roll_deg;
        s_direction_observe_rpm = s_applied_motor_rpm;
        return;
    }

    if ((uint32_t)(now_ms - s_direction_observe_started_ms) <
        MOTOR_DIRECTION_OBSERVE_MIN_MS)
    {
        return;
    }

    roll_delta = roll_deg - s_direction_observe_roll_deg;
    if (fabsf(roll_delta) >= MOTOR_DIRECTION_OBSERVE_DEG)
    {
        /*
         * sign(dR / motor RPM) is the physical plant direction. For
         * error = target_R - measured_R, the stable controller sign is
         * the same sign.
         */
        s_rpm_to_roll_sign =
            ((roll_delta * s_direction_observe_rpm) >= 0.0f) ?
            1.0f : -1.0f;
        s_controller.config.motor_sign = s_rpm_to_roll_sign;
        s_motor_direction_identified = true;
        s_direction_observe_started_ms = 0U;
        s_applied_motor_rpm = 0.0f;
        BalanceController_Reset(&s_controller);
        (void)ZDT_MotorStopNow();
    }
    else if ((uint32_t)(now_ms - s_direction_observe_started_ms) >=
             MOTOR_DIRECTION_OBSERVE_MAX_MS)
    {
        s_direction_observe_started_ms = now_ms;
        s_direction_observe_roll_deg = roll_deg;
        s_direction_observe_rpm = s_applied_motor_rpm;
    }
}

static float BalanceApp_ApplyMechanicalLimits(float requested_rpm,
                                               float roll_deg)
{
    float remaining_steps;
    float position_limited_rpm;
    float requested_roll_direction =
        requested_rpm * s_rpm_to_roll_sign;

    if (!s_startup_recovery_active &&
        !s_motor_direction_identified &&
        ((roll_deg <=
          (ROLL_HIGHEST_DEG + ROLL_LIMIT_BRAKE_MARGIN_DEG)) ||
         (roll_deg >=
          (ROLL_LOWEST_DEG - ROLL_LIMIT_BRAKE_MARGIN_DEG))))
    {
        s_mechanical_limit_active = true;
        return 0.0f;
    }

    /*
     * The outward direction is derived from the observed dR/RPM sign so
     * the angle interlock remains correct even if X42S direction wiring or
     * its menu direction is reversed.
     */
    if (!s_startup_recovery_active &&
        (requested_roll_direction < 0.0f) &&
        (roll_deg <=
         (ROLL_HIGHEST_DEG + ROLL_LIMIT_BRAKE_MARGIN_DEG)))
    {
        s_mechanical_limit_active = true;
        return 0.0f;
    }
    if (!s_startup_recovery_active &&
        (requested_roll_direction > 0.0f) &&
        (roll_deg >=
         (ROLL_LOWEST_DEG - ROLL_LIMIT_BRAKE_MARGIN_DEG)))
    {
        s_mechanical_limit_active = true;
        return 0.0f;
    }

    if (requested_rpm > 0.0f)
    {
        remaining_steps =
            (float)ZDT_MAX_POSITION_STEPS -
            ((float)s_step_position + s_step_fraction);
        if (remaining_steps <= 0.0f)
        {
            s_mechanical_limit_active = true;
            return 0.0f;
        }
        position_limited_rpm =
            remaining_steps * 60000.0f /
            ((float)ZDT_COMMAND_STEPS_PER_REVOLUTION *
             (float)STEPPER_COMMAND_PERIOD_MS);
        if (requested_rpm > position_limited_rpm)
        {
            requested_rpm = position_limited_rpm;
            s_mechanical_limit_active = true;
        }
    }
    else if (requested_rpm < 0.0f)
    {
        remaining_steps =
            ((float)s_step_position + s_step_fraction) -
            (float)ZDT_MIN_POSITION_STEPS;
        if (remaining_steps <= 0.0f)
        {
            s_mechanical_limit_active = true;
            return 0.0f;
        }
        position_limited_rpm =
            remaining_steps * 60000.0f /
            ((float)ZDT_COMMAND_STEPS_PER_REVOLUTION *
             (float)STEPPER_COMMAND_PERIOD_MS);
        if (-requested_rpm > position_limited_rpm)
        {
            requested_rpm = -position_limited_rpm;
            s_mechanical_limit_active = true;
        }
    }

    return requested_rpm;
}

static void BalanceApp_HandleMotionFrame(const h2026_link_frame_t *frame,
                                         uint32_t now_ms)
{
    uint16_t flags;

    if (frame->payload_length != H2026_MOTION_PAYLOAD_SIZE)
    {
        return;
    }

    s_selected_task = frame->payload[4];
    flags = H2026_GetU16(&frame->payload[6]);
    s_motion_active =
        ((flags & H2026_MOTION_FLAG_ACTIVE) != 0U) ? 1U : 0U;
    s_vehicle_accel_mm_s2 =
        (float)H2026_GetI16(&frame->payload[12]);
    s_last_m0_ms = now_ms;
}

static void BalanceApp_HandleTuningFrame(const h2026_link_frame_t *frame)
{
    uint8_t parameter_id;
    float value;

    if (frame->payload_length != H2026_TUNING_PAYLOAD_SIZE)
    {
        return;
    }
    parameter_id = frame->payload[0];
    value = H2026_GetF32(&frame->payload[2]);
    /*
     * A saved legacy direction must not reverse the autonomous R=0 return.
     * Direction tuning is accepted again after the center has been found.
     */
    if ((parameter_id == H2026_PARAM_MOTOR_SIGN) &&
        !s_centered &&
        !s_vision_control_started)
    {
        return;
    }
    (void)BalanceController_SetParameter(&s_controller,
                                         parameter_id,
                                         value);
    if (parameter_id == H2026_PARAM_MOTOR_SIGN)
    {
        s_rpm_to_roll_sign = value;
        s_motor_direction_identified = true;
    }
    if (parameter_id == H2026_PARAM_TARGET_MM)
    {
        s_task6_target_mm = s_controller.config.target_mm;
    }
}

static void BalanceApp_HandleActionFrame(const h2026_link_frame_t *frame)
{
    if (frame->payload_length != H2026_ACTION_PAYLOAD_SIZE)
    {
        return;
    }

    if (frame->payload[0] == H2026_ACTION_RESET_CONTROLLER)
    {
        BalanceController_Reset(&s_controller);
        s_applied_motor_rpm = 0.0f;
    }
    else if (frame->payload[0] == H2026_ACTION_ZERO_BEAM)
    {
        /*
         * R is an absolute mechanical angle now. Only the validated
         * autonomous R=0 sequence in main may establish the center.
         */
        BalanceController_Reset(&s_controller);
        s_applied_motor_rpm = 0.0f;
    }
    else if (frame->payload[0] == H2026_ACTION_CLEAR_STATS)
    {
        H2026_LinkParserInit(&s_m0_parser);
        s_stepper_fail_count = 0U;
        s_stepper_ack_count = 0U;
        s_stepper_error_reply_count = 0U;
    }
}

static void BalanceApp_ProcessM0(uint32_t now_ms)
{
    uint8_t byte;
    uint16_t processed = 0U;
    h2026_link_frame_t frame;

    while ((processed < M0_RX_BUDGET_BYTES) &&
           SerialLinks_M0ReadByte(&byte))
    {
        ++processed;
        if (H2026_LinkParserFeed(&s_m0_parser, byte, &frame))
        {
            if (frame.type == H2026_LINK_TYPE_MOTION)
            {
                BalanceApp_HandleMotionFrame(&frame, now_ms);
            }
            else if (frame.type == H2026_LINK_TYPE_TUNING)
            {
                BalanceApp_HandleTuningFrame(&frame);
            }
            else if (frame.type == H2026_LINK_TYPE_ACTION)
            {
                BalanceApp_HandleActionFrame(&frame);
            }
        }
    }
}

static void BalanceApp_SendSetpoint(void)
{
    uint8_t frame[VISION_SETPOINT_SIZE];
    size_t length = vision_build_setpoint_frame(
        s_setpoint_sequence++,
        ScaleToI16(s_controller.config.target_mm, 10.0f),
        frame);
    (void)SerialLinks_CameraWrite(frame, (uint16_t)length);
}

static void BalanceApp_ProcessCamera(uint32_t now_ms)
{
    uint8_t byte;
    uint16_t processed = 0U;
    uint16_t request_sequence;
    int16_t requested_x10_mm;

    while ((processed < CAMERA_RX_BUDGET_BYTES) &&
           SerialLinks_CameraReadByte(&byte))
    {
        ++processed;
        if (vision_parser_push_byte(&s_vision_parser, byte, &s_vision))
        {
            s_last_vision_ms = now_ms;
            if (vision_result_is_valid(&s_vision))
            {
                if (!s_vision_control_started)
                {
                    /* Drop homing-loop integral before camera takeover. */
                    BalanceController_Reset(&s_controller);
                    s_vision_control_started = true;
                    s_vision_control_started_ms = now_ms;
                    s_vision_control_blend = 0.0f;
                }
            }
        }

        if (vision_parser_take_setpoint_request(&s_vision_parser,
                                                &request_sequence,
                                                &requested_x10_mm))
        {
            (void)request_sequence;
            if (s_selected_task == 6U)
            {
                s_task6_target_mm = (float)requested_x10_mm * 0.1f;
                BalanceController_SetTarget(&s_controller,
                                            s_task6_target_mm);
            }
            /* Always acknowledge with the authoritative F103 target. */
            BalanceApp_SendSetpoint();
        }
    }
}

static void BalanceApp_ProcessStepperReplies(void)
{
    static uint8_t reply[4];
    static uint8_t count = 0U;
    uint8_t byte;
    uint16_t processed = 0U;

    while ((processed < STEPPER_RX_BUDGET_BYTES) &&
           ZDT_UART2_ReadByte(&byte))
    {
        ++processed;
        if (count == 0U)
        {
            if (byte == 0x01U) reply[count++] = byte;
            continue;
        }
        reply[count++] = byte;
        if (count >= sizeof(reply))
        {
            if (reply[3] == 0x6BU)
            {
                if ((reply[2] == 0x02U) ||
                    (reply[2] == 0x9FU) ||
                    (reply[2] == 0x12U) ||
                    (reply[2] == 0x22U))
                {
                    ++s_stepper_ack_count;
                }
                else
                {
                    ++s_stepper_error_reply_count;
                }
                count = 0U;
            }
            else
            {
                reply[0] = (byte == 0x01U) ? byte : 0U;
                count = (byte == 0x01U) ? 1U : 0U;
            }
        }
    }
}

static bool BalanceApp_BallStable(uint32_t now_ms)
{
    float position_error =
        s_controller.config.target_mm -
        vision_position_mm(&s_vision);

    if (!vision_result_is_valid(&s_vision) ||
        ((uint32_t)(now_ms - s_last_vision_ms) > VISION_TIMEOUT_MS) ||
        (fabsf(position_error) > TASK3_POSITION_TOLERANCE_MM) ||
        (fabsf(vision_velocity_mm_s(&s_vision)) >
         TASK3_SPEED_TOLERANCE_MM_S))
    {
        s_task3_stable_since_ms = 0U;
        return false;
    }

    if (s_task3_stable_since_ms == 0U)
    {
        s_task3_stable_since_ms = now_ms;
        return false;
    }
    return (uint32_t)(now_ms - s_task3_stable_since_ms) >=
           TASK3_STABLE_TIME_MS;
}

static void BalanceApp_UpdateTask(uint32_t now_ms)
{
    uint8_t task3_active =
        ((s_selected_task == 3U) && (s_motion_active != 0U)) ? 1U : 0U;

    if ((task3_active != 0U) && (s_previous_task3_active == 0U))
    {
        s_task3_state = TASK3_STABILIZE_ZERO;
        s_task3_stable_since_ms = 0U;
        BalanceController_SetTarget(&s_controller, 0.0f);
    }
    s_previous_task3_active = task3_active;

    if (task3_active != 0U)
    {
        if ((s_task3_state == TASK3_STABILIZE_ZERO) &&
            BalanceApp_BallStable(now_ms))
        {
            s_task3_state = TASK3_GOTO_POSITIVE;
            s_task3_stable_since_ms = 0U;
            BalanceController_SetTarget(&s_controller, 50.0f);
        }
        else if ((s_task3_state == TASK3_GOTO_POSITIVE) &&
                 BalanceApp_BallStable(now_ms))
        {
            s_task3_state = TASK3_GOTO_NEGATIVE;
            s_task3_stable_since_ms = 0U;
            BalanceController_SetTarget(&s_controller, -50.0f);
        }
        else if ((s_task3_state == TASK3_GOTO_NEGATIVE) &&
                 BalanceApp_BallStable(now_ms))
        {
            s_task3_state = TASK3_DONE;
        }
    }
    else if (s_selected_task != 3U)
    {
        s_task3_state = TASK3_IDLE;
        s_task3_stable_since_ms = 0U;
        if (s_selected_task == 6U)
        {
            BalanceController_SetTarget(&s_controller, s_task6_target_mm);
        }
        else
        {
            BalanceController_SetTarget(&s_controller, 0.0f);
        }
    }
}

static void BalanceApp_SendStatus(uint32_t now_ms,
                                  bool imu_valid,
                                  bool vision_valid,
                                  bool m0_valid,
                                  const BalanceOutput_t *output)
{
    uint8_t payload[H2026_STATUS_PAYLOAD_SIZE];
    uint8_t frame[H2026_LINK_MAX_FRAME];
    uint16_t flags = 0U;
    uint16_t length;

    if (s_centered || s_vision_control_started)
        flags |= H2026_BALANCE_FLAG_HOME_READY;
    if (imu_valid) flags |= H2026_BALANCE_FLAG_IMU_VALID;
    if (vision_valid) flags |= H2026_BALANCE_FLAG_VISION_VALID;
    if (m0_valid) flags |= H2026_BALANCE_FLAG_M0_LINK;
    if (s_vision_control_started && vision_valid)
        flags |= H2026_BALANCE_FLAG_ACTIVE;
    if (output->degraded) flags |= H2026_BALANCE_FLAG_DEGRADED;
    if ((s_stepper_fail_count != 0U) ||
        (s_stepper_error_reply_count != 0U) ||
        (ZDT_UART2_GetRxOverflow() != 0U))
        flags |= H2026_BALANCE_FLAG_STEPPER_FAULT;
    if (s_task3_state == TASK3_DONE)
        flags |= H2026_BALANCE_FLAG_TASK3_DONE;
    if (s_motor_direction_identified)
        flags |= H2026_BALANCE_FLAG_DIRECTION_OK;
    if (s_mechanical_limit_active)
        flags |= H2026_BALANCE_FLAG_MECH_LIMIT;
    s_snapshot.status_flags = flags;

    memset(payload, 0, sizeof(payload));
    H2026_PutU32(&payload[0], now_ms);
    H2026_PutU16(&payload[4], flags);
    payload[6] = s_selected_task;
    payload[7] = (uint8_t)s_task3_state;
    H2026_PutI16(&payload[8],
                 ScaleToI16(vision_position_mm(&s_vision), 10.0f));
    H2026_PutI16(&payload[10],
                 ScaleToI16(vision_velocity_mm_s(&s_vision), 10.0f));
    H2026_PutI16(&payload[12],
                 ScaleToI16(s_controller.config.target_mm, 10.0f));
    H2026_PutI16(&payload[14],
                 ScaleToI16(s_snapshot.relative_roll_deg, 100.0f));
    H2026_PutI16(&payload[16],
                 ScaleToI16(output->roll_command_deg, 100.0f));
    H2026_PutI16(&payload[18],
                 ScaleToI16(s_applied_motor_rpm, 10.0f));
    H2026_PutI16(&payload[20],
                 ScaleToI16(s_vehicle_accel_mm_s2, 1.0f));
    H2026_PutU16(&payload[22], s_snapshot.vision_age_ms);
    H2026_PutU16(&payload[24],
                 (uint16_t)(s_m0_parser.crc_errors +
                            SerialLinks_GetM0RxOverflow()));
    H2026_PutU16(&payload[26],
                 (uint16_t)(SerialLinks_GetCameraRxOverflow() +
                            SerialLinks_GetTxOverflow()));

    length = H2026_LinkEncode(H2026_LINK_TYPE_BALANCE_STATUS,
                             s_status_sequence++,
                             payload,
                             sizeof(payload),
                             frame,
                             sizeof(frame));
    if (length > 0U)
    {
        (void)SerialLinks_M0Write(frame, length);
    }
}

void BalanceApp_Init(uint32_t now_ms, float initial_roll_deg)
{
    (void)initial_roll_deg;
    memset(&s_snapshot, 0, sizeof(s_snapshot));
    memset(&s_vision, 0, sizeof(s_vision));
    BalanceController_Init(&s_controller);
    vision_parser_init(&s_vision_parser);
    H2026_LinkParserInit(&s_m0_parser);
    s_last_control_ms = now_ms;
    s_last_stepper_ms = now_ms;
    s_last_status_ms = now_ms;
    s_last_setpoint_ms = now_ms - SETPOINT_SEND_PERIOD_MS;
    s_last_vision_ms = now_ms - VISION_TIMEOUT_MS - 1U;
    s_last_m0_ms = now_ms - M0_TIMEOUT_MS - 1U;
    s_task3_stable_since_ms = 0U;
    s_status_sequence = 0U;
    s_setpoint_sequence = 0U;
    s_stepper_fail_count = 0U;
    s_stepper_ack_count = 0U;
    s_stepper_error_reply_count = 0U;
    s_applied_motor_rpm = 0.0f;
    s_step_fraction = 0.0f;
    s_step_position = 0;
    s_start_to_center_steps = 0;
    s_centered = false;
    s_mechanical_limit_active = false;
    s_motor_direction_identified = false;
    s_startup_recovery_active = false;
    s_vision_control_started = false;
    s_vision_control_started_ms = now_ms;
    s_vision_control_blend = 0.0f;
    s_direction_observe_started_ms = 0U;
    s_direction_observe_roll_deg = 0.0f;
    s_direction_observe_rpm = 0.0f;
    s_rpm_to_roll_sign = 1.0f;
    s_vehicle_accel_mm_s2 = 0.0f;
    s_task6_target_mm = 0.0f;
    s_selected_task = 0U;
    s_motion_active = 0U;
    s_previous_task3_active = 0U;
    s_task3_state = TASK3_IDLE;
}

void BalanceApp_Service(uint32_t now_ms,
                        bool imu_online,
                        const IMU_Attitude_t *attitude)
{
    BalanceInput_t input;
    const BalanceOutput_t *output;
    bool vision_valid;
    bool m0_valid;
    float current_roll = (attitude != 0) ? attitude->roll_deg : 0.0f;

    BalanceApp_ProcessM0(now_ms);
    BalanceApp_ProcessCamera(now_ms);
    BalanceApp_ProcessStepperReplies();
    BalanceApp_UpdateTask(now_ms);
    BalanceApp_ObserveMotorDirection(now_ms,
                                     imu_online,
                                     current_roll);

    m0_valid = (uint32_t)(now_ms - s_last_m0_ms) <= M0_TIMEOUT_MS;
    vision_valid =
        ((uint32_t)(now_ms - s_last_vision_ms) <= VISION_TIMEOUT_MS) &&
        vision_result_is_valid(&s_vision);

    if (s_vision_control_started)
    {
        uint32_t takeover_ms =
            (uint32_t)(now_ms - s_vision_control_started_ms);
        if (takeover_ms >= VISION_CONTROL_RAMP_MS)
        {
            s_vision_control_blend = 1.0f;
        }
        else
        {
            s_vision_control_blend =
                (float)takeover_ms / (float)VISION_CONTROL_RAMP_MS;
        }
    }
    else
    {
        s_vision_control_blend = 0.0f;
    }

    if ((uint32_t)(now_ms - s_last_control_ms) >=
        BALANCE_CONTROL_PERIOD_MS)
    {
        uint32_t elapsed_ms = (uint32_t)(now_ms - s_last_control_ms);
        s_last_control_ms = now_ms;

        memset(&input, 0, sizeof(input));
        input.dt_seconds = (float)elapsed_ms * 0.001f;
        input.position_mm = vision_position_mm(&s_vision);
        input.velocity_mm_s = vision_velocity_mm_s(&s_vision);
        input.roll_deg = current_roll;
        input.roll_rate_dps =
            (attitude != 0) ? attitude->roll_rate_dps : 0.0f;
        input.vehicle_accel_mm_s2 =
            m0_valid ? s_vehicle_accel_mm_s2 : 0.0f;
        input.vision_valid = vision_valid;
        input.imu_valid = imu_online;
        input.control_active = s_vision_control_started;
        input.control_blend = s_vision_control_blend;
        BalanceController_Step(&s_controller, &input);
    }

    output = BalanceController_GetOutput(&s_controller);
    s_snapshot.selected_task = s_selected_task;
    s_snapshot.task_state = (uint8_t)s_task3_state;
    s_snapshot.ball_position_mm = vision_position_mm(&s_vision);
    s_snapshot.ball_velocity_mm_s = vision_velocity_mm_s(&s_vision);
    s_snapshot.target_mm = s_controller.config.target_mm;
    s_snapshot.relative_roll_deg = current_roll;
    s_snapshot.roll_command_deg = output->roll_command_deg;
    s_snapshot.motor_rpm = s_applied_motor_rpm;
    s_snapshot.vehicle_accel_mm_s2 =
        m0_valid ? s_vehicle_accel_mm_s2 : 0.0f;
    s_snapshot.vision_age_ms =
        (uint16_t)(((uint32_t)(now_ms - s_last_vision_ms) > 65535U) ?
                   65535U : (uint32_t)(now_ms - s_last_vision_ms));
    s_snapshot.step_position = s_step_position;
    s_snapshot.start_to_center_steps = s_start_to_center_steps;
    s_snapshot.min_position_steps = ZDT_MIN_POSITION_STEPS;
    s_snapshot.max_position_steps = ZDT_MAX_POSITION_STEPS;
    s_snapshot.mechanical_limit_active =
        s_mechanical_limit_active ? 1U : 0U;
    s_snapshot.motor_direction_identified =
        s_motor_direction_identified ? 1U : 0U;
    s_snapshot.startup_recovery_active =
        s_startup_recovery_active ? 1U : 0U;
    s_snapshot.vision_control_started =
        s_vision_control_started ? 1U : 0U;
    s_snapshot.vision_control_blend = s_vision_control_blend;
    s_snapshot.rpm_to_roll_sign = s_rpm_to_roll_sign;

    if ((uint32_t)(now_ms - s_last_stepper_ms) >=
        STEPPER_COMMAND_PERIOD_MS)
    {
        uint32_t stepper_elapsed_ms =
            (uint32_t)(now_ms - s_last_stepper_ms);
        BalanceApp_IntegrateStepPosition(stepper_elapsed_ms);
        s_last_stepper_ms = now_ms;
        s_mechanical_limit_active = false;
        {
            float requested_rpm = output->motor_rpm;
            s_startup_recovery_active = false;
            if (!imu_online)
            {
                requested_rpm = 0.0f;
            }
            else if (!s_centered &&
                     !s_motor_direction_identified &&
                     (current_roll >=
                      (ROLL_LOWEST_DEG -
                       ROLL_LIMIT_BRAKE_MARGIN_DEG)))
            {
                /* Negative X42S direction lifts the mechanism. */
                requested_rpm = -STARTUP_RECOVERY_RPM;
                s_startup_recovery_active = true;
            }
            else if (!s_centered &&
                     !s_motor_direction_identified &&
                     (current_roll <=
                      (ROLL_HIGHEST_DEG +
                       ROLL_LIMIT_BRAKE_MARGIN_DEG)))
            {
                requested_rpm = STARTUP_RECOVERY_RPM;
                s_startup_recovery_active = true;
            }
            if (!s_motor_direction_identified &&
                !s_startup_recovery_active)
            {
                if (requested_rpm >
                    MOTOR_DIRECTION_PROBE_MAX_RPM)
                {
                    requested_rpm =
                        MOTOR_DIRECTION_PROBE_MAX_RPM;
                }
                else if (requested_rpm <
                         -MOTOR_DIRECTION_PROBE_MAX_RPM)
                {
                    requested_rpm =
                        -MOTOR_DIRECTION_PROBE_MAX_RPM;
                }
            }
            requested_rpm =
                BalanceApp_ApplyMechanicalLimits(requested_rpm,
                                                 current_roll);
            s_applied_motor_rpm =
                Slew(s_applied_motor_rpm,
                     requested_rpm,
                     MOTOR_RPM_SLEW_PER_COMMAND);
            s_applied_motor_rpm =
                BalanceApp_ApplyMechanicalLimits(
                    s_applied_motor_rpm,
                    current_roll);
            s_applied_motor_rpm =
                QuantizeMotorRPM(s_applied_motor_rpm);
            s_applied_motor_rpm =
                BalanceApp_ApplyMechanicalLimits(
                    s_applied_motor_rpm,
                    current_roll);
            if (!ZDT_MotorJogRPM(s_applied_motor_rpm))
            {
                ++s_stepper_fail_count;
            }
        }
        s_snapshot.step_position = s_step_position;
        s_snapshot.mechanical_limit_active =
            s_mechanical_limit_active ? 1U : 0U;
        s_snapshot.motor_direction_identified =
            s_motor_direction_identified ? 1U : 0U;
        s_snapshot.startup_recovery_active =
            s_startup_recovery_active ? 1U : 0U;
        s_snapshot.vision_control_started =
            s_vision_control_started ? 1U : 0U;
        s_snapshot.vision_control_blend = s_vision_control_blend;
        s_snapshot.rpm_to_roll_sign = s_rpm_to_roll_sign;
    }

    if ((uint32_t)(now_ms - s_last_setpoint_ms) >=
        SETPOINT_SEND_PERIOD_MS)
    {
        s_last_setpoint_ms = now_ms;
        BalanceApp_SendSetpoint();
    }

    if ((uint32_t)(now_ms - s_last_status_ms) >= STATUS_SEND_PERIOD_MS)
    {
        s_last_status_ms = now_ms;
        BalanceApp_SendStatus(now_ms,
                              imu_online,
                              vision_valid,
                              m0_valid,
                              output);
    }
}

const BalanceAppSnapshot_t *BalanceApp_GetSnapshot(void)
{
    return &s_snapshot;
}

const BalanceController_t *BalanceApp_GetController(void)
{
    return &s_controller;
}

void BalanceApp_MarkCentered(void)
{
    if (!s_centered)
    {
        float center_steps =
            (float)s_step_position + s_step_fraction;
        s_start_to_center_steps =
            (int32_t)(center_steps +
                      ((center_steps >= 0.0f) ? 0.5f : -0.5f));
    }
    s_centered = true;
    s_applied_motor_rpm = 0.0f;
    BalanceController_Reset(&s_controller);
    s_snapshot.step_position = s_step_position;
    s_snapshot.start_to_center_steps = s_start_to_center_steps;
}
