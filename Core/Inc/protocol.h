/**
  ******************************************************************************
  * @file           : protocol.h
  * @brief          : Header for content-validated command stream parsing,
  *                   liveness validation, and differential motor mapping
  ******************************************************************************
  */

#ifndef __PROTOCOL_H
#define __PROTOCOL_H

#ifdef __cplusplus
extern "C" {
#endif

#include "main.h"
#include "ring_buffer.h"
#include "config_safety.h"
#include <stdbool.h>

/* Gesture ID constants */
#define GESTURE_IDLE                0U
#define GESTURE_PALM                1U     /* Stop / Coast */
#define GESTURE_FIST                2U     /* Active Dynamic Brake */
#define GESTURE_POINT               3U     /* Forward differential tracking */
#define GESTURE_BACKWARD            4U     /* Reverse drive */
#define GESTURE_SPIN                5U     /* In-place rotation */
#define GESTURE_LEFT_ONLY           6U     /* Test Left Motor Only */
#define GESTURE_RIGHT_ONLY          7U     /* Test Right Motor Only */
#define GESTURE_FAULT_RESET         99U    /* Explicit command to reset latched fault */

/* Drive Kinematic Trim constants */
#define BASE_DRIVE_PWM              550    /* Nominal forward drive speed */
#define MIN_BREAKAWAY_PWM           380    /* Overcomes static friction */
#define STEER_GAIN_KP                 3    /* Progressive steering multiplier */

#define MOTOR_TRIM_LEFT_FORWARD       0
#define MOTOR_TRIM_RIGHT_FORWARD      0

#define REVERSE_PWM_LEFT           (-580)
#define REVERSE_PWM_RIGHT          (-580)

#define TURN_ARC_OUTER_PWM          650
#define TURN_ARC_INNER_PWM          150

/* Admission Rejection Reason Flags */
typedef enum {
    REJECT_NONE = 0,
    REJECT_MALFORMED,
    REJECT_CHECKSUM_MISMATCH,
    REJECT_SEQUENCE_STALE,
    REJECT_CONFIDENCE_LOW,
    REJECT_OUT_OF_BOUNDS
} frame_reject_reason_t;

/* Content-Validated Command Structure */
typedef struct {
    /* Received payload fields */
    uint8_t seq;
    uint32_t sender_ts;
    int16_t x_err;
    uint8_t gesture_id;
    uint8_t confidence;
    uint8_t received_crc;

    /* Liveness & Admission state */
    bool is_admitted;                      /* True only if seq advanced, fresh, and valid */
    frame_reject_reason_t last_reject_reason;
    uint8_t last_admitted_seq;
    uint32_t last_admitted_tick;          /* SysTick millisecond of last admitted frame */

    /* Admission hysteresis counters (Claim 3) */
    uint8_t consecutive_reject_count;
    uint8_t consecutive_admit_count;

    /* Manual Teleop Override (Bluetooth Phone Terminal / Keyboard) */
    bool is_manual_override;
    uint32_t manual_until_tick;

    /* Computed target PWMs (Pre-Arbitration) */
    int16_t target_pwm_left;
    int16_t target_pwm_right;

    /* Diagnostic telemetry counters */
    uint32_t total_frames_received;
    uint32_t total_frames_admitted;
    uint32_t total_frames_rejected;
    uint32_t total_stale_seq_count;
    uint32_t total_crc_error_count;
} robot_command_t;

void protocol_init(robot_command_t *cmd);
bool protocol_process_stream(ring_buffer_t *rb, robot_command_t *cmd);
uint8_t protocol_calculate_crc8(const uint8_t *data, size_t length);

#ifdef __cplusplus
}
#endif

#endif /* __PROTOCOL_H */
