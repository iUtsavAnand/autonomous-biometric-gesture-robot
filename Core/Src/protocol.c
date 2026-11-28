/**
  ******************************************************************************
  * @file           : protocol.c
  * @brief          : Content-validated command stream parsing, CRC8 checking,
  *                   sequence-liveness validation, and differential motion mapping
  ******************************************************************************
  */

#include "protocol.h"
#include "encoder.h"
#include "safety_arbitrator.h"
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#define LINE_BUF_SIZE 96U

static char s_line_buf[LINE_BUF_SIZE];
static uint8_t s_line_idx = 0;

/* CRC-8-CCITT (Polynomial 0x07, Initial 0x00) */
uint8_t protocol_calculate_crc8(const uint8_t *data, size_t length)
{
    uint8_t crc = 0x00;
    for (size_t i = 0; i < length; i++) {
        crc ^= data[i];
        for (uint8_t j = 0; j < 8; j++) {
            if (crc & 0x80) {
                crc = (uint8_t)((crc << 1) ^ 0x07);
            } else {
                crc <<= 1;
            }
        }
    }
    return crc;
}

void protocol_init(robot_command_t *cmd)
{
    if (cmd == NULL) {
        return;
    }
    cmd->seq = 0;
    cmd->sender_ts = 0;
    cmd->x_err = 0;
    cmd->gesture_id = GESTURE_IDLE;
    cmd->confidence = 0;
    cmd->received_crc = 0;

    cmd->is_admitted = false;
    cmd->last_reject_reason = REJECT_NONE;
    cmd->last_admitted_seq = 0;
    cmd->last_admitted_tick = 0;

    cmd->consecutive_reject_count = 0;
    cmd->consecutive_admit_count = 0;

    cmd->is_manual_override = false;
    cmd->manual_until_tick = 0;

    cmd->target_pwm_left = 0;
    cmd->target_pwm_right = 0;

    cmd->total_frames_received = 0;
    cmd->total_frames_admitted = 0;
    cmd->total_frames_rejected = 0;
    cmd->total_stale_seq_count = 0;
    cmd->total_crc_error_count = 0;

    s_line_idx = 0;
    memset(s_line_buf, 0, sizeof(s_line_buf));
}

static void map_motion_targets(robot_command_t *cmd)
{
    /* If frame is not admitted, motors must not be commanded to drive */
    if (!cmd->is_admitted) {
        cmd->target_pwm_left = 0;
        cmd->target_pwm_right = 0;
        return;
    }

    switch (cmd->gesture_id) {
        case GESTURE_PALM:
        case GESTURE_FIST:
            cmd->target_pwm_left = 0;
            cmd->target_pwm_right = 0;
            break;

        case GESTURE_POINT: {
            /* Differential Steering Forward with Calibrated Motor Balance */
            int16_t steer = cmd->x_err * (int16_t)STEER_GAIN_KP;
            int32_t left_calc = (int32_t)BASE_DRIVE_PWM + (int32_t)MOTOR_TRIM_LEFT_FORWARD + (int32_t)steer;
            int32_t right_calc = (int32_t)BASE_DRIVE_PWM + (int32_t)MOTOR_TRIM_RIGHT_FORWARD - (int32_t)steer;

            /* Closed-Loop Odometry Balance when driving straight (active only if both encoders are functional) */
            if (cmd->x_err == 0) {
                const encoder_data_t *enc = encoder_get_data();
                if (enc != NULL && enc->delta_ticks_l != 0 && enc->delta_ticks_r != 0) {
                    int32_t enc_diff = (int32_t)enc->delta_ticks_l - (int32_t)enc->delta_ticks_r;
                    int16_t trim = (int16_t)(enc_diff * 3);
                    if (trim > 60) trim = 60;
                    if (trim < -60) trim = -60;
                    left_calc -= trim;
                    right_calc += trim;
                }
            }

            /* Ensure forward motion overcomes static friction */
            if (left_calc > 0 && left_calc < MIN_BREAKAWAY_PWM) left_calc = MIN_BREAKAWAY_PWM;
            if (right_calc > 0 && right_calc < MIN_BREAKAWAY_PWM) right_calc = MIN_BREAKAWAY_PWM;

            /* Clamp to maximum motor ratings */
            if (left_calc > MOTOR_PWM_LIMIT_MAX) left_calc = MOTOR_PWM_LIMIT_MAX;
            if (left_calc < -MOTOR_PWM_LIMIT_MAX) left_calc = -MOTOR_PWM_LIMIT_MAX;
            if (right_calc > MOTOR_PWM_LIMIT_MAX) right_calc = MOTOR_PWM_LIMIT_MAX;
            if (right_calc < -MOTOR_PWM_LIMIT_MAX) right_calc = -MOTOR_PWM_LIMIT_MAX;

            cmd->target_pwm_left = (int16_t)left_calc;
            cmd->target_pwm_right = (int16_t)right_calc;
            break;
        }

        case GESTURE_BACKWARD:
            cmd->target_pwm_left = REVERSE_PWM_LEFT;
            cmd->target_pwm_right = REVERSE_PWM_RIGHT;
            break;

        case GESTURE_SPIN:
            if (cmd->x_err < 0) {
                /* Turn Left: True In-Place Counter-Clockwise Spin (Left Wheel Reverse, Right Wheel Forward) */
                cmd->target_pwm_left = -500;
                cmd->target_pwm_right = 500;
            } else {
                /* Turn Right: True In-Place Clockwise Spin (Left Wheel Forward, Right Wheel Reverse) */
                cmd->target_pwm_left = 500;
                cmd->target_pwm_right = -500;
            }
            break;

        case GESTURE_LEFT_ONLY:
            cmd->target_pwm_left = 650;
            cmd->target_pwm_right = 0;
            break;

        case GESTURE_RIGHT_ONLY:
            cmd->target_pwm_left = 0;
            cmd->target_pwm_right = 850;
            break;

        case GESTURE_IDLE:
        default:
            cmd->target_pwm_left = 0;
            cmd->target_pwm_right = 0;
            break;
    }
}

static bool parse_packet_string(const char *str, robot_command_t *cmd)
{
    if (str == NULL || cmd == NULL) {
        return false;
    }

    const char *header = strchr(str, PROTOCOL_HEADER_CHAR);
    if (header == NULL || header[1] != PROTOCOL_DELIMITER_CHAR) {
        cmd->last_reject_reason = REJECT_MALFORMED;
        return false;
    }

    cmd->total_frames_received++;

    int parsed_p1 = 0, parsed_p2 = 0, parsed_p3 = 0, parsed_p4 = 0, parsed_p5 = 0;
    int parsed_crc = -1;

    /* Check format:
     * Format A (New Full 6-Field with CRC): $,seq,x_err,gesture,conf,crc
     * Format B (5-Field):                   $,seq,x_err,gesture,conf
     * Format C (Legacy 3-Field):            $,x_err,gesture,conf
     */
    int fields = sscanf(header, "$,%d,%d,%d,%d,%d", &parsed_p1, &parsed_p2, &parsed_p3, &parsed_p4, &parsed_p5);

    uint8_t seq = 0;
    int16_t x_err = 0;
    uint8_t gesture = 0;
    uint8_t conf = 0;
    bool has_seq = false;

    if (fields == 5) {
        /* Format A: seq, x_err, gesture, conf, crc */
        seq = (uint8_t)(parsed_p1 & 0xFF);
        x_err = (int16_t)parsed_p2;
        gesture = (uint8_t)parsed_p3;
        conf = (uint8_t)parsed_p4;
        parsed_crc = parsed_p5;
        has_seq = true;
    } else if (fields == 4) {
        /* Format B: seq, x_err, gesture, conf */
        seq = (uint8_t)(parsed_p1 & 0xFF);
        x_err = (int16_t)parsed_p2;
        gesture = (uint8_t)parsed_p3;
        conf = (uint8_t)parsed_p4;
        has_seq = true;
    } else if (fields == 3) {
        /* Format C (Legacy): x_err, gesture, conf */
        x_err = (int16_t)parsed_p1;
        gesture = (uint8_t)parsed_p2;
        conf = (uint8_t)parsed_p3;
        has_seq = false;
    } else {
        cmd->last_reject_reason = REJECT_MALFORMED;
        cmd->total_frames_rejected++;
        cmd->consecutive_reject_count++;
        cmd->consecutive_admit_count = 0;
        return false;
    }

    /* Range bounds validation */
    if (x_err < -2000 || x_err > 2000 || conf > 100) {
        cmd->last_reject_reason = REJECT_OUT_OF_BOUNDS;
        cmd->total_frames_rejected++;
        cmd->consecutive_reject_count++;
        cmd->consecutive_admit_count = 0;
        return false;
    }

    /* CRC8 Integrity Check if CRC field was provided */
    if (parsed_crc >= 0) {
        /* Compute CRC over payload excluding the CRC field itself */
        const char *last_comma = strrchr(header, ',');
        if (last_comma != NULL) {
            size_t payload_len = (size_t)(last_comma - header);
            uint8_t calc_crc = protocol_calculate_crc8((const uint8_t *)header, payload_len);
            if (calc_crc != (uint8_t)parsed_crc) {
                cmd->last_reject_reason = REJECT_CHECKSUM_MISMATCH;
                cmd->total_crc_error_count++;
                cmd->total_frames_rejected++;
                cmd->consecutive_reject_count++;
                cmd->consecutive_admit_count = 0;
                return false;
            }
        }
    }

    /* Confidence Floor Validation */
    if (conf < SAFETY_CONFIDENCE_FLOOR && gesture != GESTURE_PALM && gesture != GESTURE_FIST) {
        cmd->last_reject_reason = REJECT_CONFIDENCE_LOW;
        cmd->total_frames_rejected++;
        cmd->consecutive_reject_count++;
        cmd->consecutive_admit_count = 0;
        cmd->is_admitted = false;
        map_motion_targets(cmd);
        return false;
    }

    /* Content-Validated Sequence Advance Check (Claim 1(i) & Claim 3) */
    if (has_seq) {
        if (cmd->total_frames_admitted == 0) {
            /* First frame after boot/reset is always admitted */
            cmd->last_admitted_seq = seq;
        } else {
            uint8_t seq_diff = (uint8_t)(seq - cmd->last_admitted_seq);

            /* A repeated sequence (seq_diff == 0) indicates a frozen remote vision process */
            if (seq_diff == 0) {
                cmd->last_reject_reason = REJECT_SEQUENCE_STALE;
                cmd->total_stale_seq_count++;
                cmd->total_frames_rejected++;
                cmd->consecutive_reject_count++;
                cmd->consecutive_admit_count = 0;
                cmd->is_admitted = false;
                map_motion_targets(cmd);
                return false;
            }

            /* Sequence jumping forward by more than permissible window indicates framing corruption */
            if (seq_diff > SEQ_MAX_FORWARD_WINDOW) {
                cmd->last_reject_reason = REJECT_OUT_OF_BOUNDS;
                cmd->total_frames_rejected++;
                cmd->consecutive_reject_count++;
                cmd->consecutive_admit_count = 0;
                cmd->is_admitted = false;
                map_motion_targets(cmd);
                return false;
            }
        }
    }

    /* All admission gates passed: ADMIT FRAME */
    cmd->seq = seq;
    cmd->x_err = x_err;
    cmd->gesture_id = gesture;
    cmd->confidence = conf;
    cmd->is_admitted = true;
    cmd->last_reject_reason = REJECT_NONE;
    cmd->last_admitted_seq = seq;
    cmd->last_admitted_tick = HAL_GetTick();

    /* Regular vision frame resets manual override */
    cmd->is_manual_override = false;
    cmd->manual_until_tick = 0;

    cmd->total_frames_admitted++;
    cmd->consecutive_admit_count++;
    cmd->consecutive_reject_count = 0;

    safety_arbitrator_request_fault_reset(NULL);
    map_motion_targets(cmd);
    return true;
}

static bool parse_single_char_shortcut(char c, robot_command_t *cmd)
{
    int16_t x = 0;
    uint8_t g = GESTURE_IDLE;
    bool is_stop = false;

    switch (c) {
        case 'w': case 'W': case 'F': g = GESTURE_POINT; x = 0; break;
        case 's': case 'S': case 'B': g = GESTURE_BACKWARD; x = 0; break;
        case 'a': case 'A': case 'L': g = GESTURE_SPIN; x = -200; break;
        case 'd': case 'D': g = GESTURE_SPIN; x = 200; break;
        case 'q': case 'Q': g = GESTURE_SPIN; x = -200; break;
        case 'e': case 'E': g = GESTURE_SPIN; x = 200; break;
        case 'r': case 'R': g = GESTURE_RIGHT_ONLY; x = 0; break;
        case ' ': case 'x': case 'X': g = GESTURE_PALM; x = 0; is_stop = true; break;
        case 'k': case 'K': g = GESTURE_FIST; x = 0; is_stop = true; break;
        default: return false;
    }
    cmd->seq = (uint8_t)(cmd->last_admitted_seq + 1);
    cmd->x_err = x;
    cmd->gesture_id = g;
    cmd->confidence = 100;
    cmd->is_admitted = true;
    cmd->last_reject_reason = REJECT_NONE;
    cmd->last_admitted_seq = cmd->seq;
    cmd->last_admitted_tick = HAL_GetTick();
    cmd->total_frames_received++;
    cmd->total_frames_admitted++;
    cmd->consecutive_admit_count = CONSECUTIVE_ADMIT_FOR_RESUME; /* Instantly admit manual commands */
    cmd->consecutive_reject_count = 0;

    if (is_stop) {
        cmd->is_manual_override = false;
        cmd->manual_until_tick = 0;
    } else {
        cmd->is_manual_override = true;
        cmd->manual_until_tick = HAL_GetTick() + 1500U; /* 1.5 seconds drive duration per press */
    }

    safety_arbitrator_request_fault_reset(NULL);
    map_motion_targets(cmd);
    return true;
}

bool protocol_process_stream(ring_buffer_t *rb, robot_command_t *cmd)
{
    if (rb == NULL || cmd == NULL) {
        return false;
    }

    bool packet_parsed = false;
    uint8_t byte = 0;

    while (ring_buffer_get(rb, &byte)) {
        /* Discard non-printable noise or framing break bytes (0x00, 0xFF) */
        if (byte == 0x00 || byte == 0xFF) {
            continue;
        }

        /* 1. Instant Single-Char Command Execution:
         * If byte is ANY valid single-char shortcut, execute immediately!
         * Never allow previous stray bytes or framing errors to block teleoperation! */
        if (byte == 'w' || byte == 'W' || byte == 's' || byte == 'S' ||
            byte == 'a' || byte == 'A' || byte == 'd' || byte == 'D' ||
            byte == 'q' || byte == 'Q' || byte == 'e' || byte == 'E' ||
            byte == ' ' || byte == 'x' || byte == 'X' || byte == 'k' || byte == 'K' ||
            byte == 'F' || byte == 'B' || byte == 'L' || byte == 'R' || byte == 'r') {
            parse_single_char_shortcut((char)byte, cmd);
            s_line_idx = 0;
            packet_parsed = true;
            continue;
        }

        if (byte == '\n' || byte == '\r') {
            if (s_line_idx > 0) {
                s_line_buf[s_line_idx] = '\0';
                if (parse_packet_string(s_line_buf, cmd)) {
                    packet_parsed = true;
                }
                s_line_idx = 0;
            }
        } else if (byte == PROTOCOL_HEADER_CHAR) {
            s_line_buf[0] = PROTOCOL_HEADER_CHAR;
            s_line_idx = 1;
        } else if (s_line_idx > 0 && s_line_idx < (LINE_BUF_SIZE - 1U)) {
            s_line_buf[s_line_idx++] = (char)byte;
        } else {
            s_line_idx = 0;
        }
    }

    return packet_parsed;
}
