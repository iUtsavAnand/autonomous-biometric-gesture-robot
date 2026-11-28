/**
  ******************************************************************************
  * @file           : safety_arbitrator.c
  * @brief          : Multi-tier safety arbitration, local motion constraints,
  *                   content-validated dead-man watchdog, and deterministic state machine
  ******************************************************************************
  */

#include "safety_arbitrator.h"
#include <stdlib.h>
#include <math.h>

static safety_arbitrator_t s_arbitrator;

static void transition_to_state(safety_arbitrator_t *arb, robot_safety_state_t new_state, state_transition_reason_t reason, uint32_t current_tick)
{
    if (arb->current_state != new_state) {
        arb->previous_state = arb->current_state;
        arb->current_state = new_state;
        arb->last_transition_reason = reason;
        arb->state_entered_tick = current_tick;
    }
}

void safety_arbitrator_init(safety_arbitrator_t *arb)
{
    if (arb == NULL) {
        arb = &s_arbitrator;
    }

    arb->current_state = STATE_INIT;
    arb->previous_state = STATE_INIT;
    arb->last_transition_reason = TRANS_REASON_NONE;
    arb->state_entered_tick = HAL_GetTick();

    arb->local_speed_ceiling = 0;
    arb->filtered_sonar_dist_cm = 100.0f;
    arb->is_sonar_obstacle_active = false;

    arb->residual_left_pwm = 0.0f;
    arb->residual_right_pwm = 0.0f;
    arb->residual_filtered = 0.0f;
    arb->residual_severe_start_tick = 0;
    arb->is_slip_or_stall_detected = false;

    arb->applied_pwm_left = 0;
    arb->applied_pwm_right = 0;

    arb->liveness_elapsed_ms = 0;
    arb->is_deadman_tripped = true;
    arb->is_override_active = false;

    arb->is_fault_latched = false;
    arb->consecutive_admitted_frames = 0;

    /* Initialize Novel Adaptive Breakaway Floor */
    arb->adaptive_breakaway_floor = ADAPTIVE_BREAKAWAY_BASE_PWM;
    arb->yaw_active_start_tick = 0;
    arb->last_yaw_adapt_tick = 0;
    arb->is_yaw_breakaway_active = false;
}

static void evaluate_sonar_speed_ceiling(safety_arbitrator_t *arb)
{
    float dist = ultrasonic_get_filtered_distance_cm();
    arb->filtered_sonar_dist_cm = dist;

    /* Sonar failure / timeout / out-of-range check */
    if (dist < SONAR_MIN_VALID_RANGE_CM || dist > SONAR_MAX_VALID_RANGE_CM) {
        /* If sensor timeout or out-of-range occurs, permit normal operational ceiling */
        arb->local_speed_ceiling = MOTOR_PWM_CEILING_MAX;
        arb->is_sonar_obstacle_active = false;
        return;
    }

    if (dist <= SONAR_ZONE_EMERGENCY_STOP_CM) {
        /* Emergency stopping zone: hard zero forward ceiling */
        arb->local_speed_ceiling = 0;
        arb->is_sonar_obstacle_active = true;
    } else if (dist < SONAR_ZONE_SLOWDOWN_START_CM) {
        /* Linear deceleration zone between 12cm and 40cm */
        float span = SONAR_ZONE_SLOWDOWN_START_CM - SONAR_ZONE_EMERGENCY_STOP_CM;
        float ratio = (dist - SONAR_ZONE_EMERGENCY_STOP_CM) / span;
        int16_t ramp = (int16_t)(ratio * (float)MOTOR_PWM_CEILING_MAX);
        if (ramp < MIN_BREAKAWAY_PWM) {
            ramp = MIN_BREAKAWAY_PWM;
        }
        arb->local_speed_ceiling = ramp;
        arb->is_sonar_obstacle_active = false;
    } else {
        /* Clear zone */
        arb->local_speed_ceiling = MOTOR_PWM_CEILING_MAX;
        arb->is_sonar_obstacle_active = false;
    }
}

static void evaluate_actuation_residual(safety_arbitrator_t *arb, uint32_t current_tick)
{
    const encoder_data_t *enc = encoder_get_data();
    if (enc == NULL) {
        return;
    }

    /* If encoders are not yet operational or running bench tests, bypass residual tracking to prevent false DEGRADED mode */
    if (enc->total_ticks_l < 30 || enc->total_ticks_r < 30) {
        arb->residual_filtered = 0.0f;
        arb->is_slip_or_stall_detected = false;
        arb->residual_severe_start_tick = 0;
        return;
    }

    /* Check for wheel stall: High commanded forward PWM but near-zero encoder counts */
    int16_t cmd_l = arb->applied_pwm_left;
    int16_t cmd_r = arb->applied_pwm_right;

    float exp_ticks_l = (float)cmd_l * 0.08f; /* Approximate scale factor at 50Hz update */
    float exp_ticks_r = (float)cmd_r * 0.08f;

    float raw_res_l = fabsf(exp_ticks_l - (float)enc->delta_ticks_l) * 10.0f;
    float raw_res_r = fabsf(exp_ticks_r - (float)enc->delta_ticks_r) * 10.0f;
    float max_raw = (raw_res_l > raw_res_r) ? raw_res_l : raw_res_r;

    /* Low-pass filter */
    arb->residual_filtered = (RESIDUAL_LPF_ALPHA * max_raw) + ((1.0f - RESIDUAL_LPF_ALPHA) * arb->residual_filtered);

    if (abs(cmd_l) > 400 && abs(cmd_r) > 400 && (enc->delta_ticks_l == 0 && enc->delta_ticks_r == 0)) {
        if (arb->residual_severe_start_tick == 0) {
            arb->residual_severe_start_tick = current_tick;
        } else if ((current_tick - arb->residual_severe_start_tick) >= RESIDUAL_FAULT_PERSIST_MS) {
            arb->is_slip_or_stall_detected = true;
        }
    } else {
        arb->residual_severe_start_tick = 0;
        arb->is_slip_or_stall_detected = false;
        arb->is_fault_latched = false;
    }
}

void safety_arbitrator_update_10ms(safety_arbitrator_t *arb, robot_command_t *cmd, uint32_t current_tick)
{
    if (arb == NULL) {
        arb = &s_arbitrator;
    }
    if (cmd == NULL) {
        return;
    }

    /* 1. Evaluate Local Ultrasonic Speed Ceiling (Independent of remote command) */
    evaluate_sonar_speed_ceiling(arb);

    /* 2. Evaluate Encoder Actuation Residual */
    evaluate_actuation_residual(arb, current_tick);

    /* 3. Evaluate Content-Validated Command Liveness (Dead-Man Watchdog) */
    uint32_t elapsed = current_tick - cmd->last_admitted_tick;
    arb->liveness_elapsed_ms = elapsed;

    if (cmd->is_manual_override) {
        /* In Manual Teleoperation Mode: command remains active until manual_until_tick */
        if (current_tick >= cmd->manual_until_tick) {
            cmd->is_manual_override = false;
            arb->is_deadman_tripped = true;
        } else {
            arb->is_deadman_tripped = false;
        }
    } else {
        /* Standard Automated Vision Stream: strict liveness watchdog */
        if (cmd->total_frames_admitted == 0 || elapsed > COMMAND_LIVENESS_TIMEOUT_MS) {
            arb->is_deadman_tripped = true;
        } else {
            arb->is_deadman_tripped = false;
        }
    }

    /* 4. State Machine Transitions */
    switch (arb->current_state) {
        case STATE_INIT:
            if ((current_tick - arb->state_entered_tick) >= 500U) {
                transition_to_state(arb, STATE_READY, TRANS_REASON_BOOT_COMPLETE, current_tick);
            }
            break;

        case STATE_READY:
            if (!arb->is_deadman_tripped && cmd->consecutive_admit_count >= CONSECUTIVE_ADMIT_FOR_RESUME) {
                transition_to_state(arb, STATE_FOLLOWING, TRANS_REASON_STREAM_ACQUIRED, current_tick);
            }
            break;

        case STATE_FOLLOWING:
        case STATE_DEGRADED:
            if (arb->is_fault_latched || arb->is_slip_or_stall_detected) {
                arb->is_fault_latched = true;
                transition_to_state(arb, STATE_FAULT, TRANS_REASON_ENCODER_SLIP, current_tick);
            } else if (arb->is_deadman_tripped) {
                state_transition_reason_t reason = (cmd->last_reject_reason == REJECT_SEQUENCE_STALE) ?
                                                    TRANS_REASON_STALE_SEQUENCE : TRANS_REASON_WATCHDOG_TIMEOUT;
                transition_to_state(arb, STATE_STOPPED, reason, current_tick);
            } else if (arb->is_sonar_obstacle_active && (cmd->target_pwm_left > 0 && cmd->target_pwm_right > 0)) {
                transition_to_state(arb, STATE_STOPPED, TRANS_REASON_SONAR_OBSTACLE, current_tick);
            } else if (arb->residual_filtered > RESIDUAL_MAX_ALLOWABLE_PWM || arb->local_speed_ceiling < MOTOR_PWM_CEILING_MAX) {
                transition_to_state(arb, STATE_DEGRADED, TRANS_REASON_NONE, current_tick);
            } else {
                transition_to_state(arb, STATE_FOLLOWING, TRANS_REASON_NONE, current_tick);
            }
            break;

        case STATE_STOPPED:
            /* Auto-recover when deadman is satisfied AND:
             * Either: (a) command is not forward drive (turning/spinning or reverse),
             * OR:     (b) forward path is clear (> 30 cm),
             * OR:     (c) manual teleoperation override is active
             */
            if (!arb->is_deadman_tripped && (cmd->consecutive_admit_count >= CONSECUTIVE_ADMIT_FOR_RESUME || cmd->is_manual_override)) {
                bool is_forward_drive = (cmd->target_pwm_left > 0 && cmd->target_pwm_right > 0);
                if (!is_forward_drive || cmd->is_manual_override || arb->filtered_sonar_dist_cm > (SONAR_ZONE_EMERGENCY_STOP_CM + 5.0f)) {
                    transition_to_state(arb, STATE_FOLLOWING, TRANS_REASON_STREAM_ACQUIRED, current_tick);
                }
            }
            break;

        case STATE_FAULT:
            /* Auto-recover from fault as soon as stall clears or user issues a command */
            if (!arb->is_deadman_tripped && !arb->is_slip_or_stall_detected) {
                arb->is_fault_latched = false;
                transition_to_state(arb, STATE_READY, TRANS_REASON_FAULT_CLEARED, current_tick);
            }
            break;

        default:
            transition_to_state(arb, STATE_STOPPED, TRANS_REASON_NONE, current_tick);
            break;
    }

    /* 5. Arbitration & Motor Command Synthesis */
    if (arb->current_state == STATE_STOPPED || 
        arb->current_state == STATE_FAULT || 
        arb->current_state == STATE_INIT || 
        arb->current_state == STATE_READY) {
        /* Safe State: Execute Dynamic Short Brake and zero PWM */
        arb->applied_pwm_left = 0;
        arb->applied_pwm_right = 0;
        arb->is_override_active = false;
        motor_brake();
        return;
    }

    /* In FOLLOWING or DEGRADED: Enforce Local Motion Constraints */
    int16_t req_l = cmd->target_pwm_left;
    int16_t req_r = cmd->target_pwm_right;
    bool override = false;

    /* -------------------------------------------------------------------------
     * Novel Patent Feature P1: Adaptive Breakaway-Torque Floor for Yaw Evasion
     * ------------------------------------------------------------------------- */
    bool is_yaw_spin = (req_l > 0 && req_r < 0) || (req_l < 0 && req_r > 0);
    if (is_yaw_spin) {
        if (!arb->is_yaw_breakaway_active) {
            /* New yaw evasive maneuver initiated: start at baseline breakaway floor */
            arb->yaw_active_start_tick = current_tick;
            arb->last_yaw_adapt_tick = current_tick;
            arb->adaptive_breakaway_floor = ADAPTIVE_BREAKAWAY_BASE_PWM;
            arb->is_yaw_breakaway_active = true;
        } else {
            /* Yaw spin persists: adaptively ramp torque to overcome static friction */
            if ((current_tick - arb->last_yaw_adapt_tick) >= ADAPTIVE_BREAKAWAY_STEP_MS) {
                if (arb->adaptive_breakaway_floor < ADAPTIVE_BREAKAWAY_MAX_PWM) {
                    arb->adaptive_breakaway_floor += ADAPTIVE_BREAKAWAY_STEP_PWM;
                }
                arb->last_yaw_adapt_tick = current_tick;
            }
        }

        /* Dynamically enforce the adaptive breakaway floor symmetrically on both wheels */
        int16_t floor_val = arb->adaptive_breakaway_floor;
        if (req_l > 0 && req_l < floor_val) req_l = floor_val;
        if (req_l < 0 && req_l > -floor_val) req_l = -floor_val;
        if (req_r > 0 && req_r < floor_val) req_r = floor_val;
        if (req_r < 0 && req_r > -floor_val) req_r = -floor_val;
        override = true;
    } else {
        /* When not spinning in place, smoothly decay adaptive floor to base level */
        arb->adaptive_breakaway_floor = ADAPTIVE_BREAKAWAY_BASE_PWM;
        arb->is_yaw_breakaway_active = false;
        arb->yaw_active_start_tick = 0;
        arb->last_yaw_adapt_tick = 0;
    }

    /* Enforce Local Sonar Speed Ceiling ONLY on Pure Forward Drive (both wheels positive).
     * In-place spins remain decoupled from obstacle ceiling to permit rotational escape! */
    bool is_both_forward = (req_l > 0 && req_r > 0);
    if (is_both_forward) {
        int16_t ceiling = arb->local_speed_ceiling;
        /* When manual teleoperation / gesture command is active, allow minimum breakaway speed if obstacle is not emergency */
        if (cmd->is_manual_override && !arb->is_sonar_obstacle_active && ceiling < ADAPTIVE_BREAKAWAY_BASE_PWM) {
            ceiling = ADAPTIVE_BREAKAWAY_BASE_PWM;
        }
        if (req_l > ceiling) {
            req_l = ceiling;
            override = true;
        }
        if (req_r > ceiling) {
            req_r = ceiling;
            override = true;
        }
    }

    /* If in DEGRADED mode due to residual/slip, scale down turning curvature */
    if (arb->current_state == STATE_DEGRADED) {
        if (abs(req_l - req_r) > 300) {
            int16_t mean_pwm = (req_l + req_r) / 2;
            req_l = (req_l + mean_pwm) / 2;
            req_r = (req_r + mean_pwm) / 2;
            override = true;
        }
    }

    arb->applied_pwm_left = req_l;
    arb->applied_pwm_right = req_r;
    arb->is_override_active = override;

    if (cmd->gesture_id == GESTURE_FIST) {
        motor_brake();
    } else {
        motor_update_slew(req_l, req_r);
    }
}

void safety_arbitrator_request_fault_reset(safety_arbitrator_t *arb)
{
    if (arb == NULL) {
        arb = &s_arbitrator;
    }
    arb->is_fault_latched = false;
    arb->residual_severe_start_tick = 0;
    arb->is_slip_or_stall_detected = false;
}

const safety_arbitrator_t* safety_arbitrator_get_instance(void)
{
    return &s_arbitrator;
}
