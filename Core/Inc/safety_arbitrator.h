/**
  ******************************************************************************
  * @file           : safety_arbitrator.h
  * @brief          : Header for multi-tier safety arbitration, local motion
  *                   constraints, dead-man watchdog, and deterministic state machine
  ******************************************************************************
  */

#ifndef __SAFETY_ARBITRATOR_H
#define __SAFETY_ARBITRATOR_H

#ifdef __cplusplus
extern "C" {
#endif

#include "main.h"
#include "config_safety.h"
#include "protocol.h"
#include "encoder.h"
#include "ultrasonic.h"
#include "motor.h"

/* Structure to hold live arbitration metrics & telemetry */
typedef struct {
    robot_safety_state_t current_state;
    robot_safety_state_t previous_state;
    state_transition_reason_t last_transition_reason;
    uint32_t state_entered_tick;

    /* Local Motion Limits */
    int16_t local_speed_ceiling;           /* Enforced maximum forward PWM from sonar */
    float filtered_sonar_dist_cm;
    bool is_sonar_obstacle_active;

    /* Actuation Consistency Residuals */
    float residual_left_pwm;
    float residual_right_pwm;
    float residual_filtered;
    uint32_t residual_severe_start_tick;
    bool is_slip_or_stall_detected;

    /* Applied Arbitrated Motor Commands */
    int16_t applied_pwm_left;
    int16_t applied_pwm_right;

    /* Dead-Man & Watchdog Metrics */
    uint32_t liveness_elapsed_ms;
    bool is_deadman_tripped;
    bool is_override_active;               /* True if local controller capped remote request */

    /* Fault Latching & Recovery */
    bool is_fault_latched;
    uint32_t consecutive_admitted_frames;

    /* Novel Adaptive Breakaway-Torque Floor for Obstacle Evasion (Patent Feature P1) */
    int16_t adaptive_breakaway_floor;
    uint32_t yaw_active_start_tick;
    uint32_t last_yaw_adapt_tick;
    bool is_yaw_breakaway_active;
} safety_arbitrator_t;

void safety_arbitrator_init(safety_arbitrator_t *arb);
void safety_arbitrator_update_10ms(safety_arbitrator_t *arb, robot_command_t *cmd, uint32_t current_tick);
const safety_arbitrator_t* safety_arbitrator_get_instance(void);
void safety_arbitrator_request_fault_reset(safety_arbitrator_t *arb);

#ifdef __cplusplus
}
#endif

#endif /* __SAFETY_ARBITRATOR_H */
