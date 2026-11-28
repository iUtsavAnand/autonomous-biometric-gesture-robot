/**
  ******************************************************************************
  * @file           : config_safety.h
  * @brief          : Master safety, timing, kinematics, and arbitration constants
  *                   for Safety-Arbitrated Human-Following Robot Prototype (TRL-4)
  ******************************************************************************
  */

#ifndef __CONFIG_SAFETY_H
#define __CONFIG_SAFETY_H

#ifdef __cplusplus
extern "C" {
#endif

#include <stdint.h>
#include <stdbool.h>

/* =========================================================================
 * 1. COMMAND VALIDATION & LIVENESS BOUNDS
 * ========================================================================= */
#define PROTOCOL_VERSION              0x01U
#define PROTOCOL_HEADER_CHAR          '$'
#define PROTOCOL_DELIMITER_CHAR       ','

/* Modulo-256 Sequence Counter Advance Limits */
#define SEQ_COUNTER_MAX               256U
#define SEQ_MAX_FORWARD_WINDOW        64U   /* Maximum permissible advance per frame */

/* Content Freshness Bounds */
#define FRAME_FRESHNESS_MAX_AGE_MS     80U  /* Frame older than 80ms is rejected */
#define COMMAND_LIVENESS_TIMEOUT_MS    250U /* Watchdog trip timeout (250ms allows robust streaming without false trip) */

/* Frame Admission Hysteresis (Claim 3) */
#define CONSECUTIVE_REJECT_FOR_STOP    2U   /* N=2 consecutive invalid/stale frames latches STOP */
#define CONSECUTIVE_ADMIT_FOR_RESUME   2U   /* M=2 consecutive fresh valid frames required to resume */

/* Confidence Floor */
#define SAFETY_CONFIDENCE_FLOOR       50U   /* Minimum tracking confidence [0-100] required */

/* =========================================================================
 * 2. LOCAL ULTRASONIC RANGE ENVELOPE (HC-SR04)
 * ========================================================================= */
#define SONAR_ZONE_EMERGENCY_STOP_CM  12.0f /* Range < 12 cm: Emergency zero-speed clamp */
#define SONAR_ZONE_SLOWDOWN_START_CM  40.0f /* Range 12-40 cm: Linear speed ceiling ramp */
#define SONAR_ZONE_CLEAR_CM           40.0f /* Range > 40 cm: Full commanded speed permitted */

#define SONAR_MIN_VALID_RANGE_CM       2.0f /* Physical HC-SR04 lower limit */
#define SONAR_MAX_VALID_RANGE_CM     300.0f /* Upper sensible indoor limit */
#define SONAR_TIMEOUT_DISCARD_TICKS    3U   /* Discard reading after 3 consecutive timeouts */

/* =========================================================================
 * 3. ACTUATION RESIDUAL & WHEEL SLIP LIMITS
 * ========================================================================= */
#define RESIDUAL_LPF_ALPHA            0.20f /* Low-pass filter smoothing coefficient */
#define RESIDUAL_MAX_ALLOWABLE_PWM    350   /* Discrepancy threshold above which speed is capped */
#define RESIDUAL_FAULT_PERSIST_MS     600U  /* Continuous severe slip for 600ms latches FAULT */

/* =========================================================================
 * 4. KINEMATIC & MOTOR SPECIFICATIONS (GA12-N20 & TB6612FNG)
 * ========================================================================= */
#define ENCODER_PPR_RAW               7.0f  /* Magnet poles per revolution */
#define ENCODER_QUADRATURE_FACTOR     4.0f  /* 4x edge counting on TIM3/TIM4 */
#define MOTOR_GEAR_RATIO              30.0f /* 30:1 gearbox */
#define ENCODER_TOTAL_TICKS_PER_REV   (ENCODER_PPR_RAW * ENCODER_QUADRATURE_FACTOR * MOTOR_GEAR_RATIO) /* 840 */

#define ROBOT_WHEEL_DIAM_MM           43.0f /* Calibrated wheel diameter (mm) */
#define ROBOT_TRACK_WIDTH_MM          95.0f /* Calibrated track width (mm) */

#define MOTOR_PWM_LIMIT_MAX           850   /* Safe upper clamp for 7.4V battery pack */
#define MOTOR_PWM_CEILING_MAX         800   /* Maximum permissible nominal speed ceiling */
#define MOTOR_PWM_BREAKAWAY           380   /* Overcomes gearbox static friction */

/* Novel Patent Feature P1: Adaptive Breakaway-Torque Floor for Obstacle Evasion */
#define ADAPTIVE_BREAKAWAY_BASE_PWM   320   /* Baseline breakaway floor (nominal) */
#define ADAPTIVE_BREAKAWAY_MAX_PWM    540   /* Maximum dynamic breakaway ramp limit */
#define ADAPTIVE_BREAKAWAY_STEP_PWM    25   /* Ramp increment per step (PWM units) */
#define ADAPTIVE_BREAKAWAY_STEP_MS     60U  /* Step adaptation interval (60ms) */

/* Forward Arc Steering Constraints */
#define TURN_ARC_OUTER_CEILING        700
#define TURN_ARC_INNER_FLOOR          200

/* =========================================================================
 * 5. SAFETY ARBITRATOR STATE MACHINE
 * ========================================================================= */
typedef enum {
    STATE_INIT = 0,         /* Boot / Power-on self-check */
    STATE_READY,            /* Hardware armed, awaiting first valid remote stream */
    STATE_FOLLOWING,        /* Normal autonomous following with active safety bounds */
    STATE_DEGRADED,         /* Speed or turning restricted due to range or encoder residual */
    STATE_STOPPED,          /* Liveness expired or obstacle clamped (Non-latched, auto-recoverable) */
    STATE_FAULT             /* Severe persistent violation (Latched, requires explicit reset) */
} robot_safety_state_t;

/* State Transition Reason Codes (for forensic telemetry & patent test logs) */
typedef enum {
    TRANS_REASON_NONE = 0,
    TRANS_REASON_BOOT_COMPLETE,
    TRANS_REASON_STREAM_ACQUIRED,
    TRANS_REASON_WATCHDOG_TIMEOUT,
    TRANS_REASON_STALE_SEQUENCE,
    TRANS_REASON_CHECKSUM_FAIL,
    TRANS_REASON_CONFIDENCE_DROP,
    TRANS_REASON_SONAR_OBSTACLE,
    TRANS_REASON_ENCODER_SLIP,
    TRANS_REASON_FAULT_LATCHED,
    TRANS_REASON_FAULT_CLEARED
} state_transition_reason_t;

#ifdef __cplusplus
}
#endif

#endif /* __CONFIG_SAFETY_H */
