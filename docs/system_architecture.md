# System Architecture & Active-Probing Mechanism Specification
**Project:** Active-Probing Sensor-Association Mobile Robot (TRL-4 Prototype)  
**Document Version:** 1.0  
**Target Submission:** October 2026 Patent Filing (India Jurisdiction)

---

## 1. System Overview & Division of Responsibilities

The system is a two-wheel differential drive autonomous mobile robot that tracks a human target while maintaining robust obstacle rejection in complex, cluttered indoor environments.

```mermaid
graph TD
    subgraph ESP32S3 [High-Level Perception & Decision Node: ESP32-S3 N16R8]
        CAM[OV3660 Camera Sensor] --> DET[Human Detection & Tracking Pipeline]
        DET --> BEARING[Target Bearing: theta_cam & Confidence: c_cam]
        BEARING --> AMB[Ambiguity Detector]
        AMB -->|Ambiguity Triggered| PROBE_REQ[Probe Request Generator]
        TELE_RX[Telemetry Receiver & Parser] --> SYNC[Time-Aligned State Buffer]
        BEARING --> SYNC
        SYNC --> CLASSIFIER[Temporal Evidence Evaluator]
        CLASSIFIER --> DECISION{Classification: HUMAN / COMPETING / UNRESOLVED}
    end

    subgraph STM32 [Low-Level Real-Time Deterministic Node: STM32F401RE]
        MOT_CTRL[Closed-Loop Motor & Motion Controller] --> TB6612[TB6612FNG Dual Driver]
        TB6612 --> GA12[GA12-N20 DC Motors]
        GA12 --> ENC[Quadrature Wheel Encoders]
        ENC -->|4x TIM3 & TIM4| ODOM[Actual Motion & Heading Delta Tracker]
        SONAR_TIM[DWT Cycle Microsecond Timer] --> HCSR04[HC-SR04 Ultrasonic Sensor]
        HCSR04 --> SONAR_FILTER[Range Validator & Filter]
        PROBE_EXEC[Micro-Yaw Trajectory Generator] --> MOT_CTRL
        ODOM --> SAFETY[Integrity & Watchdog Supervisor]
        SAFETY --> MOT_CTRL
    end

    ESP32S3 <===>|Hardware UART: 115200 Baud, 20 Hz Synchronized Packets| STM32
```

### Allocation Matrix
| Subsystem Responsibility | Primary Node | Secondary / Fallback |
| :--- | :---: | :---: |
| **Vision Target Bearing & Confidence** | ESP32-S3 | — |
| **Ultrasonic Range Timing & Acquisition** | STM32 | — |
| **Wheel Encoder Counting & Odometry** | STM32 | — |
| **Motor PWM Generation & MOE Driver** | STM32 | — |
| **Ambiguity Detection Logic** | ESP32-S3 | — |
| **Controlled Micro-Yaw Trajectory Execution**| STM32 | — |
| **Hardware Safety Watchdog & Emergency Stop**| STM32 | ESP32-S3 |
| **Sensor Synchronization & Datalogging** | ESP32-S3 | PC Ground Station |
| **Hypothesis Classification (Human/Obstacle/Unresolved)** | ESP32-S3 | Offline Post-Processing |

---

## 2. The Core Technical Problem: Sensor-Association Ambiguity

In human-following mobile robots, the camera provides high angular resolution ($\theta_{\text{cam}}$) but noisy or indirect depth, while the ultrasonic sensor (HC-SR04) provides accurate range ($R_{\text{sonar}}$) but poor angular resolution (broad beam spread of $\sim 30^\circ - 45^\circ$).

### Ambiguity Conditions in Real-World Indoors:
1. **Competing Reflector:** A doorway edge, desk leg, or trash can is closer than the human within the ultrasound cone ($R_{\text{sonar}} < R_{\text{human}}$).
2. **Partial Occlusion:** The human walks behind a chair; camera tracking confidence drops ($c_{\text{cam}} < 50\%$).
3. **Observation Discrepancy:** Camera indicates the human is at bearing $\theta_{\text{cam}} = +20^\circ$, but ultrasonic distance changes instantaneously by 1.5 meters without corresponding human velocity.
4. **Multipath / Acoustic Dropout:** Specular reflection from smooth walls causes intermittent loss of echo returns.

> [!CRITICAL]
> **Fundamental Design Principle:** The robot must **never** naively assume that an ultrasonic echo belongs to the visually tracked human simply because it appeared in the sensor buffer.

---

## 3. Proposed Solution: Active-Probing Motion Perturbation

When ambiguity is detected, rather than freezing or making an unverified association, the robot performs an **active perceptual probe**: a bounded, encoder-verified physical micro-yaw perturbation ($\Delta \theta_{\text{probe}} \approx \pm 5^\circ \text{ to } 8^\circ$).

### Probe Phase State Machine
```
[IDLE / FOLLOWING]
       │
       ▼ (Ambiguity Detected & Safe to Probe)
[PHASE 1: PROBE_ELIGIBILITY_CHECK]
       │ ──> Fail: Abort probe, safe hold
       ▼
[PHASE 2: CLOCKWISE MICRO-YAW] (+5° to +8° rotation)
       │ ──> Record time-aligned: Enc Heading, Sonar Range/Dropout, Cam Bearing
       ▼
[PHASE 3: RETURN TO HEADING] (Closed-loop return to reference)
       │ ──> Verify encoder return within ±1° tolerance
       ▼
[PHASE 4: COUNTER-CLOCKWISE MICRO-YAW] (-5° to -8° rotation)
       │ ──> Record complementary acoustic response
       ▼
[PHASE 5: RESTORE & EVALUATE]
       │
       ▼
[EVALUATION OUTPUT]
   ├── 1. HUMAN_CONSISTENT
   ├── 2. COMPETING_REFLECTOR_CONSISTENT
   └── 3. UNRESOLVED
```

---

## 4. Hypothesis Testing & Classification Criteria

During the probe, the time-series correlation between the robot's encoder-measured actual heading $\theta_{\text{robot}}(t)$, ultrasonic range $R(t)$, and visual target bearing $\theta_{\text{cam}}(t)$ is evaluated:

### 1. `HUMAN_CONSISTENT`
- When the robot yaws by $\Delta \theta$, the camera target moves in the opposite angular direction in the robot frame ($\Delta \theta_{\text{cam}} \approx -\Delta \theta_{\text{robot}}$).
- The ultrasonic return tracks the expected geometric distance of the human without abrupt dropout before the beam boundary.
- **Robot Action:** Continue human-following with verified range setpoint.

### 2. `COMPETING_REFLECTOR_CONSISTENT`
- When the robot yaws, the ultrasonic range exhibits an immediate step change or drops out early, revealing that the reflector was an edge/obstacle at a different bearing than the human.
- The visual tracking of the human remains continuous while the ultrasonic echo drops or attaches to a stationary background plane.
- **Robot Action:** Inhibit forward motion along the reflector's bearing; maintain visual tracking while executing local obstacle avoidance.

### 3. `UNRESOLVED`
- Human walked rapidly or turned during the probe maneuver, confounding ego-motion and target motion.
- Ultrasonic returns were intermittent, noisy, or completely absent.
- Encoder motion showed wheel slip or did not reach commanded threshold.
- **Robot Action:** Default to fail-safe hold (zero velocity), do not commit to association, repeat passive observation or request secondary probe after cooldown.
