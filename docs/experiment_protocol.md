# Experimental Protocol & Data-Logging Schema
**Project:** Active-Probing Sensor-Association Mobile Robot (TRL-4 Prototype)  
**Document Version:** 1.0  
**Target Submission:** October 2026 Patent Filing (India Jurisdiction)

---

## 1. Minimum Encoder-Controlled Micro-Yaw Experiment

Before evaluating the full multi-sensor classifier, a minimum controlled micro-yaw validation experiment must be executed on the physical chassis.

### Objective
Verify that the robot can execute a commanded small rotation ($\Delta \theta_{\text{cmd}} = \pm 6.0^\circ$), measure actual displacement using quadrature encoders, achieve the rotation within $\pm 0.8^\circ$ accuracy, and return to the original reference heading ($\theta_0$) without mechanical stall or runaway.

### Test Setup
1. **Surface:** Smooth, uniform indoor flooring (lab linoleum or hardwood tile).
2. **Reference Marker:** Ground-level laser pointer or optical protractor grid marking the $0^\circ$ centerline.
3. **Chassis State:** Elevated no-load test first; then ground-contact test with battery installed.

### Execution Procedure
1. Send serial command: `$,0,6,100\n` (Gesture ID `6` = Micro-Yaw Probe Request).
2. The STM32 initiates Phase 1: Clockwise yaw at nominal speed (PWM 300) until encoder delta reaches calculated ticks:
   $$\Delta \text{Ticks}_{\text{target}} = \frac{\Delta \theta_{\text{rad}} \times L_w \times \text{PPR}}{\pi \times D_w}$$
   For $6^\circ$ ($0.1047\text{ rad}$), $L_w = 95\text{ mm}$, $D_w = 43\text{ mm}$, $\text{PPR} = 840$:
   $$\Delta \text{Ticks}_{\text{target}} \approx \frac{0.1047 \times 95 \times 840}{3.14159 \times 43} \approx 62 \text{ ticks}$$
3. Phase 2: Active Dynamic Brake for 100 ms; record peak actual yaw $\theta_{\text{peak}}$.
4. Phase 3: Closed-loop reverse rotation to return to $\theta_0$ reference within $\pm 10$ ticks.
5. Record total duration, overshoot, and final heading offset.

---

## 2. Synchronized Data-Logging Schema

To provide credible, tamper-proof experimental evidence for patent filing, all sensor streams must be logged into a structured, time-aligned CSV format at 20 Hz (50 ms resolution).

### CSV Column Specification (`experiments/raw_data/trial_XXXX.csv`)

| Column # | Field Name | Data Type | Units / Range | Description |
| :---: | :--- | :---: | :---: | :--- |
| **1** | `timestamp_ms` | `uint32` | Milliseconds | Monotonic system clock timestamp |
| **2** | `seq_num` | `uint32` | Integer | Packet sequence counter (detects dropped frames) |
| **3** | `robot_state` | `uint8` | Enum (0–6) | 0: IDLE, 1: FOLLOW, 2: AMBIGUITY, 3: PROBING, 4: BRAKE, 5: FAULT |
| **4** | `enc_ticks_l` | `int32` | Ticks | Left wheel cumulative quadrature ticks |
| **5** | `enc_ticks_r` | `int32` | Ticks | Right wheel cumulative quadrature ticks |
| **6** | `actual_heading_deg` | `float` | Degrees ($-180.0$ to $+180.0$) | Encoder-derived ego-motion heading: $\theta = \frac{(R-L) \times \text{mm\_per\_tick}}{L_w} \times \frac{180}{\pi}$ |
| **7** | `actual_speed_mm_s` | `float` | mm/s | Linear forward velocity derived from wheel encoders |
| **8** | `sonar_range_cm` | `float` | Centimeters ($2.0 - 400.0$) | HC-SR04 raw range observation |
| **9** | `sonar_valid` | `uint8` | Boolean (0 or 1) | 1 = Clean echo received; 0 = Dropout / Timeout |
| **10**| `cam_bearing_deg` | `float` | Degrees ($-45.0$ to $+45.0$) | Visual angle of human centroid relative to camera optical axis |
| **11**| `cam_confidence` | `uint8` | Percent (0 – 100) | Visual detection and tracking confidence score |
| **12**| `probe_active` | `uint8` | Boolean (0 or 1) | 1 = Robot is actively executing motion perturbation |
| **13**| `ground_truth_label` | `string` | Categorical | `HUMAN_ONLY`, `OBSTACLE_ONLY`, `COMPETING_FRONT`, `OCCLUSION` |
| **14**| `classifier_output` | `string` | Categorical | `HUMAN_CONSISTENT`, `COMPETING_REFLECTOR_CONSISTENT`, `UNRESOLVED` |

---

## 3. Experimental Test Matrix (Baseline vs. Proposed)

To establish statistical validity, **20 trials per condition** (10 Baseline + 10 Proposed) will be executed across these standardized layouts:

```
  CONDITION 1: Human Only (Ground Truth: HUMAN)
  [Robot] ────────── 1.5 meters ──────────► [Human Standing Directly Ahead]

  CONDITION 2: Static Obstacle Only (Ground Truth: OBSTACLE)
  [Robot] ────────── 1.2 meters ──────────► [15cm Cardboard Cylinder / Box]

  CONDITION 3: Competing Closer Reflector (Ground Truth: COMPETING_CLOSER)
  [Robot] ──── 0.8m ────► [Obstacle at +10°]
          ──────────── 1.8m ────────────► [Human at +15°]

  CONDITION 4: Competing Farther Reflector (Ground Truth: COMPETING_FARTHER)
  [Robot] ──── 1.2m ────► [Human at -10°]
          ──────────── 2.2m ────────────► [Wall/Cabinet at -12°]

  CONDITION 5: Moving Human with Static Clutter
  [Robot] ──── Static Chair at 1.0m ────► [Human walking across background]
```

### Quantitative Metrics to Report
- **True Association Rate:** Percentage of trials where human was correctly associated without false range locks.
- **False Association Rate:** Percentage of trials where a static obstacle was incorrectly tracked as a human.
- **Unresolved Rate:** Percentage of ambiguous cases safely identified as `UNRESOLVED` (preventing false commitment).
- **Time to Resolution:** Mean duration from ambiguity detection to verified classification.
- **Energy / Distance Overhead:** Net linear and angular deviation introduced by the micro-yaw perturbation.
