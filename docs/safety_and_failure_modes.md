# Safety Architecture & Technical Failure Risk Analysis
**Project:** Active-Probing Sensor-Association Mobile Robot (TRL-4 Prototype)  
**Document Version:** 1.0  
**Target Submission:** October 2026 Patent Filing (India Jurisdiction)

---

## 1. Top Five Critical Technical Failure Risks & Mitigations

### Risk 1: Overvoltage Destruction from 3S LiPo Battery
- **Hazard:** A 3S LiPo pack delivers up to 12.6V. If this voltage is connected directly to the STM32 5V/3.3V or ESP32 5V/VIN pins, both microcontrollers, camera, and encoders will be destroyed immediately.
- **Root Cause:** Accidental connection of raw battery rail to logic power headers.
- **Firmware & Hardware Mitigations:**
  1. Mandatory physical DC-DC step-down buck converter tuned and multimeter-verified to $5.05\text{ V} \pm 0.05\text{ V}$ before connecting to boards.
  2. Separate colored power wiring (Red = 5.0V Logic, Yellow/Orange = 11.1V Motor VM, Black = Common GND).
  3. Inline 3A fast-blow fuse on battery positive lead.

---

### Risk 2: Communication Loss Leading to Uncontrolled Motion Runaway
- **Hazard:** If the ESP32-S3 crashes, locks up, or serial wire disconnects while the robot is driving or executing a probe, the robot could run away continuously.
- **Root Cause:** Software exception, memory exhaustion, or mechanical jumper disconnection.
- **Firmware Mitigations:**
  1. **Strict 500ms Hardware Watchdog:** The STM32 low-level firmware monitors UART packet arrival. If no valid packet arrives within 500 ms, STM32 immediately commands `0` PWM and enters `MOTOR_STATE_BRAKE`.
  2. **Active Keepalive Stream:** ESP32-S3 transmits at 20 Hz (50 ms interval). Any pause $\ge 500\text{ ms}$ triggers a fail-safe stop.
  3. **TB6612 STBY Pin Assertion:** On critical error, STM32 drives pin PA10 (STBY) LOW, instantly shutting down the H-bridge output FETs into high-impedance mode.

---

### Risk 3: Wheel Slip or Carpet Friction Confounding Encoder Heading
- **Hazard:** The active probe relies on encoder-measured micro-yaw ($\Delta \theta$). If a wheel slips on smooth tile or stalls on a carpet seam, the robot assumes it rotated when it physically did not (or rotated less than expected).
- **Root Cause:** Non-holonomic contact dynamics, wheel-ground traction loss.
- **Firmware Mitigations:**
  1. **Probe Integrity Check:** During a micro-yaw probe, both encoders must record opposing tick counts within a $\pm 25\%$ symmetry tolerance (Left ticks $\approx -$Right ticks).
  2. If encoder asymmetry exceeds threshold or tick accumulation stalls, the STM32 flags `PROBE_INTEGRITY_FAULT`, aborts the probe immediately, and returns `UNRESOLVED`.
  3. Maximum probe duration timeout: If commanded yaw is not achieved within 800 ms, the probe aborts.

---

### Risk 4: False-Positive Human Association Causing Obstacle Collision
- **Hazard:** The robot incorrectly classifies a close obstacle (e.g., chair leg or wall corner) as the human target and accelerates toward it.
- **Root Cause:** Overly aggressive heuristic or noise in ultrasonic reflection data.
- **Firmware Mitigations:**
  1. **Independent Low-Level Collision Guard:** Independent of high-level perception, the STM32 firmware checks HC-SR04 distance every 60 ms. If measured distance $\le 15.0\text{ cm}$, forward PWM is clamped to zero, overriding any high-level forward command.
  2. **Conservative Hypothesis Testing:** If correlation between visual bearing shift and acoustic range profile is ambiguous or noisy, the classifier **MUST output `UNRESOLVED`**. It is strictly forbidden to guess or default to `HUMAN_CONSISTENT`.
  3. **Active Dynamic Braking:** Low confidence ($< 50\%$) immediately invokes active short-brake mode on TB6612 (AIN1=1, AIN2=1, BIN1=1, BIN2=1) rather than coasting.

---

### Risk 5: Probe-Induced Collision with Bystanders or Surrounding Clutter
- **Hazard:** While executing a micro-yaw rotation, the robot's corners or rear chassis strike an unnoticed adjacent object or bystander.
- **Root Cause:** Executing an active probe without checking local clearance.
- **Firmware Mitigations:**
  1. **Pre-Probe Eligibility Gate:** A probe maneuver is strictly **INHIBITED** if:
     - Current ultrasonic distance is $< 30\text{ cm}$ (insufficient clearance).
     - Robot is actively turning or moving at speed $> 200\text{ mm/s}$.
     - Previous probe was completed less than $2.0\text{ seconds}$ ago (cooldown limit).
  2. **Bounded Rotation Envelope:** Commanded probe angle is strictly bounded to $\le \pm 8^\circ$, minimizing the outer chassis swept radius to $< 1.5\text{ cm}$.

---

## 2. Safety State Machine Summary

| State | Entry Condition | Action on Motors | Recovery Action |
| :--- | :--- | :--- | :--- |
| **NORMAL_FOLLOWING** | Camera Conf $\ge 50\%$, Sonar $> 30\text{ cm}$, No Ambiguity | Proportional Differential Steering | Continue tracking |
| **AMBIGUITY_DETECTED**| Visual/Acoustic Discrepancy detected | Reduce speed, evaluate probe eligibility | Check safety conditions |
| **PROBING_ACTIVE** | Probe conditions met | Execute bounded micro-yaw ($\pm 6^\circ$) | Record time-aligned log |
| **OBSTACLE_OVERRIDE** | Ultrasonic Distance $\le 15.0\text{ cm}$ | Forward PWM forced to 0 | Safe hold / Wait for path clear |
| **COMM_TIMEOUT** | Serial silence $> 500\text{ ms}$ | Motors Active Dynamic Brake | Wait for valid UART packet |
| **INTEGRITY_FAULT** | Wheel slip or encoder mismatch | Abort probe, return `UNRESOLVED` | Cooldown period (2.0s) |
