# Hardware Verification Checklist & Parameter Specification
**Project:** Active-Probing Sensor-Association Mobile Robot (TRL-4 Prototype)  
**Document Version:** 1.0  
**Target Date:** October 2026 Patent Filing (India Jurisdiction)

---

## 1. Confirmed Hardware Components

| Component | Part / Model Number | Verified Functionality / Status | Electrical Constraints |
| :--- | :--- | :--- | :--- |
| **Microcontroller 1** | STM32 Nucleo-F401RE (ARM Cortex-M4 @ 84 MHz) | Firmware compiled, TIM1 PWM + MOE enabled, TIM3/TIM4 encoder input capture configured | 5.0 V logic via E5V / USB. 3.3 V I/O voltage level. |
| **Microcontroller 2** | ESP32-S3 DevKit N16R8 (16MB Flash, 8MB Octal PSRAM) | Wi-Fi SoftAP, WebServer, WebSockets, UART link to STM32 | 5.0 V VIN input. 3.3 V logic. Octal PSRAM uses GPIOs 33–37 internally. |
| **Camera Sensor** | OV3660 (3MP DVP Camera Module) | 24-pin 0.5mm FPC socket on ESP32-S3 | Connects to DVP pins (GPIOs 4, 5, 6, 7, 8, 9, 10, 11, 12, 13, 15, 16, 17, 18). |
| **Motor Driver** | TB6612FNG Dual H-Bridge Driver | Direction pins on PB12–PB15, PWM on PA8/PA9, STBY on PA10 | **VM:** 11.1 V – 12.6 V (from 3S LiPo). **VCC:** 5.0 V logic. Max continuous current: 1.2 A per channel. |
| **Motors** | Two GA12-N20 DC Gearmotors | Differential drive traction | Rated 6V – 12V DC. Metal spur gearbox. |
| **Encoders** | Dual Magnetic Hall Quadrature Encoders | Mounted on rear shaft of GA12-N20 motors | 3.3 V Hall power. 2 channels (A & B) per motor, 90° phase shift. |
| **Ultrasonic Sensor**| HC-SR04 Range Finder | Front-facing center-mounted range observation | 5.0 V VCC power required for ultrasound transducers. Trig on PB8, Echo on PB9. |
| **Chassis** | Two-wheel differential drive + passive caster | Physical base for motion perturbation | Two front drive wheels + 1 low-friction rear caster wheel. |
| **Battery System** | 3S LiPo Battery (11.1 V nominal, 12.6 V peak) | External primary power source | Must pass through high-efficiency Step-Down Buck Converter (e.g., LM2596) to generate 5.0 V logic rail! |

---

## 2. Unknown Parameters & Measurement Checklist

The following physical parameters are required for accurate kinematic calculations. Default values have been initialized in firmware; physical measurements must be recorded before final patent benchmarking.

| Parameter | Default Firmware Estimate | Measurement Procedure | Status |
| :--- | :--- | :--- | :--- |
| **Wheel Diameter ($D_w$)** | `43.0 mm` | Measure rubber wheel outer diameter with digital caliper across 3 axes. | `[PENDING PHYSICAL MEASUREMENT]` |
| **Track Width / Wheelbase ($L_w$)**| `95.0 mm` | Measure center-to-center distance between the two drive wheel contact patches. | `[PENDING PHYSICAL MEASUREMENT]` |
| **Gearbox Ratio ($R_g$)** | `30:1` (Estimated) | Count output revolutions while manually turning motor pinion or inspecting gearbox stamping. | `[PENDING SPECIFICATION VERIFICATION]` |
| **Encoder Shaft Pulses ($P_m$)** | `7 PPR` | Rotate motor shaft 1 revolution manually and observe raw ticks under 4x decoding. ($7 \times 4 \times 30 = 840$ ticks/rev). | `[PENDING CALIBRATION]` |
| **HC-SR04 Center Offset ($d_s$)** | `+45.0 mm` (Forward of axle) | Measure distance from wheel axle line to HC-SR04 front transducer face. | `[PENDING PHYSICAL MEASUREMENT]` |
| **Camera Center Offset ($d_c$)** | `+45.0 mm` (Above sonar) | Measure height and forward offset of OV3660 lens relative to robot center. | `[PENDING PHYSICAL MEASUREMENT]` |

---

## 3. Pre-Flight Verification Checklist

Run through this checklist before switching on the 3S LiPo battery power:

- [ ] **Step 1: Multimeter Voltage Check on Buck Converter**  
  Disconnect the 5V output of the buck converter from all boards. Connect the 3S LiPo to the buck converter input. Measure the output with a digital multimeter. **Tune the potentiometer until the output reads exactly 5.00 V – 5.10 V.**  
  *(DO NOT proceed until verified — overvoltage will destroy the MCUs).*
- [ ] **Step 2: Common Ground Continuity**  
  With power OFF, verify zero ohms resistance ($< 0.5\ \Omega$) between:
  - Battery Negative (-)
  - Buck Converter GND
  - ESP32-S3 GND
  - STM32 Nucleo GND
  - TB6612FNG GND
  - HC-SR04 GND
- [ ] **Step 3: Free Wheel Spin (No Load Test)**  
  Elevate the robot chassis so both wheels can spin freely in the air without touching the floor.
- [ ] **Step 4: Manual Wheel Direction Verification**  
  Spin the left wheel forward by hand $\rightarrow$ check that left encoder counts increment positively. Spin the right wheel forward by hand $\rightarrow$ check that right encoder counts increment positively.
- [ ] **Step 5: Ultrasonic Free Field Check**  
  Point the robot at a flat wall 50 cm away $\rightarrow$ verify reading is $50 \pm 2$ cm. Cover the sensor with a hand at 10 cm $\rightarrow$ verify proximity warning activates and distance drops below 15 cm.
- [ ] **Step 6: Watchdog Cutoff Check**  
  Unplug the UART wire between ESP32 and STM32 while wheels are turning $\rightarrow$ verify STM32 halts motors within 500 ms.
