# Project Implementation Audit & Codebase Inspection
**Project:** Active-Probing Sensor-Association Mobile Robot (TRL-4 Prototype)  
**Date of Audit:** October 18, 2026  
**Target Submission:** October 2026 Patent Filing (India Jurisdiction)

---

## 1. Executive Summary

An audit of the repository located at `c:\Users\UTSAV ANAND SHARMA\OneDrive - vit.ac.in\VIT\ROBO PROJECT\Robot_Drive_Clean` was performed against the requirements set out in the **Antigravity Master Project Brief (Active-Probing Sensor-Association Mechanism for an Autonomous Human-Following Robot)**.

The project is structured across two computational targets:
1. **STM32F401RE Nucleo-64:** Real-time motor PWM, encoder odometry, ultrasonic pulse timing, safety watchdog, and execution of physical motion perturbations.
2. **ESP32-S3 DevKit N16R8:** OV3660 camera acquisition, human detection/tracking, ambiguity detection, high-level probe trigger, sensor-association hypothesis evaluation, and Wi-Fi data telemetry.

---

## 2. Inventory of Existing Implementation

### A. STM32 Nucleo-F401RE Subsystem (`Core/Src/` & `Core/Inc/`)
- **Status:** **Fully Implemented & Compiled** (`Robot_Drive_Clean.elf`, 28.3 KB flash, 0 errors, 0 warnings with GCC 13.3).
- **Peripherals Configured:**
  - `TIM1` (Advanced Timer): 1 kHz PWM on Channel 1 (PA8) and Channel 2 (PA9), with explicit Main Output Enable (`__HAL_TIM_MOE_ENABLE(&htim1)`) enabled in `motor.c`.
  - `TIM3` & `TIM4` (General Purpose Timers): Hardware quadrature encoder interface (`TIM_ENCODERMODE_TI12`, 4x decoding) configured on PB4/PB5 (Left) and PB6/PB7 (Right).
  - `USART2`: Interrupt-driven asynchronous serial on PA2 (TX) and PA3 (RX) at 115200 baud.
  - `DWT` (Data Watchpoint & Trace): Sub-microsecond cycle counter enabled on Cortex-M4 for HC-SR04 pulse measurement on PB8 (TRIG) and PB9 (ECHO).
  - `Slew-Rate Limiter`: Caps motor acceleration to 50 PWM units / 10 ms to prevent mechanical gearbox wear.
  - `Communication Watchdog`: Shuts down motors to 0 PWM if no serial packet arrives within 500 ms.
  - `Obstacle Emergency Override`: Clamps forward motor drive to 0 if ultrasonic distance $\le$ 15 cm.

### B. ESP32-S3 Subsystem (`ESP32S3_Firmware/`)
- **Status:** **Partially Implemented - Requires Pin & Architecture Update for N16R8**.
- **Existing Assets:**
  - `ESP32S3_Firmware.ino`: Wi-Fi Access Point (`Robot-Drive-AP`), WebServer (Port 80), WebSockets (Port 81), and DNS Captive Portal.
  - `web_dashboard.h`: Embedded browser interface with real-time MediaPipe Hand Tracking, virtual touch joystick, and telemetry visualizer.
  - `stm32_uart.cpp`: Hardware serial transmitter (20 Hz keepalive) and `#TLM` telemetry receiver.
- **Identified Deficiencies to Remediate:**
  1. *Pin Conflict:* Default sketch previously used GPIO 17 & 18 for UART, which conflicts with DVP camera data lines on N16R8. (Remediated: shifted to GPIO 43 & 44).
  2. *Brownout Cause:* The board was resetting due to insufficient USB power during Wi-Fi burst; external 3S LiPo + 5V buck converter is required.
  3. *Active Probing Logic:* The probe state machine (`BASELINE` vs `PROPOSED` micro-yaw probe maneuver) and time-aligned CSV logging must be integrated to satisfy Phase 3 and Phase 6 of the brief.

---

## 3. Gap Analysis Against Patent Brief Requirements

| Brief Phase / Requirement | Current Code Status | Required Action for TRL-4 Prototype |
| :--- | :--- | :--- |
| **Phase 1 — Repository & Hardware Audit** | In progress | Deliver hardware checklist, risk analysis, and dated timeline. |
| **Phase 2 — Encoder & Motor Scaling** | Implemented in STM32 | Verify physical ticks-per-revolution and millimeter scaling on hardware. |
| **Phase 3 — Controlled Micro-Yaw Probe** | Missing dedicated state | Add deterministic probe state machine on STM32 (commanded $\pm 5^\circ - 8^\circ$ yaw). |
| **Phase 4 — Ultrasonic Characterization** | Basic polling in STM32 | Record beam dropout and reflection profile during controlled yaw. |
| **Phase 5 — Camera Integration** | MediaPipe in Web Cockpit | Stream camera feed from OV3660 on ESP32-S3 or run browser vision. |
| **Phase 6 — Synchronized Logging** | Telemetry stream exists | Create time-aligned CSV datalogger on ESP32 / PC test runner. |
| **Phase 7 — Baseline vs. Proposed Tests** | Python test script exists | Update `robot_control_test.py` to record multi-trial benchmark datasets. |
| **Phase 8 — Deterministic Classifier** | Not yet implemented | Implement the 3-state output (`HUMAN_CONSISTENT`, `COMPETING_REFLECTOR_CONSISTENT`, `UNRESOLVED`). |

---

## 4. Change Control & Preservation Policy

All existing files (`Core/`, `Drivers/`, `Robot_Drive_Clean.ioc`, `robot_control_test.py`) will remain intact. Changes will be added modularly and tested incrementally to guarantee hardware stability.
