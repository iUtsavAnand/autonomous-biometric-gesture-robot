# Step-by-Step Build, Wiring & Testing Instructions
**Project:** Active-Probing Sensor-Association Mobile Robot (TRL-4 Prototype)  
**Document Version:** 1.0  
**Target Submission:** October 2026 Patent Filing (India Jurisdiction)

---

## 1. Dated Project Schedule (Target: End of October 2026)

Working backward from the final patent filing target window (October 29–31, 2026):

| Date | Phase | Key Milestone & Deliverable |
| :--- | :--- | :--- |
| **Oct 18 (Today)** | **Phase 1: Setup & Power** | Complete hardware verification checklist; tune 5.0V buck converter; complete wiring; eliminate brownouts. |
| **Oct 19–20** | **Phase 2 & 3: Motors & Probe** | Verify physical ticks/rev; execute minimum controlled micro-yaw ($\pm 6^\circ$) on STM32; verify return-to-heading within $\pm 0.8^\circ$. |
| **Oct 21–22** | **Phase 4 & 5: Perception** | Record ultrasonic beam dropout profile during controlled rotation; align camera bearing timestamps with odometry. |
| **Oct 23–24** | **Phase 6 & 7: Benchmarking** | Run synchronized 20 Hz datalogger across 5 standardized test conditions (10 Baseline + 10 Proposed trials each). |
| **Oct 25** | **Phase 8: Classifier & Metrics** | Compute True Association Rate, False Association Rate, and Unresolved rates; generate comparison plots. |
| **Oct 26–28** | **Phase 10: Patent Drafting** | Complete Invention Disclosure document, prior art analysis, and engineering diagrams for Indian patent agent. |
| **Oct 29–31** | **Filing Window** | Final review with registered Indian patent attorney and formal provisional patent filing. |

---

## 2. Step-by-Step Physical Assembly & Wiring Guide

Follow this sequence strictly to ensure no components are damaged by overvoltage:

### STEP 1: Power Subsystem Assembly
1. Take your **DC-DC Step-Down (Buck) Converter** (e.g., LM2596 or MP1584).
2. Connect the **3S LiPo battery** to the **IN+** and **IN-** terminals through a physical power switch.
3. Turn on the switch.
4. **DO NOT connect any microcontroller yet!**
5. Probe the **OUT+** and **OUT-** terminals with a digital multimeter in DC Volts mode.
6. Slowly turn the brass screw on the blue potentiometer counter-clockwise until your multimeter reads **exactly 5.05 V**.
7. Turn off the power switch.

### STEP 2: Ground Bus & Motor Power Connections
1. Solder or connect a common ground rail.
2. Connect:
   - Buck Converter **OUT-** $\rightarrow$ Common Ground Rail.
   - 3S LiPo **Battery (-)** $\rightarrow$ Common Ground Rail.
   - TB6612FNG pins **GND** and **PGND** $\rightarrow$ Common Ground Rail.
   - STM32 Nucleo pin **GND** $\rightarrow$ Common Ground Rail.
   - ESP32-S3 pin **GND** $\rightarrow$ Common Ground Rail.
   - HC-SR04 pin **GND** $\rightarrow$ Common Ground Rail.
   - GA12-N20 Encoders pin **GND** $\rightarrow$ Common Ground Rail.
3. Connect the 3S LiPo **Battery (+) 11.1V** (after the switch) directly to TB6612FNG pin **VM**.

### STEP 3: 5.0V Regulated Logic Power Connections
Connect the verified **5.05V OUT+** from the buck converter to:
- TB6612FNG pin **VCC**
- STM32 Nucleo pin **5V** (CN7 pin 18)
- ESP32-S3 pin **5V** (or **VIN**)
- HC-SR04 pin **VCC**

### STEP 4: Motor & Sensor Control Wiring to STM32F401RE
| Signal | Component Pin | STM32 Nucleo Header Pin |
| :--- | :--- | :--- |
| **Left PWM** | TB6612 PWMA | **PA8** (CN10 pin 23) |
| **Right PWM** | TB6612 PWMB | **PA9** (CN10 pin 21) |
| **Left Dir A** | TB6612 AIN1 | **PB12** (CN10 pin 16) |
| **Left Dir B** | TB6612 AIN2 | **PB13** (CN10 pin 18) |
| **Right Dir A** | TB6612 BIN1 | **PB14** (CN10 pin 28) |
| **Right Dir B** | TB6612 BIN2 | **PB15** (CN10 pin 26) |
| **Standby** | TB6612 STBY | **PA10** (CN10 pin 33) |
| **Left Enc A** | Left Motor C1 | **PB4** (CN10 pin 27 / D5) |
| **Left Enc B** | Left Motor C2 | **PB5** (CN10 pin 29 / D4) |
| **Right Enc A** | Right Motor C1 | **PB6** (CN10 pin 17 / D10) |
| **Right Enc B** | Right Motor C2 | **PB7** (CN10 pin 19 / D11) |
| **Sonar Trig** | HC-SR04 TRIG | **PB8** (CN10 pin 3) |
| **Sonar Echo** | HC-SR04 ECHO | **PB9** (CN10 pin 5) |
| **Encoders VCC** | Both Encoders VCC | **3V3** (CN6 pin 4) |

### STEP 5: Serial Communication Link (ESP32-S3 to STM32)
| ESP32-S3 N16R8 Pin | STM32 Nucleo Pin | Function |
| :--- | :--- | :--- |
| **GPIO 43** (TXD) | **PA3** (D0 / RX) | Motion Commands & Micro-Yaw Requests |
| **GPIO 44** (RXD) | **PA2** (D1 / TX) | Real-time Telemetry Feedback Stream |
| **GND** | **GND** | Ground reference (already connected in Step 2) |

---

## 3. Initial Firmware Verification (No-Load Bench Test)

1. Elevate the robot chassis so both wheels can spin in the air without touching the ground.
2. Turn ON the 3S LiPo battery power switch.
3. Observe:
   - STM32 Green LED LD2 pulses smoothly (firmware loop active).
   - ESP32-S3 boots without brownout resets.
4. On your phone or laptop, open Wi-Fi settings and connect to **`Robot-Drive-AP`** (Password: `robot1234`).
5. Open browser to **`http://192.168.4.1/`**.
6. Check that the live telemetry cards on the right show:
   - Ultrasonic Distance: Reading room distance in cm.
   - Left & Right Encoders: Increment when wheels are gently turned by hand.
   - Proximity safety bar: Turns red when you place a hand closer than 15 cm.
7. Tap the virtual joystick forward $\rightarrow$ verify both wheels spin forward smoothly.
