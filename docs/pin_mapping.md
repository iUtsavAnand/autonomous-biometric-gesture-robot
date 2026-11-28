# Master Pin Mapping & Electrical Interconnect Specification
**Project:** Active-Probing Sensor-Association Mobile Robot (TRL-4 Prototype)  
**Document Version:** 1.0  
**Target Date:** October 2026 Patent Filing (India Jurisdiction)

---

## 1. Power Distribution Architecture (3S LiPo Battery System)

> [!CAUTION]
> **CRITICAL VOLTAGE WARNING:**  
> A 3S LiPo battery provides **11.1 V nominal (up to 12.6 V fully charged)**.  
> **DO NOT** connect the 11.1 V / 12.6 V battery directly to the 5V or 3.3V pins of the ESP32-S3 or STM32 Nucleo! Doing so will instantly destroy both microcontrollers.
> A high-efficiency **DC-DC Step-Down (Buck) Converter** (e.g., LM2596, MP1584, or XL4015) is **MANDATORY** to step down 11.1V to regulated **5.0V**.

### Power Rail Summary Table

| Power Rail | Voltage Range | Source | Destinations |
| :--- | :--- | :--- | :--- |
| **BATT_RAW (Motor Power)** | 9.9 V – 12.6 V | 3S LiPo Battery via Fuse/Switch | TB6612FNG **VM** Pin (Motor Driver Power, rated to 15V) |
| **REG_5V0 (Logic Power)** | 5.0 V ± 0.1 V (2.5A min) | DC-DC Buck Converter (Step-down from 3S LiPo) | ESP32-S3 **5V/VIN**, STM32 Nucleo **E5V/5V**, HC-SR04 **VCC**, TB6612FNG **VCC** |
| **GND (Common Ground)** | 0.0 V (Reference) | Battery Negative | **ALL COMPONENTS MUST SHARE COMMON GROUND!** |

### Complete Power Wiring Schematic
```
  [3S LiPo Battery: 11.1V - 12.6V]
      │
      ├──(+) RED ─────────[Power Switch]────┬────► TB6612FNG "VM" pin (Motor Voltage: 11.1V)
      │                                     │
      │                                     └────► [DC-DC Buck Converter IN+]
      │                                                │
      │                                                │ (Steps down 11.1V to clean 5.0V)
      │                                                ▼
      │                                            [5.0V OUT+]
      │                                                ├────► ESP32-S3 "5V" or "VIN" pin
      │                                                ├────► STM32 Nucleo "5V" (CN7 pin 18)
      │                                                ├────► TB6612FNG "VCC" (Logic 5V)
      │                                                └────► HC-SR04 "VCC" (5V required)
      │
      └──(-) BLACK ────────────────────────────────────┬────► [DC-DC Buck Converter IN- / OUT-]
                                                       ├────► TB6612FNG "GND" (Both PGND & GND)
                                                       ├────► ESP32-S3 "GND"
                                                       ├────► STM32 Nucleo "GND" (CN7 pin 20/22)
                                                       ├────► HC-SR04 "GND"
                                                       └────► GA12-N20 Encoder "GND"
```

---

## 2. Microcontroller Inter-Board Communication (UART Link)

The ESP32-S3 N16R8 handles high-level vision, ambiguity detection, and experiment logging.  
The STM32 Nucleo-F401RE handles low-level encoder odometry, closed-loop micro-yaw probing, TB6612 PWM, and ultrasonic timing.

> [!IMPORTANT]
> On the ESP32-S3 N16R8 with camera, **GPIO 17 and 18 are DVP camera data pins (`Y8`, `Y7`)**.  
> Therefore, we use **GPIO 43 (U0TXD)** and **GPIO 44 (U0RXD)** (or GPIO 1 and GPIO 2) on the ESP32-S3 header to completely avoid camera bus collisions!

| Wire # | Signal Name | ESP32-S3 N16R8 Pin | STM32 Nucleo-F401RE Pin | Signal Description |
| :---: | :--- | :--- | :--- | :--- |
| **1** | **ESP_TX $\rightarrow$ STM_RX** | **GPIO 43** (or GPIO 1) | **PA3** (Header D0 / USART2_RX) | Motion Commands & Probe Requests (`$,<x_err>,<gesture_id>,<conf>\n`) |
| **2** | **ESP_RX $\leftarrow$ STM_TX** | **GPIO 44** (or GPIO 2) | **PA2** (Header D1 / USART2_TX) | Synchronized Telemetry Feed (`#TLM,<enc_l>,<enc_r>,<dist_cm>,...`) |
| **3** | **COMMON GND** | **GND** | **GND** (Header GND) | **MANDATORY Ground Reference** |

---

## 3. STM32 Nucleo-F401RE Pin Connections

### A. TB6612FNG Motor Driver Interface
| TB6612FNG Pin | STM32F401RE Pin | STM32 Peripheral / Mode | Purpose |
| :--- | :--- | :--- | :--- |
| **PWMA** | **PA8** | TIM1_CH1 (PWM Generation) | **Left Motor Speed** (Advanced Timer MOE enabled, 1 kHz) |
| **PWMB** | **PA9** | TIM1_CH2 (PWM Generation) | **Right Motor Speed** (Advanced Timer MOE enabled, 1 kHz) |
| **AIN1** | **PB12** | GPIO Output Push-Pull | **Left Motor Direction A** |
| **AIN2** | **PB13** | GPIO Output Push-Pull | **Left Motor Direction B** |
| **BIN1** | **PB14** | GPIO Output Push-Pull | **Right Motor Direction A** |
| **BIN2** | **PB15** | GPIO Output Push-Pull | **Right Motor Direction B** |
| **STBY** | **PA10** | GPIO Output Push-Pull | Driver Standby Enable (Driven HIGH to enable H-Bridge) |
| **VM** | — | Connected to **3S LiPo (11.1V)** | Motor H-bridge drive voltage |
| **VCC** | — | Connected to **Buck Regulated 5V** | Internal logic voltage |
| **GND** | — | Connected to **Common GND** | Ground reference |
| **AO1** | — | Connected to **Left Motor M1** | Left Motor Terminal 1 |
| **AO2** | — | Connected to **Left Motor M2** | Left Motor Terminal 2 |
| **BO1** | — | Connected to **Right Motor M1** | Right Motor Terminal 1 |
| **BO2** | — | Connected to **Right Motor M2** | Right Motor Terminal 2 |

### B. GA12-N20 Quadrature Encoders (Pin Order: `M1 | GND | C1 | C2 | VCC | M2`)
| Motor / Pin | Connected To | Signal Description |
| :--- | :--- | :--- |
| **LEFT MOTOR** | | |
| **M1** | TB6612 **AO1** | Motor Power Terminal 1 |
| **GND** | Common **GND** | Hall Sensor Ground |
| **C1** | STM32 **PB4** (TIM3_CH1) | Left Wheel Encoder Phase A (CN10 pin 27 / D5) |
| **C2** | STM32 **PB5** (TIM3_CH2) | Left Wheel Encoder Phase B (CN10 pin 29 / D4) |
| **VCC** | STM32 **3V3** | Hall Sensor 3.3V Power (CN6 pin 4) |
| **M2** | TB6612 **AO2** | Motor Power Terminal 2 |
| **RIGHT MOTOR** | | |
| **M1** | TB6612 **BO1** | Motor Power Terminal 1 |
| **GND** | Common **GND** | Hall Sensor Ground |
| **C1** | STM32 **PB6** (TIM4_CH1) | Right Wheel Encoder Phase A (CN10 pin 17 / D10) |
| **C2** | STM32 **PB7** (TIM4_CH2) | Right Wheel Encoder Phase B (CN10 pin 19 / D11) |
| **VCC** | STM32 **3V3** | Hall Sensor 3.3V Power (CN6 pin 4) |
| **M2** | TB6612 **BO2** | Motor Power Terminal 2 |

### C. HC-SR04 Ultrasonic Distance Sensor
| HC-SR04 Pin | STM32F401RE Pin | STM32 Peripheral / Mode | Notes |
| :--- | :--- | :--- | :--- |
| **VCC** | — | Connected to **Buck Regulated 5V** | HC-SR04 requires 5.0V for reliable transducer burst |
| **GND** | — | Connected to **Common GND** | Ground |
| **TRIG** | **PB8** | GPIO Output Push-Pull | 10 µs clean trigger pulse generated by firmware |
| **ECHO** | **PB9** | GPIO Input (DWT cycle timing) | Measured by DWT sub-microsecond cycle counter. *Note: PB9 is 5V-tolerant on STM32F401, but a 1k/2k resistor divider is recommended for safety.* |

---

## 4. ESP32-S3 DevKit N16R8 Pin Connections

### A. OV3660 DVP Camera Interface (Internal on FPC Ribbon)
The OV3660 24-pin ribbon connector interfaces directly via the onboard FPC socket:
- **DVP Data Lines:** Y2 (GPIO 11), Y3 (GPIO 9), Y4 (GPIO 8), Y5 (GPIO 10), Y6 (GPIO 12), Y7 (GPIO 18), Y8 (GPIO 17), Y9 (GPIO 16)
- **Clock & Sync Lines:** XCLK (GPIO 15), PCLK (GPIO 13), VSYNC (GPIO 6), HREF (GPIO 7)
- **SCCB / I2C Control:** SIOD / SDA (GPIO 4), SIOC / SCL (GPIO 5)
- **Power & Reset:** PWDN (Unconnected/-1), RESET (Unconnected/-1)
- **Internal PSRAM:** The 8MB Octal PSRAM (R8) is permanently tied to GPIOs 33–37 internally.

### B. External Header Pins for Robotics Control
| ESP32-S3 Header Pin | Connected To | Function |
| :--- | :--- | :--- |
| **5V / VIN** | Regulated 5.0V Buck Output | Powers the ESP32-S3 and onboard 3.3V LDO |
| **GND** | Common System GND | Ground Reference |
| **GPIO 43 (U0TXD)** | STM32 Nucleo **PA3** | UART Serial TX (115200 baud) |
| **GPIO 44 (U0RXD)** | STM32 Nucleo **PA2** | UART Serial RX (115200 baud) |
| **GPIO 0 (BOOT)** | Pushbutton on PCB | Bootloader recovery |
| **CHIP_PU (RST)** | Pushbutton on PCB | Hardware reset |

---

## 5. TB6612FNG Direction Logic Truth Table

| Mode | AIN1 / BIN1 | AIN2 / BIN2 | PWMA / PWMB | Motor Output Action |
| :--- | :---: | :---: | :---: | :--- |
| **Forward Drive** | **HIGH (1)** | **LOW (0)** | PWM Duty (0–1000) | Clockwise Rotation |
| **Reverse Drive** | **LOW (0)** | **HIGH (1)** | PWM Duty (0–1000) | Counter-Clockwise Rotation |
| **Active Short Brake** | **HIGH (1)** | **HIGH (1)** | 0 | Dynamic Motor Braking |
| **Coasting Stop** | **LOW (0)** | **LOW (0)** | 0 | High-Impedance Coast |
| **Standby (Sleep)** | X | X | X (STBY = LOW) | Complete H-bridge shutoff (<1 µA) |
