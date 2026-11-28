# Autonomous Biometric & Gesture-Controlled Mobile Robot

A dual-MCU differential-drive mobile robot that separates **AI vision and identity verification** (ESP32-S3 + Python/MediaPipe) from **hard real-time motor control and collision safety arbitration** (STM32F401RE in bare-metal C).

<p align="center">
  <img src="assets/robot_prototype.jpg" alt="Hardware Prototype" width="340"/>
</p>

## Why This Design Is Different

Most gesture-controlled robots run computer vision and PWM on the same processor and accept hand commands from anyone in frame. This system addresses three real-world failure modes:

1. **Owner-Bound Biometric Deadman Gate:** Hand gestures are ignored unless the enrolled operator's face is verified in the same frame via OpenCV LBPH (`d < 70.0`) and the wrist lies inside the operator's upper-body reach box. If the owner leaves or an unauthorized person gestures, the robot latches a safe stop within one frame (33 ms).
2. **Decoupled Real-Time Safety Arbitrator (100 Hz):** All vision commands pass through a bare-metal STM32 gatekeeper (`safety_arbitrator.c`) that checks a 150 ms dead-man watchdog, CRC/sequence integrity, and HC-SR04 ultrasonic range (`< 18 cm` clamps forward motion while permitting in-place yaw rotation with breakaway torque compensation so the robot never stalls in corners).
3. **Dual-MCU Isolation:** High-current motor switching and encoder interrupts (`TIM3`/`TIM4` hardware quadrature mode, zero CPU polling) stay isolated on the STM32 Cortex-M4, preventing Wi-Fi/camera CPU spikes from delaying emergency braking.

## System Architecture

![Decoupled Dual-MCU System Architecture](assets/system_architecture.png)

## Authorization & Safety Pipeline

![Biometric Authorization & Real-Time Safety Pipeline](assets/biometric_safety_flow.png)

## Hardware & Tech Stack

| Layer | Hardware / Tech | Role |
| :--- | :--- | :--- |
| **Real-Time MCU** | STM32F401RE (ARM Cortex-M4 @ 84 MHz, C/HAL) | 1 kHz PWM (`TIM1`), hardware quadrature (`TIM3`/`TIM4`), 100 Hz safety FSM |
| **Vision & Wireless** | ESP32-S3 (OV2640) + ESP32 Receiver (ESP-NOW) | 30 FPS camera stream, sub-4 ms 2.4 GHz command/telemetry bridge |
| **Host Vision** | Python, OpenCV (Haar + LBPH), MediaPipe Hands | Face authentication, 21-point hand kinematics, 5-frame stability filter |
| **Actuation & Sensing** | TB6612FNG, GA12-N20 Encoders, HC-SR04 | Dual DC drive with active short-brake, odometry, obstacle ranging |

## Repository Layout

```text
├── Core/                         # STM32F401RE bare-metal C firmware (main, motor, encoder, protocol, safety)
├── Drivers/                      # STM32F4xx CMSIS & HAL drivers
├── ESP_NOW_Production_Firmware/  # ESP32-S3 camera dongle, laptop bridge, and robot receiver (.ino)
├── assets/                       # Hardware prototype photo & architecture diagrams
├── docs/                         # Pin mapping, architecture notes, and safety verification logs
├── wireless_robot_cockpit.py     # Vision cockpit (LBPH face gate + MediaPipe gestures + HUD)
├── gui_robot_remote.py           # Tkinter fallback controller for bench testing
├── robot_control_test.py         # Automated UART protocol & safety-gate test suite
└── START_WIRELESS_COCKPIT.bat    # Windows launcher for wireless teleoperation
```

## Quick Start

1. **Flash STM32:** Open `Robot_Drive_Clean.ioc` in STM32CubeIDE (or run `build_stm32.bat` / `flash_stm32.bat`).
2. **Run Host Cockpit:**
   ```bash
   pip install opencv-contrib-python mediapipe pyserial numpy
   python wireless_robot_cockpit.py
   ```
3. **Run Protocol & Safety Tests:**
   ```bash
   python robot_control_test.py
   ```

See [docs/pin_mapping.md](docs/pin_mapping.md) and [docs/safety_and_failure_modes.md](docs/safety_and_failure_modes.md) for wiring and test logs.

## License

This project is licensed under the [MIT License](LICENSE).
