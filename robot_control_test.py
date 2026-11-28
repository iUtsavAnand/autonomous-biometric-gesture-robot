#!/usr/bin/env python3
"""
Differential Robot Control & Telemetry Test Suite
Communicates with STM32F401RE over USART2 Virtual COM Port at 115200 baud.
Protocol format:
  TX Command:   $,<x_err>,<gesture_id>,<confidence>\n
  RX Telemetry: #TLM,<enc_l>,<enc_r>,<dist_cm>,<pwm_l>,<pwm_r>,<is_safe>,<obstacle>\r\n
"""

import sys
import time
import threading
import serial
import serial.tools.list_ports

DEFAULT_BAUD = 115200

# Gesture constants matching protocol.h
GESTURE_IDLE = 0
GESTURE_PALM = 1      # Stop / Coast
GESTURE_FIST = 2      # Brake
GESTURE_POINT = 3     # Forward / Steering
GESTURE_BACKWARD = 4  # Reverse
GESTURE_SPIN = 5      # In-place spin

def find_stm32_port():
    ports = list(serial.tools.list_ports.comports())
    for p in ports:
        if "STMicroelectronics" in p.description or "STLink" in p.description or "Virtual COM" in p.description:
            return p.device
    if ports:
        return ports[0].device
    return "COM4"

class RobotTester:
    def __init__(self, port, baud=DEFAULT_BAUD):
        self.port = port
        self.baud = baud
        self.ser = None
        self.running = False
        self.latest_tlm = None
        self.lock = threading.Lock()

    def connect(self):
        print(f"[*] Connecting to {self.port} at {self.baud} baud...")
        self.ser = serial.Serial(self.port, self.baud, timeout=0.2)
        time.sleep(0.5)
        self.ser.reset_input_buffer()
        self.ser.reset_output_buffer()
        self.running = True
        self.rx_thread = threading.Thread(target=self._rx_loop, daemon=True)
        self.rx_thread.start()
        print(f"[+] Successfully connected to {self.port}!")

    def disconnect(self):
        self.running = False
        if self.ser and self.ser.is_open:
            self.send_command(0, GESTURE_PALM, 100)
            time.sleep(0.1)
            self.ser.close()
        print("[*] Serial port closed.")

    def _rx_loop(self):
        while self.running:
            try:
                line = self.ser.readline().decode('utf-8', errors='ignore').strip()
                if line.startswith("#TLM"):
                    parts = line.split(',')
                    if len(parts) >= 8:
                        with self.lock:
                            self.latest_tlm = {
                                "raw": line,
                                "enc_l": int(parts[1]) if parts[1] else 0,
                                "enc_r": int(parts[2]) if parts[2] else 0,
                                "dist_cm": float(parts[3]) if parts[3] else 0.0,
                                "pwm_l": int(parts[4]) if parts[4] else 0,
                                "pwm_r": int(parts[5]) if parts[5] else 0,
                                "is_safe": bool(int(parts[6])) if parts[6] else False,
                                "obstacle": bool(int(parts[7])) if parts[7] else False,
                                "timestamp": time.time()
                            }
            except Exception:
                pass

    def send_command(self, x_err, gesture_id, confidence):
        cmd_str = f"$,{x_err},{gesture_id},{confidence}\n"
        if self.ser and self.ser.is_open:
            self.ser.write(cmd_str.encode('utf-8'))
        return cmd_str.strip()

    def get_telemetry(self):
        with self.lock:
            return self.latest_tlm

def run_automated_tests(port):
    print("=" * 65)
    print("      STM32F401RE DIFFERENTIAL ROBOT - AUTOMATED TEST SUITE      ")
    print("=" * 65)
    robot = RobotTester(port)
    try:
        robot.connect()
    except Exception as e:
        print(f"[-] Failed to connect: {e}")
        return

    time.sleep(0.5)
    tlm = robot.get_telemetry()
    print(f"[*] Initial Telemetry: {tlm['raw'] if tlm else 'Waiting...'}\n")

    test_cases = [
        ("Stop / Palm (Gesture 1)", 0, GESTURE_PALM, 100, lambda t: t['pwm_l'] == 0 and t['pwm_r'] == 0),
        ("Forward Drive (Gesture 3, x_err=0)", 0, GESTURE_POINT, 100, lambda t: t['pwm_l'] > 0 and t['pwm_r'] > 0),
        ("Steer Left (Gesture 3, x_err=-50)", -50, GESTURE_POINT, 100, lambda t: t['pwm_r'] > t['pwm_l']),
        ("Steer Right (Gesture 3, x_err=50)", 50, GESTURE_POINT, 100, lambda t: t['pwm_l'] > t['pwm_r']),
        ("Reverse Drive (Gesture 4)", 0, GESTURE_BACKWARD, 100, lambda t: t['pwm_l'] < 0 and t['pwm_r'] < 0),
        ("Spin Left (Gesture 5, x_err=-1)", -1, GESTURE_SPIN, 100, lambda t: t['pwm_l'] < 0 and t['pwm_r'] > 0),
        ("Spin Right (Gesture 5, x_err=1)", 1, GESTURE_SPIN, 100, lambda t: t['pwm_l'] > 0 and t['pwm_r'] < 0),
        ("Safety Threshold Reject (Conf < 50)", 0, GESTURE_POINT, 30, lambda t: t['pwm_l'] == 0 and t['pwm_r'] == 0 and not t['is_safe']),
    ]

    passed = 0
    total = len(test_cases) + 1  # Including watchdog test

    for name, x_err, g_id, conf, validator in test_cases:
        print(f"[*] Running: {name} ... ", end="", flush=True)
        # Send packets repeatedly for 400 ms to satisfy watchdog and allow slew ramp
        t_end = time.time() + 0.40
        while time.time() < t_end:
            robot.send_command(x_err, g_id, conf)
            time.sleep(0.04)
        tlm = robot.get_telemetry()
        if tlm and validator(tlm):
            print(f"[PASS] -> PWM: ({tlm['pwm_l']}, {tlm['pwm_r']}) Safe: {tlm['is_safe']}")
            passed += 1
        else:
            pwm_info = f"({tlm['pwm_l']}, {tlm['pwm_r']})" if tlm else "None"
            print(f"[FAIL] -> PWM: {pwm_info}")
        # Brief stop before next test
        robot.send_command(0, GESTURE_PALM, 100)
        time.sleep(0.15)

    # Watchdog timeout test
    print("[*] Running: Watchdog Timeout Test (Motor auto-cutoff on loss of stream) ... ", end="", flush=True)
    # Start motors moving
    for _ in range(6):
        robot.send_command(0, GESTURE_POINT, 100)
        time.sleep(0.04)
    # Stop sending packets and wait 600 ms (timeout is 500 ms)
    time.sleep(0.65)
    tlm = robot.get_telemetry()
    if tlm and tlm['pwm_l'] == 0 and tlm['pwm_r'] == 0 and not tlm['is_safe']:
        print("[PASS] -> Motors halted and safety flag cleared after 500ms inactivity")
        passed += 1
    else:
        print(f"[FAIL] -> PWM remained: ({tlm['pwm_l'] if tlm else 'N/A'}, {tlm['pwm_r'] if tlm else 'N/A'})")

    print("\n" + "=" * 65)
    print(f"   TEST SUMMARY: {passed}/{total} Passed ({'ALL PASSED!' if passed == total else 'SOME FAILED'})")
    print("=" * 65)
    robot.disconnect()

def run_interactive_dashboard(port):
    print("=" * 65)
    print("       STM32F401RE DIFFERENTIAL ROBOT - INTERACTIVE DASHBOARD    ")
    print("=" * 65)
    print(" Controls: [W]=Forward  [S]=Reverse  [A]=Steer Left  [D]=Steer Right")
    print("           [Q]=Spin L   [E]=Spin R   [SPACE]=Stop    [X]=Exit")
    print("=" * 65)

    robot = RobotTester(port)
    try:
        robot.connect()
    except Exception as e:
        print(f"[-] Connection failed: {e}")
        return

    cur_cmd = (0, GESTURE_PALM, 100)
    cmd_lock = threading.Lock()
    active = True

    def tx_keepalive():
        while active:
            with cmd_lock:
                x_err, g_id, conf = cur_cmd
            robot.send_command(x_err, g_id, conf)
            time.sleep(0.05)  # 20 Hz heartbeat stream

    tx_thread = threading.Thread(target=tx_keepalive, daemon=True)
    tx_thread.start()

    try:
        while True:
            tlm = robot.get_telemetry()
            if tlm:
                sys.stdout.write(
                    f"\r[STATUS] Enc L:{tlm['enc_l']:6d} | Enc R:{tlm['enc_r']:6d} | "
                    f"Dist:{tlm['dist_cm']:5.1f}cm | PWM:({tlm['pwm_l']:4d},{tlm['pwm_r']:4d}) | "
                    f"Safe:{'YES' if tlm['is_safe'] else ' NO'} | Obs:{'YES' if tlm['obstacle'] else ' NO'} "
                )
                sys.stdout.flush()
            time.sleep(0.1)
    except KeyboardInterrupt:
        print("\n[*] Exiting...")
    finally:
        active = False
        robot.disconnect()

if __name__ == "__main__":
    com_port = find_stm32_port()
    if len(sys.argv) > 1:
        com_port = sys.argv[1]

    print(f"Detected STM32 Port: {com_port}")
    print("Select Mode:")
    print("  1. Run Automated Protocol & Watchdog Validation Suite")
    print("  2. Run Live Telemetry & Keepalive Monitor")
    
    choice = input("Enter choice [1/2] (default 1): ").strip()
    if choice == "2":
        run_interactive_dashboard(com_port)
    else:
        run_automated_tests(com_port)
