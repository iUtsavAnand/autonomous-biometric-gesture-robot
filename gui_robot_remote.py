#!/usr/bin/env python3
"""
===============================================================================
🏆 EXPO 2026: CLICKABLE ROBOT REMOTE DASHBOARD (TKINTER GUI)
Zero Terminal Typing Required - Click Buttons or Press Keys 1, 2, 3, 4, 5
===============================================================================
"""

import sys
import time
import threading
import tkinter as tk
from tkinter import ttk, messagebox
import serial
import serial.tools.list_ports

def get_best_port():
    ports = list(serial.tools.list_ports.comports())
    for p in ports:
        if "STMicroelectronics" in p.description or "STLink" in p.description or p.device == "COM4":
            return p.device, 9600
    for p in ports:
        if p.device in ["COM9", "COM6"]:
            return p.device, 921600
    if ports:
        return ports[0].device, 9600
    return None, 9600

class RobotGuiApp:
    def __init__(self, root):
        self.root = root
        self.root.title("EXPO 2026: Robot Teleoperation Remote")
        self.root.geometry("460x560")
        self.root.resizable(False, False)
        self.root.configure(bg="#1e1e2e")

        self.ser = None
        self.port = None
        self.baud = 9600
        self.lock = threading.Lock()
        self.active_cmd = "x"
        self.cmd_until = 0.0
        self.running = True

        self._build_ui()
        self._auto_connect()

        # Start background transmitter thread
        self.tx_thread = threading.Thread(target=self._tx_worker, daemon=True)
        self.tx_thread.start()

        # Keyboard bindings
        self.root.bind("<Key>", self._on_key_press)

    def _build_ui(self):
        # Header Frame
        hdr_frame = tk.Frame(self.root, bg="#181825", pady=10)
        hdr_frame.pack(fill=tk.X)

        title_lbl = tk.Label(
            hdr_frame,
            text="🏆 AUTONOMOUS ROBOT REMOTE",
            font=("Segoe UI", 15, "bold"),
            fg="#cdd6f4",
            bg="#181825"
        )
        title_lbl.pack()

        sub_lbl = tk.Label(
            hdr_frame,
            text="Click Buttons or Press Keys 1, 2, 3, 4, 5 / Space",
            font=("Segoe UI", 9),
            fg="#a6adc8",
            bg="#181825"
        )
        sub_lbl.pack()

        # Status Bar
        self.status_frame = tk.Frame(self.root, bg="#313244", pady=6)
        self.status_frame.pack(fill=tk.X, padx=12, pady=10)

        self.status_lbl = tk.Label(
            self.status_frame,
            text="Connecting...",
            font=("Segoe UI", 10, "bold"),
            fg="#f9e2af",
            bg="#313244"
        )
        self.status_lbl.pack(side=tk.LEFT, padx=10)

        recon_btn = tk.Button(
            self.status_frame,
            text="🔄 Reconnect",
            font=("Segoe UI", 8, "bold"),
            bg="#45475a",
            fg="#cdd6f4",
            activebackground="#585b70",
            relief=tk.FLAT,
            command=self._auto_connect
        )
        recon_btn.pack(side=tk.RIGHT, padx=10)

        # Control Panel Box
        btn_box = tk.Frame(self.root, bg="#1e1e2e", padx=20, pady=10)
        btn_box.pack(fill=tk.BOTH, expand=True)

        # 1. Forward Navigation (Gentle Forward Arc)
        self.btn_fwd = tk.Button(
            btn_box,
            text="▲ [ 1 ] FORWARD ARC",
            font=("Segoe UI", 13, "bold"),
            bg="#a6e3a1",
            fg="#11111b",
            activebackground="#94e2d5",
            relief=tk.RAISED,
            bd=3,
            pady=10,
            command=lambda: self.send_action("d", "[1] FORWARD ARC", 1.8)
        )
        self.btn_fwd.pack(fill=tk.X, pady=6)

        # Middle Row: Left and Right
        mid_row = tk.Frame(btn_box, bg="#1e1e2e")
        mid_row.pack(fill=tk.X, pady=6)

        # 2. Hard Left Turn (High-Speed Left Pivot Spin)
        self.btn_left = tk.Button(
            mid_row,
            text="◄ [ 2 ] SHARP LEFT",
            font=("Segoe UI", 12, "bold"),
            bg="#f9e2af",
            fg="#11111b",
            activebackground="#fab387",
            relief=tk.RAISED,
            bd=3,
            pady=10,
            command=lambda: self.send_action("s", "[2] SHARP LEFT PIVOT", 1.5)
        )
        self.btn_left.pack(side=tk.LEFT, fill=tk.BOTH, expand=True, padx=(0, 5))

        # 3. Hard Right Turn (High-Speed Clockwise Right Pivot Spin)
        self.btn_right = tk.Button(
            mid_row,
            text="[ 3 ] SHARP RIGHT ►",
            font=("Segoe UI", 12, "bold"),
            bg="#fab387",
            fg="#11111b",
            activebackground="#f9e2af",
            relief=tk.RAISED,
            bd=3,
            pady=10,
            command=lambda: self.send_action("w", "[3] SHARP RIGHT PIVOT", 1.5)
        )
        self.btn_right.pack(side=tk.RIGHT, fill=tk.BOTH, expand=True, padx=(5, 0))

        # 4. Reverse Navigation (Reverse Exit Arc)
        self.btn_rev = tk.Button(
            btn_box,
            text="▼ [ 4 ] REVERSE ARC",
            font=("Segoe UI", 13, "bold"),
            bg="#89b4fa",
            fg="#11111b",
            activebackground="#b4befe",
            relief=tk.RAISED,
            bd=3,
            pady=10,
            command=lambda: self.send_action("a", "[4] REVERSE ARC", 1.5)
        )
        self.btn_rev.pack(fill=tk.X, pady=6)

        # 5. Stop Button
        self.btn_stop = tk.Button(
            btn_box,
            text="🛑 [ 5 / SPACE ] EMERGENCY STOP",
            font=("Segoe UI", 13, "bold"),
            bg="#f38ba8",
            fg="#11111b",
            activebackground="#eba0ac",
            relief=tk.RAISED,
            bd=3,
            pady=12,
            command=lambda: self.send_action("x", "[5] EMERGENCY STOP", 0.0)
        )
        self.btn_stop.pack(fill=tk.X, pady=10)

        # Last Action Display Banner
        self.action_lbl = tk.Label(
            self.root,
            text="STATUS: READY / STANDBY",
            font=("Consolas", 11, "bold"),
            fg="#a6e3a1",
            bg="#11111b",
            pady=8
        )
        self.action_lbl.pack(fill=tk.X, side=tk.BOTTOM)

    def _auto_connect(self):
        with self.lock:
            if self.ser and self.ser.is_open:
                try:
                    self.ser.close()
                except Exception:
                    pass

        p, b = get_best_port()
        if p is None:
            self.status_lbl.config(text="DISCONNECTED: No Robot Port Found", fg="#f38ba8")
            self.ser = None
            return

        try:
            self.ser = serial.Serial(p, b, timeout=0.1)
            self.port = p
            self.baud = b
            self.status_lbl.config(text=f"CONNECTED: {p} @ {b} baud", fg="#a6e3a1")
        except Exception as e:
            self.status_lbl.config(text=f"ERROR opening {p}: {e}", fg="#f38ba8")
            self.ser = None

    def send_action(self, cmd_char, desc, duration=1.8):
        with self.lock:
            self.active_cmd = cmd_char
            self.cmd_until = time.time() + duration if cmd_char != "x" else 0.0

        if cmd_char == "x":
            self.action_lbl.config(text="ROVER STOPPED (Brake Engaged)", fg="#f38ba8")
        else:
            self.action_lbl.config(text=f"DRIVING >> {desc} [{duration:.1f}s]", fg="#89b4fa")

    def _tx_worker(self):
        while self.running:
            with self.lock:
                now = time.time()
                if self.active_cmd != "x" and now > self.cmd_until:
                    self.active_cmd = "x"
                    self.root.after(0, lambda: self.action_lbl.config(text="AUTO-PARKED / SAFE STOP", fg="#f9e2af"))

                if self.ser and self.ser.is_open:
                    try:
                        self.ser.write(self.active_cmd.encode("ascii"))
                        self.ser.flush()
                    except Exception:
                        pass
            time.sleep(0.033)

    def _on_key_press(self, event):
        k = event.char.lower() if event.char else ""
        keysym = event.keysym.lower()

        if k == '1' or keysym == 'up':
            self.send_action("d", "[1] FORWARD", 1.8)
        elif k == '2' or keysym == 'left':
            self.send_action("s", "[2] TURN LEFT", 1.5)
        elif k == '3' or keysym == 'right':
            self.send_action("w", "[3] TURN RIGHT", 1.5)
        elif k == '4' or keysym == 'down':
            self.send_action("a", "[4] REVERSE", 1.5)
        elif k in ['5', '0', ' ', 'x'] or keysym in ['space', 'escape']:
            self.send_action("x", "[5] EMERGENCY STOP", 0.0)

    def close(self):
        self.running = False
        with self.lock:
            if self.ser and self.ser.is_open:
                try:
                    self.ser.write(b"x")
                    self.ser.flush()
                    self.ser.close()
                except Exception:
                    pass

def main():
    root = tk.Tk()
    app = RobotGuiApp(root)
    def on_closing():
        app.close()
        root.destroy()
    root.protocol("WM_DELETE_WINDOW", on_closing)
    root.mainloop()

if __name__ == "__main__":
    main()

