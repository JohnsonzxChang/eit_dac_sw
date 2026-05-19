"""
EIT DAC 控制面板 — 4 通道 AD9959 频率/幅值 GUI
通过 UDP 与 ESP32 通信 (端口 5005 命令, 5006 广播发现)
"""

import socket
import threading
import tkinter as tk
from tkinter import ttk

LISTEN_PORT = 5006
ESP_CMD_PORT = 5005

# AD9959 SYSCLK = 500 MHz, 最大输出 = SYSCLK/2
MAX_FREQ_HZ = 250_000_000
MAX_ASF = 1023
NUM_CH = 4


class EitDacApp:
    def __init__(self, root):
        self.root = root
        self.root.title("EIT DAC Control Panel")
        self.root.resizable(False, False)

        self.esp_ip = None
        self.connected = False

        # 每通道当前值
        self.freq_vars = [tk.StringVar(value="10000") for _ in range(NUM_CH)]
        self.amp_vars = [tk.StringVar(value="0") for _ in range(NUM_CH)]

        self._build_ui()
        self._start_listener()

    # ---- UI ----
    def _build_ui(self):
        # 状态栏
        status_frame = ttk.Frame(self.root, padding=5)
        status_frame.pack(fill=tk.X)
        self.status_label = ttk.Label(status_frame, text="等待 ESP32 上线...",
                                      foreground="gray")
        self.status_label.pack(side=tk.LEFT)

        # 通道面板
        ch_frame = ttk.Frame(self.root, padding=10)
        ch_frame.pack()

        self.freq_entries = []
        self.amp_entries = []
        self.freq_btns = []
        self.amp_btns = []

        # 表头
        ttk.Label(ch_frame, text="通道", width=6, anchor=tk.CENTER).grid(row=0, column=0, pady=(0, 5))
        ttk.Label(ch_frame, text="频率 (Hz)", width=14, anchor=tk.CENTER).grid(row=0, column=1, columnspan=2, pady=(0, 5))
        ttk.Label(ch_frame, text="幅值 (ASF 0-1023)", width=18, anchor=tk.CENTER).grid(row=0, column=3, columnspan=2, pady=(0, 5))

        for i in range(NUM_CH):
            row = i + 1
            ttk.Label(ch_frame, text=f"CH{i+1}", width=6, anchor=tk.CENTER).grid(row=row, column=0, padx=5, pady=3)

            fe = ttk.Entry(ch_frame, textvariable=self.freq_vars[i], width=14)
            fe.grid(row=row, column=1, padx=(5, 2), pady=3)
            fe.bind("<Return>", lambda e, ch=i: self._send_freq(ch))
            self.freq_entries.append(fe)

            fb = ttk.Button(ch_frame, text="设置", width=5,
                            command=lambda ch=i: self._send_freq(ch))
            fb.grid(row=row, column=2, padx=(2, 10), pady=3)
            self.freq_btns.append(fb)

            ae = ttk.Entry(ch_frame, textvariable=self.amp_vars[i], width=14)
            ae.grid(row=row, column=3, padx=(10, 2), pady=3)
            ae.bind("<Return>", lambda e, ch=i: self._send_amp(ch))
            self.amp_entries.append(ae)

            ab = ttk.Button(ch_frame, text="设置", width=5,
                            command=lambda ch=i: self._send_amp(ch))
            ab.grid(row=row, column=4, padx=(2, 5), pady=3)
            self.amp_btns.append(ab)

        # 快捷操作
        btn_frame = ttk.Frame(self.root, padding=(10, 5, 10, 10))
        btn_frame.pack(fill=tk.X)

        ttk.Button(btn_frame, text="全部应用", command=self._apply_all).pack(side=tk.LEFT, padx=5)
        ttk.Button(btn_frame, text="全部静音", command=self._mute_all).pack(side=tk.LEFT, padx=5)

        # 日志
        log_frame = ttk.LabelFrame(self.root, text="日志", padding=5)
        log_frame.pack(fill=tk.BOTH, expand=True, padx=10, pady=(0, 10))
        self.log_text = tk.Text(log_frame, height=8, width=55, state=tk.DISABLED,
                                font=("Consolas", 9))
        self.log_text.pack(fill=tk.BOTH, expand=True)

    def _log(self, msg):
        self.log_text.configure(state=tk.NORMAL)
        self.log_text.insert(tk.END, msg + "\n")
        self.log_text.see(tk.END)
        self.log_text.configure(state=tk.DISABLED)

    # ---- UDP 发现 ----
    def _start_listener(self):
        t = threading.Thread(target=self._listen_announce, daemon=True)
        t.start()

    def _listen_announce(self):
        sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        sock.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        sock.bind(("0.0.0.0", LISTEN_PORT))
        while True:
            data, addr = sock.recvfrom(256)
            msg = data.decode(errors="replace")
            # HELLO,EIT_DAC,<ip>,<port>,<f1>,<f2>,<f3>,<f4>
            if msg.startswith("HELLO,EIT_DAC,"):
                parts = msg.split(",")
                self.esp_ip = parts[2]
                self.connected = True
                self.root.after(0, self._on_connected, parts)

    def _on_connected(self, parts):
        self.status_label.config(text=f"已连接: {self.esp_ip}", foreground="green")
        self._log(f"[+] ESP32 上线: {self.esp_ip}")
        # 解析当前频率
        if len(parts) >= 7:
            for i in range(NUM_CH):
                try:
                    f = float(parts[4 + i])
                    self.freq_vars[i].set(f"{f:.0f}" if f == int(f) else f"{f:.3f}")
                except (IndexError, ValueError):
                    pass

    # ---- UDP 命令 ----
    def _send_udp(self, cmd_str):
        if not self.connected or self.esp_ip is None:
            self._log("[!] ESP32 未连接")
            return None
        sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        sock.settimeout(2.0)
        try:
            sock.sendto(cmd_str.encode(), (self.esp_ip, ESP_CMD_PORT))
            data, _ = sock.recvfrom(128)
            resp = data.decode(errors="replace")
            return resp
        except socket.timeout:
            self._log(f"[!] 超时: {cmd_str}")
            return None
        finally:
            sock.close()

    def _send_freq(self, ch_idx):
        try:
            hz = float(self.freq_vars[ch_idx].get())
        except ValueError:
            self._log(f"[ERR] CH{ch_idx+1} 频率输入无效")
            return
        if hz < 0 or hz > MAX_FREQ_HZ:
            self._log(f"[ERR] 频率超出范围 0~{MAX_FREQ_HZ}")
            return
        cmd = f"FREQ,{ch_idx+1},{hz:.6f}"
        resp = self._send_udp(cmd)
        if resp:
            self._log(f"CH{ch_idx+1} 频率 -> {hz} Hz : {resp}")

    def _send_amp(self, ch_idx):
        try:
            asf = int(self.amp_vars[ch_idx].get())
        except ValueError:
            self._log(f"[ERR] CH{ch_idx+1} 幅值输入无效")
            return
        if asf < 0 or asf > MAX_ASF:
            self._log(f"[ERR] ASF 范围 0~{MAX_ASF}")
            return
        cmd = f"AMP,{ch_idx+1},{asf}"
        resp = self._send_udp(cmd)
        if resp:
            self._log(f"CH{ch_idx+1} 幅值 -> {asf} : {resp}")

    def _apply_all(self):
        for i in range(NUM_CH):
            self._send_freq(i)
            self._send_amp(i)

    def _mute_all(self):
        for i in range(NUM_CH):
            self.amp_vars[i].set("0")
            self._send_amp(i)


def main():
    root = tk.Tk()
    EitDacApp(root)
    root.mainloop()


if __name__ == "__main__":
    main()
