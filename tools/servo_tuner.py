# -*- coding: utf-8 -*-
"""servo_tuner.py —— 相机俯角 / 夹爪角度 实时调试器（拖滑块出图）

把 USART3 调试口（115200）接到电脑，拖滑块就能让舵机动起来。

    pip install pyserial
    python tools/servo_tuner.py

命令与 MCU 侧 comm.c 一致：
    C<deg>   相机俯角 -20 ~ 80（0 = 水平，负 = 抬头）
    G<deg>   夹爪     0 ~ 180（5 = 关紧，47 = 张开）
每条以 '\\n' 结尾，MCU 收到换行立刻解析（不依赖 50ms 空闲）。

注意：香橙派正在发 04 / 03 时会覆盖这里的值，调机时先让它停发。
"""

import queue
import threading
import tkinter as tk
from tkinter import ttk

BAUD = 115200
TX_GAP_MS = 60          # 滑块连续拖动时的最小发送间隔
CAM_MIN, CAM_MAX = -20, 80
GRIP_MIN, GRIP_MAX = 0, 180


class ServoTuner(object):
    def __init__(self, root):
        self.root = root
        self.ser = None
        self.rx_q = queue.Queue()
        self.pending = {"C": None, "G": None}
        self.sent = {"C": None, "G": None}

        root.title("舵机调试器 —— 相机 C / 夹爪 G")
        root.geometry("600x560")
        root.minsize(520, 480)

        self._build_ui()
        self._refresh_ports()
        self._pump_tx()
        self._pump_rx()

    # ------------------------------------------------------------------ UI
    def _build_ui(self):
        top = ttk.Frame(self.root, padding=8)
        top.pack(fill="x")

        ttk.Label(top, text="串口").pack(side="left")
        self.port_var = tk.StringVar()
        self.cmb = ttk.Combobox(top, textvariable=self.port_var, width=10,
                                state="readonly")
        self.cmb.pack(side="left", padx=6)
        ttk.Button(top, text="刷新", width=6,
                   command=self._refresh_ports).pack(side="left")
        self.btn = ttk.Button(top, text="连接", width=8, command=self._toggle)
        self.btn.pack(side="left", padx=6)
        self.stat = ttk.Label(top, text="未连接", foreground="#b00000")
        self.stat.pack(side="left", padx=6)

        self.cam_scale = self._slider_block(
            "相机俯角   C<deg>    0 = 水平，负 = 抬头",
            CAM_MIN, CAM_MAX, "C", 0,
            [("水平 C0", 0), ("抬头 C-10", -10), ("最深 C80", 80)])
        self.grip_scale = self._slider_block(
            "夹爪   G<deg>    5 = 关紧，47 = 张开",
            GRIP_MIN, GRIP_MAX, "G", 5,
            [("关紧 G5", 5), ("半开 G25", 25), ("张开 G47", 47)])

        box = ttk.LabelFrame(self.root, text="MCU 回显（#C=.. / #G=..）", padding=6)
        box.pack(fill="both", expand=True, padx=8, pady=(4, 8))
        self.log = tk.Text(box, height=12, wrap="none")
        self.log.pack(fill="both", expand=True)

        # 初值不发：等用户动滑块才下发，避免一连上就把夹爪夹死
        self.sent["C"] = int(round(self.cam_scale.get()))
        self.sent["G"] = int(round(self.grip_scale.get()))

    def _slider_block(self, title, lo, hi, key, init, presets):
        frame = ttk.LabelFrame(self.root, text=title, padding=8)
        frame.pack(fill="x", padx=8, pady=4)

        val_text = tk.StringVar(value=str(init))
        scale = ttk.Scale(frame, from_=lo, to=hi, orient="horizontal")

        def on_move(_evt=None):
            v = int(round(float(scale.get())))
            val_text.set(str(v))
            self.pending[key] = v

        scale.configure(command=on_move)
        scale.set(init)
        scale.pack(fill="x")

        row = ttk.Frame(frame)
        row.pack(fill="x", pady=(6, 0))
        ttk.Label(row, textvariable=val_text, width=6,
                  font=("Consolas", 16, "bold")).pack(side="left")
        for text, value in presets:
            ttk.Button(row, text=text, width=11,
                       command=lambda v=value: scale.set(v)).pack(side="left", padx=3)
        return scale

    # -------------------------------------------------------------- 串口
    def _refresh_ports(self):
        try:
            from serial.tools import list_ports
        except ImportError:
            self._log("!! 没装 pyserial：pip install pyserial")
            return
        ports = [p.device for p in list_ports.comports()]
        self.cmb["values"] = ports
        if ports and not self.port_var.get():
            self.port_var.set(ports[0])

    def _toggle(self):
        if self.ser is None:
            self._open()
        else:
            self._close()

    def _open(self):
        port = self.port_var.get()
        if not port:
            self._log("!! 先选串口")
            return
        try:
            import serial
            self.ser = serial.Serial(port, BAUD, timeout=0.2, write_timeout=0.5)
        except Exception as exc:                       # noqa: BLE001
            self.ser = None
            self._log("!! 打开 %s 失败：%s" % (port, exc))
            return
        self.btn.configure(text="断开")
        self.stat.configure(text="已连接 %s" % port, foreground="#006000")
        self._log("== 已连接 %s @ %d ==" % (port, BAUD))
        threading.Thread(target=self._reader, daemon=True).start()

    def _close(self):
        ser, self.ser = self.ser, None
        if ser is not None:
            try:
                ser.close()
            except Exception:                          # noqa: BLE001
                pass
        self.btn.configure(text="连接")
        self.stat.configure(text="未连接", foreground="#b00000")
        self._log("== 已断开 ==")

    def _reader(self):
        while True:
            ser = self.ser
            if ser is None:
                return
            try:
                raw = ser.readline()
            except Exception:                          # noqa: BLE001
                return
            if not raw:
                continue
            self.rx_q.put(raw.decode("utf-8", "replace").strip())

    # ------------------------------------------------------------ 收发泵
    def _pump_tx(self):
        ser = self.ser
        if ser is not None:
            for key in ("C", "G"):
                value = self.pending[key]
                if (value is not None) and (value != self.sent[key]):
                    try:
                        ser.write(("%s%d\n" % (key, value)).encode("ascii"))
                        ser.flush()
                        self.sent[key] = value
                    except Exception as exc:           # noqa: BLE001
                        self._log("!! 发送失败：%s" % exc)
                        self._close()
                        break
        self.root.after(TX_GAP_MS, self._pump_tx)

    def _pump_rx(self):
        while True:
            try:
                line = self.rx_q.get_nowait()
            except queue.Empty:
                break
            if line:
                self._log(line)
        self.root.after(100, self._pump_rx)

    def _log(self, text):
        self.log.insert("end", text + "\n")
        if int(self.log.index("end-1c").split(".")[0]) > 400:
            self.log.delete("1.0", "150.0")
        self.log.see("end")


def main():
    root = tk.Tk()
    ServoTuner(root)
    root.mainloop()


if __name__ == "__main__":
    main()
