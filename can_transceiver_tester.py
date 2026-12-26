# -*- coding: utf-8 -*-
"""SN65HVD230 收发器链路测试工具。

一键自动双向收发固定测试帧，主窗口左右分栏显示 A / B 两侧数据，
自动测试区右侧用大字显示 OK / ERROR，用于快速判断收发链路是否通畅。
"""

from collections import deque
import queue
import threading
import time
import tkinter as tk
from tkinter import messagebox, ttk

import serial
from serial.tools import list_ports

BAUD_LIST = [1200, 2400, 4800, 9600, 19200, 38400, 57600,
             115200, 230400, 460800, 921600]
SCAN_BAUDS = [9600, 19200, 38400, 57600, 115200, 230400, 460800]
FRAME_LEN = 16
WAIT_SEC = 0.08
ROUND_INTERVAL = 0.05
RECENT_WINDOW = 5
DIRECTIONS = ("A->B", "B->A")


def format_hex(data):
    """
    把字节数据格式化为大写 HEX 文本

    参数:
        data: bytes 或 bytearray 数据

    返回:
        str: 形如 "AA 55 01 02" 的字符串
    """
    return " ".join("{:02X}".format(b) for b in data)


def build_frame(counter):
    """
    生成一帧带序号的固定长度测试帧

    参数:
        counter: 帧序号，用于识别错帧与乱序

    返回:
        bytes: 长度为 FRAME_LEN 的测试帧
    """
    head = bytes([0xAA, 0x55, counter & 0xFF])
    body = bytes([(counter + i) & 0xFF for i in range(3, FRAME_LEN)])
    return head + body


def list_serial_ports():
    """
    枚举本机可用串口名称

    参数:
        无

    返回:
        list[str]: 串口名列表
    """
    return [port.device for port in list_ports.comports()]


def open_serial(port_name, baudrate):
    """
    打开单个串口，固定 8N1、无流控

    参数:
        port_name: 串口名，如 COM1
        baudrate: 波特率

    返回:
        serial.Serial: 已打开的串口对象
    """
    ser = serial.Serial(
        port=port_name, baudrate=baudrate, bytesize=8,
        parity="N", stopbits=1, timeout=0.03, write_timeout=0.5,
        xonxoff=False, rtscts=False, dsrdtr=False,
    )
    ser.reset_input_buffer()
    ser.reset_output_buffer()
    return ser


def emit_event(emit, *payload):
    """
    将事件各字段打包为单个元组后投递

    参数:
        emit: 队列 put 方法
        *payload: 事件类型及数据

    返回:
        无
    """
    emit(tuple(payload))


class SerialHub:
    """管理双串口的打开、关闭、后台接收与线程安全缓冲。"""

    def __init__(self):
        """初始化串口字典、缓冲锁与事件队列。"""
        self.ports = {}
        self.buffers = {}
        self.lock = threading.Lock()
        self.events = queue.Queue()
        self.running = False

    def open_pair(self, port_a, port_b, baudrate, dtr=None, rts=None):
        """
        同时打开 A、B 两路串口并启动接收线程

        参数:
            port_a: A 路串口名
            port_b: B 路串口名
            baudrate: 波特率
            dtr: 可选，设置 DTR 电平
            rts: 可选，设置 RTS 电平

        返回:
            无；失败时关闭已打开的串口并抛出异常
        """
        self.close_pair()
        try:
            self.ports["A"] = open_serial(port_a, baudrate)
            self.ports["B"] = open_serial(port_b, baudrate)
            for ser in self.ports.values():
                if dtr is not None:
                    ser.dtr = bool(dtr)
                if rts is not None:
                    ser.rts = bool(rts)
        except Exception:
            self.close_pair()
            raise
        self.buffers = {"A": bytearray(), "B": bytearray()}
        self.running = True
        for tag in ("A", "B"):
            threading.Thread(target=self._receive_loop, args=(tag,), daemon=True).start()

    def close_pair(self):
        """
        关闭两路串口并停止接收线程

        参数:
            无

        返回:
            无
        """
        self.running = False
        for ser in list(self.ports.values()):
            try:
                ser.close()
            except Exception:
                pass
        self.ports.clear()
        with self.lock:
            self.buffers = {}

    def _receive_loop(self, tag):
        """
        单路后台接收线程，把收到字节追加到缓冲并推送事件

        参数:
            tag: 串口标签 "A" 或 "B"

        返回:
            无
        """
        while self.running and tag in self.ports:
            try:
                data = self.ports[tag].read(64)
            except Exception:
                break
            if data:
                with self.lock:
                    if tag in self.buffers:
                        self.buffers[tag].extend(data)
                self.events.put(("rx", tag, data))

    def send(self, tag, data):
        """
        向指定串口发送一帧数据

        参数:
            tag: 串口标签 "A" 或 "B"
            data: bytes 待发送数据

        返回:
            无
        """
        self.ports[tag].write(data)

    def drain(self, tag):
        """
        取出并清空指定串口的接收缓冲

        参数:
            tag: 串口标签 "A" 或 "B"

        返回:
            bytes: 已接收的数据
        """
        with self.lock:
            buf = self.buffers.get(tag)
            if buf is None:
                return b""
            data = bytes(buf)
            buf.clear()
            return data


class ChannelTester:
    """执行 A→B / B→A 双向自动探测与波特率扫描。"""

    def __init__(self, hub, emit, is_stopped):
        """
        初始化测试器

        参数:
            hub: SerialHub 串口管理对象
            emit: 事件上报回调
            is_stopped: 查询停止标志的函数
        """
        self.hub = hub
        self.emit = emit
        self.is_stopped = is_stopped

    def probe_direction(self, src, dst, frame):
        """
        执行一次单方向收发探测

        参数:
            src: 发送端标签
            dst: 接收端标签
            frame: 待发送帧

        返回:
            tuple: (是否匹配, 收到的数据)
        """
        try:
            self.hub.drain(src)
            self.hub.drain(dst)
            self.hub.send(src, frame)
            time.sleep(WAIT_SEC)
            received = self.hub.drain(dst)
        except Exception:
            return False, b""
        return (frame in received), received

    def run_auto(self, check_switch=None):
        """
        持续双向轮流测试直到停止

        参数:
            check_switch: 可选回调，每轮检查是否切换波特率

        返回:
            无
        """
        stats = {direction: [0, 0] for direction in DIRECTIONS}
        counter = 0
        while not self.is_stopped():
            for direction in DIRECTIONS:
                if self.is_stopped():
                    break
                if check_switch is not None:
                    check_switch()
                counter += 1
                frame = build_frame(counter)
                src, dst = (("A", "B") if direction == "A->B" else ("B", "A"))
                ok, received = self.probe_direction(src, dst, frame)
                stats[direction][0] += int(ok)
                stats[direction][1] += 1
                emit_event(self.emit, "result", direction, ok, frame, received,
                           tuple(stats[direction]))
                time.sleep(ROUND_INTERVAL)

    def run_scan(self, port_a, port_b):
        """
        扫描各波特率下的双向链路

        参数:
            port_a: A 路串口名
            port_b: B 路串口名

        返回:
            无
        """
        for baud in SCAN_BAUDS:
            if self.is_stopped():
                break
            emit_event(self.emit, "scan_begin", baud)
            try:
                self.hub.open_pair(port_a, port_b, baud)
            except Exception as exc:
                emit_event(self.emit, "scan_error", baud, str(exc))
                continue
            frame = build_frame(baud & 0xFF)
            a_ok, _ = self.probe_direction("A", "B", frame)
            b_ok, _ = self.probe_direction("B", "A", frame)
            emit_event(self.emit, "scan_row", baud, a_ok, b_ok)
            self.hub.close_pair()


class App:
    """SN65HVD230 链路测试工具主界面。"""

    def __init__(self, root):
        """
        初始化界面与运行状态

        参数:
            root: tkinter 根窗口

        返回:
            无
        """
        self.root = root
        self.root.title("SN65HVD230 收发器链路测试工具")
        self.root.geometry("860x620")
        self.root.minsize(820, 580)
        self.hub = SerialHub()
        self.ui_queue = queue.Queue()
        self.stop_event = threading.Event()
        self.worker = None
        self.pending_baud = None
        self.scanning = False
        self.stats = {direction: [0, 0] for direction in DIRECTIONS}
        self.recent = {direction: deque(maxlen=RECENT_WINDOW) for direction in DIRECTIONS}
        self.result_var = tk.StringVar(value="等待测试")
        self.result_label = None
        self.port_vars = {}
        self._build_ui()
        self._refresh_ports()
        self.root.after(60, self._poll_events)

    def _build_ui(self):
        """
        搭建主界面各分区

        参数:
            无

        返回:
            无
        """
        self.root.columnconfigure(0, weight=1)
        self._build_port_section()
        self._build_control_section()
        self._build_panels_section()
        self._build_footer()

    def _build_port_section(self):
        """
        搭建串口配置区

        参数:
            无

        返回:
            无
        """
        box = ttk.LabelFrame(self.root, text="串口配置（8N1，无流控）", padding=8)
        box.pack(fill="x", padx=10, pady=(10, 4))
        row = ttk.Frame(box)
        row.pack(fill="x")
        for tag in ("A", "B"):
            ttk.Label(row, text="{} 路串口：".format(tag)).pack(side="left", padx=(6, 2))
            var = ttk.Combobox(row, width=10, state="readonly")
            var.pack(side="left")
            self.port_vars[tag] = var
        ttk.Label(row, text="波特率（测试中可切换）：").pack(side="left", padx=(14, 2))
        self.baud_var = ttk.Combobox(row, width=10, values=BAUD_LIST, state="readonly")
        self.baud_var.set(115200)
        self.baud_var.bind("<<ComboboxSelected>>", self._on_baud_changed)
        self.baud_var.pack(side="left")
        ttk.Button(row, text="刷新端口", command=self._refresh_ports).pack(side="left", padx=(10, 0))
        self.open_btn = ttk.Button(row, text="打开串口", command=self._on_open_ports)
        self.open_btn.pack(side="right", padx=(6, 0))

    def _build_control_section(self):
        """
        搭建测试控制区

        参数:
            无

        返回:
            无
        """
        box = ttk.LabelFrame(self.root, text="自动测试", padding=8)
        box.pack(fill="x", padx=10, pady=4)
        row = ttk.Frame(box)
        row.pack(fill="x")
        self.start_btn = ttk.Button(row, text="开始测试", width=14, command=self._on_start_test)
        self.start_btn.pack(side="left", padx=(4, 0))
        self.stop_btn = ttk.Button(row, text="停止测试", width=14,
                                   command=self._on_stop_test, state="disabled")
        self.stop_btn.pack(side="left", padx=(8, 0))
        self.scan_btn = ttk.Button(row, text="自动查找波特率", width=18,
                                   command=self._on_start_scan)
        self.scan_btn.pack(side="left", padx=(8, 0))
        self.status_var = tk.StringVar(value="就绪：点「开始测试」自动双向收发")
        ttk.Label(row, textvariable=self.status_var).pack(side="left", padx=(14, 0))
        result_box = ttk.Frame(row, width=210, height=64)
        result_box.pack(side="right", padx=(10, 4))
        result_box.pack_propagate(False)
        self.result_label = tk.Label(result_box, textvariable=self.result_var,
                                     font=("Microsoft YaHei UI", 30, "bold"), fg="#666666")
        self.result_label.pack(fill="both", expand=True)

    def _set_result(self, verdict):
        """
        在自动测试区右侧显示 OK / ERROR 大字

        参数:
            verdict: "OK"、"ERROR" 或测试中提示文本

        返回:
            无
        """
        self.result_var.set(verdict)
        color = {"OK": "#1E8E3E", "ERROR": "#D93025"}.get(verdict, "#666666")
        self.result_label.configure(fg=color)

    def _build_panels_section(self):
        """
        搭建 A / B 双栏实时收发显示区

        参数:
            无

        返回:
            无
        """
        box = ttk.LabelFrame(self.root, text="A / B 两侧实时收发", padding=8)
        box.pack(fill="both", expand=True, padx=10, pady=4)
        row = ttk.Frame(box)
        row.pack(fill="both", expand=True)
        self.panel_a = self._make_panel(row, "A 侧")
        self.panel_b = self._make_panel(row, "B 侧")
        btn_row = ttk.Frame(box)
        btn_row.pack(fill="x", pady=(6, 0))
        ttk.Button(btn_row, text="清空显示", command=self._clear_panels).pack(side="right")

    def _make_panel(self, parent, title):
        """
        构建单侧收发显示文本框

        参数:
            parent: 父容器
            title: 面板标题

        返回:
            tk.Text: 对应侧的文本框
        """
        sub = ttk.LabelFrame(parent, text=title, padding=4)
        sub.pack(side="left", fill="both", expand=True, padx=(0, 6))
        text = tk.Text(sub, height=14, wrap="none", state="disabled")
        scroll = ttk.Scrollbar(sub, orient="vertical", command=text.yview)
        text.configure(yscrollcommand=scroll.set)
        text.pack(side="left", fill="both", expand=True)
        scroll.pack(side="right", fill="y")
        return text

    def _build_footer(self):
        """
        搭建底部版权栏

        参数:
            无

        返回:
            无
        """
        ttk.Label(self.root, text="佳文电子 版权所有  |  仅验证物理收发链路，非 CAN 协议帧",
                  anchor="center").pack(fill="x", pady=(2, 6))

    def _refresh_ports(self):
        """
        刷新 A、B 两路串口下拉列表

        参数:
            无

        返回:
            无
        """
        ports = list_serial_ports()
        for tag, var in self.port_vars.items():
            old = var.get()
            var["values"] = ports
            if old in ports:
                var.set(old)
            elif ports:
                var.set(ports[0 if tag == "A" else min(1, len(ports) - 1)])

    def _on_open_ports(self):
        """
        打开或关闭两路串口

        参数:
            无

        返回:
            无
        """
        if self.hub.ports:
            self.hub.close_pair()
            self.open_btn.configure(text="打开串口")
            self.status_var.set("已关闭串口")
            return
        port_a = self.port_vars["A"].get()
        port_b = self.port_vars["B"].get()
        if not port_a or not port_b or port_a == port_b:
            messagebox.showwarning("串口选择", "请选择两个不同的串口")
            return
        try:
            self.hub.open_pair(port_a, port_b, int(self.baud_var.get()))
        except Exception as exc:
            messagebox.showerror("打开串口失败", str(exc))
            return
        self.open_btn.configure(text="关闭串口")
        self.status_var.set("已打开 A={}  B={}  baud={}".format(port_a, port_b, self.baud_var.get()))

    def _is_testing(self):
        """
        判断当前是否正在运行自动测试

        参数:
            无

        返回:
            bool: 测试线程存活且未停止时返回 True
        """
        return (self.worker is not None and self.worker.is_alive()
                and not self.stop_event.is_set())

    def _on_baud_changed(self, event=None):
        """
        波特率下拉改变时应用新波特率，测试中不停止而由后台线程安全切换

        参数:
            event: tkinter 事件对象，可忽略

        返回:
            无
        """
        baud = int(self.baud_var.get())
        if self.scanning:
            return
        if self._is_testing():
            self.pending_baud = baud
            self.recent = {direction: deque(maxlen=RECENT_WINDOW) for direction in DIRECTIONS}
            self._set_result("测试中")
            self.status_var.set("准备切换到 {} bps …".format(baud))
            return
        if "A" in self.hub.ports and "B" in self.hub.ports:
            try:
                self.hub.open_pair(self.port_vars["A"].get(),
                                   self.port_vars["B"].get(), baud)
            except Exception as exc:
                messagebox.showerror("切换波特率失败", str(exc))
                return
            self.status_var.set("已切换波特率到 {} bps".format(baud))

    def _apply_pending_baud(self):
        """
        在测试线程中应用待切换的波特率，避免与串口读写冲突

        参数:
            无

        返回:
            无
        """
        baud = self.pending_baud
        if baud is None:
            return
        self.pending_baud = None
        try:
            self.hub.open_pair(self.port_vars["A"].get(),
                               self.port_vars["B"].get(), baud)
            self.ui_queue.put(("baud_changed", baud))
        except Exception as exc:
            self.ui_queue.put(("error", "切换波特率失败: " + str(exc)))

    def _on_start_test(self):
        """
        启动自动双向收发测试

        参数:
            无

        返回:
            无
        """
        if not self._ensure_open():
            return
        self.stats = {direction: [0, 0] for direction in DIRECTIONS}
        self.recent = {direction: deque(maxlen=RECENT_WINDOW) for direction in DIRECTIONS}
        self.pending_baud = None
        self.scanning = False
        self._set_result("测试中")
        self._set_running(True)
        self.status_var.set("测试中：A ↔ B 自动轮流收发…")
        self.worker = threading.Thread(target=self._worker_auto, daemon=True)
        self.worker.start()

    def _worker_auto(self):
        """
        后台运行自动双向测试

        参数:
            无

        返回:
            无
        """
        tester = ChannelTester(self.hub, self.ui_queue.put, self.stop_event.is_set)
        try:
            tester.run_auto(self._apply_pending_baud)
        except Exception as exc:
            self.ui_queue.put(("error", str(exc)))
        finally:
            self.ui_queue.put(("finished",))

    def _on_start_scan(self):
        """
        启动波特率自动查找

        参数:
            无

        返回:
            无
        """
        port_a = self.port_vars["A"].get()
        port_b = self.port_vars["B"].get()
        if not port_a or not port_b or port_a == port_b:
            messagebox.showwarning("串口选择", "请先选择两个不同的串口")
            return
        self.hub.close_pair()
        self.open_btn.configure(text="打开串口")
        self._set_result("测试中")
        self._set_running(True)
        self.scanning = True
        self.status_var.set("正在自动查找可用波特率…")
        self.worker = threading.Thread(
            target=self._worker_scan, args=(port_a, port_b), daemon=True)
        self.worker.start()

    def _worker_scan(self, port_a, port_b):
        """
        后台运行波特率扫描

        参数:
            port_a: A 路串口名
            port_b: B 路串口名

        返回:
            无
        """
        tester = ChannelTester(self.hub, self.ui_queue.put, self.stop_event.is_set)
        try:
            tester.run_scan(port_a, port_b)
        except Exception as exc:
            self.ui_queue.put(("error", str(exc)))
        finally:
            self.ui_queue.put(("finished",))

    def _on_stop_test(self):
        """
        停止当前测试

        参数:
            无

        返回:
            无
        """
        self.stop_event.set()
        self.status_var.set("正在停止…")

    def _ensure_open(self):
        """
        检查两路串口是否已打开

        参数:
            无

        返回:
            bool: 已打开返回 True，否则弹窗提示并返回 False
        """
        if "A" in self.hub.ports and "B" in self.hub.ports:
            return True
        messagebox.showwarning("串口未打开", "请先点击「打开串口」")
        return False

    def _set_running(self, running):
        """
        切换测试运行态按钮可用性

        参数:
            running: True 表示正在运行

        返回:
            无
        """
        self.start_btn.configure(state="disabled" if running else "normal")
        self.scan_btn.configure(state="disabled" if running else "normal")
        self.stop_btn.configure(state="normal" if running else "disabled")
        self.open_btn.configure(state="disabled" if running else "normal")
        if not running:
            self.stop_event.clear()

    def _clear_panels(self):
        """
        清空 A / B 两侧显示内容

        参数:
            无

        返回:
            无
        """
        for panel in (self.panel_a, self.panel_b):
            panel.configure(state="normal")
            panel.delete("1.0", "end")
            panel.configure(state="disabled")

    @staticmethod
    def _append_line(panel, text):
        """
        向指定显示面板追加一行文本并滚到底部

        参数:
            panel: tk.Text 文本框
            text: 待追加文本

        返回:
            无
        """
        panel.configure(state="normal")
        panel.insert("end", text + "\n")
        panel.see("end")
        panel.configure(state="disabled")

    def _poll_events(self):
        """
        定时轮询测试事件并刷新界面

        参数:
            无

        返回:
            无
        """
        while True:
            try:
                self.hub.events.get_nowait()
            except queue.Empty:
                break
        while True:
            try:
                event = self.ui_queue.get_nowait()
            except queue.Empty:
                break
            self._handle_ui_event(event)
        self.root.after(60, self._poll_events)

    def _handle_ui_event(self, event):
        """
        分发测试器上报的事件

        参数:
            event: 事件元组，首元素为事件类型

        返回:
            无
        """
        kind = event[0]
        if kind == "result":
            self._on_result_event(event[1:])
        elif kind == "scan_begin":
            self.status_var.set("正在测试 {} bps …".format(event[1]))
        elif kind == "scan_error":
            self.status_var.set("{} bps 打开失败: {}".format(event[1], event[2]))
        elif kind == "scan_row":
            self._on_scan_row(event[1], event[2], event[3])
        elif kind == "baud_changed":
            self.stats = {d: [0, 0] for d in DIRECTIONS}
            self.recent = {d: deque(maxlen=RECENT_WINDOW) for d in DIRECTIONS}
            self._set_result("测试中")
            self.status_var.set("已切换到 {} bps，继续测试…".format(event[1]))
        elif kind == "error":
            messagebox.showerror("测试异常", event[1])
        elif kind == "finished":
            self._set_running(False)
            self.scanning = False
            self.status_var.set("测试已停止")

    def _on_result_event(self, payload):
        """
        处理单次方向结果，刷新双栏与 OK/ERROR 判定

        参数:
            payload: (方向, 是否匹配, 发送帧, 接收数据, (成功数, 总数))

        返回:
            无
        """
        direction, ok, frame, received, stat = payload
        self.stats[direction] = list(stat)
        self.recent[direction].append(ok)
        src_panel = self.panel_a if direction.startswith("A") else self.panel_b
        dst_panel = self.panel_b if direction == "A->B" else self.panel_a
        self._append_line(src_panel, "[TX] " + format_hex(frame))
        self._append_line(dst_panel, "[RX] " + format_hex(received) if received else "[--] 未收到")
        self._update_verdict()

    def _on_scan_row(self, baud, a_ok, b_ok):
        """
        处理单个波特率的扫描结果

        参数:
            baud: 当前波特率
            a_ok: A→B 是否通
            b_ok: B→A 是否通

        返回:
            无
        """
        self._append_line(self.panel_a, "[{} bps] A→B {}  B→A {}".format(
            baud, "OK" if a_ok else "ERROR", "OK" if b_ok else "ERROR"))
        if a_ok and b_ok:
            self.baud_var.set(baud)
            self._set_result("OK")
            self.status_var.set("找到可用波特率 {} bps，双向链路 OK".format(baud))
            self.stop_event.set()

    def _state_text(self, direction):
        """
        按最近若干次结果判断单个方向状态，支持断线重连后自动恢复

        参数:
            direction: 方向标签

        返回:
            str: "OK"、"ERROR" 或 "等待"
        """
        window = self.recent[direction]
        if not window:
            return "等待"
        return "OK" if all(window) else "ERROR"

    def _update_verdict(self):
        """
        根据双向最近结果刷新自动测试区右侧的 OK / ERROR 大字

        参数:
            无

        返回:
            无
        """
        a_text = self._state_text("A->B")
        b_text = self._state_text("B->A")
        if a_text == "OK" and b_text == "OK":
            verdict = "OK"
            self.status_var.set("A 发的 B 收到，B 发的 A 收到")
        elif a_text == "ERROR" or b_text == "ERROR":
            verdict = "ERROR"
            self.status_var.set("链路异常：A→B={}  B→A={}，请查 TXD/RXD 同名相接、3.3V、Rs、CANH/CANL"
                                .format(a_text, b_text))
        else:
            verdict = "测试中"
        self._set_result(verdict)


def main():
    """
    程序入口，启动主窗口

    参数:
        无

    返回:
        无
    """
    root = tk.Tk()
    App(root)
    root.mainloop()


if __name__ == "__main__":
    main()
