#!/usr/bin/env python3
"""
stm32_lora_logger_ui.py - LoRaECG V2.1: giam sat nguoi deo qua LoRa (doc cong COM cua tram RX).

4 trang: Giam sat (trang thai nguoi deo + song ECG + xu huong), Cau hinh, Ban do, Nhat ky.
Nguyen tac: UI chi hien "dang bat / da doi" khi TX da xac nhan qua RX (@OTA), khong hien theo nut vua bam.
"""
from __future__ import annotations

import csv
import ctypes
import json
import os
import queue
import re
import time
import tkinter as tk
import traceback
from collections import deque
from datetime import datetime
from tkinter import messagebox, ttk
from typing import Any, Callable, Dict, List, Optional, Tuple

import image_map_tab
from image_map_tab import ImageMapTab
from lora_core import (BATTERY_MATRIX, HAS_SERIAL, LOG_DIR, THRESHOLDS, SerialLoggerWorker,
                       calc_lora_metrics, get_pc_battery_status, serial)
from ui_theme import TONES, Theme

APP_NAME = "LoRaECG V2.2"
SETTINGS_PATH = os.path.join(LOG_DIR, "ui_settings.json")

# Khop voi activeCfg / co mac dinh trong firmware TX ngay sau khi khoi dong
TX_BOOT_CFG: Dict[str, int] = {"sf": 10, "bw": 125000, "cr": 6, "pre": 12, "tx_pwr": 17, "tx_ocp": 180, "pkt": 3, "tx_per": 4500}
FLAG_BITS = {"adr": 0x01, "bat": 0x02, "alert": 0x04, "stop": 0x08, "lo": 0x10}
# Cau hinh ma TX tu lui ve sau 5 goi mat ACK (AUTO-FALLBACK)
TX_FALLBACK_CFG = {**TX_BOOT_CFG, "sf": 12, "cr": 8, "tx_pwr": 20, "tx_ocp": 240}
TX_BOOT_FLAGS = {"adr": False, "bat": False, "alert": False, "stop": False, "lo": True}
MAX_TOA_MS = 5500.0  # = LORA_MAX_TOA_MS trong lora_stm32_proto.h
TARGET_H = 72

PKT_BYTES = {1: 32, 2: 220, 3: 8}
PKT_NAMES = {3: "8 B · Trạng thái", 1: "32 B · Chỉ số sinh tồn", 2: "220 B · Sóng ECG"}
BW_NAMES = {62500: "62.5 kHz", 125000: "125 kHz", 250000: "250 kHz", 500000: "500 kHz"}
CFG_LABELS = {"sf": "SF", "bw": "Băng thông", "cr": "Mã sửa lỗi", "pre": "Preamble", "tx_pwr": "Công suất", "tx_ocp": "Giới hạn dòng PA", "pkt": "Loại gói", "tx_per": "Chu kỳ gửi"}
LEVEL_NAMES = {
    "Không giới hạn": "Khong gioi han (Raw)", "Pin bình thường": "NORMAL (>30%)", "Có cảnh báo": "ALERT (ECG / SOS)",
    "Tiết kiệm (pin 15–30%)": "POWER_SAVE (15-30%)", "Cạn pin (<15%)": "CRITICAL (<15%)",
}
MISSIONS = [
    (1, "Theo dõi lâu dài", "Gửi trạng thái 8 byte, tự kèm sóng ECG khi có bất thường."),
    (2, "Xem sóng ECG", "Gửi gói 220 byte chứa sóng ECG. Tốn pin nhất."),
    (3, "Xuyên vật cản", "Tốc độ chậm nhất, vượt tường và cây tốt nhất."),
]
FLAG_TEXT = [
    ("adr", "Tự chỉnh sóng (ADR)", "TX tự đổi SF và công suất theo chất lượng sóng."),
    ("bat", "Tự quản lý pin", "TX tự đổi mức tiết kiệm, tự chuyển sang mức cảnh báo khi mất nhịp."),
    ("lo", "Dò tuột điện cực", "Nên luôn bật. Tắt thì nhiễu điện cực hở sẽ bị xử lý như ECG."),
    ("stop", "Ngủ sâu giữa hai gói (STOP)", "ECG ngừng đo khi bật: trạng thái sẽ là Chưa xác định."),
    ("alert", "Cảnh báo thủ công", "Buộc TX chạy ở mức ưu tiên cao nhất, tốn pin."),
]
ADR_NAMES = {"S0_ULTRA_LOW": "S0 · Cực tiết kiệm", "S1_NORMAL": "S1 · Bình thường", "S2_ADAPTIVE": "S2 · Thích ứng", "S3_ROBUST": "S3 · Bền sóng", "S4_RECOVERY": "S4 · Khôi phục"}
ADR_CODES = tuple(ADR_NAMES)
GRADES = {"ON_DINH": ("Ổn định", "ok"), "CANH_BAO": ("Yếu", "warn"), "KHONG_ON_DINH": ("Không ổn định", "crit"), "NO_LORA": ("Không có LoRa", "crit")}
STATUS_VIEW = {
    "ALIVE": ("ok", "heart", "CÓ NHỊP TIM", "Điện cực đang bám, TX phát hiện được nhịp."),
    "LEAD_OFF": ("warn", "warn", "TUỘT ĐIỆN CỰC", "Không phải mất nhịp. Dán lại điện cực và kiểm tra dây LA/RA."),
    "NO_PULSE": ("crit", "alarm", "KHÔNG THẤY NHỊP TIM", "Kiểm tra người đeo ngay. Sau đó kiểm tra điện cực."),
    "UNKNOWN": ("info", "unknown", "CHƯA XÁC ĐỊNH", "TX chưa đo đủ nhịp, hoặc đang ngừng đo ECG vì chế độ STOP."),
}
STATUS_SHORT = {k: v[2].capitalize() for k, v in STATUS_VIEW.items()}
RESET_NAMES = {"IWDG": "watchdog (chương trình bị treo)", "WWDG": "window watchdog", "SOFTWARE": "phần mềm hoặc nạp lại firmware", "LOW_POWER": "lỗi vào chế độ ngủ",
               "POWER_ON": "vừa cấp nguồn", "BROWNOUT": "sụt áp nguồn", "PIN": "bấm nút RESET"}

# (khoa, ten, don vi, dinh dang). Nhom dau hien o cot phai, con lai chon trong o "Chi so"
METRICS: List[Tuple[str, str, str, str]] = [
    ("hr", "Nhịp tim", "bpm", "{:.0f}"), ("rssi", "RSSI", "dBm", "{:.0f}"), ("snr", "SNR", "dB", "{:+.1f}"),
    ("lm_db", "Biên dự phòng", "dB", "{:+.0f}"), ("pdr", "Tỷ lệ nhận", "%", "{:.1f}"), ("delta_ms", "Khoảng cách gói", "ms", "{:.0f}"),
    ("i_ma", "Dòng TX (ước tính)", "mA", "{:.1f}"),
    ("toa_ms", "Thời gian phát", "ms", "{:.0f}"), ("duty_pct", "Tỷ lệ phát", "%", "{:.1f}"), ("sens_dbm", "Độ nhạy thu", "dBm", "{:.0f}"),
    ("lb_db", "Link budget", "dB", "{:.0f}"), ("pc_bat", "Pin máy tính", "%", "{:.0f}"),
]
METRIC_MAP = {m[0]: m for m in METRICS}
LISTED = [m[0] for m in METRICS[:9]]


def cfg_text(c: Dict[str, int]) -> str:
    return f"SF{c['sf']} · {BW_NAMES[c['bw']]} · 4/{c['cr']} · +{c['tx_pwr']} dBm · {PKT_BYTES[c['pkt']]} B · {c['tx_per'] / 1000:g} s"


def age_text(sec: float) -> str:
    s = int(sec)
    return f"{s} giây" if s < 60 else (f"{s // 60} phút {s % 60:02d} giây" if s < 3600 else f"{s // 3600} giờ {s % 3600 // 60:02d} phút")


def airtime_pkt(c: Dict[str, int]) -> int:
    """Loai goi firmware se thuc su dung: cung quy tac voi limitPktType() trong lora_stm32_proto.h."""
    pkt = c["pkt"]
    for big, small in ((2, 1), (1, 3)):
        if pkt == big and calc_lora_metrics(c["sf"], c["bw"], c["cr"], PKT_BYTES[big], c["tx_pwr"], c["pre"], c["tx_per"])["toa_ms"] > MAX_TOA_MS:
            pkt = small
    return pkt


def fluid(lbl: ttk.Label) -> ttk.Label:
    """Chu tu xuong dong theo be rong that. width=1 de nhan khong doi be rong cho khung cha (tranh vong lap Configure)."""
    lbl.configure(width=1, justify="left")
    lbl.bind("<Configure>", lambda e: lbl.configure(wraplength=max(20, e.width - 4)))
    return lbl


class App:
    def __init__(self, root: tk.Tk) -> None:
        self.root = root
        root.title(APP_NAME)
        self.settings = self._load_settings()
        self.th = Theme(root)
        px = self.th.px
        sw, sh = root.winfo_screenwidth(), root.winfo_screenheight()
        root.geometry(f"{min(px(1440), sw - 40)}x{min(px(880), sh - 80)}+20+10")
        root.minsize(min(px(1120), sw - 40), min(px(680), sh - 80))

        self.event_q: "queue.Queue[Dict[str, Any]]" = queue.Queue()
        self.worker = SerialLoggerWorker(self.event_q)
        self._closing_port = False
        self.port_devices: List[str] = []

        # Trang thai nguoi deo
        self.last_pkt_t: Optional[float] = None
        self.status = "UNKNOWN"
        self.hr: Optional[float] = None
        self.hr_ts = "--"
        self.hr_t = 0.0
        self.no_lora = False
        self.last: Dict[str, Any] = {}
        self.last_seq: Optional[int] = None
        self._odd_len = 0
        self.segments: deque = deque(maxlen=12)   # moi goi 220 B = 1 doan ECG rieng
        self._hero_key: Any = None

        # Cau hinh: applied = dang chay tren TX+RX (theo @OTA), form = nguoi dung dang sua
        self.applied: Dict[str, int] = dict(TX_BOOT_CFG)
        self.applied_known = False
        self.flags: Dict[str, bool] = dict(TX_BOOT_FLAGS)
        self.flags_known = False
        self.want_flags: Optional[Dict[str, bool]] = None
        self.want_cfg: Optional[Dict[str, int]] = None
        self.want_t = 0.0
        self._desired_adr: Optional[bool] = None
        self._adr_mismatch_cnt = 0
        self._last_adr_resync = 0.0
        self.adr_state = ""
        self.adr_detail = ""
        self.th_now: Dict[str, Any] = THRESHOLDS[1]

        # Xu huong
        self.series: Dict[str, deque] = {k: deque(maxlen=500) for k in METRIC_MAP}
        self.point_sids: Dict[str, deque] = {k: deque(maxlen=500) for k in METRIC_MAP}
        self.snapshots: Dict[int, Dict[str, Any]] = {}
        self._sid = 0
        self.selected_sid: Optional[int] = None
        self.packet_history: deque = deque(maxlen=5000)
        self.metric = "rssi"
        self.view = "ecg"
        self.chart_style = "line"
        self.draw_tool = "pointer"
        self.view_state = {k: {"count": 60, "offset": 0} for k in METRIC_MAP}
        self.drawings: Dict[str, List[Dict[str, Any]]] = {k: [] for k in METRIC_MAP}
        self._drag: Optional[Dict[str, Any]] = None
        self._down: Optional[Tuple[int, int, int]] = None
        self._hover: Optional[Tuple[int, int]] = None
        self._hits: List[Tuple[float, int]] = []
        self._last_hover = 0.0

        # Pin TX (uoc tinh tu dung luong + dong)
        self.pc_bat_pct: Optional[int] = None
        self.used_mah = 0.0
        self.tx_ma: Optional[float] = None

        # Ghi phien
        self.rec_active = False
        self.rec_path = ""
        self._rec_file: Any = None
        self._rec_writer: Any = None
        self._rec_t0 = 0.0
        self._rec_rows = 0

        self._canvases: List[tk.Canvas] = []
        self._build()
        self._set_theme(self.settings.get("theme", "dark"))
        self._load_form(self.applied)
        self.refresh_ports()
        self.show_page("monitor")
        self._refresh_flags()
        self._refresh_monitor()

        root.protocol("WM_DELETE_WINDOW", self._on_close)
        for i, p in enumerate(("monitor", "config", "map", "log"), 1):
            root.bind(f"<Control-Key-{i}>", lambda _e, p=p: self.show_page(p))
        root.bind("<Control-r>", lambda _e: self._toggle_recording())
        root.bind("<F5>", lambda _e: self._retry_link())
        root.after(60, self._poll)
        root.after(1000, self._tick)
        self._poll_pc_battery()

    # ================================================================== Cai dat nho
    @staticmethod
    def _load_settings() -> Dict[str, Any]:
        try:
            with open(SETTINGS_PATH, encoding="utf-8") as f:
                d = json.load(f)
            return d if isinstance(d, dict) else {}
        except (OSError, ValueError):
            return {}

    def _save_settings(self) -> None:
        self.settings.update(theme=self.th.name, mah=self.mah_var.get(), port=self._selected_port() or self.settings.get("port", ""))
        try:
            with open(SETTINGS_PATH, "w", encoding="utf-8") as f:
                json.dump(self.settings, f)
        except OSError:
            pass

    # ================================================================== Dung giao dien
    def _build(self) -> None:
        px = self.th.px
        self.root.columnconfigure(0, weight=1)
        self.root.rowconfigure(2, weight=1)

        # ---- Thanh tren
        top = ttk.Frame(self.root, padding=(px(16), px(8)))
        top.grid(row=0, column=0, sticky="ew")
        ttk.Label(top, text="LoRaECG", style="H2.TLabel").pack(side="left", padx=(0, px(16)))
        self.page_var = tk.StringVar(value="monitor")
        for key, text in (("monitor", "Giám sát"), ("config", "Cấu hình"), ("map", "Bản đồ"), ("log", "Nhật ký")):
            ttk.Radiobutton(top, text=text, value=key, variable=self.page_var, style="Nav.TRadiobutton",
                            command=lambda k=key: self.show_page(k)).pack(side="left", padx=px(1))
        self.theme_btn = ttk.Button(top, style="Small.TButton", command=self._toggle_theme)
        self.theme_btn.pack(side="right", padx=(px(8), 0))
        self.rec_btn = ttk.Button(top, text="Ghi phiên", style="Small.TButton", command=self._toggle_recording)
        self.rec_btn.pack(side="right", padx=(px(8), 0))
        self.conn_btn = ttk.Button(top, text="Kết nối", style="Primary.TButton", command=self._toggle_connection)
        self.conn_btn.pack(side="right", padx=(px(8), 0))
        self.port_var = tk.StringVar()
        self.port_cb = ttk.Combobox(top, textvariable=self.port_var, state="readonly", width=20, postcommand=self.refresh_ports)
        self.port_cb.pack(side="right")
        ttk.Label(top, text="Trạm RX", style="Muted.TLabel").pack(side="right", padx=(0, px(8)))

        # ---- Thong bao: nam yen toi khi nguoi dung xu ly hoac dong
        self.notice_fr = ttk.Frame(self.root, style="warn.Hero.TFrame", padding=(px(14), px(8)))
        self.notice_fr.columnconfigure(0, weight=1)
        self.notice_lbl = ttk.Label(self.notice_fr, style="warn.HeroS.TLabel", justify="left")
        self.notice_lbl.grid(row=0, column=0, sticky="w")
        self.notice_act = ttk.Button(self.notice_fr, style="Small.TButton")
        ttk.Button(self.notice_fr, text="Đóng", style="Small.TButton", command=self.clear_notice).grid(row=0, column=2, padx=(px(8), 0))

        self.pages: Dict[str, tk.Widget] = {}
        self._build_monitor()
        self._build_config()
        self._build_log()
        image_map_tab.FONT_UI = image_map_tab.FONT_SEMI = self.th.font  # cung font da kiem tra la co tren may
        image_map_tab.FONT_MONO = self.th.mono
        self.pages["map"] = self.map_tab = ImageMapTab(
            self.root, log_dir=LOG_DIR, get_packets=lambda: list(self.packet_history),
            get_rf_state=lambda: (self._full_cfg(), self._metrics(self.applied)),
            on_log=lambda lvl, msg: self._log(lvl, msg), theme=self.th.T)

        # ---- Chan trang
        foot = ttk.Frame(self.root, padding=(px(16), px(4)))
        foot.grid(row=3, column=0, sticky="ew")
        self.foot_lbl = ttk.Label(foot, style="Muted.TLabel", text="Chưa ghi dữ liệu. File CSV tự tạo khi kết nối trạm RX.")
        self.foot_lbl.pack(side="left")
        ttk.Label(foot, style="Muted.TLabel", text="Thiết bị nghiên cứu, không thay thế thiết bị y tế").pack(side="right")

    def _card(self, parent: tk.Widget, title: str = "", pad: int = 14) -> ttk.Frame:
        f = ttk.Frame(parent, style="Card.TFrame", padding=self.th.px(pad))
        if title:
            ttk.Label(f, text=title, style="H2.TLabel").pack(anchor="w", pady=(0, self.th.px(8)))
        return f

    # ------------------------------------------------------------------ Trang Giam sat
    def _build_monitor(self) -> None:
        px = self.th.px
        pg = self.pages["monitor"] = ttk.Frame(self.root, style="Page.TFrame", padding=(px(16), px(12), px(16), px(8)))
        pg.columnconfigure(0, weight=1)
        pg.rowconfigure(1, weight=1)

        band = ttk.Frame(pg, style="Page.TFrame")
        band.grid(row=0, column=0, columnspan=2, sticky="ew", pady=(0, px(12)))
        band.columnconfigure(0, weight=5, uniform="band", minsize=px(400))
        for i in range(1, 5):
            band.columnconfigure(i, weight=2, uniform="band")
        self.hero = ttk.Frame(band, style="idle.Hero.TFrame", padding=(px(18), px(14)))
        self.hero.grid(row=0, column=0, sticky="nsew")
        self.hero.columnconfigure(1, weight=1)
        self.hero_icon = ttk.Label(self.hero, style="idle.HeroS.TLabel")
        self.hero_icon.grid(row=0, column=0, rowspan=3, padx=(0, px(16)))
        self.hero_title = ttk.Label(self.hero, style="idle.HeroT.TLabel")
        self.hero_title.grid(row=0, column=1, sticky="w")
        self.hero_text = fluid(ttk.Label(self.hero, style="idle.HeroS.TLabel"))
        self.hero_text.grid(row=1, column=1, sticky="ew")
        self.hero_age = ttk.Label(self.hero, style="idle.HeroM.TLabel")
        self.hero_age.grid(row=2, column=1, sticky="w", pady=(px(4), 0))
        self.kpi: Dict[str, Tuple[ttk.Label, ttk.Label]] = {}
        for i, (k, cap) in enumerate((("hr", "Nhịp tim"), ("link", "Chất lượng sóng"), ("pdr", "Tỷ lệ nhận gói"), ("bat", "Pin TX (ước tính)")), 1):
            c = ttk.Frame(band, style="Card.TFrame", padding=(px(14), px(12)))
            c.grid(row=0, column=i, sticky="nsew", padx=(px(12), 0))
            ttk.Label(c, text=cap, style="Cap.TLabel").pack(anchor="w")
            v = ttk.Label(c, text="–", style="Kpi.TLabel")
            v.pack(anchor="w", pady=(px(2), 0))
            s = fluid(ttk.Label(c, text="", style="Muted.TLabel"))
            s.pack(fill="x")
            self.kpi[k] = (v, s)

        # Bieu do
        cc = self._card(pg)
        cc.grid(row=1, column=0, sticky="nsew")
        head = ttk.Frame(cc)
        head.pack(fill="x", pady=(0, px(8)))
        self.view_var = tk.StringVar(value="ecg")
        for key, text in (("ecg", "Sóng ECG"), ("trend", "Xu hướng")):
            ttk.Radiobutton(head, text=text, value=key, variable=self.view_var, style="Seg.TRadiobutton", command=self._on_view).pack(side="left", padx=(0, px(4)))
        self.trend_bar = ttk.Frame(head)
        self.metric_var = tk.StringVar(value=METRIC_MAP[self.metric][1])
        mcb = ttk.Combobox(self.trend_bar, textvariable=self.metric_var, state="readonly", width=20, values=[m[1] for m in METRICS])
        mcb.pack(side="left", padx=(px(8), px(8)))
        mcb.bind("<<ComboboxSelected>>", lambda _e: self._select_metric(next(m[0] for m in METRICS if m[1] == self.metric_var.get())))
        self.tool_mb = ttk.Menubutton(self.trend_bar, text="Công cụ", style="Tool.TMenubutton")
        self.tool_mb.pack(side="left")
        self.tool_menu = m = tk.Menu(self.tool_mb, tearoff=0)
        self.tool_var = tk.StringVar(value="pointer")
        for k, t in (("pointer", "Xem giá trị / chọn mốc"), ("line", "Kẻ đường thẳng"), ("hline", "Kẻ mức ngang"), ("pen", "Vẽ tay")):
            m.add_radiobutton(label=t, value=k, variable=self.tool_var, command=lambda k=k: setattr(self, "draw_tool", k))
        m.add_command(label="Xóa nét vẽ", command=self._clear_drawings)
        m.add_separator()
        self.style_var = tk.StringVar(value="line")
        for k, t in (("line", "Biểu đồ đường"), ("bar", "Biểu đồ cột tăng/giảm")):
            m.add_radiobutton(label=t, value=k, variable=self.style_var, command=self._on_chart_style)
        m.add_separator()
        m.add_command(label="Xem toàn bộ", command=self._view_all)
        m.add_command(label="Về hiện tại", command=self._view_live)
        self.tool_mb.configure(menu=m)
        self.chart_info = ttk.Label(head, style="Muted.TLabel")
        self.chart_info.pack(side="right")
        self.chart = tk.Canvas(cc, highlightthickness=0, height=px(200))
        self.chart.pack(fill="both", expand=True)
        self._canvases.append(self.chart)
        c = self.chart
        c.bind("<Configure>", lambda _e: self._draw_chart())
        c.bind("<ButtonPress-1>", self._chart_down)
        c.bind("<B1-Motion>", self._chart_drag)
        c.bind("<ButtonRelease-1>", self._chart_up)
        c.bind("<Motion>", self._chart_move)
        c.bind("<Leave>", self._chart_leave)
        c.bind("<MouseWheel>", lambda e: self._pan(4 if e.delta > 0 else -4) if e.state & 1 else self._zoom(0.82 if e.delta > 0 else 1.22))
        c.bind("<Button-4>", lambda _e: self._zoom(0.82))
        c.bind("<Button-5>", lambda _e: self._zoom(1.22))

        # Cot phai
        side = ttk.Frame(pg, style="Page.TFrame", width=px(316))
        side.grid(row=1, column=1, sticky="ns", padx=(px(12), 0))
        side.grid_propagate(False)
        side.columnconfigure(0, weight=1)
        side.rowconfigure(1, weight=1)
        run = self._card(side, "Cấu hình đang chạy")
        run.grid(row=0, column=0, sticky="ew", pady=(0, px(12)))
        self.run_cfg = ttk.Label(run, justify="left", wraplength=px(284))
        self.run_cfg.pack(anchor="w")
        self.run_auto = ttk.Label(run, style="Muted.TLabel", justify="left", wraplength=px(284))
        self.run_auto.pack(anchor="w", pady=(px(4), px(8)))
        rb = ttk.Frame(run)
        rb.pack(fill="x")
        ttk.Button(rb, text="Thay đổi", style="Small.TButton", command=lambda: self.show_page("config")).pack(side="left")
        ttk.Button(rb, text="Dò lại sóng", style="Small.TButton", command=self._retry_link).pack(side="left", padx=px(8))
        lst = self._card(side, "Chỉ số")
        lst.grid(row=1, column=0, sticky="nsew")
        self.rows: Dict[str, Dict[str, Any]] = {}
        for k in LISTED:
            r = ttk.Frame(lst, cursor="hand2")
            r.pack(fill="x", pady=px(1))
            r.columnconfigure(0, weight=1)
            n = ttk.Label(r, text=METRIC_MAP[k][1])
            n.grid(row=0, column=0, sticky="w")
            sp = tk.Canvas(r, width=px(60), height=px(22), highlightthickness=0, cursor="hand2")
            sp.grid(row=0, column=1, padx=px(8))
            self._canvases.append(sp)
            v = ttk.Label(r, text="–", style="B.TLabel", width=9, anchor="e")
            v.grid(row=0, column=2, sticky="e")
            for w in (r, n, sp, v):
                w.bind("<Button-1>", lambda _e, k=k: self._open_trend(k))
            self.rows[k] = {"spark": sp, "val": v, "name": n}

    # ------------------------------------------------------------------ Trang Cau hinh
    def _build_config(self) -> None:
        px = self.th.px
        pg = self.pages["config"] = ttk.Frame(self.root, style="Page.TFrame", padding=(px(16), px(12), px(4), px(8)))
        pg.columnconfigure(0, weight=1)
        pg.rowconfigure(0, weight=1)
        cv = tk.Canvas(pg, highlightthickness=0)
        cv.grid(row=0, column=0, sticky="nsew")
        sb = ttk.Scrollbar(pg, orient="vertical", command=cv.yview)
        sb.grid(row=0, column=1, sticky="ns")
        cv.configure(yscrollcommand=sb.set)
        self.cfg_canvas = cv
        inner = ttk.Frame(cv, style="Page.TFrame")
        win = cv.create_window(0, 0, window=inner, anchor="nw")
        inner.bind("<Configure>", lambda _e: cv.configure(scrollregion=cv.bbox("all")))
        cv.bind("<Configure>", lambda e: cv.itemconfigure(win, width=e.width - px(8)))

        def wheel(e: tk.Event) -> None:
            if self.page_var.get() == "config" and inner.winfo_height() > cv.winfo_height():
                cv.yview_scroll(-1 if (e.delta > 0 or e.num == 4) else 1, "units")
        for seq in ("<MouseWheel>", "<Button-4>", "<Button-5>"):
            self.root.bind_all(seq, wheel, add="+")
        # Lan chuot tren o chon khong duoc vo tinh doi gia tri
        self.root.unbind_class("TCombobox", "<MouseWheel>")
        inner.columnconfigure(0, weight=3)
        inner.columnconfigure(1, weight=2, minsize=px(360))
        left = ttk.Frame(inner, style="Page.TFrame")
        left.grid(row=0, column=0, sticky="nsew")
        right = ttk.Frame(inner, style="Page.TFrame")
        right.grid(row=0, column=1, sticky="nsew", padx=(px(12), 0))

        # 1. Kieu theo doi
        c1 = self._card(left, "1. Kiểu theo dõi")
        c1.pack(fill="x", pady=(0, px(12)))
        grid = ttk.Frame(c1)
        grid.pack(fill="x")
        self.mission_var = tk.IntVar(value=1)
        self.choices: Dict[int, List[ttk.Widget]] = {}
        for i, (m, name, desc) in enumerate(MISSIONS):
            grid.columnconfigure(i, weight=1, uniform="m")
            f = ttk.Frame(grid, style="Choice.TFrame", padding=px(12), cursor="hand2", takefocus=1)
            f.grid(row=0, column=i, sticky="nsew", padx=(0 if i == 0 else px(8), 0))
            t = ttk.Label(f, text=name, style="ChoiceB.TLabel")
            t.pack(anchor="w")
            d = fluid(ttk.Label(f, text=desc, style="ChoiceM.TLabel"))
            d.pack(fill="x", pady=(px(2), px(4)))
            e = ttk.Label(f, style="ChoiceB.TLabel")
            e.pack(anchor="w", side="bottom")
            for w in (f, t, d, e):
                w.bind("<Button-1>", lambda _e, m=m: self._pick_mission(m))
            for key in ("<Return>", "<space>"):
                f.bind(key, lambda _e, m=m: self._pick_mission(m))
            self.choices[m] = [f, t, d, e]
        lv = ttk.Frame(c1)
        lv.pack(fill="x", pady=(px(10), 0))
        ttk.Label(lv, text="Mức pin áp dụng").pack(side="left", padx=(0, px(10)))
        self.level_var = tk.StringVar(value="Không giới hạn")
        self.level_cb = ttk.Combobox(lv, textvariable=self.level_var, state="readonly", values=list(LEVEL_NAMES), width=24)
        self.level_cb.pack(side="left")
        self.level_cb.bind("<<ComboboxSelected>>", lambda _e: self._pick_mission(self.mission_var.get()))

        # 2. Tu dong
        c2 = self._card(left, "2. Chế độ tự động trên TX")
        c2.pack(fill="x", pady=(0, px(12)))
        self.flag_note = ttk.Label(c2, style="Muted.TLabel", justify="left")
        self.flag_note.pack(anchor="w", pady=(0, px(6)))
        fg = ttk.Frame(c2)
        fg.pack(fill="x")
        fg.columnconfigure(1, weight=1)
        self.flag_vars: Dict[str, tk.BooleanVar] = {}
        self.flag_state: Dict[str, ttk.Label] = {}
        for i, (k, name, desc) in enumerate(FLAG_TEXT):
            v = self.flag_vars[k] = tk.BooleanVar()
            ttk.Checkbutton(fg, variable=v, style="Switch.TCheckbutton", command=lambda k=k: self._toggle_flag(k)).grid(row=i, column=0, sticky="w", pady=px(6), padx=(0, px(12)))
            bx = ttk.Frame(fg)
            bx.grid(row=i, column=1, sticky="ew")
            nl = ttk.Label(bx, text=name, style="B.TLabel")
            nl.pack(anchor="w")
            dl = fluid(ttk.Label(bx, text=desc, style="Muted.TLabel"))
            dl.pack(fill="x")
            for w in (bx, nl, dl):
                w.configure(cursor="hand2")
                w.bind("<Button-1>", lambda _e, k=k: (self.flag_vars[k].set(not self.flag_vars[k].get()), self._toggle_flag(k)))
            s = self.flag_state[k] = ttk.Label(fg, style="idle.TLabel")
            s.grid(row=i, column=2, sticky="e", padx=(px(8), 0))

        # 3. Thong so vo tuyen
        c3 = self._card(left, "3. Thông số vô tuyến (dùng chung TX và RX)")
        c3.pack(fill="x")
        self.lock_fr = ttk.Frame(c3)
        self.lock_lbl = ttk.Label(self.lock_fr, style="warn.TLabel")
        self.lock_lbl.pack(side="left")
        ttk.Button(self.lock_fr, text="Tắt để chỉnh tay", style="Small.TButton", command=self._unlock_manual).pack(side="left", padx=px(10))
        self.form = ttk.Frame(c3)
        self.form.pack(fill="x")
        self.fv: Dict[str, tk.StringVar] = {}
        self.fw: Dict[str, ttk.Widget] = {}
        fields = [
            ("sf", "SF", ["7", "8", "9", "10", "11", "12"], "Cao hơn: xa hơn, chậm hơn"),
            ("bw", "Băng thông", list(BW_NAMES.values()), "Hẹp hơn: xa hơn, chậm hơn"),
            ("tx_pwr", "Công suất (dBm)", [str(x) for x in range(2, 21)], "Áp cho cả ACK của RX"),
            ("pkt", "Loại gói", [PKT_NAMES[p] for p in (3, 1, 2)], ""),
            ("tx_per", "Chu kỳ gửi (ms)", None, "400 – 30000"),
            ("cr", "Mã sửa lỗi", ["4/5", "4/6", "4/7", "4/8"], "4/8: bền nhất, dài nhất"),
            ("pre", "Preamble", ["6", "8", "10", "12", "16", "20"], ""),
            ("tx_ocp", "Giới hạn dòng PA (mA)", ["100", "140", "180", "200", "240"], "Ngưỡng bảo vệ, không phải dòng thật"),
        ]
        for i, (k, name, vals, hint) in enumerate(fields):
            col = i % 4
            self.form.columnconfigure(col, weight=1, uniform="f")
            bx = ttk.Frame(self.form)
            bx.grid(row=i // 4, column=col, sticky="new", padx=(0 if col == 0 else px(12), 0), pady=px(6))
            ttk.Label(bx, text=name, style="Cap.TLabel").pack(anchor="w")
            v = self.fv[k] = tk.StringVar()
            w: ttk.Widget = ttk.Combobox(bx, textvariable=v, state="readonly", values=vals) if vals else ttk.Entry(bx, textvariable=v)
            w.pack(fill="x", pady=(px(2), 0))
            self.fw[k] = w
            hl = fluid(ttk.Label(bx, text=hint, style="Muted.TLabel"))
            hl.pack(fill="x")
            if k == "tx_per":
                self.per_hint = hl
                w.bind("<FocusOut>", lambda _e: self._refresh_preview(True))
            v.trace_add("write", lambda *_a: self._refresh_preview())

        # Cot phai: ket qua du kien + ap dung
        pv = self._card(right, "Kết quả dự kiến")
        pv.pack(fill="x", pady=(0, px(12)))
        self.pv: Dict[str, Tuple[ttk.Label, ttk.Label]] = {}
        g = ttk.Frame(pv)
        g.pack(fill="x")
        g.columnconfigure(0, weight=1)
        for col, t in ((1, "Đang chạy"), (2, "Sau khi đổi")):
            ttk.Label(g, text=t, style="Cap.TLabel").grid(row=0, column=col, sticky="e", padx=(px(12), 0))
        for i, (k, name) in enumerate((("toa", "Thời gian phát 1 gói"), ("duty", "Tỷ lệ thời gian phát"), ("i", "Dòng trung bình"), ("life", "Thời lượng pin"), ("lb", "Link budget"), ("sens", "Độ nhạy thu")), 1):
            ttk.Label(g, text=name, style="Muted.TLabel").grid(row=i, column=0, sticky="w", pady=px(3))
            a, b = ttk.Label(g, style="Muted.TLabel"), ttk.Label(g, style="B.TLabel")
            a.grid(row=i, column=1, sticky="e")
            b.grid(row=i, column=2, sticky="e", padx=(px(12), 0))
            self.pv[k] = (a, b)
        mr = ttk.Frame(pv)
        mr.pack(fill="x", pady=(px(8), 0))
        ttk.Label(mr, text="Dung lượng pin TX (mAh)", style="Muted.TLabel").pack(side="left")
        self.mah_var = tk.StringVar(value=str(self.settings.get("mah", "750")))
        mcb = ttk.Combobox(mr, textvariable=self.mah_var, values=["750", "800", "900", "1000", "1500", "2000"], width=8)
        mcb.pack(side="right")
        self.mah_var.trace_add("write", lambda *_a: self._refresh_preview())
        ur = ttk.Frame(pv)
        ur.pack(fill="x", pady=(px(6), 0))
        self.used_lbl = ttk.Label(ur, style="Muted.TLabel")
        self.used_lbl.pack(side="left")
        ttk.Button(ur, text="Vừa sạc đầy", style="Small.TButton", command=self._battery_full).pack(side="right")
        ttk.Label(pv, style="Muted.TLabel", justify="left", wraplength=px(330), text="Số liệu tính từ mô hình dòng trong firmware và 85% dung lượng pin, chưa phải số đo.").pack(anchor="w", pady=(px(8), 0))

        ap = self._card(right, "Áp dụng")
        ap.pack(fill="x")
        self.diff_lbl = ttk.Label(ap, justify="left", wraplength=px(330))
        self.diff_lbl.pack(anchor="w")
        self.warn_lbl = ttk.Label(ap, style="warn.TLabel", justify="left", wraplength=px(330))
        self.apply_btn = ttk.Button(ap, text="Áp dụng cho TX và RX", style="Primary.TButton", command=self._apply)
        self.apply_btn.pack(fill="x", pady=(px(10), px(6)))
        self.undo_btn = ttk.Button(ap, text="Bỏ thay đổi", command=lambda: self._load_form(self.applied))
        self.undo_btn.pack(fill="x")
        self.apply_state = ttk.Label(ap, style="Muted.TLabel", justify="left", wraplength=px(330))
        self.apply_state.pack(anchor="w", pady=(px(8), 0))
        adv = ttk.Frame(ap)
        adv.pack(fill="x", pady=(px(12), 0))
        ttk.Label(adv, text="Cáp USB nối thẳng TX (nếu có)", style="Muted.TLabel").pack(anchor="w")
        self.port2_var = tk.StringVar(value="Không dùng")
        self.port2_cb = ttk.Combobox(adv, textvariable=self.port2_var, state="readonly", values=["Không dùng"], postcommand=self.refresh_ports)
        self.port2_cb.pack(fill="x", pady=(px(2), 0))

    # ------------------------------------------------------------------ Trang Nhat ky
    def _build_log(self) -> None:
        px = self.th.px
        pg = self.pages["log"] = ttk.Frame(self.root, style="Page.TFrame", padding=(px(16), px(12), px(16), px(8)))
        card = self._card(pg)
        card.pack(fill="both", expand=True)
        head = ttk.Frame(card)
        head.pack(fill="x", pady=(0, px(8)))
        self.log_var = tk.StringVar(value="pkt")
        self.log_frames: Dict[str, ttk.Frame] = {}
        for k, t in (("pkt", "Gói tin"), ("cfg", "Đổi cấu hình"), ("adr", "Trạng thái ADR"), ("ser", "Serial")):
            ttk.Radiobutton(head, text=t, value=k, variable=self.log_var, style="Seg.TRadiobutton", command=self._show_log).pack(side="left", padx=(0, px(4)))
            self.log_frames[k] = ttk.Frame(card)
        ttk.Button(head, text="Mở thư mục file CSV", style="Small.TButton", command=self._open_log_dir).pack(side="right")
        ttk.Button(head, text="Đặt lại bộ đếm RX", style="Small.TButton", command=self._reset_counters).pack(side="right", padx=px(8))

        def table(key: str, cols: List[Tuple[str, int, str]]) -> ttk.Treeview:
            f = self.log_frames[key]
            t = ttk.Treeview(f, columns=[str(i) for i in range(len(cols))], show="headings")
            for i, (name, w, anchor) in enumerate(cols):
                t.heading(str(i), text=name, anchor=anchor)
                t.column(str(i), width=px(w), anchor=anchor, stretch=(i == len(cols) - 1))
            s = ttk.Scrollbar(f, orient="vertical", command=t.yview)
            t.configure(yscrollcommand=s.set)
            s.pack(side="right", fill="y")
            t.pack(side="left", fill="both", expand=True)
            return t
        self.pkt_tree = table("pkt", [("Thời gian", 90, "w"), ("Số gói", 70, "e"), ("Cỡ", 60, "e"), ("   Người đeo", 160, "w"), ("Nhịp tim", 80, "e"), ("RSSI", 80, "e"), ("SNR", 80, "e"), ("Biên", 80, "e"), ("Tỷ lệ nhận", 90, "e"), ("Dòng TX", 90, "e"), ("   Đánh giá sóng", 160, "w")])
        self.cfg_tree = table("cfg", [("Thời gian", 90, "w"), ("Nguồn", 170, "w"), ("Kết quả", 170, "w"), ("Cấu hình", 420, "w")])
        self.adr_tree = table("adr", [("Thời gian", 90, "w"), ("Từ", 170, "w"), ("Sang", 170, "w"), ("Chỉ số lúc chuyển", 420, "w")])
        f = self.log_frames["ser"]
        self.log_text = tk.Text(f, font=(self.th.mono, 10), wrap="word", relief="flat", state="disabled", highlightthickness=0, padx=px(8), pady=px(6))
        s = ttk.Scrollbar(f, orient="vertical", command=self.log_text.yview)
        self.log_text.configure(yscrollcommand=s.set)
        s.pack(side="right", fill="y")
        self.log_text.pack(side="left", fill="both", expand=True)
        self._show_log()

    def _show_log(self) -> None:
        for f in self.log_frames.values():
            f.pack_forget()
        self.log_frames[self.log_var.get()].pack(fill="both", expand=True)

    # ================================================================== Dieu huong / theme / thong bao
    def show_page(self, key: str) -> None:
        self.page_var.set(key)
        for w in self.pages.values():
            w.grid_forget()
        self.pages[key].grid(row=2, column=0, sticky="nsew")
        if key == "map":
            self.map_tab._update_range_preview()
            self.map_tab.redraw()
        elif key == "monitor":
            self._draw_chart()

    def _toggle_theme(self) -> None:
        self._set_theme("light" if self.th.name == "dark" else "dark")
        self._save_settings()

    def _set_theme(self, name: str) -> None:
        T = self.T = self.th.apply(name if name in ("dark", "light") else "dark")
        self.root.configure(bg=T["bg"])
        self.theme_btn.configure(text="Nền sáng" if self.th.name == "dark" else "Nền tối")
        for c in self._canvases:
            c.configure(bg=T["panel"])
        self.cfg_canvas.configure(bg=T["bg"])
        self.log_text.configure(bg=T["panel"], fg=T["fg"], insertbackground=T["fg"], selectbackground=T["sel_bg"])
        self.log_text.tag_configure("ERR", foreground=T["down"])
        self.log_text.tag_configure("INFO", foreground=T["muted"])
        self.tool_menu.configure(bg=T["panel2"], fg=T["fg"], activebackground=T["accent"], activeforeground="#ffffff", selectcolor=T["fg"], bd=0, font=self.th.f(10))
        for t in (self.pkt_tree, self.cfg_tree):
            for tone in ("ok", "warn", "crit"):
                t.tag_configure(tone, foreground=T[TONES[tone][0]])
        self.map_tab.apply_theme(T)
        self._hero_key = None
        self._refresh_monitor()
        self._draw_chart()

    def notice(self, tone: str, text: str, label: str = "", action: Optional[Callable[[], None]] = None) -> None:
        px = self.th.px
        self.notice_fr.configure(style=f"{tone}.Hero.TFrame")
        self.notice_lbl.configure(style=f"{tone}.HeroS.TLabel", text=text, wraplength=max(px(500), self.root.winfo_width() - px(360)))
        self.notice_act.grid_forget()
        if action:
            self.notice_act.configure(text=label, command=lambda: (self.clear_notice(), action()))
            self.notice_act.grid(row=0, column=1, padx=(px(12), 0))
        self.notice_fr.grid(row=1, column=0, sticky="ew", padx=px(16), pady=(px(10), 0))

    def clear_notice(self) -> None:
        self.notice_fr.grid_forget()

    # ================================================================== Ket noi
    def refresh_ports(self) -> None:
        if not HAS_SERIAL or serial is None:
            self.port_var.set("Chưa cài pyserial")
            return
        try:
            ports = list(serial.tools.list_ports.comports())
        except Exception as exc:
            self._log("ERR", f"Lỗi quét cổng COM: {exc}")
            return
        self.port_devices = [p.device for p in ports]
        labels = [p.device if p.description in ("n/a", p.device) else f"{p.device} · {p.description}" for p in ports]
        self.port_cb["values"] = labels
        if self.port_var.get() not in labels:
            want = self.settings.get("port", "")
            self.port_var.set(next((l for l, d in zip(labels, self.port_devices) if d == want), labels[0] if labels else "Không tìm thấy cổng COM"))
        vals = ["Không dùng"] + self.port_devices
        self.port2_cb["values"] = vals
        if self.port2_var.get() not in vals:
            self.port2_var.set("Không dùng")

    def _selected_port(self) -> str:
        i = self.port_cb.current()
        return self.port_devices[i] if 0 <= i < len(self.port_devices) else ""

    def _toggle_connection(self) -> None:
        self._closing_port = True
        if self.worker.connected:
            self.worker.disconnect()
            return
        self.refresh_ports()
        port = self._selected_port()
        if not port:
            self.notice("warn", "Không tìm thấy cổng COM nào. Cắm cáp USB của trạm RX (cáp phải có dây dữ liệu), rồi thử lại.", "Quét lại", self._toggle_connection)
            return
        ok, info = self.worker.connect(port, 115200)
        if ok:
            self.clear_notice()
            self._save_settings()
        else:
            busy = "Access" in info or "denied" in info.lower() or "busy" in info.lower()
            why = "Cổng đang bị phần mềm khác giữ (PlatformIO Monitor, Arduino IDE...). Đóng phần mềm đó rồi thử lại." if busy else info
            self.notice("crit", f"Không mở được {port}. {why}", "Thử lại", self._toggle_connection)

    def _retry_link(self) -> None:
        if not self.worker.connected:
            self._toggle_connection()
        elif self._send("\nRETRY\n"):
            self.foot_lbl.configure(text=f"{time.strftime('%H:%M:%S')}  Trạm RX đang khởi động lại module LoRa để dò sóng.")

    def _send(self, cmd: str) -> bool:
        ok, err = self.worker.send_cmd(cmd)
        if not ok:
            self.notice("warn", f"Chưa gửi được lệnh: {err}.", "Kết nối", self._toggle_connection)
        return ok

    def _send_tx_port(self, cmd: str) -> bool:
        p2 = self.port2_var.get()
        if p2 not in self.port_devices or p2 == self.worker.port_name or serial is None:
            return False
        try:
            with serial.Serial(p2, 115200, timeout=0.2) as s:
                s.write(cmd.encode("ascii"))
                s.flush()
            self._log("INFO", f"Gửi thẳng TX qua {p2}: {cmd.strip()}")
            return True
        except Exception as exc:
            self._log("ERR", f"Lỗi cổng TX {p2}: {exc}")
            return False

    # ================================================================== Cau hinh
    def _mah(self) -> int:
        try:
            return max(100, min(50000, int(self.mah_var.get().strip())))
        except ValueError:
            return 750

    def _battery_full(self) -> None:
        self.used_mah = 0.0
        self._refresh_monitor()

    def _metrics(self, c: Dict[str, int], flags: Optional[Dict[str, bool]] = None) -> Dict[str, Any]:
        return calc_lora_metrics(c["sf"], c["bw"], c["cr"], PKT_BYTES[airtime_pkt(c)], c["tx_pwr"], c["pre"], c["tx_per"], stop_mode=(flags or self.flags)["stop"])

    def _full_cfg(self) -> Dict[str, int]:
        c = self.applied
        return {**c, "rx_pwr": c["tx_pwr"], "rx_ocp": c["tx_ocp"], "rx_to": c["tx_per"] * 2 + 1500, "tx_bat_mah": self._mah()}

    def _load_form(self, c: Dict[str, int]) -> None:
        self._loading = True
        for k, v in (("sf", str(c["sf"])), ("bw", BW_NAMES[c["bw"]]), ("cr", f"4/{c['cr']}"), ("pre", str(c["pre"])), ("tx_pwr", str(c["tx_pwr"])),
                     ("tx_ocp", str(c["tx_ocp"])), ("pkt", PKT_NAMES[c["pkt"]]), ("tx_per", str(c["tx_per"]))):
            self.fv[k].set(v)
        self._loading = False
        self._refresh_preview()

    def _form_cfg(self) -> Tuple[Dict[str, int], str]:
        g = {k: v.get() for k, v in self.fv.items()}
        err, per = "", self.applied["tx_per"]
        try:
            per = int(g["tx_per"].strip())
            if not 400 <= per <= 30000:
                raise ValueError
        except ValueError:
            err = "Chu kỳ gửi phải là số từ 400 đến 30000 ms."
        return {"sf": int(g["sf"]), "bw": next(b for b, n in BW_NAMES.items() if n == g["bw"]), "cr": int(g["cr"][2:]), "pre": int(g["pre"]),
                "tx_pwr": int(g["tx_pwr"]), "tx_ocp": int(g["tx_ocp"]), "pkt": next(p for p, n in PKT_NAMES.items() if n == g["pkt"]),
                "tx_per": per if not err else self.applied["tx_per"]}, err

    @staticmethod
    def _preset(level: str, mission: int) -> Dict[str, int]:
        p = BATTERY_MATRIX[LEVEL_NAMES[level]][mission]
        return {"sf": p["sf"], "bw": p["bw"], "cr": p["cr"], "pre": p["pre"], "tx_pwr": p["pwr"], "tx_ocp": p["ocp"], "pkt": p["pkt"], "tx_per": p["per"]}

    def _pick_mission(self, m: int) -> None:
        if self._locked():
            return
        self.mission_var.set(m)
        self._load_form(self._preset(self.level_var.get(), m))

    def _locked(self) -> bool:
        return self.flags["adr"] or self.flags["bat"]

    def _refresh_preview(self, leaving_field: bool = False) -> None:
        if getattr(self, "_loading", True) or not hasattr(self, "apply_state"):
            return
        new, err = self._form_cfg()
        a, b, mah = self._metrics(self.applied), self._metrics(new), self._mah()

        def cells(m: Dict[str, Any]) -> Dict[str, str]:
            return {"toa": f"{m['toa_ms']:.0f} ms", "duty": f"{m['duty_pct']:.1f} %", "i": f"{m['i_tot_ma']:.1f} mA", "life": f"{mah * 0.85 / m['i_tot_ma']:.0f} giờ",
                    "lb": f"{m['link_budget_db']:.0f} dB", "sens": f"{m['sens_dbm']:.0f} dBm"}
        ca, cb = cells(a), cells(b)
        for k, (la, lb) in self.pv.items():
            la.configure(text=ca[k])
            lb.configure(text=cb[k])
        self.pv["life"][1].configure(style="ok.TLabel" if mah * 0.85 / b["i_tot_ma"] >= TARGET_H else "warn.TLabel")
        # The kieu theo doi: noi ro moi lua chon giu pin duoc bao lau
        for m, (f, t, d, e) in self.choices.items():
            p = self._preset(self.level_var.get(), m)
            s = "ChoiceSel" if p == new else "Choice"
            f.configure(style=f"{s}.TFrame")
            for w, k in ((t, "B"), (d, "M"), (e, "B")):
                w.configure(style=f"{s}{k}.TLabel")
            e.configure(text=f"Pin khoảng {mah * 0.85 / self._metrics(p)['i_tot_ma']:.0f} giờ")

        self.fw["tx_per"].state(["invalid"] if err else ["!invalid"])
        self.per_hint.configure(text=err if err and leaving_field else "400 – 30000", style="crit.TLabel" if err and leaving_field else "Muted.TLabel")
        diff = [k for k in CFG_LABELS if new[k] != self.applied[k]]
        show = {"bw": lambda v: BW_NAMES[v], "cr": lambda v: f"4/{v}", "pkt": lambda v: f"{PKT_BYTES[v]} B", "tx_pwr": lambda v: f"+{v} dBm", "tx_per": lambda v: f"{v} ms", "tx_ocp": lambda v: f"{v} mA"}
        self.diff_lbl.configure(text="\n".join(f"{CFG_LABELS[k]}:  {show.get(k, str)(self.applied[k])}  →  {show.get(k, str)(new[k])}" for k in diff) or "Biểu mẫu đang khớp với cấu hình đang chạy.",
                                style="TLabel" if diff else "Muted.TLabel")
        warns = []
        used = airtime_pkt(new)
        if used != new["pkt"]:
            warns.append(f"Gói {PKT_BYTES[new['pkt']]} B quá dài ở SF/băng thông này. Firmware sẽ tự hạ xuống {PKT_BYTES[used]} B.")
        if new["tx_per"] < b["min_period_ms"]:
            warns.append(f"Chu kỳ ngắn hơn thời gian phát và chờ ACK. Nên từ {b['min_period_ms']} ms.")
        if new["tx_pwr"] > 17 and b["duty_pct"] > 1:
            warns.append(f"Trên +17 dBm, SX1278 chỉ được phát tối đa 1% thời gian. Cấu hình này phát {b['duty_pct']:.0f}%.")
        life = mah * 0.85 / b["i_tot_ma"]
        if life < TARGET_H:
            warns.append(f"Không đạt mục tiêu {TARGET_H} giờ: cần dòng ≤ {mah * 0.85 / TARGET_H:.1f} mA.")
        self.warn_lbl.pack_forget()
        if warns:
            self.warn_lbl.configure(text="\n".join("• " + w for w in warns))
            self.warn_lbl.pack(anchor="w", pady=(self.th.px(8), 0), after=self.diff_lbl)
        locked, busy = self._locked(), self.want_cfg is not None
        for k, w in self.fw.items():
            w.state(["disabled"] if locked else ["!disabled"])
        self.level_cb.state(["disabled"] if locked else ["!disabled"])
        self.apply_btn.state(["disabled"] if (locked or busy or not diff) else ["!disabled"])
        self.undo_btn.state(["disabled"] if (busy or not diff) else ["!disabled"])
        self.lock_fr.pack_forget()
        if locked:
            who = " và ".join(n for k, n in (("adr", "Tự chỉnh sóng"), ("bat", "Tự quản lý pin")) if self.flags[k])
            self.lock_lbl.configure(text=f"{who} đang bật nên TX tự quyết định các thông số này.")
            self.lock_fr.pack(fill="x", pady=(0, self.th.px(8)), before=self.form)

    # ---- Co tu dong: cong tac chi "chac chan" khi TX xac nhan
    def _toggle_flag(self, k: str) -> None:
        if k == "adr":
            self._desired_adr = bool(self.flag_vars[k].get())
        self._request_flags({**(self.want_flags or self.flags), k: self.flag_vars[k].get()})

    def _unlock_manual(self) -> None:
        self._desired_adr = False
        self._request_flags({**self.flags, "adr": False, "bat": False})

    def _apply(self) -> None:
        new, err = self._form_cfg()
        if err:
            self._refresh_preview(True)
            self.fw["tx_per"].focus_set()
            return
        new["pkt"] = airtime_pkt(new)
        cmd = f"\nCFG:{new['sf']},{new['bw']},{new['cr']},{new['tx_pwr']},{new['tx_ocp']},{new['pre']},{new['tx_per']},{new['pkt']}\n"
        if not self._send_tx_port(cmd) and not self._send(cmd):
            return
        self.want_cfg, self.want_t = new, time.monotonic()
        self._set_apply_state("info", "Đang chờ TX xác nhận. Lệnh đi kèm gói kế tiếp của TX.")
        self._refresh_preview()

    def _set_apply_state(self, tone: str, text: str) -> None:
        self.apply_state.configure(style=f"{tone}.TLabel", text=text)

    # ---- Co tu dong: cong tac chi "chac chan" khi TX xac nhan
    def _request_flags(self, want: Dict[str, bool]) -> None:
        if want["stop"] and not self.flags["stop"] and not messagebox.askyesno(
                "Bật ngủ sâu", "Khi ngủ sâu, TX ngừng đo ECG nên không phát hiện được mất nhịp.\n\nVẫn bật?", icon="warning", parent=self.root):
            self._refresh_flags()
            return
        # Luon gui qua RX: do la duong duy nhat co xac nhan nguoc lai tu TX
        if self._send(f"\nCTRL:{sum(b for k, b in FLAG_BITS.items() if want[k])}\n"):
            self.want_flags, self.want_t = dict(want), time.monotonic()
        self._refresh_flags()

    @staticmethod
    def _flag_diff(keys: List[str], want: Dict[str, bool]) -> str:
        names = {k: n for k, n, _d in FLAG_TEXT}
        return ", ".join(f"{names[k]}: {'bật' if want[k] else 'tắt'}" for k in keys) or "Gửi lại các chế độ tự động"

    def _refresh_flags(self) -> None:
        shown = self.want_flags or self.flags
        for k, v in self.flag_vars.items():
            v.set(shown[k])
            if self.want_flags and self.want_flags[k] != self.flags[k]:
                tone, text = "warn", "Đang chờ TX…"
            elif not self.flags_known:
                tone, text = "idle", "Chưa xác nhận"
            else:
                tone, text = ("ok", "Đang bật") if self.flags[k] else ("idle", "Đang tắt")
            self.flag_state[k].configure(style=f"{tone}.TLabel", text=text)
        self.flag_note.configure(text="Công tắc chỉ báo Đang bật khi TX đã xác nhận qua sóng." if self.flags_known else
                                 "Chưa biết trạng thái thật trên TX. Đang hiện mặc định sau khi khởi động; bấm một công tắc để đồng bộ.")
        self._refresh_preview()
        self._refresh_running()

    def _refresh_running(self) -> None:
        self.run_cfg.configure(text=cfg_text(self.applied))
        on = [n for k, n in (("adr", "Tự chỉnh sóng"), ("bat", "Tự quản lý pin"), ("stop", "Ngủ sâu"), ("alert", "Cảnh báo thủ công")) if self.flags[k]]
        t = ("Bật: " + ", ".join(on)) if on else "Các chế độ tự động đang tắt."
        if self.flags["adr"] and self.adr_state:
            t += f"\nADR: {ADR_NAMES.get(self.adr_state, self.adr_state)}"
        if not self.flags["lo"]:
            t += "\nDò tuột điện cực đang TẮT."
        if not self.applied_known:
            t = "Chưa có xác nhận từ TX.\n" + t
        self.run_auto.configure(text=t)

    def _set_applied(self, c: Dict[str, int]) -> None:
        dirty = self._form_cfg()[0] != self.applied
        self.applied, self.applied_known = c, True
        m = self._metrics(c)
        # Nguong danh gia song theo dung SF/BW dang chay, khong theo nguong co dinh cua tung Mode
        self.worker.custom_th = self.th_now = {
            "rssi_sens": m["sens_dbm"], "rssi_stable": round(m["sens_dbm"] + 12.0, 1), "snr_limit": m["snr_limit"], "snr_stable": round(m["snr_limit"] + 8.0, 1),
            "pdr_stable": 95.0, "crc_max_pct": 2.0, "max_gap_ms": c["tx_per"] * 2 + 1500}
        if not dirty or self.want_cfg is not None or self._locked():
            self._load_form(c)
        self._refresh_preview()
        self._refresh_running()

    def _on_ota(self, o: Dict[str, Any]) -> None:
        st = str(o.get("state", "")).upper()
        try:
            bw = int(o.get("bw", 125000))
            c = {"sf": int(o["sf"]), "bw": bw if bw in BW_NAMES else 125000, "cr": int(o["cr"]), "pre": int(o.get("pre", 12)), "tx_pwr": int(o["pwr"]),
                 "tx_ocp": self.want_cfg["tx_ocp"] if (self.want_cfg and st == "OK") else self.applied["tx_ocp"], "pkt": int(o.get("pkt", 1)), "tx_per": int(o.get("per", 4500))}
        except (KeyError, ValueError):
            return
        ts = time.strftime("%H:%M:%S")
        mine = self.want_cfg is not None and all(self.want_cfg[k] == c[k] for k in ("sf", "bw", "cr", "tx_pwr", "pkt", "tx_per"))
        if st == "PENDING":
            if mine:
                self._set_apply_state("info", "Trạm RX đã nhận lệnh, đang chờ gói kế tiếp của TX.")
        elif st == "OK":
            # Chi tin nhung gi co trong ban tin: OK cua lenh RF khong xac nhan cong tac, va nguoc lai
            if "ctrl" in o:
                f = {k: bool(int(o["ctrl"]) & b) for k, b in FLAG_BITS.items()}
                self._record_cfg("Bạn", "TX đã xác nhận", "ok", self._flag_diff([k for k in f if f[k] != self.flags[k]], f))
                self.flags, self.flags_known, self.want_flags = f, True, None
            if mine or "ctrl" not in o:
                self._record_cfg("Bạn", "TX đã xác nhận", "ok", cfg_text(c))
                self._set_applied(c)
                self.want_cfg = None
                self._set_apply_state("ok", f"TX đã xác nhận lúc {ts}.")
            self._refresh_flags()
        elif st == "TX_AUTO":
            self._set_applied(c)
            self._record_cfg("Bạn (cáp USB)" if mine else "TX tự đổi", "Đã áp dụng", "ok", cfg_text(c))
            if mine:
                self.want_cfg = None
                self._set_apply_state("ok", f"TX đã đổi lúc {ts}.")
            self._refresh_flags()
        elif st == "RX_CFG":  # tra loi lenh INFO ngay sau khi ket noi
            self._set_applied(c)
        elif st == "RX_FALLBACK":
            self._set_applied(c)
            self.applied_known = False
            self._record_cfg("Trạm RX", "Đang dò sóng", "warn", cfg_text(c))
            self._refresh_running()
        elif st == "FAIL":
            self._ota_failed("TX không xác nhận sau 3 lần gửi", mine or "ctrl" not in o, "ctrl" in o)

    def _ota_failed(self, why: str, cfg_failed: bool = True, flags_failed: bool = True) -> None:
        cfg, flags = self.want_cfg if cfg_failed else None, self.want_flags if flags_failed else None
        if cfg is None and flags is None:
            return
        self.want_cfg = None if cfg else self.want_cfg
        self.want_flags = None if flags else self.want_flags
        if cfg:
            self._record_cfg("Bạn", "Không thành công", "crit", cfg_text(cfg))
        if flags:
            self._record_cfg("Bạn", "Không thành công", "crit", self._flag_diff([k for k in flags if flags[k] != self.flags[k]], flags))
        if cfg:
            self._set_apply_state("crit", f"{why}. Lệnh chưa được áp dụng.")
        self._refresh_flags()

        def again() -> None:
            if cfg:
                self._load_form(cfg)
                self._apply()
            if flags:
                self._request_flags(flags)
        self.notice("crit", f"{why}. Lệnh chưa được áp dụng. Đưa TX lại gần trạm RX rồi gửi lại.", "Gửi lại", again)

    def _record_cfg(self, source: str, result: str, tone: str, text: str) -> None:
        self.cfg_tree.insert("", 0, values=(time.strftime("%H:%M:%S"), source, result, text), tags=(tone,))
        for old in self.cfg_tree.get_children()[200:]:
            self.cfg_tree.delete(old)
        if self.rec_active:
            self._write_rec(f"CFG:{result}", None)

    # ================================================================== Goi tin
    def _on_packet(self, d: Dict[str, Any]) -> None:
        now, ts = time.monotonic(), str(d.get("ts", time.strftime("%H:%M:%S")))[:8]
        self.no_lora = d.get("err") == "NO_LORA"
        rec = {**d, "epoch": time.time()}
        self.packet_history.append(rec)
        if self.rec_active:
            self._write_rec("PKT", d)
        if self.no_lora or not d.get("ok"):
            self._add_pkt_row(ts, d)
            self._refresh_monitor()
            return
        self.last, self.last_pkt_t = d, now
        self._sid += 1
        self.snapshots[self._sid] = {"ts": ts, "cfg": dict(self.applied)}
        self.snapshots.pop(self._sid - 1000, None)

        seq = int(d.get("seq", 0))
        if self.last_seq is not None and (seq - self.last_seq) & 0xFFFF > 4096:  # cung quy tac voi trackSeq() ben RX
            self._on_tx_reboot(str(d.get("rst", "")))
        self.last_seq = seq
        # Hon 2 goi lien tiep khac loai (2 goi la cum su kien binh thuong): cau hinh dang hien khong con dung, vd RX vua reset
        self._odd_len = self._odd_len + 1 if int(d.get("len", 0)) != PKT_BYTES[self.applied["pkt"]] else 0
        if self._odd_len == 3 and self.applied_known:
            self.applied_known = False
            self._refresh_running()

        st = str(d.get("status")) if d.get("status") in STATUS_VIEW else "UNKNOWN"
        if st == "NO_PULSE" and self.status != "NO_PULSE":
            self.root.bell()
        self.status = st
        if st != "ALIVE":
            self.hr = None  # nhip tim truoc su co khong duoc hien lai nhu so hien tai
        hr = float(d.get("hr") or 0.0)
        if hr > 0:
            self.hr, self.hr_ts, self.hr_t = hr, ts, now
            self._push("hr", hr, ts)
        wave = d.get("wave")
        if isinstance(wave, list) and len(wave) > 1:
            # Firmware gui mV x 2 (processEcgHalf: scaled = clean * 2)
            self.segments.append({"t": now, "ts": ts, "seq": seq, "wave": [float(x) / 2.0 for x in wave], "hr": hr, "status": st})

        self._push("rssi", float(d.get("rssi", -130)), ts)
        self._push("snr", float(d.get("snr", -20)), ts)
        self._push("pdr", float(d.get("pdr", 0)), ts)
        self._push("lm_db", float(d.get("link_margin_db", 0)), ts)
        delta = int(d.get("delta_ms", 0))
        m = self._metrics(self.applied)
        if delta > 0:
            self._push("delta_ms", delta, ts)
            self._push("duty_pct", min(100.0, m["toa_ms"] / delta * 100.0), ts)
        self._push("toa_ms", m["toa_ms"], ts)
        self._push("sens_dbm", m["sens_dbm"], ts)
        self._push("lb_db", m["link_budget_db"], ts)
        if d.get("i_ma") is not None:
            self.tx_ma = float(d["i_ma"])
            self._push("i_ma", self.tx_ma, ts)
        # Dong bo vong kin (Closed-Loop Hardware Truth): doi chieu trang thai ADR/BAT/STOP that tu goi tin TX
        if "adr_on" in d and self.want_flags is None:
            hw_adr = bool(d["adr_on"])
            hw_bat = bool(d["bat_on"]) if "bat_on" in d else None
            hw_stop = bool(d["stop_on"]) if "stop_on" in d else None
            if not self.flags_known:
                self.flags["adr"] = hw_adr
                if hw_bat is not None:
                    self.flags["bat"] = hw_bat
                if hw_stop is not None:
                    self.flags["stop"] = hw_stop
                self.flags_known = True
                self._adr_mismatch_cnt = 0
                self._refresh_flags()
            else:
                changed = False
                if hw_bat is not None and self.flags["bat"] != hw_bat:
                    self.flags["bat"] = hw_bat
                    changed = True
                if hw_stop is not None and self.flags["stop"] != hw_stop:
                    self.flags["stop"] = hw_stop
                    changed = True
                if self.flags["adr"] != hw_adr:
                    self._adr_mismatch_cnt += 1
                    if self._adr_mismatch_cnt >= 2:
                        self._adr_mismatch_cnt = 0
                        self.flags["adr"] = hw_adr
                        if not hw_adr:
                            self.adr_state = ""
                        changed = True
                        if self._desired_adr is True and not hw_adr and (now - self._last_adr_resync > 12.0):
                            self._last_adr_resync = now
                            self._log("INFO", "Phát hiện TX đang tắt ADR ngoài ý muốn → tự động gửi lệnh bật lại ADR.")
                            self._request_flags({**self.flags, "adr": True})
                        else:
                            self._log("INFO", f"Cập nhật trạng thái ADR từ phần cứng TX: {'BẬT' if hw_adr else 'TẮT'}")
                else:
                    self._adr_mismatch_cnt = 0
                if changed:
                    self._refresh_flags()

        code = d.get("adr_st")
        hw_adr_ok = bool(d.get("adr_on", self.flags["adr"]))
        if code is not None and hw_adr_ok and 0 <= int(code) < len(ADR_CODES):
            self._set_adr(ADR_CODES[int(code)], f"RSSI {d.get('rssi')} dBm · SNR {d.get('snr')} dB · nhận {d.get('pdr')}%")
        self._add_pkt_row(ts, d)
        self._refresh_monitor()
        if self.page_var.get() == "map":
            self.map_tab._update_range_preview()
        if self.view == "trend" or wave:
            self._draw_chart()

    def _on_tx_reboot(self, cause: str) -> None:
        lost = {**self.flags} if self.flags != TX_BOOT_FLAGS else None
        self.flags, self.flags_known, self.want_flags = dict(TX_BOOT_FLAGS), True, None
        self.adr_state = ""
        same = (self.applied["sf"], self.applied["bw"]) == (TX_BOOT_CFG["sf"], TX_BOOT_CFG["bw"])
        self._set_applied(dict(TX_BOOT_CFG if same else TX_FALLBACK_CFG))
        why = RESET_NAMES.get(cause, "không rõ nguyên nhân")
        self._log("ERR", f"TX vừa khởi động lại: {why}")
        self._record_cfg("TX", "Khởi động lại", "warn", f"Nguyên nhân: {why}")
        text = f"TX vừa khởi động lại lúc {time.strftime('%H:%M:%S')} ({why})."
        if lost and self._desired_adr is True:
            self._last_adr_resync = time.monotonic()
            self._log("INFO", "TX khởi động lại khi ADR đang bật → tự động đồng bộ lại chế độ tự động.")
            self._request_flags(lost)
            self.notice("warn", text + " Đang tự động gửi lại các chế độ tự động (ADR) sang TX.")
        elif lost:
            self.notice("warn", text + " Các chế độ tự động đã về mặc định.", "Bật lại như trước", lambda: self._request_flags(lost))
        else:
            self.notice("warn", text)
        self._refresh_flags()

    def _add_pkt_row(self, ts: str, d: Dict[str, Any]) -> None:
        g, tone = GRADES.get("NO_LORA" if d.get("err") == "NO_LORA" else str(d.get("link_grade", "")), ("–", ""))
        if d.get("err") == "NO_LORA":
            row = (ts, "", "", "", "", "", "", "", "", "", f"   {g}")
        else:
            hr, ma = float(d.get("hr") or 0), d.get("i_ma")
            row = (ts, d.get("seq", ""), f"{d.get('len', 0)} B", "   " + STATUS_SHORT.get(str(d.get("status")), "Lỗi CRC" if not d.get("ok") else "–"), f"{hr:.0f}" if hr > 0 else "–",
                   d.get("rssi", ""), d.get("snr", ""), f"{d.get('link_margin_db', 0):+.0f} dB", f"{d.get('pdr', 0)} %", f"{float(ma):.1f} mA" if ma is not None else "–", f"   {g}")
        self.pkt_tree.insert("", 0, values=row, tags=(tone,) if tone in ("warn", "crit") else ())
        for old in self.pkt_tree.get_children()[200:]:
            self.pkt_tree.delete(old)

    def _set_adr(self, state: str, detail: str) -> None:
        if state != self.adr_state:
            self.adr_tree.insert("", 0, values=(time.strftime("%H:%M:%S"), ADR_NAMES.get(self.adr_state, "–"), ADR_NAMES.get(state, state), detail))
            for old in self.adr_tree.get_children()[150:]:
                self.adr_tree.delete(old)
        self.adr_state, self.adr_detail = state, detail
        self._refresh_running()

    def _push(self, key: str, value: float, ts: str) -> None:
        self.series[key].append((ts, float(value)))
        self.point_sids[key].append(self._sid)

    # ================================================================== Trang Giam sat: noi dung
    def _stale_after(self) -> float:
        return max(12.0, self.applied["tx_per"] / 1000.0 * 2 + 4.0)

    def _hero_view(self) -> Tuple[str, str, str, str, str]:
        if not self.worker.connected:
            return "idle", "unknown", "CHƯA KẾT NỐI", "Chọn cổng COM của trạm RX ở góc trên bên phải, rồi bấm Kết nối.", ""
        if self.no_lora:
            return "crit", "nosignal", "TRẠM RX KHÔNG THẤY MODULE LORA", "Kiểm tra dây SPI và nguồn 3.3 V của Ra-02 trên trạm RX, rồi bấm Dò lại sóng.", ""
        if self.last_pkt_t is None:
            return "idle", "unknown", "ĐANG CHỜ GÓI ĐẦU TIÊN", "Bật TX và gắn ăng-ten. Gói đầu tiên thường tới sau 5–10 giây.", ""
        age = time.monotonic() - self.last_pkt_t
        if age > self._stale_after():
            return ("crit", "nosignal", "MẤT TÍN HIỆU TỪ TX", "Không biết tình trạng người đeo lúc này. Kiểm tra nguồn TX, ăng-ten và khoảng cách.",
                    f"Gói cuối cách đây {age_text(age)} · khi đó: {STATUS_SHORT[self.status].lower()}")
        tone, icon, title, text = STATUS_VIEW[self.status]
        return tone, icon, title, text, f"Cập nhật {age_text(age)} trước · gói #{self.last_seq}"

    def _refresh_monitor(self) -> None:
        tone, icon, title, text, age = self._hero_view()
        if (tone, icon, title, text) != self._hero_key:
            self._hero_key = (tone, icon, title, text)
            self.hero.configure(style=f"{tone}.Hero.TFrame")
            self.hero_icon.configure(style=f"{tone}.HeroS.TLabel", image=self.th.icon(icon, *TONES[tone]))
            self.hero_title.configure(style=f"{tone}.HeroT.TLabel", text=title)
            self.hero_text.configure(style=f"{tone}.HeroS.TLabel", text=text)
            self.hero_age.configure(style=f"{tone}.HeroM.TLabel")
        self.hero_age.configure(text=age)
        live = self.worker.connected and self.last_pkt_t is not None and time.monotonic() - self.last_pkt_t <= self._stale_after()

        def kpi(k: str, val: str, sub: str, t: str = "") -> None:
            v, s = self.kpi[k]
            v.configure(text=val, style=f"{t}.Kpi.TLabel" if t else "Kpi.TLabel")
            s.configure(text=sub)
        if live and self.status == "ALIVE" and self.hr:
            old = time.monotonic() - self.hr_t > 60
            kpi("hr", f"{self.hr:.0f} bpm", f"Đo lúc {self.hr_ts}" + (". Gói 8 B không kèm nhịp tim." if old else ""), "idle" if old else "")
        elif live and self.status == "ALIVE":
            kpi("hr", "–", "Gói 8 B không kèm nhịp tim", "idle")
        else:
            kpi("hr", "–", "Chưa có nhịp hợp lệ" if live or self.last_pkt_t is None else "Mất tín hiệu", "idle")
        if live:
            g, t = GRADES.get(str(self.last.get("link_grade")), ("–", "idle"))
            kpi("link", g, f"{self.last.get('rssi')} dBm · SNR {self.last.get('snr')} dB", t)
        else:
            kpi("link", "–", "Chưa có dữ liệu" if self.last_pkt_t is None else "Mất sóng", "idle")
        if self.last:
            v, lost = int(self.last.get("valid", 0)), int(self.last.get("lost", 0))
            p = float(self.last.get("pdr", 0))
            kpi("pdr", f"{p:.1f} %", f"Mất {lost} trong {v + lost} gói", "" if p >= 95 else ("warn" if p >= 85 else "crit"))
        else:
            kpi("pdr", "–", "Chưa có dữ liệu", "idle")
        ma = self._tx_ma_now()
        left = max(0.0, self._mah() * 0.85 - self.used_mah)
        h = left / ma
        self.used_lbl.configure(text=f"Đã dùng khoảng {self.used_mah:.1f} mAh")
        kpi("bat", f"{h:.0f} giờ", f"{ma:.1f} mA · pin {self._mah()} mAh", "" if h >= 12 else ("warn" if h >= 3 else "crit"))

        for k, r in self.rows.items():
            data = self.series[k]
            _k, _n, unit, fmt = METRIC_MAP[k]
            # So cu khong duoc trong giong so hien tai: mat song thi lam mo, mat nhip thi bo HR
            show = bool(data) and not (k == "hr" and not (live and self.status == "ALIVE"))
            r["val"].configure(text=f"{fmt.format(data[-1][1])} {unit}" if show else "–", style="B.TLabel" if live and show else "idle.Row.TLabel")
            r["name"].configure(style="info.Row.TLabel" if (self.view == "trend" and k == self.metric) else "TLabel")
            sp = r["spark"]
            sp.delete("all")
            pts = [v for _t, v in list(data)[-24:]]
            if len(pts) >= 2:
                w, hh, lo, hi = self.th.px(60) - 4, self.th.px(22) - 6, min(pts), max(pts)
                xy = [c for i, v in enumerate(pts) for c in (2 + i * w / (len(pts) - 1), 3 + hh - (v - lo) / max(1e-6, hi - lo) * hh)]
                sp.create_line(*xy, fill=self.T["info"], width=1.5)

    def _tx_ma_now(self) -> float:
        # Uu tien so TX gui ve (chi co trong goi 32 B / 220 B); chua co thi dung cung mo hinh tren PC
        return max(0.2, self.tx_ma if self.tx_ma else float(self._metrics(self.applied)["i_tot_ma"]))

    # ================================================================== Bieu do
    def _on_view(self) -> None:
        self.view = self.view_var.get()
        if self.view == "trend":
            self.trend_bar.pack(side="left")
        else:
            self.trend_bar.pack_forget()
        self._refresh_monitor()
        self._draw_chart()

    def _open_trend(self, key: str) -> None:
        self.view_var.set("trend")
        self._select_metric(key)

    def _select_metric(self, key: str) -> None:
        self.metric = key
        self.metric_var.set(METRIC_MAP[key][1])
        self._on_view()

    def _on_chart_style(self) -> None:
        self.chart_style = self.style_var.get()
        self._draw_chart()

    def _clear_drawings(self) -> None:
        self.drawings[self.metric].clear()
        self._draw_chart()

    def _view_live(self) -> None:
        self.view_state[self.metric]["offset"] = 0
        self._draw_chart()

    def _view_all(self) -> None:
        self.view_state[self.metric].update(offset=0, count=max(24, len(self.series[self.metric])))
        self._draw_chart()

    def _zoom(self, k: float) -> None:
        if self.view == "trend" and self.page_var.get() == "monitor":
            st = self.view_state[self.metric]
            st["count"] = max(8, min(500, int(round(st["count"] * k))))
            self._draw_chart()

    def _pan(self, d: int) -> None:
        st = self.view_state[self.metric]
        st["offset"] = max(0, min(max(0, len(self.series[self.metric]) - st["count"]), st["offset"] + d))
        self._draw_chart()

    def _norm(self, e: tk.Event) -> Tuple[float, float]:
        return max(0.0, min(1.0, e.x / max(1, self.chart.winfo_width()))), max(0.0, min(1.0, e.y / max(1, self.chart.winfo_height())))

    def _chart_down(self, e: tk.Event) -> None:
        if self.view != "trend":
            return
        if self.draw_tool == "pointer":
            self._down = (e.x, e.y, self.view_state[self.metric]["offset"])
        elif self.draw_tool == "hline":
            y = self._norm(e)[1]
            self.drawings[self.metric].append({"tool": "hline", "pts": [(0.0, y), (1.0, y)]})
            self._draw_chart()
        else:
            self._drag = {"tool": self.draw_tool, "pts": [self._norm(e)] * (2 if self.draw_tool == "line" else 1)}

    def _chart_drag(self, e: tk.Event) -> None:
        if self._drag:
            if self._drag["tool"] == "line":
                self._drag["pts"][1] = self._norm(e)
            else:
                self._drag["pts"].append(self._norm(e))
        elif self._down and abs(e.x - self._down[0]) > 4:
            st = self.view_state[self.metric]
            st["offset"] = self._down[2] + int((e.x - self._down[0]) * st["count"] / max(100, self.chart.winfo_width()))
            self._pan(0)
            return
        else:
            return
        self._draw_chart()

    def _chart_up(self, e: tk.Event) -> None:
        if self._drag:
            self.drawings[self.metric].append(self._drag)
            self._drag = None
        elif self._down and abs(e.x - self._down[0]) < 5 and self._hits:
            x, sid = min(self._hits, key=lambda h: abs(h[0] - e.x))
            self.selected_sid = None if (sid == self.selected_sid or abs(x - e.x) > self.th.px(20)) else sid
        self._down = None
        self._draw_chart()

    def _chart_move(self, e: tk.Event) -> None:
        self._hover = (e.x, e.y)
        if self.view == "trend" and time.monotonic() - self._last_hover > 0.033:
            self._last_hover = time.monotonic()
            self._draw_chart()

    def _chart_leave(self, _e: tk.Event) -> None:
        self._hover = None
        if self.view == "trend":
            self._draw_chart()

    def _draw_chart(self) -> None:
        c = self.chart
        c.delete("all")
        w, h = c.winfo_width(), c.winfo_height()
        if w < 80 or h < 60:
            return
        (self._draw_ecg if self.view == "ecg" else self._draw_trend)(c, w, h)

    def _empty(self, c: tk.Canvas, w: int, h: int, title: str, text: str, label: str = "", action: Optional[Callable[[], None]] = None) -> None:
        T, px, y = self.T, self.th.px, h / 2
        c.create_text(w / 2, y - px(26), text=title, fill=T["fg"], font=self.th.f(12, True))
        c.create_text(w / 2, y, text=text, fill=T["muted"], font=self.th.f(10), width=min(w - px(60), px(560)), justify="center")
        if action:
            i = c.create_text(w / 2, y + px(34), text=label, fill=T["info"], font=self.th.f(10, True))
            c.tag_bind(i, "<Button-1>", lambda _e: action())
            c.tag_bind(i, "<Enter>", lambda _e: c.configure(cursor="hand2"))
            c.tag_bind(i, "<Leave>", lambda _e: c.configure(cursor=""))

    def _draw_ecg(self, c: tk.Canvas, w: int, h: int) -> None:
        """Moi goi chi chua 0.96 s ECG. Ve tung doan rieng, khoang khong co du lieu duoc danh dau ro (khong noi lien)."""
        T, px = self.T, self.th.px
        if not self.segments:
            self.chart_info.configure(text="")
            if self.applied["pkt"] == 2:
                self._empty(c, w, h, "Chưa nhận được sóng ECG", "Sóng sẽ hiện khi gói 220 byte đầu tiên tới.")
            else:
                self._empty(c, w, h, "Chế độ hiện tại không gửi sóng ECG liên tục", "TX chỉ gửi kèm sóng khi phát hiện bất thường. Muốn xem thường xuyên, chọn kiểu Xem sóng ECG.",
                            "Mở Cấu hình", lambda: self.show_page("config"))
            return
        top, bot, right = px(24), h - px(26), w - px(48)
        gap = px(46)
        n = max(1, min(len(self.segments), max(2, w // px(250))))
        slots = max(2, w // px(250))
        segs = list(self.segments)[-n:]
        sw = (right - gap * (slots - 1)) / slots
        vals = [v for s in segs for v in s["wave"]]
        lo, hi = min(vals), max(vals)
        span = max(200.0, (hi - lo) * 1.2)
        mid = (lo + hi) / 2

        def Y(v: float) -> float:
            return bot - (v - (mid - span / 2)) / span * (bot - top)
        step = next(s for s in (50, 100, 200, 500, 1000, 2000, 5000) if span / s <= 7)
        v = int((mid - span / 2) // step + 1) * step
        while v < mid + span / 2:
            c.create_line(0, Y(v), right, Y(v), fill=T["grid"])
            c.create_text(right + px(8), Y(v), text=f"{v}", fill=T["muted"], anchor="w", font=self.th.f(9))
            v += step
        c.create_text(right + px(8), px(8), text="mV", fill=T["muted"], anchor="w", font=self.th.f(9, True))
        x0 = right - sw * n - gap * (n - 1)
        for i, s in enumerate(segs):
            x = x0 + i * (sw + gap)
            for k in range(6):  # vach 0.2 s
                gx = x + k * 0.2 / 0.96 * sw
                if gx <= x + sw:
                    c.create_line(gx, top, gx, bot, fill=T["grid"])
            wv = s["wave"]
            last = i == n - 1
            pts = [p for j, val in enumerate(wv) for p in (x + j * sw / (len(wv) - 1), Y(val))]
            col = T["up"] if s["status"] == "ALIVE" else (T["down"] if s["status"] == "NO_PULSE" else T["info"])
            c.create_line(*pts, fill=col, width=2.2 if last else 1.6, joinstyle="round")
            c.create_text(x, px(8), text=f"{s['ts']}  #{s['seq']}" + (f"  {s['hr']:.0f} bpm" if s["hr"] > 0 else ""), fill=T["fg"] if last else T["muted"], anchor="w", font=self.th.f(9, last))
            if i:
                p = segs[i - 1]
                dt = max(0.0, s["t"] - p["t"] - 0.96)
                lost = max(0, ((s["seq"] - p["seq"]) & 0xFFFF) - 1) if self.applied["pkt"] == 2 else 0
                gx0 = x - gap + px(5)
                c.create_rectangle(gx0, top, x - px(5), bot, fill=T["panel2"], outline="")
                c.create_text(x - gap / 2, (top + bot) / 2, text=f"{dt:.0f} s không có dữ liệu" + (f", mất {lost} gói" if lost else ""),
                              fill=T["down"] if lost else T["muted"], angle=90, font=self.th.f(9, bool(lost)))
        c.create_text(x0, bot + px(14), text="Mỗi đoạn dài 0.96 s, mỗi ô ngang 0.2 s. Đo tại ngõ ra AD8232.", fill=T["muted"], anchor="w", font=self.th.f(9))
        age = time.monotonic() - segs[-1]["t"]
        self.chart_info.configure(text=f"Đoạn mới nhất cách đây {age_text(age)}")

    def _draw_trend(self, c: tk.Canvas, w: int, h: int) -> None:
        T, px = self.T, self.th.px
        key, name, unit, fmt = METRIC_MAP[self.metric]
        full, sids_all = list(self.series[key]), list(self.point_sids[key])
        st = self.view_state[key]
        st["offset"] = max(0, min(st["offset"], max(0, len(full) - st["count"])))
        end = len(full) - st["offset"]
        data, sids = full[max(0, end - st["count"]):end], sids_all[max(0, end - st["count"]):end]
        self._hits = []
        if not data:
            self.chart_info.configure(text="")
            tip = "Nhịp tim chỉ có trong gói 32 byte và 220 byte." if key == "hr" else "Biểu đồ sẽ hiện khi có gói tin từ TX."
            self._empty(c, w, h, f"Chưa có dữ liệu {name}", tip)
            return
        vals = [v for _t, v in data]
        self.chart_info.configure(text=f"Thấp nhất {fmt.format(min(vals))} · trung bình {fmt.format(sum(vals) / len(vals))} · cao nhất {fmt.format(max(vals))} {unit} · {len(data)}/{len(full)} mẫu")
        x0, x1, y0, y1 = px(6), w - px(62), px(10), h - px(26)
        lo, hi = min(vals), max(vals)
        pad = max((hi - lo) * 0.15, abs(hi) * 0.02, 1.0)
        lo, hi = lo - pad, hi + pad
        n = len(data)

        def X(i: int) -> float:
            return x0 + i * (x1 - x0) / max(1, n - 1) if n > 1 else (x0 + x1) / 2

        def Y(v: float) -> float:
            return y1 - (v - lo) / (hi - lo) * (y1 - y0)
        for i in range(5):
            v = lo + (hi - lo) * i / 4
            c.create_line(x0, Y(v), x1, Y(v), fill=T["grid"])
            c.create_text(x1 + px(8), Y(v), text=fmt.format(v), fill=T["muted"], anchor="w", font=self.th.f(9))
        for i in sorted({round(k * (n - 1) / 5) for k in range(6)}):
            c.create_text(X(i), h - px(10), text=data[i][0], fill=T["muted"], anchor="w" if X(i) < px(40) else ("e" if X(i) > x1 - px(30) else "center"), font=self.th.f(9))
        limit = {"rssi": self.th_now["rssi_stable"], "snr": self.th_now["snr_stable"], "pdr": 95.0}.get(key)
        if limit is not None and lo < limit < hi:
            c.create_line(x0, Y(limit), x1, Y(limit), fill=T["warn"], dash=(6, 4))
            c.create_text(x0 + px(4), Y(limit) - px(9), text=f"Ngưỡng ổn định {fmt.format(limit)} {unit}", fill=T["warn"], anchor="w", font=self.th.f(9))
        if self.chart_style == "bar":
            bw = max(2.0, min(px(14), (x1 - x0) / n * 0.6)) / 2
            for i in range(n):
                p, v = vals[max(0, i - 1)], vals[i]
                a, b = sorted((Y(p), Y(v)))
                c.create_rectangle(X(i) - bw, a - 1, X(i) + bw, b + 1, fill=T["muted"] if v == p else (T["info"] if v > p else T["border"]), outline="")
        else:
            pts = [p for i, v in enumerate(vals) for p in (X(i), Y(v))]
            if n > 1:
                c.create_line(*pts, fill=T["info"], width=2)
            c.create_oval(X(n - 1) - 4, Y(vals[-1]) - 4, X(n - 1) + 4, Y(vals[-1]) + 4, fill=T["info"], outline=T["panel"], width=2)
            if n > 12:
                sma = [p for i in range(n) for p in (X(i), Y(sum(vals[max(0, i - 9):i + 1]) / min(10, i + 1)))]
                c.create_line(*sma, fill=T["muted"], width=1.4, dash=(2, 3))
        self._hits = [(X(i), s) for i, s in enumerate(sids)]
        for dr in self.drawings[key] + ([self._drag] if self._drag else []):
            flat = [p for a, b in dr["pts"] for p in (a * w, b * h)]
            if len(flat) >= 4:
                c.create_line(*flat, fill=T["draw"], width=2, capstyle="round")

        def tip(i: int, lines: List[str], color: str) -> None:
            x, y = X(i), Y(vals[i])
            c.create_line(x, y0, x, y1, fill=color, dash=(3, 3))
            c.create_oval(x - 4, y - 4, x + 4, y + 4, fill=color, outline=T["panel"], width=2)
            t = c.create_text(0, 0, text="\n".join(lines), fill=T["fg"], anchor="nw", font=self.th.f(9), justify="left")
            bx = c.bbox(t)
            tw, tth = bx[2] - bx[0] + px(16), bx[3] - bx[1] + px(12)
            tx, ty = (x + px(12) if x + px(12) + tw < x1 else x - px(12) - tw), max(y0, min(y1 - tth, y - tth / 2))
            r = c.create_rectangle(tx, ty, tx + tw, ty + tth, fill=T["panel2"], outline=color)
            c.moveto(t, tx + px(8), ty + px(6))
            c.tag_raise(t, r)
        if self.selected_sid in sids:
            i = sids.index(self.selected_sid)
            snap = self.snapshots.get(self.selected_sid or 0)
            tip(i, [f"{data[i][0]}   {fmt.format(vals[i])} {unit}"] + ([cfg_text(snap["cfg"])] if snap else []), T["pick"])
        if self._hover and self.draw_tool == "pointer" and x0 <= self._hover[0] <= x1 and y0 <= self._hover[1] <= y1:
            i = max(0, min(n - 1, round((self._hover[0] - x0) / max(1, x1 - x0) * (n - 1))))
            if sids[i] != self.selected_sid:
                tip(i, [f"{data[i][0]}   {fmt.format(vals[i])} {unit}"], T["muted"])

    # ================================================================== Ghi phien
    def _toggle_recording(self) -> None:
        (self._stop_recording if self.rec_active else self._start_recording)()

    def _start_recording(self) -> None:
        self.rec_path = os.path.join(LOG_DIR, f"session_{datetime.now():%Y%m%d_%H%M%S}.csv")
        try:
            self._rec_file = open(self.rec_path, "w", newline="", encoding="utf-8")
        except OSError as exc:
            self.notice("crit", f"Không tạo được file ghi phiên: {exc}. Kiểm tra dung lượng đĩa và quyền ghi thư mục logs.", "Thử lại", self._start_recording)
            return
        self._rec_writer = csv.writer(self._rec_file)
        self._rec_writer.writerow(["timestamp", "elapsed_s", "event", "sf", "bw_hz", "cr", "preamble", "tx_pwr_dbm", "pkt_type", "period_ms", "toa_ms", "sens_dbm", "link_budget_db", "duty_pct",
                                   "seq", "patient_status", "hr_bpm", "grade", "rssi_dbm", "snr_db", "link_margin_db", "pdr_pct", "delta_ms", "i_avg_ma", "tx_reset_cause"])
        self.rec_active, self._rec_t0, self._rec_rows = True, time.time(), 0
        self.rec_btn.configure(style="Danger.TButton", text="Dừng ghi 00:00")
        self._write_rec("START", None)
        self._log("INFO", f"Bắt đầu ghi phiên: {os.path.basename(self.rec_path)}")

    def _write_rec(self, event: str, p: Optional[Dict[str, Any]]) -> None:
        if not self._rec_writer:
            return
        c, m, p = self.applied, self._metrics(self.applied), p or {}
        g = (lambda k: "") if p.get("err") == "NO_LORA" else (lambda k: p.get(k, ""))
        row = [datetime.now().isoformat(timespec="milliseconds"), round(time.time() - self._rec_t0, 2), event, c["sf"], c["bw"], f"4/{c['cr']}", c["pre"], c["tx_pwr"],
                                   f"{PKT_BYTES[c['pkt']]}B", c["tx_per"], m["toa_ms"], m["sens_dbm"], m["link_budget_db"], m["duty_pct"], g("seq"), g("status"), g("hr"),
                                   "NO_LORA" if p.get("err") == "NO_LORA" else g("link_grade"), g("rssi"), g("snr"), g("link_margin_db"), g("pdr"), g("delta_ms"), g("i_ma"), g("rst")]
        try:
            self._rec_writer.writerow(row)
            self._rec_file.flush()
            self._rec_rows += 1
        except OSError as exc:
            self._close_rec()
            self.notice("crit", f"Đã dừng ghi phiên sau {self._rec_rows} dòng: {exc}. Kiểm tra dung lượng đĩa.", "Ghi phiên mới", self._start_recording)

    def _close_rec(self) -> None:
        self.rec_active = False
        try:
            self._rec_file.close()
        except OSError:
            pass
        self._rec_file = self._rec_writer = None
        self.rec_btn.configure(style="Small.TButton", text="Ghi phiên")

    def _stop_recording(self) -> None:
        if not self.rec_active:
            return
        self._write_rec("STOP", None)
        if not self.rec_active:  # dong STOP ghi khong duoc: da bao loi roi
            return
        self._close_rec()
        name = os.path.basename(self.rec_path)
        self._log("INFO", f"Dừng ghi phiên: {name}, {self._rec_rows} dòng")
        self.notice("ok", f"Đã lưu phiên ghi {name} ({age_text(time.time() - self._rec_t0)}, {self._rec_rows} dòng).", "Mở thư mục", self._open_log_dir)

    # ================================================================== Nhat ky / phu tro
    def _open_log_dir(self) -> None:
        try:
            os.startfile(LOG_DIR)  # type: ignore[attr-defined]
        except Exception:
            self.notice("info", f"Thư mục file CSV: {LOG_DIR}")

    def _reset_counters(self) -> None:
        if self._send("\nr"):
            self.foot_lbl.configure(text=f"{time.strftime('%H:%M:%S')}  Đã đặt lại bộ đếm gói trên trạm RX.")

    def _log(self, level: str, text: str) -> None:
        t = self.log_text
        at_end = t.yview()[1] > 0.999
        t.configure(state="normal")
        t.insert("end", f"[{time.strftime('%H:%M:%S')}] {text}\n", level)
        n = int(t.index("end-1c").split(".")[0])
        if n > 500:
            t.delete("1.0", f"{n - 450}.0")
        t.configure(state="disabled")
        if at_end:  # dang cuon len doc lai thi khong keo xuong
            t.see("end")

    def _on_log_line(self, level: str, msg: str) -> None:
        # Khi cong chinh cam thang vao TX: doc cau hinh va trang thai ADR tu log cua TX
        m = re.search(r"\[F412 TX\].* SF(\d+)/BW([\d.]+)k/CR4_(\d+)/\+(\d+)dBm/OCP(\d+)mA/Pre(\d+)/T=(\d+)ms/Pkt=(\S+)", msg)
        if m:
            sf, bw, cr, pwr, ocp, pre, per, pkt = m.groups()
            self._set_applied({"sf": int(sf), "bw": {62: 62500, 125: 125000, 250: 250000, 500: 500000}.get(int(float(bw)), 125000), "cr": int(cr), "pre": int(pre), "tx_pwr": int(pwr),
                               "tx_ocp": int(ocp), "pkt": 2 if "220" in pkt else (3 if "8B" in pkt else 1), "tx_per": int(per)})
        if "[ADR]" in msg:
            parts = [p.strip() for p in msg.split("[ADR]", 1)[1].split("|")]
            state = parts[0].split(" ")[0]
            if state in ADR_NAMES:
                self._set_adr(state, " · ".join(parts[1:]) + (" · quay lui" if "ROLLBACK" in parts[0] else ""))
        self._log(level, msg)

    def _on_status(self, ev: Dict[str, Any]) -> None:
        on = bool(ev.get("connected"))
        self.conn_btn.configure(text="Ngắt kết nối" if on else "Kết nối", style="TButton" if on else "Primary.TButton")
        self.port_cb.state(["disabled"] if on else ["!disabled"])
        if on:
            self._closing_port = False
            self.last_pkt_t, self.last_seq, self.no_lora, self.last = None, None, False, {}
            self.applied_known = self.flags_known = False
            self.worker.send_cmd("\nINFO\n")  # hoi RX dang chay cau hinh nao
            self.foot_lbl.configure(text=f"Đang ghi vào logs/{ev.get('csv', '')}")
        else:
            self.want_cfg = self.want_flags = None
            self.foot_lbl.configure(text="Đã ngắt kết nối trạm RX.")
            if not self._closing_port:
                self.notice("crit", "Mất cổng COM của trạm RX. Kiểm tra cáp USB.", "Kết nối lại", self._toggle_connection)
        self._refresh_flags()
        self._refresh_monitor()

    def _poll(self) -> None:
        try:
            while True:
                ev = self.event_q.get_nowait()
                self._event(ev)
        except queue.Empty:
            pass
        finally:  # mot loi le khong duoc lam UI dung cap nhat ma van hien trang thai cu
            self.root.after(60, self._poll)

    def _event(self, ev: Dict[str, Any]) -> None:
        kind = ev.get("type")
        if kind == "pkt":
            self._on_packet(ev["data"])
        elif kind == "ota":
            self._on_ota(ev["data"])
        elif kind == "log":
            self._on_log_line(ev.get("level", "INFO"), str(ev.get("msg", "")))
        elif kind == "status":
            self._on_status(ev)

    def _tick(self) -> None:
        self.root.after(1000, self._tick)  # dat truoc: loi ben duoi khong duoc lam dung dong ho
        self._refresh_monitor()
        if self.worker.connected and self.last_pkt_t is not None:
            self.used_mah += self._tx_ma_now() / 3600.0
        if (self.want_cfg or self.want_flags) and time.monotonic() - self.want_t > max(60.0, self.applied["tx_per"] / 1000.0 * 6):
            self._ota_failed("Quá lâu không có phản hồi từ TX")
        if self.rec_active:
            s = int(time.time() - self._rec_t0)
            self.rec_btn.configure(text=f"Dừng ghi {s // 60:02d}:{s % 60:02d}")
        if self.view == "ecg" and self.segments:
            self.chart_info.configure(text=f"Đoạn mới nhất cách đây {age_text(time.monotonic() - self.segments[-1]['t'])}")

    def _poll_pc_battery(self) -> None:
        i = get_pc_battery_status()
        if i["pct"] is not None and i["pct"] != self.pc_bat_pct:
            self.pc_bat_pct = int(i["pct"])
            self._push("pc_bat", self.pc_bat_pct, time.strftime("%H:%M:%S"))
        self.root.after(10000, self._poll_pc_battery)

    def _on_close(self) -> None:
        self._save_settings()
        if self.rec_active:
            self._stop_recording()
        self.worker.disconnect()
        self.root.destroy()


def main() -> None:
    for call in (lambda: ctypes.windll.shcore.SetProcessDpiAwareness(1), lambda: ctypes.windll.user32.SetProcessDPIAware()):
        try:
            call()
            break
        except Exception:
            continue
    def save_crash(text: str) -> None:
        try:
            with open(os.path.join(LOG_DIR, "ui_crash.log"), "a", encoding="utf-8") as f:
                f.write(f"[{datetime.now():%Y-%m-%d %H:%M:%S}]\n{text}\n")
        except OSError:
            pass
    try:
        root = tk.Tk()
        app = App(root)

        def on_error(*exc: Any) -> None:
            text = "".join(traceback.format_exception(*exc))
            save_crash(text)
            app._log("ERR", f"Lỗi nội bộ (đã ghi vào logs/ui_crash.log): {exc[1]}")
        root.report_callback_exception = on_error
        root.mainloop()
    except Exception:
        crash = traceback.format_exc()
        save_crash(crash)
        messagebox.showerror(f"{APP_NAME}: lỗi", crash[-1500:])
        raise


if __name__ == "__main__":
    main()
