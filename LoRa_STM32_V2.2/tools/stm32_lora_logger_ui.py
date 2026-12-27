#!/usr/bin/env python3
"""
stm32_lora_logger_ui.py - Trading-Terminal Style Local Desktop App
Giam sat, ve bieu do theo dong thoi gian, thiet ke RF tach rieng TX (F412) / RX (F103),
va ghi log CSV/RAW cho LoRa_STM32_Test_V1.
- Giao dien giong phong cach trading terminal (Image 1) + ho tro Dark / Light (Image 2).
- Cot trai: Danh sach thong so (bam vao tung cai de mo bieu do trung tam + sparkline xanh/do).
- Giua: Bieu do dong thoi gian + thanh cong cu ve truc tiep (Duong / Ngang / But ve / Xoa).
- Phai: 2 tab TX / RX (kieu Buy / Sell) de chinh & gui rieng tung mach hoac dong bo ca hai.
- Duoi: Khung keo ra/vao (PanedWindow) gom Lich su nhap thong so, Bang goi tin, Serial Log.
"""
from __future__ import annotations

import csv
import ctypes
import json
import math
import os
import queue
import threading
import time
import tkinter as tk
from collections import deque
from datetime import datetime
from tkinter import messagebox, ttk
from typing import Any, Dict, List, Optional, Tuple

from image_map_tab import ImageMapTab

try:
    import serial
    import serial.tools.list_ports
    HAS_SERIAL = True
except ImportError:
    serial = None  # type: ignore[assignment]
    HAS_SERIAL = False

LOG_DIR = os.path.join(os.path.dirname(os.path.dirname(os.path.abspath(__file__))), "logs")
os.makedirs(LOG_DIR, exist_ok=True)

ECG_CASE_NAMES = {
    0: "LIVE AD8232 (Binh thuong)",
    1: "LIVE AD8232 (Nhip nhanh)",
    2: "LIVE AD8232 (Nhip cham)",
    3: "LIVE AD8232 (Tuot dien cuc)",
}

THRESHOLDS: Dict[int, Dict[str, Any]] = {
    1: {
        "name": "Mode 1 MAX_RANGE (SF12 / 125 kHz / CR 4/8 / +20 dBm / Pre 12)",
        "rssi_sens": -137.0,
        "rssi_stable": -125.0,
        "snr_limit": -20.0,
        "snr_stable": -12.0,
        "pdr_stable": 95.0,
        "crc_max_pct": 2.0,
        "max_gap_ms": 10000,
    },
    2: {
        "name": "Mode 2 MAX_ECG (SF10 / 125 kHz / CR 4/8 / +20 dBm / Pre 12)",
        "rssi_sens": -132.0,
        "rssi_stable": -120.0,
        "snr_limit": -15.0,
        "snr_stable": -8.0,
        "pdr_stable": 95.0,
        "crc_max_pct": 2.0,
        "max_gap_ms": 9000,
    },
    3: {
        "name": "Mode 3 ULTRA_62K (SF12 / 62.5 kHz / CR 4/8 / +20 dBm / Pre 12)",
        "rssi_sens": -140.0,
        "rssi_stable": -128.0,
        "snr_limit": -20.0,
        "snr_stable": -12.0,
        "pdr_stable": 95.0,
        "crc_max_pct": 2.0,
        "max_gap_ms": 18000,
    },
}

SNR_LIMITS: Dict[int, float] = {7: -7.5, 8: -10.0, 9: -12.5, 10: -15.0, 11: -17.5, 12: -20.0}

PRESET_RF: Dict[int, Dict[str, Any]] = {
    1: {"sf": 10, "bw": 125000, "cr": 6, "pwr": 17, "ocp": 180, "pre": 12, "per": 4500, "pkt": 3},
    2: {"sf": 10, "bw": 125000, "cr": 8, "pwr": 20, "ocp": 240, "pre": 12, "per": 4000, "pkt": 2},
    3: {"sf": 12, "bw": 62500,  "cr": 8, "pwr": 20, "ocp": 240, "pre": 12, "per": 8500, "pkt": 1},
}

# Ma tran rang buoc: M1/M2/M3 chi hoat dong TOI DA trong vung cho phep cua tung Mode pin!
# M1 mac dinh Hybrid 8B Status (ALIVE/LEAD_OFF/NO_PULSE + tu chen 2 goi song 220B khi bat thuong!)
BATTERY_MATRIX: Dict[str, Dict[int, Dict[str, Any]]] = {
    "Khong gioi han (Raw)": {
        1: {"sf": 10, "bw": 125000, "cr": 6, "pwr": 17, "ocp": 180, "pre": 12, "per": 4500,  "pkt": 3},
        2: {"sf": 10, "bw": 125000, "cr": 8, "pwr": 20, "ocp": 240, "pre": 12, "per": 4000,  "pkt": 2},
        3: {"sf": 12, "bw": 62500,  "cr": 8, "pwr": 20, "ocp": 240, "pre": 12, "per": 8500,  "pkt": 1},
    },
    "NORMAL (>30%)": {
        1: {"sf": 10, "bw": 125000, "cr": 6, "pwr": 14, "ocp": 140, "pre": 10, "per": 6000,  "pkt": 3},
        2: {"sf": 9,  "bw": 125000, "cr": 6, "pwr": 17, "ocp": 180, "pre": 10, "per": 6000,  "pkt": 2},
        3: {"sf": 12, "bw": 125000, "cr": 8, "pwr": 20, "ocp": 240, "pre": 12, "per": 10000, "pkt": 1},
    },
    "ALERT (ECG / SOS)": {
        1: {"sf": 10, "bw": 125000, "cr": 7, "pwr": 20, "ocp": 240, "pre": 12, "per": 4500,  "pkt": 3},
        2: {"sf": 10, "bw": 125000, "cr": 8, "pwr": 20, "ocp": 240, "pre": 12, "per": 4000,  "pkt": 2},
        3: {"sf": 12, "bw": 62500,  "cr": 8, "pwr": 20, "ocp": 240, "pre": 12, "per": 8500,  "pkt": 1},
    },
    "POWER_SAVE (15-30%)": {
        1: {"sf": 10, "bw": 125000, "cr": 6, "pwr": 14, "ocp": 140, "pre": 10, "per": 18000, "pkt": 3},
        2: {"sf": 8,  "bw": 250000, "cr": 5, "pwr": 14, "ocp": 140, "pre": 8,  "per": 18000, "pkt": 2},
        3: {"sf": 11, "bw": 125000, "cr": 7, "pwr": 17, "ocp": 180, "pre": 12, "per": 24000, "pkt": 1},
    },
    "CRITICAL (<15%)": {
        1: {"sf": 10, "bw": 125000, "cr": 5, "pwr": 10, "ocp": 100, "pre": 10, "per": 25000, "pkt": 3},
        2: {"sf": 8,  "bw": 250000, "cr": 5, "pwr": 10, "ocp": 100, "pre": 8,  "per": 25000, "pkt": 2},
        3: {"sf": 12, "bw": 125000, "cr": 6, "pwr": 14, "ocp": 140, "pre": 12, "per": 30000, "pkt": 1},
    },
}
BATTERY_MODES = BATTERY_MATRIX

# Font hien dai, net min va sac net tren Windows (tu dong fallback ve Segoe UI neu may cu)
FONT_UI = "Segoe UI Variable Text"
FONT_DISP = "Segoe UI Variable Display"
FONT_SEMI = "Segoe UI Semibold"
FONT_MONO = "Consolas"

# 2 bang mau: Dark (giong anh 1) & Light (nen trang chu den giong anh 2)
THEMES: Dict[str, Dict[str, str]] = {
    "dark": {
        "bg": "#0b0e14",
        "panel": "#12161f",
        "panel2": "#181d29",
        "canvas": "#0d1118",
        "grid": "#1b2232",
        "border": "#232a3b",
        "fg": "#eef2f7",
        "muted": "#9aa4b2",
        "up": "#00c087",
        "down": "#f6465d",
        "warn": "#f59e0b",
        "info": "#38bdf8",
        "accent": "#7c3aed",
        "btn_bg": "#1e2433",
        "btn_fg": "#e2e8f0",
        "sel_bg": "#1f293d",
        "tab_tx": "#ea580c",
        "tab_rx": "#2563eb",
        "btn_both": "#eab308",
        "btn_both_fg": "#0f172a",
        "entry_bg": "#0d1118",
        "entry_fg": "#f1f5f9",
        "draw": "#fbbf24",
    },
    "light": {
        "bg": "#f1f5f9",
        "panel": "#ffffff",
        "panel2": "#e2e8f0",
        "canvas": "#ffffff",
        "grid": "#e2e8f0",
        "border": "#cbd5e1",
        "fg": "#0f172a",
        "muted": "#475569",
        "up": "#15803d",
        "down": "#b91c1c",
        "warn": "#b45309",
        "info": "#0369a1",
        "accent": "#6d28d9",
        "btn_bg": "#e2e8f0",
        "btn_fg": "#0f172a",
        "sel_bg": "#dbeafe",
        "tab_tx": "#ea580c",
        "tab_rx": "#2563eb",
        "btn_both": "#facc15",
        "btn_both_fg": "#0f172a",
        "entry_bg": "#ffffff",
        "entry_fg": "#0f172a",
        "draw": "#d97706",
    },
}

# Danh sach thong so ben cot trai (bam vao se mo bieu do trung tam)
# (key, title, unit, higher_is_better, default_fmt)
METRIC_SPECS: List[Tuple[str, str, str, bool, str]] = [
    ("rssi",     "RSSI",        "dBm", True,  "{:.1f}"),
    ("snr",      "SNR",         "dB",  True,  "{:.1f}"),
    ("pdr",      "PDR",         "%",   True,  "{:.1f}"),
    ("delta_ms", "DELTA",       "ms",  False, "{:.0f}"),
    ("toa_ms",   "ToA",         "ms",  False, "{:.1f}"),
    ("sens_dbm", "S_RX",        "dBm", False, "{:.1f}"),
    ("lb_db",    "LINK BUDGET", "dB",  True,  "{:.1f}"),
    ("lm_db",    "LINK MARGIN", "dB",  True,  "{:+.1f}"),
    ("duty_pct", "DUTY CYCLE",  "%",   False, "{:.1f}"),
    ("i_ma",     "I_AVG",       "mA",  False, "{:.1f}"),
    ("pc_bat",   "PIN PC",      "%",   True,  "{:.0f}"),
    ("rem_h",    "PIN LEGION5", "gio", True,  "{:.0f}"),
    ("m1_status","M1 STATUS",   "8B STS",True,  "{:.0f}"),
    ("ecg_wave", "ECG WAVE",    "mV",  True,  "{:.0f}"),
]
METRIC_MAP = {k: (k, t, u, hib, fmt) for (k, t, u, hib, fmt) in METRIC_SPECS}


class _SYSTEM_POWER_STATUS(ctypes.Structure):
    _fields_ = [
        ("ACLineStatus", ctypes.c_ubyte),
        ("BatteryFlag", ctypes.c_ubyte),
        ("BatteryLifePercent", ctypes.c_ubyte),
        ("SystemStatusFlag", ctypes.c_ubyte),
        ("BatteryLifeTime", ctypes.c_ulong),
        ("BatteryFullLifeTime", ctypes.c_ulong),
    ]


def get_pc_battery_status() -> Dict[str, Any]:
    try:
        st = _SYSTEM_POWER_STATUS()
        if ctypes.windll.kernel32.GetSystemPowerStatus(ctypes.byref(st)):
            pct = int(st.BatteryLifePercent)
            has_bat = (st.BatteryFlag != 128) and (pct <= 100)
            charging = (st.ACLineStatus == 1)
            life_sec = int(st.BatteryLifeTime) if st.BatteryLifeTime != 0xFFFFFFFF else -1
            return {"has_battery": has_bat, "pct": pct if has_bat else None, "charging": charging, "life_sec": life_sec}
    except Exception:
        pass
    return {"has_battery": False, "pct": None, "charging": False, "life_sec": -1}


def calc_lora_metrics(
    sf: int,
    bw_hz: int,
    cr_denom: int,
    pkt_bytes: int,
    tx_pwr: int = 20,
    preamble: int = 12,
    period_ms: int = 4500,
    ack_bytes: int = 8,
) -> Dict[str, Any]:
    cr = max(1, min(4, cr_denom - 4))
    t_sym = (2 ** sf / float(bw_hz)) * 1000.0
    de = 1 if t_sym > 16.0 else 0
    t_pre = (preamble + 4.25) * t_sym
    den = 4.0 * (sf - 2 * de)
    n_pl = 8 + max(math.ceil((8 * pkt_bytes - 4 * sf + 28 + 16) / den) * (cr + 4), 0)
    n_ak = 8 + max(math.ceil((8 * ack_bytes - 4 * sf + 28 + 16) / den) * (cr + 4), 0)
    toa = t_pre + n_pl * t_sym
    toa_ack = t_pre + n_ak * t_sym
    min_per = int(math.ceil((toa + toa_ack + 300.0) / 100.0) * 100)
    rb = sf * (bw_hz / float(2 ** sf)) * (4.0 / float(cr_denom))
    thr_net = (pkt_bytes * 8.0) / (max(1, period_ms) / 1000.0)
    snr_lim = SNR_LIMITS.get(sf, -15.0)
    sens = round(-174.0 + 10.0 * math.log10(bw_hz) + 6.0 + snr_lim, 1)
    lb = round(tx_pwr - sens, 1)
    duty = min(100.0, (toa / max(1.0, float(period_ms))) * 100.0)
    i_tx = 120.0 if tx_pwr >= 18 else (90.0 if tx_pwr >= 14 else (55.0 if tx_pwr >= 10 else 35.0))
    rx_ms = min(float(period_ms), toa_ack + 25.0)
    stby_ms = max(0.0, float(period_ms) - toa - rx_ms)
    i_lora = (toa * i_tx + rx_ms * 11.0 + stby_ms * 1.6) / max(1.0, float(period_ms))
    i_tot = 35.0 + 1.5 + 2.5 + i_lora
    p_bat = (i_tot * 5.0) / 0.85
    rem_h = 80000.0 / p_bat if p_bat > 0.1 else 0.0
    return {
        "t_sym_ms": round(t_sym, 2),
        "ldo": de,
        "toa_ms": round(toa, 1),
        "toa_ack_ms": round(toa_ack, 1),
        "min_period_ms": min_per,
        "period_ok": period_ms >= min_per,
        "rb_bps": round(rb, 1),
        "thr_net_bps": round(thr_net, 1),
        "sens_dbm": sens,
        "snr_limit": snr_lim,
        "link_budget_db": lb,
        "duty_pct": round(duty, 1),
        "i_tot_ma": round(i_tot, 1),
        "p_bat_mw": round(p_bat, 1),
        "rem_h_80wh": round(rem_h, 1),
    }


def evaluate_link(
    mode: int,
    ok: bool,
    rssi: float,
    snr: float,
    pdr: float,
    crc_err_pct: float,
    delta_ms: int,
    th_override: Optional[Dict[str, Any]] = None,
) -> Dict[str, Any]:
    th = th_override if th_override is not None else THRESHOLDS.get(mode, THRESHOLDS[1])
    margin = round(rssi - th["rssi_sens"], 1)
    rssi_ok = rssi >= th["rssi_stable"]
    snr_ok = snr >= th["snr_stable"]
    pdr_ok = pdr >= th["pdr_stable"]
    crc_ok = crc_err_pct <= th["crc_max_pct"]
    gap_ok = (delta_ms == 0) or (delta_ms <= th["max_gap_ms"])
    if ok and rssi_ok and snr_ok and pdr_ok and crc_ok and gap_ok:
        grade = "ON_DINH"
    elif ok and pdr >= 90.0 and margin >= 5.0 and snr > th["snr_limit"]:
        grade = "CANH_BAO"
    else:
        grade = "KHONG_ON_DINH"
    return {
        "link_margin_db": margin,
        "rssi_ok": rssi_ok,
        "snr_ok": snr_ok,
        "pdr_ok": pdr_ok,
        "crc_ok": crc_ok,
        "gap_ok": gap_ok,
        "link_grade": grade,
        "th": th,
    }


class SerialLoggerWorker:
    def __init__(self, event_queue: "queue.Queue[Dict[str, Any]]") -> None:
        self.q = event_queue
        self.connected = False
        self.port_name = ""
        self.ser: Any = None
        self._stop = threading.Event()
        self._thread: Optional[threading.Thread] = None
        self.csv_path = ""
        self._csv_file = None
        self._csv_writer = None
        self._raw_file = None
        self._last_pkt_ts = 0.0
        self.custom_th: Optional[Dict[str, Any]] = None

    def _emit_log(self, level: str, msg: str) -> None:
        self.q.put({"type": "log", "ts": time.strftime("%H:%M:%S"), "level": level, "msg": msg})

    def _open_log_files(self) -> None:
        stamp = datetime.now().strftime("%Y%m%d_%H%M%S")
        self.csv_path = os.path.join(LOG_DIR, f"lora_channel_{stamp}.csv")
        raw_path = os.path.join(LOG_DIR, f"lora_raw_{stamp}.log")
        self._csv_file = open(self.csv_path, "w", newline="", encoding="utf-8")
        self._csv_writer = csv.writer(self._csv_file)
        self._csv_writer.writerow([
            "timestamp", "delta_ms", "seq", "mode", "ecg_case", "len_bytes",
            "ok", "err", "rssi_dbm", "snr_db", "link_margin_db", "pdr_pct",
            "crc_err_pct", "link_grade",
            "total", "valid", "lost", "crc_err",
            "hr_bpm", "rr_ms", "rmssd_ms", "sdnn_ms",
            "i_ma", "p_mw", "rem_h", "bat_wh", "pc_bat_pct",
        ])
        self._csv_file.flush()
        self._raw_file = open(raw_path, "w", encoding="utf-8")
        self._emit_log("INFO", f"Dang ghi CSV: {os.path.basename(self.csv_path)}")

    def _close_log_files(self) -> None:
        for f in (self._csv_file, self._raw_file):
            if f:
                try:
                    f.flush()
                    f.close()
                except Exception:
                    pass
        self._csv_file = None
        self._csv_writer = None
        self._raw_file = None

    def connect(self, port: str, baud: int = 115200) -> Tuple[bool, str]:
        self.disconnect()
        if not HAS_SERIAL or serial is None:
            msg = "Chua cai pyserial - app van chay o che do khong COM."
            self._emit_log("ERR", msg)
            return False, msg
        try:
            self.ser = serial.Serial(port, baud, timeout=0.25, write_timeout=0.5)
            try:
                # Tao canh len DTR sach (False -> True) de STM32 USB-CDC tu dong xoa dem & bao RX_CFG ngay
                self.ser.dtr = False
                self.ser.rts = False
                time.sleep(0.06)
                self.ser.dtr = True
                self.ser.rts = True
                self.ser.reset_input_buffer()
                self.ser.reset_output_buffer()
            except Exception:
                pass
        except Exception as exc:
            self._emit_log("ERR", f"Khong mo duoc {port}: {exc}")
            return False, str(exc)

        self._open_log_files()
        self.connected = True
        self.port_name = port
        self._last_pkt_ts = 0.0
        self._rx_lines_since_connect = 0
        self._stop.clear()
        self._thread = threading.Thread(target=self._serial_loop, daemon=True)
        self._thread.start()
        self._emit_log("INFO", f"Da ket noi {port} @ {baud} baud")
        self.q.put({"type": "status", "connected": True, "port": port, "csv": os.path.basename(self.csv_path)})
        return True, os.path.basename(self.csv_path)

    def disconnect(self) -> None:
        self._stop.set()
        if self._thread and self._thread.is_alive():
            self._thread.join(timeout=1.0)
        if self.ser:
            try:
                self.ser.close()
            except Exception:
                pass
            self.ser = None
        self._close_log_files()
        self.connected = False
        self.port_name = ""
        self.q.put({"type": "status", "connected": False, "port": "", "csv": ""})

    def send_cmd(self, cmd: str) -> Tuple[bool, str]:
        if not self.ser or not self.connected:
            return False, "Chua ket noi cong COM"
        try:
            self.ser.write(cmd.encode("ascii"))
            self._emit_log("INFO", f"Gui lenh: {cmd.strip()}")
            return True, ""
        except Exception as exc:
            return False, str(exc)

    def pulse_dtr_wake(self) -> None:
        if not self.ser or not self.connected:
            return
        try:
            self.ser.dtr = False
            time.sleep(0.08)
            self.ser.dtr = True
            self.ser.rts = True
            self.ser.reset_input_buffer()
            self.ser.write(b"\nINFO\n")
            self._emit_log("INFO", "↻ Auto-Wake USB-CDC: da kich lai DTR & gui INFO xuong RX")
        except Exception:
            pass

    def _serial_loop(self) -> None:
        while not self._stop.is_set() and self.ser:
            try:
                raw = self.ser.readline()
                if not raw:
                    continue
                line = raw.decode("utf-8", errors="replace").strip()
                if not line:
                    continue
                self._rx_lines_since_connect = getattr(self, "_rx_lines_since_connect", 0) + 1
                if self._raw_file:
                    self._raw_file.write(f"[{datetime.now().strftime('%H:%M:%S.%f')[:-3]}] {line}\n")
                    self._raw_file.flush()

                if line.startswith("@LORA "):
                    try:
                        obj = json.loads(line[6:])
                        now_ts = time.time()
                        delta_ms = int((now_ts - self._last_pkt_ts) * 1000) if self._last_pkt_ts > 0 else 0
                        self._last_pkt_ts = now_ts
                        valid = int(obj.get("valid", 0))
                        lost = int(obj.get("lost", 0))
                        total = int(obj.get("total", 0))
                        rf_err = int(obj.get("rf_err", 0))
                        expected = valid + lost
                        pdr = round(100.0 * valid / expected, 2) if expected > 0 else 0.0
                        crc_err_pct = round(100.0 * rf_err / total, 2) if total > 0 else 0.0
                        mode_i = int(obj.get("mode", 1))
                        case_i = int(obj.get("case", 0))
                        case_name = ECG_CASE_NAMES.get(case_i, f"CASE_{case_i}")
                        rssi_f = float(obj.get("rssi", -130.0))
                        snr_f = float(obj.get("snr", -20.0))
                        ev = evaluate_link(mode_i, bool(obj.get("ok", False)), rssi_f, snr_f, pdr, crc_err_pct, delta_ms, self.custom_th)

                        obj["ts"] = datetime.now().strftime("%H:%M:%S.%f")[:-3]
                        obj["delta_ms"] = delta_ms
                        obj["pdr"] = pdr
                        obj["crc_err_pct"] = crc_err_pct
                        obj["ecg_case"] = case_name
                        obj["link_margin_db"] = ev["link_margin_db"]
                        obj["link_grade"] = ev["link_grade"]
                        obj["checks"] = {"rssi": ev["rssi_ok"], "snr": ev["snr_ok"], "pdr": ev["pdr_ok"], "crc": ev["crc_ok"], "gap": ev["gap_ok"]}
                        obj["th"] = ev["th"]

                        if self._csv_writer and self._csv_file:
                            self._csv_writer.writerow([
                                datetime.now().isoformat(timespec="milliseconds"),
                                delta_ms, obj.get("seq", ""), mode_i,
                                "NO_LORA" if obj.get("err") == "NO_LORA" else case_name,
                                obj.get("len", ""), obj.get("ok", False), obj.get("err", ""),
                                rssi_f, snr_f, ev["link_margin_db"], pdr, crc_err_pct,
                                "NO_LORA" if obj.get("err") == "NO_LORA" else ev["link_grade"],
                                total, valid, lost, rf_err,
                                obj.get("hr", ""), obj.get("rr", ""), obj.get("rmssd", ""), obj.get("sdnn", ""),
                                obj.get("i_ma", ""), obj.get("p_mw", ""), obj.get("rem_h", ""), obj.get("bat_wh", ""),
                                get_pc_battery_status().get("pct", ""),
                            ])
                            self._csv_file.flush()
                        self.q.put({"type": "pkt", "data": obj})
                    except json.JSONDecodeError:
                        pass
                elif line.startswith("@OTA "):
                    try:
                        ota = json.loads(line[5:])
                        self.q.put({"type": "ota", "data": ota})
                    except json.JSONDecodeError:
                        pass
                elif line.startswith("#"):
                    lvl = "ERR" if ("LOI" in line or "ERR" in line) else "INFO"
                    self._emit_log(lvl, line)
            except Exception as exc:
                self._emit_log("ERR", f"Mat ket noi Serial: {exc}")
                break

        self._close_log_files()
        self.connected = False
        self.q.put({"type": "status", "connected": False, "port": "", "csv": ""})


class LoraLoggerDesktopApp:
    def __init__(self, root: tk.Tk) -> None:
        self.root = root
        self.root.title("STM32 LoRa Terminal — LowPower V2.2 + OTA (Backend V2.1/V2.2 • UI V2)")
        sw = self.root.winfo_screenwidth()
        sh = self.root.winfo_screenheight()
        win_w = min(1440, max(1060, sw - 40))
        win_h = min(860, max(660, sh - 70))
        self.root.geometry(f"{win_w}x{win_h}+20+16")
        self.root.minsize(1020, 620)
        self.root.deiconify()
        self.root.lift()
        self.root.attributes("-topmost", True)
        self.root.after(400, lambda: self.root.attributes("-topmost", False))

        self.theme_name = "dark"
        self.T = THEMES[self.theme_name]
        self.event_q: "queue.Queue[Dict[str, Any]]" = queue.Queue()
        self.worker = SerialLoggerWorker(self.event_q)

        self.port_devices: List[str] = []
        self.pc_bat_pct: Optional[int] = None
        self.last_grade = "CHO DU LIEU"
        self.last_pkt_info = "0 / 0 / 0"
        self.last_wave: List[float] = []
        self.ecg_ring: deque = deque(maxlen=128)
        self.ecg_pending: deque = deque()
        self._ecg_anim_id: Optional[str] = None
        self._ecg_pkt_dt: float = 2.0
        self._ecg_last_pkt_t: float = 0.0
        self._ecg_accum: float = 0.0
        self._ecg_y_min: float = -200.0
        self._ecg_y_max: float = 200.0
        self._ecg_y_init: bool = False
        self._last_hover_draw = 0.0
        self.last_wave_case = "LIVE AD8232"
        self.last_wave_hr = 0.0
        self.last_wave_seq = 0
        self.last_wave_ts = "--"
        # Trang thai goi M1 8-byte (Stm32StatusPkt: ALIVE / LEAD_OFF / NO_PULSE)
        self.m1_status = "CHO M1"
        self.m1_tx_bat: Optional[int] = None
        self.m1_seq: Optional[int] = None
        self.m1_rssi: Optional[float] = None
        self.m1_snr: Optional[float] = None
        self.m1_last_ts = "--"
        self.m1_history: deque = deque(maxlen=60)
        self.packet_history: deque = deque(maxlen=5000)
        self.active_view = "terminal"
        self.last_rf_metrics: Dict[str, Any] = {}
        self.active_side = "TX"          # "TX" or "RX" tab in right panel (like Buy / Sell)
        self.active_metric = "rssi"      # metric currently shown on center chart
        self.chart_style = "bar"         # "bar" (trading candle/delta bars) or "line"
        self.draw_tool = "pointer"       # "pointer" | "line" | "hline" | "pen"
        self.bottom_collapsed = False
        # Session Recorder (Start / Stop quay thong so)
        self.rec_active = False
        self.rec_start_ts = 0.0
        self.rec_path = ""
        self._rec_file = None
        self._rec_writer = None
        self.rec_rows = 0
        self._rec_rssi_vals: List[float] = []
        self._rec_pdr_vals: List[float] = []
        self._rec_timer_id: Optional[str] = None

        # History series for every metric: deque of (timestamp_str, float_value)
        self.series: Dict[str, deque] = {k: deque(maxlen=500) for (k, *_rest) in METRIC_SPECS}
        # Dong bo moc thoi gian (sample_id) giua tat ca thong so + snapshot cau hinh RF
        self.point_sids: Dict[str, deque] = {k: deque(maxlen=500) for (k, *_rest) in METRIC_SPECS}
        self.sample_snapshots: Dict[int, Dict[str, Any]] = {}
        self._next_sid = 1
        self._cur_sid = 0
        self.selected_sid: Optional[int] = None
        self._last_bar_hits: List[Tuple[float, float, int]] = []
        self._down_xy: Optional[Tuple[int, int]] = None
        # Trang thai zoom/pan rieng cho tung thong so: count = so mau hien thi, offset = lui ve qua khu
        self.view_state: Dict[str, Dict[str, int]] = {k: {"count": 48, "offset": 0} for (k, *_rest) in METRIC_SPECS}
        self._pan_start: Optional[Tuple[int, int]] = None
        # User drawings on center chart (stored in normalized coords 0..1 so resizing preserves them!)
        # Item: {"tool": "line"|"hline"|"pen", "pts": [(nx, ny), ...]}
        self.drawings: Dict[str, List[Dict[str, Any]]] = {k: [] for (k, *_rest) in METRIC_SPECS}
        self._drag_drawing: Optional[Dict[str, Any]] = None
        self._hover_xy: Optional[Tuple[int, int]] = None
        self._metric_widgets: Dict[str, Dict[str, Any]] = {}
        self._tool_btns: Dict[str, tk.Button] = {}
        self._themed_frames: List[Tuple[tk.Widget, str]] = []
        self._themed_labels: List[Tuple[tk.Widget, str, str]] = []
        self._themed_buttons: List[Tuple[tk.Button, str]] = []
        self._themed_entries: List[tk.Entry] = []
        self._bat_lock_combos: List[ttk.Combobox] = []
        self._bat_lock_widgets: List[tk.Widget] = []
        self._rf_field_lbls: Dict[str, tk.Label] = {}
        self._rf_field_rows: Dict[str, tk.Frame] = {}
        self._rf_field_stars: Dict[str, tk.Label] = {}
        self._rf_field_inputs: Dict[str, tk.Widget] = {}
        self._blink_after_id: Optional[str] = None
        self._blink_keys: List[str] = []
        self._blink_ticks = 0
        self._last_hist_item: Optional[str] = None

        # RF config variables (shared + TX + RX)
        self.rf_sf_var  = tk.StringVar(value="12")
        self.rf_bw_var  = tk.StringVar(value="125 kHz")
        self.rf_cr_var  = tk.StringVar(value="4/8")
        self.rf_pre_var = tk.StringVar(value="12")
        self.tx_pwr_var = tk.StringVar(value="20")
        self.tx_ocp_var = tk.StringVar(value="240")
        self.tx_pkt_var = tk.StringVar(value="32B Vitals")
        self.tx_per_var = tk.StringVar(value="4500")
        self.tx_bat_mah_var = tk.StringVar(value="900")
        self._tx_bat_cap_ref = 900.0
        self._tx_rem_mah = 900.0 * 0.85  # 85% dung luong kha dung thuc te cua Li-Po
        self.tx_bat_mode_var = tk.StringVar(value="NORMAL (>30%)")
        self.tx_auto_bat_on = False
        self.tx_ecg_alert_on = False
        self.tx_adr_on = False
        self.tx_adr_hw_confirmed: Optional[bool] = None  # Trang thai ADR THAT bao ve tu chip TX (adr_on)
        self._last_adr_resync_t: float = 0.0
        self._adr_ewma_rssi: Optional[float] = None
        self._adr_ewma_snr: Optional[float] = None
        self._adr_win: deque = deque(maxlen=10)
        self._adr_last_lost_total: int = 0
        self.tx_stop_on = False
        self.tx_auto_lo_on = True  # Khop mac dinh firmware TX V2.1/V2.2 (autoLeadOff = true)
        self._last_rx_seq: Optional[int] = None
        self.m1_last_rst: str = "--"
        self._user_disconnected: bool = False
        self._last_connected_port: str = ""
        self._auto_reconn_left: int = 0
        self.adr_state_str = "S2_ADAPTIVE"
        self.adr_metrics_str = "EWMA: -- dBm / -- dB  •  PDR10: --%  •  E_ok: -- mAs/pkt"
        self.adr_last_trans = "Chuyen gan nhat: chua co"
        self._last_adr_hist_state = ""
        self.active_preset = 1
        self._preset_btns: Dict[int, tk.Button] = {}
        self.rx_pwr_var = tk.StringVar(value="20")
        self.rx_ocp_var = tk.StringVar(value="240")
        self.rx_to_var  = tk.StringVar(value="10500")
        self.port_var   = tk.StringVar()
        self.port2_var  = tk.StringVar(value="Khong dung")

        self._build_ui()
        self._apply_theme()
        self.refresh_ports()
        self._update_rf_preview(commit=True)
        self._update_pc_battery()
        self.root.after(1000, self._tick_tx_battery_countdown)

        self.root.protocol("WM_DELETE_WINDOW", self._on_close)
        self.root.after(60, self._poll_queue)
        self.root.after(700, lambda: self._on_connect(auto=True))

    # ------------------------------------------------------------------ Helpers
    def _reg_frame(self, w: tk.Widget, role: str = "panel") -> tk.Widget:
        self._themed_frames.append((w, role))
        return w

    def _reg_lbl(self, w: tk.Label, fg_role: str = "fg", bg_role: str = "panel") -> tk.Label:
        self._themed_labels.append((w, fg_role, bg_role))
        return w

    def _mk_btn(self, parent: tk.Widget, text: str, cmd, kind: str = "default", **kw) -> tk.Button:
        b = tk.Button(parent, text=text, command=cmd, relief="flat", cursor="hand2",
                      padx=kw.pop("padx", 10), pady=kw.pop("pady", 5),
                      font=kw.pop("font", (FONT_SEMI, 9)), **kw)
        self._themed_buttons.append((b, kind))
        return b

    def _mk_combo(self, parent: tk.Widget, var: tk.StringVar, vals: List[str], w: int = 8, cb=None) -> ttk.Combobox:
        c = ttk.Combobox(parent, textvariable=var, values=vals, width=w, state="readonly")
        if cb:
            c.bind("<<ComboboxSelected>>", lambda _e: cb())
        return c

    # ------------------------------------------------------------------ Build UI
    def _build_ui(self) -> None:
        # ==================== 1. TOP BAR ====================
        top = self._reg_frame(tk.Frame(self.root, padx=10, pady=6, highlightthickness=1), "panel")
        top.pack(fill="x")

        self._reg_lbl(tk.Label(top, text="LoRaECG", font=("Segoe UI", 12, "bold")), "up", "panel").pack(side="left", padx=(2, 8))
        self._reg_lbl(tk.Label(top, text="TERMINAL", font=("Segoe UI", 8, "bold")), "muted", "panel").pack(side="left", padx=(0, 12))

        self.port_cb = self._mk_combo(top, self.port_var, [], 22)
        self.port_cb.pack(side="left", padx=2)
        self._reg_lbl(tk.Label(top, text="TX/Phu:", font=("Segoe UI", 8, "bold")), "muted", "panel").pack(side="left", padx=(6, 2))
        self.port2_cb = self._mk_combo(top, self.port2_var, ["Khong dung"], 14)
        self.port2_cb.pack(side="left", padx=2)

        self._mk_btn(top, "Quet", self.refresh_ports).pack(side="left", padx=2)
        self._mk_btn(top, "Ket noi", self._on_connect, kind="info").pack(side="left", padx=2)
        self._mk_btn(top, "Ngat", self._on_disconnect, kind="down").pack(side="left", padx=2)
        self._mk_btn(top, "↻ Retry", self._on_retry_link, kind="both").pack(side="left", padx=2)

        b_m1 = tk.Button(top, text="M1 MAX", command=lambda: self._select_preset(1),
                         relief="flat", cursor="hand2", padx=10, pady=5, font=(FONT_SEMI, 9))
        b_m1.pack(side="left", padx=(8, 2))
        b_m2 = tk.Button(top, text="M2 ECG", command=lambda: self._select_preset(2),
                         relief="flat", cursor="hand2", padx=10, pady=5, font=(FONT_SEMI, 9))
        b_m2.pack(side="left", padx=2)
        b_m3 = tk.Button(top, text="M3 ULTRA", command=lambda: self._select_preset(3),
                         relief="flat", cursor="hand2", padx=10, pady=5, font=(FONT_SEMI, 9))
        b_m3.pack(side="left", fill="x", expand=False, padx=2)
        self._preset_btns = {1: b_m1, 2: b_m2, 3: b_m3}

        self.map_btn = tk.Button(top, text="🗺 Ban do", command=self._toggle_map_tab,
                                 relief="flat", cursor="hand2", padx=11, pady=5, font=(FONT_SEMI, 9))
        self.map_btn.pack(side="left", padx=(10, 2))

        self.theme_btn = self._mk_btn(top, "Sang", self._toggle_theme)
        self.theme_btn.pack(side="right", padx=2)
        self._mk_btn(top, "Logs", self._open_log_dir).pack(side="right", padx=2)
        self.rec_btn = self._mk_btn(top, "● REC Start", self._toggle_recording, kind="down")
        self.rec_btn.pack(side="right", padx=(6, 4))
        self.status_lbl = self._reg_lbl(tk.Label(top, text="Khong COM (UI san sang)", font=(FONT_SEMI, 8)), "warn", "panel")
        self.status_lbl.pack(side="right", padx=8)

        # ==================== 2. MAIN HORIZONTAL SPLIT ====================
        body = self._reg_frame(tk.Frame(self.root), "bg")
        self.body_frame = body
        body.pack(fill="both", expand=True)

        # ---------- LEFT WATCHLIST (Clickable KPI Metrics) ----------
        left = self._reg_frame(tk.Frame(body, width=228, highlightthickness=1), "panel")
        left.pack(side="left", fill="y")
        left.pack_propagate(False)

        lh = self._reg_frame(tk.Frame(left, padx=8, pady=6), "panel")
        lh.pack(fill="x")
        self._reg_lbl(tk.Label(lh, text="THONG SO KENH", font=("Segoe UI", 9, "bold")), "fg", "panel").pack(side="left")
        self._reg_lbl(tk.Label(lh, text="CLICK DE XEM", font=("Segoe UI", 7, "bold")), "muted", "panel").pack(side="right")

        list_wrap = self._reg_frame(tk.Frame(left), "panel")
        list_wrap.pack(fill="both", expand=True)
        for (key, title, unit, hib, fmt) in METRIC_SPECS:
            row = tk.Frame(list_wrap, padx=6, pady=4, cursor="hand2", highlightthickness=1)
            row.pack(fill="x", padx=4, pady=1)

            left_col = tk.Frame(row, cursor="hand2")
            left_col.pack(side="left", fill="x", expand=True)
            t_lbl = tk.Label(left_col, text=title, font=(FONT_SEMI, 9), anchor="w", cursor="hand2")
            t_lbl.pack(fill="x")
            u_lbl = tk.Label(left_col, text=unit, font=(FONT_UI, 8), anchor="w", cursor="hand2")
            u_lbl.pack(fill="x")

            spark = tk.Canvas(row, width=54, height=24, highlightthickness=0, cursor="hand2")
            spark.pack(side="left", padx=4)

            val_col = tk.Frame(row, cursor="hand2", width=66)
            val_col.pack(side="right")
            val_col.pack_propagate(False)
            v_lbl = tk.Label(val_col, text="--", font=(FONT_SEMI, 9), anchor="e", cursor="hand2")
            v_lbl.pack(fill="x")
            d_lbl = tk.Label(val_col, text="--", font=(FONT_UI, 8), anchor="e", cursor="hand2")
            d_lbl.pack(fill="x")

            for w in (row, left_col, t_lbl, u_lbl, spark, val_col, v_lbl, d_lbl):
                w.bind("<Button-1>", lambda _e, k=key: self._select_metric(k))

            self._metric_widgets[key] = {
                "row": row, "left": left_col, "val_col": val_col,
                "t": t_lbl, "u": u_lbl, "v": v_lbl, "d": d_lbl, "spark": spark,
            }

        # ---------- RIGHT ORDER PANEL (TX / RX like Buy / Sell) ----------
        right = self._reg_frame(tk.Frame(body, width=292, highlightthickness=1), "panel")
        right.pack(side="right", fill="y")
        right.pack_propagate(False)

        tabs = self._reg_frame(tk.Frame(right, padx=8, pady=8), "panel")
        tabs.pack(fill="x")
        self.tx_tab_btn = tk.Button(tabs, text="TX  (F412 Deo)", command=lambda: self._switch_side("TX"),
                                    relief="flat", cursor="hand2", pady=7, font=("Segoe UI", 9, "bold"))
        self.tx_tab_btn.pack(side="left", fill="x", expand=True, padx=(0, 3))
        self.rx_tab_btn = tk.Button(tabs, text="RX  (F103 Tram)", command=lambda: self._switch_side("RX"),
                                    relief="flat", cursor="hand2", pady=7, font=("Segoe UI", 9, "bold"))
        self.rx_tab_btn.pack(side="left", fill="x", expand=True, padx=(3, 0))

        # RF Common block
        common_box = self._reg_frame(tk.Frame(right, padx=10, pady=8, highlightthickness=1), "panel2")
        common_box.pack(fill="x", padx=8, pady=(0, 6))
        self._reg_lbl(tk.Label(common_box, text="THONG SO RF CHUNG (TX & RX)", font=("Segoe UI", 8, "bold")), "info", "panel2").pack(anchor="w", pady=(0, 4))

        g1 = self._reg_frame(tk.Frame(common_box), "panel2")
        g1.pack(fill="x", pady=2)
        lbl_sf = self._reg_lbl(tk.Label(g1, text="SF*", font=("Segoe UI", 8, "bold"), width=4, anchor="w"), "down", "panel2")
        lbl_sf.pack(side="left")
        self._rf_field_lbls["sf"] = lbl_sf
        self._rf_field_rows["sf"] = g1
        self.sf_cb = self._mk_combo(g1, self.rf_sf_var, ["7", "8", "9", "10", "11", "12"], 6, self._update_rf_preview)
        self.sf_cb.pack(side="left", padx=(0, 8))
        self._rf_field_inputs["sf"] = self.sf_cb
        self._bat_lock_combos.append(self.sf_cb)
        lbl_bw = self._reg_lbl(tk.Label(g1, text="BW*", font=("Segoe UI", 8, "bold"), width=4, anchor="w"), "down", "panel2")
        lbl_bw.pack(side="left")
        self._rf_field_lbls["bw"] = lbl_bw
        self._rf_field_rows["bw"] = g1
        self.bw_cb = self._mk_combo(g1, self.rf_bw_var, ["62.5 kHz", "125 kHz", "250 kHz", "500 kHz"], 9, self._update_rf_preview)
        self.bw_cb.pack(side="left")
        self._rf_field_inputs["bw"] = self.bw_cb
        self._bat_lock_combos.append(self.bw_cb)

        g2 = self._reg_frame(tk.Frame(common_box), "panel2")
        g2.pack(fill="x", pady=2)
        lbl_cr = self._reg_lbl(tk.Label(g2, text="CR*", font=("Segoe UI", 8, "bold"), width=4, anchor="w"), "down", "panel2")
        lbl_cr.pack(side="left")
        self._rf_field_lbls["cr"] = lbl_cr
        self._rf_field_rows["cr"] = g2
        self.cr_cb = self._mk_combo(g2, self.rf_cr_var, ["4/5", "4/6", "4/7", "4/8"], 6, self._update_rf_preview)
        self.cr_cb.pack(side="left", padx=(0, 8))
        self._rf_field_inputs["cr"] = self.cr_cb
        self._bat_lock_combos.append(self.cr_cb)
        lbl_pre = self._reg_lbl(tk.Label(g2, text="Pre*", font=("Segoe UI", 8, "bold"), width=4, anchor="w"), "down", "panel2")
        lbl_pre.pack(side="left")
        self._rf_field_lbls["pre"] = lbl_pre
        self._rf_field_rows["pre"] = g2
        self.pre_cb = self._mk_combo(g2, self.rf_pre_var, ["6", "8", "10", "12", "16", "20"], 9, self._update_rf_preview)
        self.pre_cb.pack(side="left")
        self._rf_field_inputs["pre"] = self.pre_cb
        self._bat_lock_combos.append(self.pre_cb)
        self._reg_lbl(tk.Label(common_box, text="* Co the anh huong toi pin TX (qua dong bo CFG1)", font=(FONT_UI, 7), anchor="w"), "down", "panel2").pack(fill="x", pady=(3, 0))

        # Side-specific container (TX vs RX)
        self.side_container = self._reg_frame(tk.Frame(right, padx=8), "panel")
        self.side_container.pack(fill="x")

        # TX pane (cam)
        self.tx_pane = self._reg_frame(tk.Frame(self.side_container, padx=8, pady=8, highlightthickness=1), "panel2")
        self._reg_lbl(tk.Label(self.tx_pane, text="CAU HINH TX (F412 - DEO NGUOI)", font=("Segoe UI", 8, "bold")), "tab_tx", "panel2").pack(anchor="w", pady=(0, 6))
        bm_row = self._reg_frame(tk.Frame(self.tx_pane), "panel2")
        bm_row.pack(fill="x", pady=(0, 4))
        self._reg_lbl(tk.Label(bm_row, text="Mode pin", font=(FONT_SEMI, 8), anchor="w"), "warn", "panel2").pack(side="left")
        bm_cb = self._mk_combo(bm_row, self.tx_bat_mode_var, list(BATTERY_MODES.keys()), 20, self._on_battery_mode_select)
        bm_cb.pack(side="right")
        self.bm_cb = bm_cb
        self._bat_lock_combos.append(bm_cb)
        # Slot cau hinh dung luong pin TX (cho phep chon nhanh hoac go tuy y: 750, 900, 1000, ...)
        cap_row = self._reg_frame(tk.Frame(self.tx_pane), "panel2")
        cap_row.pack(fill="x", pady=(0, 4))
        self._reg_lbl(tk.Label(cap_row, text="Pin TX (mAh)", font=(FONT_UI, 8), anchor="w"), "muted", "panel2").pack(side="left")
        self.tx_bat_mah_cb = ttk.Combobox(
            cap_row, textvariable=self.tx_bat_mah_var,
            values=["500", "750", "900", "1000", "1500", "2000", "3000", "5000"],
            width=10, state="normal",
        )
        self.tx_bat_mah_cb.pack(side="right")
        self.tx_bat_mah_cb.bind("<<ComboboxSelected>>", lambda _e: self._update_rf_preview(commit=True))
        self.tx_bat_mah_cb.bind("<Return>", lambda _e: self._update_rf_preview(commit=True))
        self.tx_bat_mah_cb.bind("<KeyRelease>", lambda _e: self._update_rf_preview(commit=False))
        bm_btns = self._reg_frame(tk.Frame(self.tx_pane), "panel2")
        bm_btns.pack(fill="x", pady=(0, 5))
        self.auto_bat_btn = tk.Button(bm_btns, text="Auto Pin: OFF (a)", command=self._toggle_tx_auto_bat,
                                      relief="flat", cursor="hand2", padx=4, pady=4, font=(FONT_SEMI, 8))
        self.auto_bat_btn.pack(side="left", fill="x", expand=True, padx=(0, 2))
        self.ecg_alert_btn = tk.Button(bm_btns, text="ECG Alert: OFF (e)", command=self._toggle_tx_ecg_alert,
                                       relief="flat", cursor="hand2", padx=4, pady=4, font=(FONT_SEMI, 8))
        self.ecg_alert_btn.pack(side="left", fill="x", expand=True, padx=(2, 0))
        self.auto_lock_lbl = self._reg_lbl(tk.Label(self.tx_pane, text="", font=(FONT_SEMI, 7), anchor="w"), "warn", "panel2")
        self.auto_lock_lbl.pack(fill="x", pady=(0, 2))
        self._form_combo(self.tx_pane, "TX Power (dBm) *", self.tx_pwr_var, [str(x) for x in range(2, 21)], 8)
        self._form_combo(self.tx_pane, "TX OCP (mA)", self.tx_ocp_var, ["100", "140", "180", "200", "240"], 8)
        self._form_combo(self.tx_pane, "Loai goi tin *", self.tx_pkt_var, ["8B Status", "32B Vitals", "220B ECG"], 10)
        self._form_entry(self.tx_pane, "Period (ms) *", self.tx_per_var, 10)
        self._reg_lbl(tk.Label(
            self.tx_pane,
            text="* Anh huong truc tiep toi pin TX\n(OCP chi la nguong bao ve dong PA)",
            font=(FONT_UI, 7), justify="left", anchor="w",
        ), "down", "panel2").pack(fill="x", pady=(3, 2))
        self.auto_per_btn = self._mk_btn(self.tx_pane, "Auto Period an toan", self._auto_set_period)
        self.auto_per_btn.pack(fill="x", pady=(4, 4))
        self._bat_lock_widgets.append(self.auto_per_btn)
        self.send_tx_btn = self._mk_btn(self.tx_pane, "GUI CAU HINH TX", self._apply_tx_rf, kind="tx", pady=7)
        self.send_tx_btn.pack(fill="x", pady=(2, 0))
        self._bat_lock_widgets.append(self.send_tx_btn)

        # RX pane (xanh duong)
        self.rx_pane = self._reg_frame(tk.Frame(self.side_container, padx=8, pady=8, highlightthickness=1), "panel2")
        self._reg_lbl(tk.Label(self.rx_pane, text="CAU HINH RX (F103 - TRAM CO DINH)", font=("Segoe UI", 8, "bold")), "tab_rx", "panel2").pack(anchor="w", pady=(0, 6))
        self._form_combo(self.rx_pane, "ACK Power (dBm) *", self.rx_pwr_var, [str(x) for x in range(2, 21)], 8)
        self._form_combo(self.rx_pane, "RX OCP (mA) *", self.rx_ocp_var, ["100", "140", "180", "200", "240"], 8)
        self._form_entry(self.rx_pane, "Timeout (ms) *", self.rx_to_var, 10)
        self._reg_lbl(tk.Label(
            self.rx_pane,
            text="* Dieu chinh co the gay anh huong toi pin TX\n(mat ACK / timeout som -> TX mo nghe lau & fallback)",
            font=(FONT_UI, 7), justify="left", anchor="w",
        ), "down", "panel2").pack(fill="x", pady=(4, 2))
        self._mk_btn(self.rx_pane, "Reset bo dem RX", lambda: self._send_cmd("r")).pack(fill="x", pady=(4, 4))
        self.send_rx_btn = self._mk_btn(self.rx_pane, "GUI CAU HINH RX", self._apply_rx_rf, kind="rx", pady=7)
        self.send_rx_btn.pack(fill="x", pady=(2, 0))
        self._bat_lock_widgets.append(self.send_rx_btn)

        # Side-by-side TX | RX comparison stats table
        sum_box = self._reg_frame(tk.Frame(right, padx=8, pady=7, highlightthickness=1), "panel2")
        sum_box.pack(fill="x", padx=8, pady=6)
        self._reg_lbl(tk.Label(sum_box, text="BANG STATS DOI CHIEU  (TX  |  RX)", font=(FONT_SEMI, 8)), "muted", "panel2").pack(anchor="w", pady=(0, 4))
        st_grid = self._reg_frame(tk.Frame(sum_box), "panel2")
        st_grid.pack(fill="x")
        st_grid.columnconfigure(0, weight=1)
        st_grid.columnconfigure(1, weight=1)
        st_grid.columnconfigure(2, weight=1)
        self._reg_lbl(tk.Label(st_grid, text="Thong so", font=(FONT_SEMI, 8), anchor="w"), "muted", "panel2").grid(row=0, column=0, sticky="w", pady=(0, 2))
        self._reg_lbl(tk.Label(st_grid, text="TX (F412)", font=(FONT_SEMI, 8), anchor="e"), "tab_tx", "panel2").grid(row=0, column=1, sticky="e", padx=4, pady=(0, 2))
        self._reg_lbl(tk.Label(st_grid, text="RX (F103)", font=(FONT_SEMI, 8), anchor="e"), "tab_rx", "panel2").grid(row=0, column=2, sticky="e", pady=(0, 2))
        self._stat_cells: Dict[str, Tuple[tk.Label, tk.Label]] = {}
        for r_idx, (skey, sname) in enumerate([
            ("pwr",  "Power / OCP"),
            ("toa",  "ToA / ACK"),
            ("lb",   "Link Budget"),
            ("sens", "S_RX / SNR"),
            ("rate", "Duty / Rb"),
            ("bat",  "I_avg / Pin"),
        ], start=1):
            self._reg_lbl(tk.Label(st_grid, text=sname, font=(FONT_UI, 8), anchor="w"), "muted", "panel2").grid(row=r_idx, column=0, sticky="w", pady=1)
            l_tx = self._reg_lbl(tk.Label(st_grid, text="--", font=(FONT_SEMI, 8), anchor="e"), "fg", "panel2")
            l_tx.grid(row=r_idx, column=1, sticky="e", padx=4, pady=1)
            l_rx = self._reg_lbl(tk.Label(st_grid, text="--", font=(FONT_SEMI, 8), anchor="e"), "fg", "panel2")
            l_rx.grid(row=r_idx, column=2, sticky="e", pady=1)
            self._stat_cells[skey] = (l_tx, l_rx)
        self.sum_warn_lbl = self._reg_lbl(tk.Label(sum_box, text="", font=(FONT_SEMI, 8), anchor="w"), "down", "panel2")
        self.sum_warn_lbl.pack(fill="x", pady=(3, 0))
        self.sync_both_btn = self._mk_btn(right, "DONG BO CA HAI (TX + RX)", self._apply_both_rf, kind="both", pady=8)
        self.sync_both_btn.pack(fill="x", padx=8, pady=(0, 4))
        self._bat_lock_widgets.append(self.sync_both_btn)
        self.ota_status_lbl = self._reg_lbl(
            tk.Label(right, text="OTA TX: San sang", font=(FONT_SEMI, 8), anchor="w", padx=6, pady=4, wraplength=268, justify="left"),
            "muted", "panel2",
        )
        self.ota_status_lbl.pack(fill="x", padx=8, pady=(0, 4))
        self.csv_lbl = self._reg_lbl(tk.Label(right, text="CSV: --", font=(FONT_UI, 8), anchor="w"), "muted", "panel")
        self.csv_lbl.pack(fill="x", padx=10, pady=(2, 6))

        # ---------- CENTER: PANED (CHART TOP + DRAGGABLE HISTORY/LOG BOTTOM) ----------
        center_paned = tk.PanedWindow(body, orient="vertical", sashwidth=6, sashrelief="flat", bd=0)
        center_paned.pack(side="left", fill="both", expand=True)
        self.center_paned = center_paned

        chart_area = self._reg_frame(tk.Frame(center_paned), "bg")
        self.chart_area = chart_area
        center_paned.add(chart_area, stretch="always", minsize=280)

        # Metric Header Strip (like OBBY 79.22 +2.80%)
        mhdr = self._reg_frame(tk.Frame(chart_area, padx=12, pady=8, highlightthickness=1), "panel")
        mhdr.pack(fill="x")
        self.hdr_title_lbl = self._reg_lbl(tk.Label(mhdr, text="RSSI", font=(FONT_SEMI, 11)), "fg", "panel")
        self.hdr_title_lbl.pack(side="left", padx=(0, 10))
        self.hdr_val_lbl = self._reg_lbl(tk.Label(mhdr, text="-- dBm", font=(FONT_DISP, 20, "bold")), "up", "panel")
        self.hdr_val_lbl.pack(side="left", padx=(0, 8))
        self.hdr_chg_lbl = self._reg_lbl(tk.Label(mhdr, text="--", font=(FONT_SEMI, 9), padx=7, pady=2), "up", "panel2")
        self.hdr_chg_lbl.pack(side="left", padx=(0, 14))
        self.hdr_meta_lbl = self._reg_lbl(tk.Label(mhdr, text="CHO DU LIEU", font=(FONT_UI, 9)), "muted", "panel")
        self.hdr_meta_lbl.pack(side="left")

        self.style_btn = self._mk_btn(mhdr, "Cot", self._toggle_chart_style)
        self.style_btn.pack(side="right", padx=2)
        self._mk_btn(mhdr, "An/Hien Lich su", self._toggle_bottom_panel).pack(side="right", padx=2)

        # ==================== 2 KHUNG: ADAPTIVE EMBEDDED & ENERGY-AWARE ====================
        ae_strip = self._reg_frame(tk.Frame(chart_area, padx=6, pady=4), "bg")
        ae_strip.pack(fill="x")
        ae_strip.columnconfigure(0, weight=1)
        ae_strip.columnconfigure(1, weight=1)

        # Khung 1: Adaptive Embedded System (ADR S0..S4)
        self.adr_card = self._reg_frame(tk.Frame(ae_strip, padx=8, pady=4, highlightthickness=1), "panel")
        self.adr_card.grid(row=0, column=0, sticky="ew", padx=(0, 3))
        adr_top = self._reg_frame(tk.Frame(self.adr_card), "panel")
        adr_top.pack(fill="x")
        self._reg_lbl(tk.Label(adr_top, text="ADAPTIVE EMBEDDED SYSTEM (ADR)", font=(FONT_SEMI, 8)), "accent", "panel").pack(side="left")
        self.adr_state_lbl = self._reg_lbl(tk.Label(adr_top, text="S2_ADAPTIVE", font=(FONT_MONO, 8, "bold"), padx=6, pady=1), "info", "panel2")
        self.adr_state_lbl.pack(side="right", padx=(4, 0))
        self.adr_toggle_btn = tk.Button(adr_top, text="Auto ADR: OFF (d)", command=self._toggle_tx_adr,
                                        relief="flat", cursor="hand2", padx=7, pady=1, font=(FONT_SEMI, 7))
        self.adr_toggle_btn.pack(side="right")
        self.adr_info_lbl = self._reg_lbl(tk.Label(self.adr_card, text=self.adr_metrics_str, font=(FONT_UI, 8), anchor="w"), "muted", "panel")
        self.adr_info_lbl.pack(fill="x", pady=(2, 0))
        self.adr_trans_lbl = self._reg_lbl(tk.Label(self.adr_card, text=self.adr_last_trans, font=(FONT_SEMI, 7), anchor="w"), "info", "panel")
        self.adr_trans_lbl.pack(fill="x", pady=(1, 0))

        # Khung 2: Energy-Aware Design (Power State Machine)
        self.en_card = self._reg_frame(tk.Frame(ae_strip, padx=8, pady=4, highlightthickness=1), "panel")
        self.en_card.grid(row=0, column=1, sticky="ew", padx=(3, 0))
        en_top = self._reg_frame(tk.Frame(self.en_card), "panel")
        en_top.pack(fill="x")
        self._reg_lbl(tk.Label(en_top, text="ENERGY-AWARE DESIGN (POWER)", font=(FONT_SEMI, 8)), "up", "panel").pack(side="left")
        self.lo_toggle_btn = tk.Button(en_top, text="LO±: OFF (l)", command=self._toggle_tx_auto_lo,
                                       relief="flat", cursor="hand2", padx=6, pady=1, font=(FONT_SEMI, 7))
        self.lo_toggle_btn.pack(side="right", padx=(3, 0))
        self.stop_toggle_btn = tk.Button(en_top, text="STOP: OFF (p)", command=self._toggle_tx_stop,
                                         relief="flat", cursor="hand2", padx=6, pady=1, font=(FONT_SEMI, 7))
        self.stop_toggle_btn.pack(side="right")
        self.bat_rst_btn = tk.Button(en_top, text="↺", command=self._reset_tx_battery_clock,
                                     relief="flat", cursor="hand2", padx=5, pady=1, font=(FONT_SEMI, 8))
        self.bat_rst_btn.pack(side="right", padx=(0, 3))
        self.bat_clock_lbl = self._reg_lbl(
            tk.Label(en_top, text="⏱ --:--:--", font=(FONT_MONO, 8, "bold"), padx=6, pady=1),
            "up", "panel2",
        )
        self.bat_clock_lbl.pack(side="right", padx=(0, 3))
        self.en_info_lbl = self._reg_lbl(tk.Label(self.en_card, text="Pin: NORMAL  •  MCU: Idle __WFI  •  LoRa: Sleep 0.2µA  •  ECG: Duty", font=(FONT_UI, 8), anchor="w"), "muted", "panel")
        self.en_info_lbl.pack(fill="x", pady=(2, 0))
        self.en_ctrl_lbl = self._reg_lbl(tk.Label(self.en_card, text="Dieu khien: THU CONG  •  Nhip: Observe -> Decide -> Adapt -> Verify", font=(FONT_SEMI, 7), anchor="w"), "up", "panel")
        self.en_ctrl_lbl.pack(fill="x", pady=(1, 0))

        # Chart row: drawing toolbar + main canvas
        crow = self._reg_frame(tk.Frame(chart_area), "canvas")
        crow.pack(fill="both", expand=True)

        dbar = self._reg_frame(tk.Frame(crow, width=42, pady=6, highlightthickness=1), "panel")
        dbar.pack(side="left", fill="y")
        dbar.pack_propagate(False)
        for tool_key, label in [("pointer", "Chuot"), ("line", "Duong"), ("hline", "Ngang"), ("pen", "Ve")]:
            tb = tk.Button(dbar, text=label, command=lambda k=tool_key: self._set_draw_tool(k),
                           relief="flat", cursor="hand2", font=("Segoe UI", 7, "bold"), pady=6)
            tb.pack(fill="x", padx=3, pady=2)
            self._tool_btns[tool_key] = tb
        self._mk_btn(dbar, "Xoa", self._clear_drawings, kind="down", padx=2, pady=5, font=("Segoe UI", 7, "bold")).pack(fill="x", padx=3, pady=(10, 2))

        self.chart_canvas = tk.Canvas(crow, highlightthickness=0, cursor="crosshair")
        self.chart_canvas.pack(side="left", fill="both", expand=True)
        self.chart_canvas.bind("<Configure>", lambda _e: self._draw_main_chart())
        self.chart_canvas.bind("<ButtonPress-1>", self._on_chart_down)
        self.chart_canvas.bind("<B1-Motion>", self._on_chart_drag)
        self.chart_canvas.bind("<ButtonRelease-1>", self._on_chart_up)
        self.chart_canvas.bind("<Motion>", self._on_chart_move)
        self.chart_canvas.bind("<Leave>", self._on_chart_leave)
        self.chart_canvas.bind("<MouseWheel>", self._on_chart_wheel)
        self.chart_canvas.bind("<Shift-MouseWheel>", self._on_chart_wheel_shift)
        self.chart_canvas.bind("<Button-4>", lambda _e: self._zoom_chart(0.8))
        self.chart_canvas.bind("<Button-5>", lambda _e: self._zoom_chart(1.25))

        # Thanh nut noi -  +  -> (giong TradingView trong anh mau)
        self.zoom_pill = tk.Frame(self.chart_canvas, highlightthickness=1)
        self._reg_frame(self.zoom_pill, "panel2")
        self._mk_btn(self.zoom_pill, "−", lambda: self._zoom_chart(1.25), padx=9, pady=2, font=(FONT_SEMI, 10)).pack(side="left")
        self._mk_btn(self.zoom_pill, "+", lambda: self._zoom_chart(0.8), padx=9, pady=2, font=(FONT_SEMI, 10)).pack(side="left")
        self._mk_btn(self.zoom_pill, "→", self._reset_view_live, padx=9, pady=2, font=(FONT_SEMI, 10)).pack(side="left")
        self.zoom_pill.place(relx=0.47, rely=0.90, anchor="center")

        # Nut A (auto-fit) goc duoi ben phai, tach rieng khoi nhan truc Y
        self.auto_fit_btn = self._mk_btn(self.chart_canvas, "A", self._reset_view_full, padx=7, pady=1, font=(FONT_SEMI, 8))
        self.auto_fit_btn.place(relx=0.992, rely=0.985, anchor="se")

        # ---------- BOTTOM DRAGGABLE DRAWER (History / Packets / Serial Log) ----------
        bottom = self._reg_frame(tk.Frame(center_paned, highlightthickness=1), "panel")
        self.bottom_panel = bottom
        center_paned.add(bottom, stretch="never", height=190, minsize=90)

        self.nb = ttk.Notebook(bottom)
        self.nb.pack(fill="both", expand=True, padx=2, pady=2)

        # Tab 1: Lich su nhap thong so
        hist_tab = self._reg_frame(tk.Frame(self.nb), "panel")
        self.nb.add(hist_tab, text="  Lich su thong so  ")
        hcols = ("ts", "target", "ota", "sf", "bw", "cr", "pre", "tx_pwr", "rx_pwr", "pkt", "period", "timeout")
        hheads = ("Thoi gian", "Dich", "Trang thai OTA", "SF", "BW", "CR", "Pre", "TX dBm", "ACK dBm", "Goi", "Period", "Timeout")
        hwidths = (74, 72, 112, 36, 66, 40, 36, 52, 58, 66, 56, 60)
        self.hist_tree = ttk.Treeview(hist_tab, columns=hcols, show="headings")
        for c, h, w in zip(hcols, hheads, hwidths):
            self.hist_tree.heading(c, text=h)
            self.hist_tree.column(c, width=w, anchor="center")
        hsb = ttk.Scrollbar(hist_tab, orient="vertical", command=self.hist_tree.yview)
        self.hist_tree.configure(yscrollcommand=hsb.set)
        self.hist_tree.pack(side="left", fill="both", expand=True)
        hsb.pack(side="right", fill="y")

        # Tab 2: Bang goi tin
        pkt_tab = self._reg_frame(tk.Frame(self.nb), "panel")
        self.nb.add(pkt_tab, text="  Goi tin  ")
        cols = ("ts", "seq", "case", "len", "grade", "rssi", "margin", "snr", "pdr", "ima", "rem")
        headers = ("Thoi gian", "Seq", "Case ECG", "Len", "Danh gia", "RSSI", "Margin", "SNR", "PDR%", "Dong", "Pin con")
        widths = (78, 46, 120, 44, 100, 56, 60, 48, 52, 66, 62)
        self.tree = ttk.Treeview(pkt_tab, columns=cols, show="headings")
        for c, h, w in zip(cols, headers, widths):
            self.tree.heading(c, text=h)
            self.tree.column(c, width=w, anchor="center")
        psb = ttk.Scrollbar(pkt_tab, orient="vertical", command=self.tree.yview)
        self.tree.configure(yscrollcommand=psb.set)
        self.tree.pack(side="left", fill="both", expand=True)
        psb.pack(side="right", fill="y")

        # Tab 4: Lich su chuyen trang thai ADR (S0..S4 + Verify/Rollback)
        adr_tab = self._reg_frame(tk.Frame(self.nb), "panel")
        self.nb.add(adr_tab, text="  Trang thai ADR  ")
        acols = ("ts", "from_st", "to_st", "detail", "mah")
        aheads = ("Thoi gian", "Tu trang thai", "Sang trang thai", "Chi so / Ly do", "Pin TX")
        awidths = (78, 118, 138, 340, 82)
        self.adr_tree = ttk.Treeview(adr_tab, columns=acols, show="headings")
        for c, h, w in zip(acols, aheads, awidths):
            self.adr_tree.heading(c, text=h)
            self.adr_tree.column(c, width=w, anchor="w" if c == "detail" else "center")
        asb = ttk.Scrollbar(adr_tab, orient="vertical", command=self.adr_tree.yview)
        self.adr_tree.configure(yscrollcommand=asb.set)
        self.adr_tree.pack(side="left", fill="both", expand=True)
        asb.pack(side="right", fill="y")

        # Tab 3: Serial Log
        log_tab = self._reg_frame(tk.Frame(self.nb), "panel")
        self.nb.add(log_tab, text="  Serial Log  ")
        self.log_text = tk.Text(log_tab, font=("Consolas", 9), wrap="word", relief="flat", state="disabled")
        lsb = ttk.Scrollbar(log_tab, orient="vertical", command=self.log_text.yview)
        self.log_text.configure(yscrollcommand=lsb.set)
        self.log_text.pack(side="left", fill="both", expand=True)
        lsb.pack(side="right", fill="y")

        # Status bar (tiny footer)
        foot = self._reg_frame(tk.Frame(self.root, padx=10, pady=3, highlightthickness=1), "panel")
        self.foot_frame = foot
        foot.pack(fill="x")
        self.foot_lbl = self._reg_lbl(tk.Label(foot, text="San sang | Keo thanh ngan giua bieu do & bang duoi de thay doi do cao", font=("Segoe UI", 8)), "muted", "panel")
        self.foot_lbl.pack(side="left")

        # ==================== 3. HUST 2D IMAGE MAP TAB (Hidden until clicked) ====================
        self.map_tab = ImageMapTab(
            self.root,
            log_dir=LOG_DIR,
            get_packets=lambda: list(self.packet_history),
            get_rf_state=lambda: (self._parse_rf_split(), dict(self.last_rf_metrics)),
            on_back=self._toggle_map_tab,
            on_log=lambda lvl, msg: self._append_log(lvl, f"[{time.strftime('%H:%M:%S')}] {msg}"),
            theme=self.T,
        )

        self._switch_side("TX")

    def _form_combo(self, parent: tk.Widget, label: str, var: tk.StringVar, vals: List[str], w: int = 8) -> None:
        r = self._reg_frame(tk.Frame(parent), "panel2")
        r.pack(fill="x", pady=3)
        star_lbl = None
        if label.endswith("*"):
            main_lbl = self._reg_lbl(tk.Label(r, text=label[:-1].rstrip(), font=(FONT_UI, 8), anchor="w"), "muted", "panel2")
            main_lbl.pack(side="left")
            star_lbl = self._reg_lbl(tk.Label(r, text=" *", font=(FONT_SEMI, 9), anchor="w"), "down", "panel2")
            star_lbl.pack(side="left")
        else:
            main_lbl = self._reg_lbl(tk.Label(r, text=label, font=(FONT_UI, 8), anchor="w"), "muted", "panel2")
            main_lbl.pack(side="left")
        cb = self._mk_combo(r, var, vals, w, self._update_rf_preview)
        cb.pack(side="right")
        for prefix, fkey in [
            ("TX Power", "tx_pwr"), ("TX OCP", "tx_ocp"), ("Loai goi", "pkt"),
            ("ACK Power", "rx_pwr"), ("RX OCP", "rx_ocp"),
        ]:
            if label.startswith(prefix):
                self._rf_field_lbls[fkey] = main_lbl
                self._rf_field_rows[fkey] = r
                self._rf_field_inputs[fkey] = cb
                if star_lbl is not None:
                    self._rf_field_stars[fkey] = star_lbl
                break
        if label.endswith("*"):
            self._bat_lock_combos.append(cb)

    def _form_entry(self, parent: tk.Widget, label: str, var: tk.StringVar, w: int = 10) -> None:
        r = self._reg_frame(tk.Frame(parent), "panel2")
        r.pack(fill="x", pady=3)
        star_lbl = None
        if label.endswith("*"):
            main_lbl = self._reg_lbl(tk.Label(r, text=label[:-1].rstrip(), font=(FONT_UI, 8), anchor="w"), "muted", "panel2")
            main_lbl.pack(side="left")
            star_lbl = self._reg_lbl(tk.Label(r, text=" *", font=(FONT_SEMI, 9), anchor="w"), "down", "panel2")
            star_lbl.pack(side="left")
        else:
            main_lbl = self._reg_lbl(tk.Label(r, text=label, font=(FONT_UI, 8), anchor="w"), "muted", "panel2")
            main_lbl.pack(side="left")
        e = tk.Entry(r, textvariable=var, width=w, relief="solid", bd=1, font=("Consolas", 9))
        e.bind("<KeyRelease>", lambda _e: self._update_rf_preview())
        self._themed_entries.append(e)
        e.pack(side="right")
        fkey = "tx_per" if label.startswith("Period") else ("rx_to" if label.startswith("Timeout") else "")
        if fkey:
            self._rf_field_lbls[fkey] = main_lbl
            self._rf_field_rows[fkey] = r
            self._rf_field_inputs[fkey] = e
            if star_lbl is not None:
                self._rf_field_stars[fkey] = star_lbl
        if label.endswith("*"):
            self._bat_lock_widgets.append(e)

    def _flash_changed_fields(self, keys: List[str]) -> None:
        if not keys:
            return
        if self._blink_after_id:
            try:
                self.root.after_cancel(self._blink_after_id)
            except Exception:
                pass
            self._blink_after_id = None
        self._blink_keys = [k for k in keys if k in self._rf_field_lbls]
        if not self._blink_keys:
            return
        self._blink_ticks = 8  # Nhap nhay xanh duong CA DONG 8 nhip x 550ms (~4.4 giay)
        self._step_blink_fields()

    def _step_blink_fields(self) -> None:
        T = self.T
        on = (self._blink_ticks > 0) and (self._blink_ticks % 2 == 0)
        blink_bg = "#1d4ed8"
        touched_rows = set()
        for k in self._blink_keys:
            row = self._rf_field_rows.get(k)
            lbl = self._rf_field_lbls.get(k)
            star = self._rf_field_stars.get(k)
            inp = self._rf_field_inputs.get(k)
            if row is not None and row not in touched_rows:
                row.configure(bg=blink_bg if on else T["panel2"])
                touched_rows.add(row)
            if lbl is not None:
                base_fg = T["down"] if k in ("sf", "bw", "cr", "pre") else T["muted"]
                lbl.configure(bg=blink_bg if on else T["panel2"], fg="#ffffff" if on else base_fg)
            if star is not None:
                star.configure(bg=blink_bg if on else T["panel2"], fg="#fde047" if on else T["down"])
            if inp is not None:
                if isinstance(inp, ttk.Combobox):
                    inp.configure(style="Blink.TCombobox" if on else "TCombobox")
                elif isinstance(inp, tk.Entry):
                    if on:
                        inp.configure(bg=blink_bg, fg="#ffffff", disabledbackground=blink_bg, disabledforeground="#ffffff")
                    else:
                        inp.configure(bg=T["entry_bg"], fg=T["entry_fg"], disabledbackground=T["panel2"], disabledforeground=T["muted"])
        if self._blink_ticks <= 0:
            self._blink_after_id = None
            return
        self._blink_ticks -= 1
        self._blink_after_id = self.root.after(550, self._step_blink_fields)

    # ------------------------------------------------------------------ Theme
    def _toggle_theme(self) -> None:
        self.theme_name = "light" if self.theme_name == "dark" else "dark"
        self.T = THEMES[self.theme_name]
        self._apply_theme()

    def _apply_theme(self) -> None:
        T = self.T
        self.root.configure(bg=T["bg"])
        self.center_paned.configure(bg=T["border"])
        self.theme_btn.configure(text="Toi" if self.theme_name == "light" else "Sang")

        style = ttk.Style()
        try:
            style.theme_use("clam")
        except Exception:
            pass
        style.configure("TCombobox", fieldbackground=T["entry_bg"], background=T["btn_bg"],
                        foreground=T["entry_fg"], arrowcolor=T["entry_fg"], font=(FONT_UI, 9))
        style.map("TCombobox",
                  fieldbackground=[("readonly", T["entry_bg"]), ("disabled", T["panel2"])],
                  foreground=[("readonly", T["entry_fg"]), ("disabled", T["muted"])],
                  selectbackground=[("readonly", T["sel_bg"])],
                  selectforeground=[("readonly", T["fg"])])
        # Style nhap nhay xanh duong ro net ca khi o dang bi khoa (disabled) luc bat ADR!
        style.configure("Blink.TCombobox", fieldbackground="#1d4ed8", background="#2563eb",
                        foreground="#ffffff", arrowcolor="#ffffff", font=(FONT_SEMI, 9))
        style.map("Blink.TCombobox",
                  fieldbackground=[("readonly", "#1d4ed8"), ("disabled", "#1d4ed8")],
                  foreground=[("readonly", "#ffffff"), ("disabled", "#ffffff")],
                  selectbackground=[("readonly", "#1d4ed8")],
                  selectforeground=[("readonly", "#ffffff")])
        style.configure("Treeview", background=T["canvas"], foreground=T["fg"],
                        fieldbackground=T["canvas"], rowheight=26, borderwidth=0, font=(FONT_UI, 9))
        style.configure("Treeview.Heading", background=T["panel2"], foreground=T["fg"],
                        font=(FONT_SEMI, 9), relief="flat")
        style.map("Treeview", background=[("selected", T["sel_bg"])], foreground=[("selected", T["fg"])])
        style.configure("TNotebook", background=T["panel"], borderwidth=0)
        style.configure("TNotebook.Tab", background=T["panel2"], foreground=T["muted"], padding=[12, 5], font=(FONT_SEMI, 9))
        style.map("TNotebook.Tab", background=[("selected", T["canvas"])], foreground=[("selected", T["fg"])])

        for w, role in self._themed_frames:
            w.configure(bg=T[role])
            if "highlightbackground" in w.keys():
                try:
                    w.configure(highlightbackground=T["border"])
                except Exception:
                    pass
        for w, fgr, bgr in self._themed_labels:
            w.configure(fg=T[fgr], bg=T[bgr])
        for b, kind in self._themed_buttons:
            if kind == "up":
                b.configure(bg=T["up"], fg="#ffffff", activebackground=T["up"], activeforeground="#ffffff")
            elif kind == "down":
                b.configure(bg=T["down"], fg="#ffffff", activebackground=T["down"], activeforeground="#ffffff")
            elif kind == "info":
                b.configure(bg=T["info"], fg="#ffffff", activebackground=T["info"], activeforeground="#ffffff")
            elif kind == "accent":
                b.configure(bg=T["accent"], fg="#ffffff", activebackground=T["accent"], activeforeground="#ffffff")
            elif kind == "tx":
                b.configure(bg=T["tab_tx"], fg="#ffffff", activebackground=T["tab_tx"], activeforeground="#ffffff")
            elif kind == "rx":
                b.configure(bg=T["tab_rx"], fg="#ffffff", activebackground=T["tab_rx"], activeforeground="#ffffff")
            elif kind == "both":
                b.configure(bg=T["btn_both"], fg=T["btn_both_fg"], activebackground=T["btn_both"], activeforeground=T["btn_both_fg"])
            else:
                b.configure(bg=T["btn_bg"], fg=T["btn_fg"], activebackground=T["sel_bg"], activeforeground=T["fg"])
        for e in self._themed_entries:
            e.configure(bg=T["entry_bg"], fg=T["entry_fg"], insertbackground=T["entry_fg"])

        self.chart_canvas.configure(bg=T["canvas"])
        self.log_text.configure(bg=T["canvas"], fg=T["fg"])
        self.log_text.tag_config("ERR", foreground=T["down"])
        self.log_text.tag_config("INFO", foreground=T["info"])

        # Mau to ca dong trong bang Lich su thong so (RX=xanh duong, TX=cam, CA HAI/PRESET=vang, OTA=vang/xanh la/do)
        if self.theme_name == "dark":
            self.hist_tree.tag_configure("hist_rx",     background="#1e3a8a", foreground="#e0f2fe")
            self.hist_tree.tag_configure("hist_tx",     background="#9a3412", foreground="#ffedd5")
            self.hist_tree.tag_configure("hist_both",   background="#854d0e", foreground="#fef9c3")
            self.hist_tree.tag_configure("ota_pending", background="#713f12", foreground="#fef08a")
            self.hist_tree.tag_configure("ota_ok",      background="#065f46", foreground="#d1fae5")
            self.hist_tree.tag_configure("ota_fail",    background="#7f1d1d", foreground="#fee2e2")
        else:
            self.hist_tree.tag_configure("hist_rx",     background="#bfdbfe", foreground="#0f172a")
            self.hist_tree.tag_configure("hist_tx",     background="#fed7aa", foreground="#0f172a")
            self.hist_tree.tag_configure("hist_both",   background="#fef08a", foreground="#0f172a")
            self.hist_tree.tag_configure("ota_pending", background="#fef08a", foreground="#713f12")
            self.hist_tree.tag_configure("ota_ok",      background="#bbf7d0", foreground="#064e3b")
            self.hist_tree.tag_configure("ota_fail",    background="#fecaca", foreground="#7f1d1d")

        self._refresh_side_tabs()
        self._refresh_preset_buttons()
        self._refresh_map_button()
        self._refresh_tx_flag_buttons()
        self._refresh_tool_buttons()
        self._refresh_watchlist()
        if self.active_metric == "ecg_wave" and self.chart_canvas.find_withtag("ecg_line"):
            self._update_ecg_header(self.T, len(self.ecg_ring) or len(self.last_wave))
            banners = self.chart_canvas.find_withtag("ecg_banner")
            if banners:
                self.chart_canvas.itemconfigure(
                    banners[0],
                    text=f"● LIVE AD8232 • Goi #{self.last_wave_seq} ({self.last_wave_ts}) • {self.last_wave_case}",
                )
        else:
            self._draw_main_chart()
        if hasattr(self, "map_tab"):
            self.map_tab.apply_theme(T)

    def _refresh_map_button(self) -> None:
        T = self.T
        if self.active_view == "map":
            self.map_btn.configure(text="← Terminal", bg="#be123c", fg="#ffffff", activebackground="#9f1239", activeforeground="#ffffff")
        else:
            self.map_btn.configure(text="🗺 Ban do", bg=T["info"], fg="#ffffff", activebackground=T["info"], activeforeground="#ffffff")

    def _toggle_map_tab(self) -> None:
        if self.active_view == "terminal":
            self.active_view = "map"
            self.body_frame.pack_forget()
            self.map_tab.pack(fill="both", expand=True, before=self.foot_frame)
            self.map_tab._update_range_preview()
            self.map_tab.redraw()
        else:
            self.active_view = "terminal"
            self.map_tab.pack_forget()
            self.body_frame.pack(fill="both", expand=True, before=self.foot_frame)
            self._draw_main_chart()
        self._refresh_map_button()

    def _refresh_side_tabs(self) -> None:
        T = self.T
        if self.active_side == "TX":
            self.tx_tab_btn.configure(bg=T["tab_tx"], fg="#ffffff")
            self.rx_tab_btn.configure(bg=T["btn_bg"], fg=T["muted"])
        else:
            self.tx_tab_btn.configure(bg=T["btn_bg"], fg=T["muted"])
            self.rx_tab_btn.configure(bg=T["tab_rx"], fg="#ffffff")

    def _refresh_tool_buttons(self) -> None:
        T = self.T
        for k, b in self._tool_btns.items():
            if k == self.draw_tool:
                b.configure(bg=T["info"], fg="#ffffff")
            else:
                b.configure(bg=T["btn_bg"], fg=T["btn_fg"])

    # ------------------------------------------------------------------ Interactions
    def _switch_side(self, side: str) -> None:
        self.active_side = side
        self.tx_pane.pack_forget()
        self.rx_pane.pack_forget()
        if side == "TX":
            self.tx_pane.pack(fill="x")
        else:
            self.rx_pane.pack(fill="x")
        self._refresh_side_tabs()

    def _select_metric(self, key: str) -> None:
        self.active_metric = key
        self._refresh_watchlist()
        if self.active_metric == "ecg_wave" and self.chart_canvas.find_withtag("ecg_line"):
            self._update_ecg_header(self.T, len(self.ecg_ring) or len(self.last_wave))
            banners = self.chart_canvas.find_withtag("ecg_banner")
            if banners:
                self.chart_canvas.itemconfigure(
                    banners[0],
                    text=f"● LIVE AD8232 • Goi #{self.last_wave_seq} ({self.last_wave_ts}) • {self.last_wave_case}",
                )
        else:
            self._draw_main_chart()

    def _toggle_chart_style(self) -> None:
        self.chart_style = "line" if self.chart_style == "bar" else "bar"
        self.style_btn.configure(text="Duong" if self.chart_style == "line" else "Cot")
        self._draw_main_chart()

    def _toggle_bottom_panel(self) -> None:
        if self.bottom_collapsed:
            self.center_paned.add(self.bottom_panel, stretch="never", height=190, minsize=90)
            self.bottom_collapsed = False
        else:
            self.center_paned.forget(self.bottom_panel)
            self.bottom_collapsed = True

    def _set_draw_tool(self, tool: str) -> None:
        self.draw_tool = tool
        self._refresh_tool_buttons()

    def _clear_drawings(self) -> None:
        self.drawings[self.active_metric].clear()
        self._draw_main_chart()

    # ------------------------------------------------------------------ Chart Zoom / Pan / Draw
    def _zoom_chart(self, factor: float) -> None:
        st = self.view_state[self.active_metric]
        new_cnt = int(round(st["count"] * factor))
        st["count"] = max(8, min(300, new_cnt))
        self._draw_main_chart()

    def _pan_chart(self, delta_pts: int) -> None:
        st = self.view_state[self.active_metric]
        total = len(self.series[self.active_metric])
        max_off = max(0, total - min(st["count"], total))
        st["offset"] = max(0, min(max_off, st["offset"] + delta_pts))
        self._draw_main_chart()

    def _reset_view_live(self) -> None:
        self.view_state[self.active_metric]["offset"] = 0
        self._draw_main_chart()

    def _reset_view_full(self) -> None:
        st = self.view_state[self.active_metric]
        st["offset"] = 0
        st["count"] = max(24, min(300, len(self.series[self.active_metric]) or 48))
        self._draw_main_chart()

    def _on_chart_wheel(self, ev) -> None:
        # Lan chuot de zoom in / zoom out (giu Ctrl hoac Shift se cuon ngang)
        if ev.state & 0x0001:  # Shift pressed
            self._pan_chart(4 if ev.delta > 0 else -4)
        else:
            self._zoom_chart(0.82 if ev.delta > 0 else 1.22)

    def _on_chart_wheel_shift(self, ev) -> None:
        self._pan_chart(4 if ev.delta > 0 else -4)

    def _to_norm(self, x: float, y: float) -> Tuple[float, float]:
        w = max(1.0, float(self.chart_canvas.winfo_width()))
        h = max(1.0, float(self.chart_canvas.winfo_height()))
        return (max(0.0, min(1.0, x / w)), max(0.0, min(1.0, y / h)))

    def _on_chart_down(self, ev) -> None:
        if self.draw_tool == "pointer":
            self._down_xy = (ev.x, ev.y)
            self._pan_start = (ev.x, self.view_state[self.active_metric]["offset"])
            return
        nx, ny = self._to_norm(ev.x, ev.y)
        if self.draw_tool == "hline":
            self.drawings[self.active_metric].append({"tool": "hline", "pts": [(0.0, ny), (1.0, ny)]})
            self._draw_main_chart()
        else:
            self._drag_drawing = {"tool": self.draw_tool, "pts": [(nx, ny)]}
            if self.draw_tool == "line":
                self._drag_drawing["pts"].append((nx, ny))

    def _on_chart_drag(self, ev) -> None:
        if self.draw_tool == "pointer":
            if self._pan_start:
                start_x, start_off = self._pan_start
                if abs(ev.x - start_x) < 4:
                    return
                st = self.view_state[self.active_metric]
                total = len(self.series[self.active_metric])
                pw = max(100.0, float(self.chart_canvas.winfo_width()) - 82.0)
                pts_per_px = max(1, st["count"]) / pw
                delta_pts = int(round((ev.x - start_x) * pts_per_px))
                max_off = max(0, total - min(st["count"], total))
                st["offset"] = max(0, min(max_off, start_off + delta_pts))
                self._draw_main_chart()
            return
        if not self._drag_drawing:
            return
        nx, ny = self._to_norm(ev.x, ev.y)
        if self._drag_drawing["tool"] == "line":
            self._drag_drawing["pts"][1] = (nx, ny)
        else:
            self._drag_drawing["pts"].append((nx, ny))
        self._draw_main_chart()

    def _on_chart_up(self, ev) -> None:
        if self.draw_tool == "pointer" and self._down_xy:
            dx = abs(ev.x - self._down_xy[0])
            dy = abs(ev.y - self._down_xy[1])
            if dx < 5 and dy < 5 and self._last_bar_hits:
                # Tim cot gan vi tri click nhat
                best_sid: Optional[int] = None
                best_dist = 9999.0
                for (bx, bw, sid) in self._last_bar_hits:
                    dist = abs(ev.x - bx)
                    if dist <= max(14.0, bw + 6.0) and dist < best_dist:
                        best_dist = dist
                        best_sid = sid
                if best_sid is not None:
                    self.selected_sid = None if self.selected_sid == best_sid else best_sid
                else:
                    self.selected_sid = None
                self._refresh_watchlist()
                self._draw_main_chart()
        self._down_xy = None
        self._pan_start = None
        if self._drag_drawing:
            self.drawings[self.active_metric].append(self._drag_drawing)
            self._drag_drawing = None
            self._draw_main_chart()

    def _on_chart_move(self, ev) -> None:
        self._hover_xy = (ev.x, ev.y)
        # ECG WAVE & M1 STATUS khong dung crosshair -> khong ve lai khi re chuot (het lag!)
        if self.active_metric in ("ecg_wave", "m1_status"):
            return
        now = time.monotonic()
        if not self._drag_drawing and (now - self._last_hover_draw) >= 0.033:
            self._last_hover_draw = now
            self._draw_main_chart()

    def _on_chart_leave(self, _ev) -> None:
        self._hover_xy = None
        if self.active_metric not in ("ecg_wave", "m1_status"):
            self._draw_main_chart()

    def _new_sample_snapshot(self, source: str = "RF", ts: Optional[str] = None) -> int:
        if ts is None:
            ts = datetime.now().strftime("%H:%M:%S")
        sid = self._next_sid
        self._next_sid += 1
        self._cur_sid = sid
        cfg = self._parse_rf_split()
        self.sample_snapshots[sid] = {
            "sid": sid,
            "ts": ts,
            "source": source,
            "mission": f"M{self.active_preset}",
            "bat_mode": self.tx_bat_mode_var.get(),
            "sf": cfg["sf"],
            "bw": cfg["bw"],
            "cr": cfg["cr"],
            "pre": cfg["pre"],
            "tx_pwr": cfg["tx_pwr"],
            "tx_ocp": cfg["tx_ocp"],
            "rx_pwr": cfg["rx_pwr"],
            "rx_ocp": cfg["rx_ocp"],
            "pkt": cfg["pkt"],
            "tx_per": cfg["tx_per"],
            "rx_to": cfg["rx_to"],
        }
        if len(self.sample_snapshots) > 1000:
            oldest = min(self.sample_snapshots.keys())
            del self.sample_snapshots[oldest]
        return sid

    def _push_metric(self, key: str, value: float, ts: Optional[str] = None, sid: Optional[int] = None) -> None:
        if ts is None:
            ts = datetime.now().strftime("%H:%M:%S")
        if sid is None:
            sid = self._cur_sid if self._cur_sid > 0 else self._new_sample_snapshot("AUTO", ts)
        self.series[key].append((ts, float(value)))
        self.point_sids[key].append(sid)

    def _trend_color(self, key: str, delta: float) -> str:
        _, _, _, hib, _ = METRIC_MAP[key]
        if abs(delta) < 1e-6:
            return self.T["info"]
        good = (delta > 0) if hib else (delta < 0)
        return self.T["up"] if good else self.T["down"]

    def _refresh_watchlist(self) -> None:
        T = self.T
        for (key, _title, _unit, hib, fmt) in METRIC_SPECS:
            mw = self._metric_widgets[key]
            is_sel = (key == self.active_metric)
            bg = T["sel_bg"] if is_sel else T["panel"]
            brd = T["info"] if is_sel else T["border"]
            mw["row"].configure(bg=bg, highlightbackground=brd)
            mw["left"].configure(bg=bg)
            mw["val_col"].configure(bg=bg)
            mw["t"].configure(bg=bg, fg=T["fg"])
            mw["u"].configure(bg=bg, fg=T["muted"])
            mw["spark"].configure(bg=bg)

            if key == "m1_status":
                st = self.m1_status
                st_col = T["up"] if st == "ALIVE" else (T["warn"] if st == "LEAD_OFF" else (T["down"] if st == "NO_PULSE" else (T["info"] if st == "UNKNOWN" else T["muted"])))
                mw["v"].configure(bg=bg, fg=st_col, text=st)
                bat_txt = f"Pin {self.m1_tx_bat}%" if self.m1_tx_bat is not None else (f"RST:{self.m1_last_rst}" if self.m1_last_rst != "--" else "cho 8B")
                mw["d"].configure(bg=bg, fg=T["muted"], text=bat_txt)
                sp = mw["spark"]
                sp.delete("all")
                hist = list(self.m1_history)[-18:]
                if hist:
                    bw = 50.0 / max(1, len(hist))
                    for i, (_ht, hst, _hb, _hr, _hs, _hq) in enumerate(hist):
                        hc = T["up"] if hst == "ALIVE" else (T["warn"] if hst == "LEAD_OFF" else (T["info"] if hst == "UNKNOWN" else T["down"]))
                        hh = 18 if hst == "ALIVE" else (12 if hst == "LEAD_OFF" else (10 if hst == "UNKNOWN" else 16))
                        sp.create_rectangle(2 + i * bw, 22 - hh, 2 + (i + 1) * bw - 1, 22, fill=hc, outline="")
                continue

            data = list(self.series[key])
            if not data:
                mw["v"].configure(bg=bg, fg=T["muted"], text="--")
                mw["d"].configure(bg=bg, fg=T["muted"], text="--")
                mw["spark"].delete("all")
                continue

            cur = data[-1][1]
            prev = data[-2][1] if len(data) >= 2 else cur
            delta = cur - prev
            col = self._trend_color(key, delta)
            mw["v"].configure(bg=bg, fg=col, text=fmt.format(cur))
            mw["d"].configure(bg=bg, fg=col, text=f"{delta:+.1f}")

            # Mini sparkline (+ cham tim o dung moc thoi gian dang chon!)
            sp = mw["spark"]
            sp.delete("all")
            if key == "ecg_wave" and len(self.last_wave) >= 2:
                pts_src = self.last_wave[-48:]
                mn, mx = min(pts_src), max(pts_src)
                span = max(20.0, mx - mn)
                coords = []
                n = len(pts_src)
                for i, v in enumerate(pts_src):
                    coords.extend([2 + i * 50.0 / (n - 1), 21 - ((v - mn) / span) * 18.0])
                sp.create_line(*coords, fill=T["up"], width=1.4)
                mw["v"].configure(bg=bg, fg=T["up"], text=f"{self.last_wave_hr:.0f} bpm" if self.last_wave_hr > 0 else f"{len(self.last_wave)} mau")
                mw["d"].configure(bg=bg, fg=T["muted"], text=self.last_wave_case[:10])
                continue
            pts_src = [v for _, v in data[-24:]]
            sids_src = list(self.point_sids[key])[-24:]
            if len(pts_src) >= 2:
                mn, mx = min(pts_src), max(pts_src)
                span = max(1e-3, mx - mn)
                coords: List[float] = []
                n = len(pts_src)
                sel_xy: Optional[Tuple[float, float]] = None
                for i, v in enumerate(pts_src):
                    px = 2 + i * 50.0 / (n - 1)
                    py = 21 - ((v - mn) / span) * 18.0
                    coords.extend([px, py])
                    if self.selected_sid is not None and i < len(sids_src) and sids_src[i] == self.selected_sid:
                        sel_xy = (px, py)
                sp.create_line(*coords, fill=col, width=1.6)
                if sel_xy is not None:
                    sx, sy = sel_xy
                    sp.create_line(sx, 1, sx, 23, fill="#a855f7", width=1)
                    sp.create_oval(sx - 3, sy - 3, sx + 3, sy + 3, fill="#a855f7", outline="#ffffff", width=1)
                    mw["row"].configure(highlightbackground="#a855f7")

    def _draw_m1_status_view(self, c: tk.Canvas, T: Dict[str, str], w: int, h: int,
                             pad_l: int, pad_r: int, pad_t: int, pad_b: int, pw: int, ph: int) -> None:
        st = self.m1_status
        st_col = T["up"] if st == "ALIVE" else (T["warn"] if st == "LEAD_OFF" else (T["down"] if st == "NO_PULSE" else (T["info"] if st == "UNKNOWN" else T["muted"])))
        st_desc = {
            "ALIVE": "ECG_ACTIVITY — Dien cuc tot, QRS hop le >= 3 nhip, SNR >= 2x (co hoat dong dien tim)",
            "LEAD_OFF": "LEAD_OFF — Tuot dien cuc (LO+/LO-) — khong phan tich mat nhip, kiem tra day LA/RA/RL",
            "NO_PULSE": "NO_QRS_DETECTED — Mat QRS >= 4.0s (dien cuc tot, tin hieu khong bao hoa) — CAN XAC MINH NGAY",
            "UNKNOWN": "SIGNAL_INVALID — Bao hoa ADC / nhieu nen cao / dang hoc nguong — khong ket luan sai",
            "CHO M1": "Chua nhan goi 8B. Ket noi RX va chuyen TX sang '8B Status' (hoac bam 's').",
        }.get(st, st)

        self.hdr_title_lbl.configure(text="M1 STATUS (8 byte • Stm32StatusPkt)")
        self.hdr_val_lbl.configure(text=st, fg=st_col)
        bat_txt = f"Pin TX: {self.m1_tx_bat}%" if self.m1_tx_bat is not None else (f"RST: {self.m1_last_rst}" if self.m1_last_rst != "--" else "cho goi 8B")
        self.hdr_chg_lbl.configure(text=bat_txt, fg=st_col if self.m1_tx_bat is not None else T["muted"])
        seq_txt = f"#{self.m1_seq}" if self.m1_seq is not None else "--"
        self.hdr_meta_lbl.configure(text=f"Seq: {seq_txt} | Lan cuoi: {self.m1_last_ts} | Kenh: {self.last_grade}")

        cx = pad_l + (w - pad_l - pad_r) / 2.0
        card_w = min(680, max(300, w - pad_l - pad_r - 36))
        x1, x2 = cx - card_w / 2.0, cx + card_w / 2.0

        # Big status hero card
        y1 = max(24, pad_t + 8)
        y2 = y1 + min(132, max(92, ph * 0.34))
        hero_bg = (
            ("#0f2e24" if self.theme_name == "dark" else "#dcfce7") if st == "ALIVE"
            else ("#33240c" if self.theme_name == "dark" else "#fef3c7") if st == "LEAD_OFF"
            else ("#3b121c" if self.theme_name == "dark" else "#fee2e2") if st == "NO_PULSE"
            else T["panel2"]
        )
        c.create_rectangle(x1, y1, x2, y2, fill=hero_bg, outline=st_col, width=2)
        c.create_text(cx, y1 + (y2 - y1) * 0.38, text=st, fill=st_col, font=(FONT_DISP, 32, "bold"))
        c.create_text(cx, y1 + (y2 - y1) * 0.76, text=st_desc, fill=T["fg"], font=(FONT_UI, 9))

        # 4 metric cards row
        my1 = y2 + 16
        my2 = my1 + 66
        toa_txt = f"{self.last_rf_metrics['toa_ms']:.1f} ms" if self.last_rf_metrics else "--"
        cards = [
            ("PIN TX", f"{self.m1_tx_bat}%" if self.m1_tx_bat is not None else "--", T["up"] if (self.m1_tx_bat or 0) >= 30 else (T["warn"] if self.m1_tx_bat is not None else T["muted"])),
            ("RSSI", f"{self.m1_rssi:.1f} dBm" if self.m1_rssi is not None else "--", T["info"] if self.m1_rssi is not None else T["muted"]),
            ("SNR", f"{self.m1_snr:+.1f} dB" if self.m1_snr is not None else "--", T["info"] if self.m1_snr is not None else T["muted"]),
            ("ToA (8B)", toa_txt, T["fg"] if self.last_rf_metrics else T["muted"]),
        ]
        gap = 10
        cw = (card_w - gap * 3) / 4.0
        for idx, (label, val, col) in enumerate(cards):
            bx1 = x1 + idx * (cw + gap)
            bx2 = bx1 + cw
            c.create_rectangle(bx1, my1, bx2, my2, fill=T["panel"], outline=T["border"], width=1)
            c.create_text((bx1 + bx2) / 2.0, my1 + 20, text=label, fill=T["muted"], font=(FONT_SEMI, 8))
            c.create_text((bx1 + bx2) / 2.0, my1 + 44, text=val, fill=col, font=(FONT_DISP, 13, "bold"))

        # Compact status timeline bar
        ty1 = my2 + 20
        ty2 = min(h - pad_b - 28, ty1 + 62)
        if ty2 > ty1 + 28:
            c.create_text(x1, ty1, text=f"LICH SU TRANG THAI M1 ({len(self.m1_history)}/60 goi gan nhat)", fill=T["muted"], anchor="w", font=(FONT_SEMI, 8))
            bar_top = ty1 + 16
            c.create_rectangle(x1, bar_top, x2, ty2, fill=T["panel"], outline=T["border"], width=1)
            hist = list(self.m1_history)
            if not hist:
                c.create_text(cx, (bar_top + ty2) / 2.0, text="Chua co mau trang thai 8B nao.", fill=T["muted"], font=(FONT_UI, 8))
            else:
                n = len(hist)
                bw = (card_w - 8) / max(1, n)
                for i, (hts, hst, _hb, _hr, _hs, _hq) in enumerate(hist):
                    hc = T["up"] if hst == "ALIVE" else (T["warn"] if hst == "LEAD_OFF" else T["down"])
                    sx1 = x1 + 4 + i * bw
                    sx2 = sx1 + max(2.0, bw - 2.0)
                    c.create_rectangle(sx1, bar_top + 4, sx2, ty2 - 4, fill=hc, outline="")
                c.create_text(x1 + 4, ty2 + 10, text=hist[0][0], fill=T["muted"], anchor="w", font=(FONT_UI, 7))
                c.create_text(x2 - 4, ty2 + 10, text=hist[-1][0], fill=T["muted"], anchor="e", font=(FONT_UI, 7))

        # Safety note at bottom
        c.create_text(
            cx, h - 14,
            text="Luu y: Phan biet LEAD_OFF (tuot dien cuc) vs NO_PULSE (mat nhip). Chi phuc vu thu nghiem ky thuat, khong thay the thiet bi y te.",
            fill=T["muted"], font=(FONT_UI, 7),
        )

    def _update_ecg_header(self, T: Dict[str, str], n_pts: int) -> None:
        self.hdr_title_lbl.configure(text="ECG LIVE • CUON LIEN TUC 30 FPS TU AD8232 (M2)")
        if n_pts >= 2:
            is_lo = "Tuot dien cuc" in self.last_wave_case or "LEAD-OFF" in self.last_wave_case
            if self.last_wave_hr > 0:
                val_txt, val_col = f"{self.last_wave_hr:.1f} bpm", T["up"]
            elif is_lo:
                val_txt, val_col = "LEAD-OFF", T["warn"]
            else:
                val_txt, val_col = "0 bpm (PHANG)", T["warn"]
            self.hdr_val_lbl.configure(text=val_txt, fg=val_col)
            self.hdr_chg_lbl.configure(
                text=f"● LIVE #{self.last_wave_seq} • {self._ecg_pkt_dt:.1f}s/goi (dem {len(self.ecg_pending)})",
                fg=T["up"],
            )
        else:
            self.hdr_val_lbl.configure(text="-- bpm", fg=T["muted"])
            self.hdr_chg_lbl.configure(text="cho goi M2 ECG", fg=T["muted"])
        self.hdr_meta_lbl.configure(
            text=f"Trang thai: {self.last_wave_case} | Thu luc: {self.last_wave_ts} | Kenh: {self.last_grade}"
        )

    def _compute_ecg_coords(self, wave: List[float], pad_l: int, pad_t: int, pw: float, ph: float,
                            sub_shift: float = 0.0) -> Tuple[List[float], float, float]:
        w_min, w_max = float(min(wave)), float(max(wave))
        w_mid = 0.5 * (w_min + w_max)
        half_span = max(80.0, 0.58 * (w_max - w_min))
        t_mn, t_mx = w_mid - half_span, w_mid + half_span
        if not self._ecg_y_init:
            self._ecg_y_min, self._ecg_y_max = t_mn, t_mx
            self._ecg_y_init = True
        else:
            self._ecg_y_min += (t_mn - self._ecg_y_min) * 0.14
            self._ecg_y_max += (t_mx - self._ecg_y_max) * 0.14
        mn, mx = self._ecg_y_min, self._ecg_y_max
        span = max(160.0, mx - mn)
        n = len(wave)
        step_x = pw / max(1, n - 1)
        dx = sub_shift * step_x
        pts: List[float] = []
        for i, v in enumerate(wave):
            x = pad_l + i * step_x - dx
            if x < pad_l:
                x = float(pad_l)
            y = pad_t + ph - ((v - mn) / span) * ph
            y = max(float(pad_t), min(float(pad_t + ph), y))
            pts.extend([x, y])
        return pts, mn, mx

    def _draw_ecg_wave_view(self, c: tk.Canvas, T: Dict[str, str], w: int, h: int,
                            pad_l: int, pad_r: int, pad_t: int, pad_b: int, pw: int, ph: int) -> None:
        # Hien thi lien tuc 30 FPS tu du lieu AD8232 that (tu dong dan deu theo nhip goi)
        wave = list(self.ecg_ring) if len(self.ecg_ring) >= 2 else self.last_wave
        self._update_ecg_header(T, len(wave))

        # Luoi ECG kieu y te
        ecg_grid = "#182c25" if self.theme_name == "dark" else "#d1fae5"
        for gx in range(pad_l, int(w - pad_r), 26):
            c.create_line(gx, pad_t, gx, h - pad_b, fill=ecg_grid, width=1)
        for gy in range(pad_t, int(h - pad_b), 26):
            c.create_line(pad_l, gy, w - pad_r, gy, fill=ecg_grid, width=1)

        wm_col = "#122620" if self.theme_name == "dark" else "#dcfce7"
        c.create_text(pad_l + pw / 2, pad_t + ph / 2, text="LIVE ECG", fill=wm_col, font=(FONT_DISP, 42, "bold"))

        if len(wave) < 2:
            c.create_text(pad_l + pw / 2, pad_t + ph / 2 + 42,
                          text="Chua co du lieu ECG tu AD8232. Ket noi RX va chuyen sang M2 ECG (220B) de xem doan dang thu.",
                          fill=T["muted"], font=(FONT_UI, 9))
            return

        pts, mn, mx = self._compute_ecg_coords(wave, pad_l, pad_t, pw, ph, 0.0)
        span = max(160.0, mx - mn)
        for i in range(5):
            val = mx - i * span / 4.0
            y = pad_t + i * ph / 4.0
            c.create_text(w - pad_r + 8, y, text=f"{val:.0f}", fill=T["muted"], anchor="w",
                          font=(FONT_UI, 8), tags=f"ecg_ytick_{i}")

        c.create_line(*pts, fill=T["up"], width=2.2, tags="ecg_line")
        lx, ly = pts[-2], pts[-1]
        c.create_oval(lx - 4, ly - 4, lx + 4, ly + 4, fill=T["up"], outline="#ffffff", width=1, tags="ecg_dot")
        c.create_text(
            pad_l + 6, 12,
            text=f"● LIVE AD8232 • Goi #{self.last_wave_seq} ({self.last_wave_ts}) • {self.last_wave_case}",
            fill=T["up"], anchor="w", font=(FONT_SEMI, 9), tags="ecg_banner",
        )

    def _tick_ecg_smooth(self) -> None:
        self._ecg_anim_id = None
        if not self.ecg_pending:
            return
        # 20 FPS (50 ms) nhe CPU gap doi + toc do cuon tu nhien (nhanh hon khi goi 1s, khong bi cham 6x)
        eff_dt = max(0.85, min(3.2, self._ecg_pkt_dt))
        base_rate = 96.0 / eff_dt
        qlen = len(self.ecg_pending)
        if qlen > 110:
            rate = base_rate * 1.50
        elif qlen > 80:
            rate = base_rate * 1.20
        elif qlen < 14:
            rate = base_rate * 0.65
        else:
            rate = base_rate

        self._ecg_accum += rate * 0.050
        popped = int(self._ecg_accum)
        if popped > 0:
            self._ecg_accum -= popped
            for _ in range(min(popped, qlen)):
                self.ecg_ring.append(self.ecg_pending.popleft())

        if self.active_metric == "ecg_wave" and self.active_view == "terminal":
            c = self.chart_canvas
            items = c.find_withtag("ecg_line")
            wave = list(self.ecg_ring)
            if items and len(wave) >= 2:
                w = max(240, c.winfo_width())
                h = max(180, c.winfo_height())
                pad_l, pad_r, pad_t, pad_b = 14, 78, 22, 34
                pw, ph = max(50, w - pad_l - pad_r - 18), max(50, h - pad_t - pad_b)
                pts, mn, mx = self._compute_ecg_coords(wave, pad_l, pad_t, pw, ph, min(0.99, self._ecg_accum))
                c.coords(items[0], *pts)
                dots = c.find_withtag("ecg_dot")
                if dots:
                    lx, ly = pts[-2], pts[-1]
                    c.coords(dots[0], lx - 4, ly - 4, lx + 4, ly + 4)
            else:
                self._draw_main_chart()

        if self.ecg_pending:
            self._ecg_anim_id = self.root.after(50, self._tick_ecg_smooth)

    def _draw_main_chart(self) -> None:
        c = self.chart_canvas
        T = self.T
        c.delete("all")
        w = max(240, c.winfo_width())
        h = max(180, c.winfo_height())
        pad_l, pad_r, pad_t, pad_b = 14, 78, 22, 34
        pw, ph = max(50, w - pad_l - pad_r - 18), max(50, h - pad_t - pad_b)

        key, title, unit, hib, fmt = METRIC_MAP[self.active_metric]
        if key == "m1_status":
            self._draw_m1_status_view(c, T, w, h, pad_l, pad_r, pad_t, pad_b, pw, ph)
            return
        if key == "ecg_wave":
            self._draw_ecg_wave_view(c, T, w, h, pad_l, pad_r, pad_t, pad_b, pw, ph)
            return
        full_data = list(self.series[key])
        full_sids = list(self.point_sids[key])
        st = self.view_state[key]
        total_n = len(full_data)
        vis_cnt = max(1, min(st["count"], total_n)) if total_n else 0
        max_off = max(0, total_n - vis_cnt)
        if st["offset"] > max_off:
            st["offset"] = max_off
        end_idx = total_n - st["offset"]
        start_idx = max(0, end_idx - vis_cnt)
        data = full_data[start_idx:end_idx]
        sids = full_sids[start_idx:end_idx]
        self._last_bar_hits = []
        SEL_PURPLE = "#a855f7" if self.theme_name == "dark" else "#9333ea"

        # Update header strip (dua tren gia tri moi nhat toan bo)
        dir_hint = "↑ tot hon" if hib else "↓ tot hon"
        self.hdr_title_lbl.configure(text=f"{title} ({unit})  [{dir_hint}]")
        if full_data:
            cur_all = full_data[-1][1]
            prev_all = full_data[-2][1] if len(full_data) >= 2 else cur_all
            delta_all = cur_all - prev_all
            pct = (delta_all / abs(prev_all) * 100.0) if abs(prev_all) > 1e-6 else 0.0
            col_all = self._trend_color(key, delta_all)
            self.hdr_val_lbl.configure(text=f"{fmt.format(cur_all)} {unit}", fg=col_all)
            self.hdr_chg_lbl.configure(text=f"{delta_all:+.2f} ({pct:+.1f}%)", fg=col_all)
        else:
            self.hdr_val_lbl.configure(text=f"-- {unit}", fg=T["muted"])
            self.hdr_chg_lbl.configure(text="--", fg=T["muted"])
        self.hdr_meta_lbl.configure(text=f"Kenh: {self.last_grade} | Hien thi: {len(data)}/{total_n} mau | Lan chuot = Zoom, Keo = Roll")

        # Grid lines
        for i in range(5):
            y = pad_t + i * ph / 4.0
            c.create_line(pad_l, y, w - pad_r, y, fill=T["grid"], width=1)
        for i in range(6):
            x = pad_l + i * pw / 5.0
            c.create_line(x, pad_t, x, h - pad_b, fill=T["grid"], width=1)

        # Watermark mo o giua bieu do (giong anh TradingView)
        wm_col = "#161c29" if self.theme_name == "dark" else "#e2e8f0"
        c.create_text(pad_l + pw / 2, pad_t + ph / 2, text=title, fill=wm_col, font=(FONT_DISP, 42, "bold"))

        if not data:
            c.create_text(pad_l + pw / 2, pad_t + ph / 2 + 40,
                          text=f"Chua co mau. Chinh RF hoac ket noi COM de bat dau ve {title}.",
                          fill=T["muted"], font=(FONT_UI, 9))
        else:
            cur = data[-1][1]
            vals = [v for _, v in data]
            mn, mx = min(vals), max(vals)
            pad_v = max((mx - mn) * 0.16, abs(cur) * 0.05, 1.0)
            y_min, y_max = mn - pad_v, mx + pad_v
            span = max(1e-3, y_max - y_min)

            def to_y(val: float) -> float:
                return pad_t + ph - ((val - y_min) / span) * ph

            def to_x(i: int) -> float:
                return pad_l + (i * pw / max(1, len(data) - 1)) if len(data) > 1 else pad_l + pw / 2

            def y_to_val(py: float) -> float:
                ratio = max(0.0, min(1.0, (pad_t + ph - py) / max(1.0, ph)))
                return y_min + ratio * span

            # Top-left OHLC-style readout inside chart (giong CHIP · O H L C)
            o_v, h_v, l_v, c_v = vals[0], max(vals), min(vals), vals[-1]
            ohlc_col = self._trend_color(key, c_v - o_v)
            c.create_text(pad_l + 6, 12,
                          text=f"{title} · {len(data)} mau   O {fmt.format(o_v)}   H {fmt.format(h_v)}   L {fmt.format(l_v)}   C {fmt.format(c_v)}",
                          fill=ohlc_col, anchor="w", font=(FONT_SEMI, 8))

            # Y-axis labels on right (luon nam gon ben phai, khong cham cot nến & nut A)
            for i in range(5):
                val = y_max - i * span / 4.0
                y = pad_t + i * ph / 4.0
                c.create_text(w - pad_r + 8, y, text=fmt.format(val), fill=T["muted"], anchor="w", font=(FONT_UI, 8))

            # X-axis timestamps (tu can trai/phai o mep de khong bi cat chu)
            n = len(data)
            step = max(1, n // 5)
            for i in range(0, n, step):
                tx = to_x(i)
                anc = "w" if tx < pad_l + 28 else ("e" if tx > pad_l + pw - 22 else "center")
                c.create_text(tx, h - 18, text=data[i][0], fill=T["muted"], anchor=anc, font=(FONT_UI, 8))

            # Faint delta magnitude histogram at bottom (giong cot Volume)
            deltas = [abs(data[i][1] - data[i - 1][1]) if i > 0 else 0.0 for i in range(n)]
            max_d = max(deltas) if deltas else 0.0
            if max_d > 1e-6:
                hb_w = max(2.0, min(12.0, (pw / max(1, n)) * 0.55))
                vol_h = ph * 0.18
                for i, dv in enumerate(deltas):
                    if dv <= 0:
                        continue
                    bh = (dv / max_d) * vol_h
                    vx = to_x(i)
                    vcol = "#133d33" if (self._trend_color(key, data[i][1] - data[i - 1][1]) == T["up"]) else "#3f1c28"
                    if self.theme_name == "light":
                        vcol = "#bbf7d0" if (self._trend_color(key, data[i][1] - data[i - 1][1]) == T["up"]) else "#fecaca"
                    c.create_rectangle(vx - hb_w / 2, pad_t + ph - bh, vx + hb_w / 2, pad_t + ph, fill=vcol, outline="")

            # Draw series: bar (candle-like) or colored line segments
            sel_idx: Optional[int] = None
            if self.chart_style == "bar":
                bw = max(3.0, min(18.0, (pw / max(1, n)) * 0.62))
                for i, (_ts, v) in enumerate(data):
                    x = to_x(i)
                    sid_i = sids[i] if i < len(sids) else -1
                    self._last_bar_hits.append((x, bw / 2.0, sid_i))
                    prev_v = data[i - 1][1] if i > 0 else v
                    is_sel = (self.selected_sid is not None and sid_i == self.selected_sid)
                    col = SEL_PURPLE if is_sel else self._trend_color(key, v - prev_v if i > 0 else 0.0)
                    y0, y1 = to_y(prev_v), to_y(v)
                    if abs(y1 - y0) < 3:
                        y0, y1 = to_y(v) - 2, to_y(v) + 2
                    if is_sel:
                        sel_idx = i
                        c.create_line(x, pad_t, x, pad_t + ph, fill=SEL_PURPLE, dash=(4, 3), width=1.4)
                    c.create_line(x, min(y0, y1) - 3, x, max(y0, y1) + 3, fill=col, width=2 if is_sel else 1)
                    c.create_rectangle(x - bw / 2, min(y0, y1), x + bw / 2, max(y0, y1),
                                       fill=col, outline=("#ffffff" if is_sel else col), width=(2 if is_sel else 1))
            else:
                for i in range(1, n):
                    col = self._trend_color(key, data[i][1] - data[i - 1][1])
                    c.create_line(to_x(i - 1), to_y(data[i - 1][1]), to_x(i), to_y(data[i][1]), fill=col, width=2.2)
                for i, (_ts, v) in enumerate(data):
                    x, y = to_x(i), to_y(v)
                    sid_i = sids[i] if i < len(sids) else -1
                    self._last_bar_hits.append((x, 10.0, sid_i))
                    if self.selected_sid is not None and sid_i == self.selected_sid:
                        sel_idx = i
                        c.create_line(x, pad_t, x, pad_t + ph, fill=SEL_PURPLE, dash=(4, 3), width=1.4)
                        c.create_oval(x - 5, y - 5, x + 5, y + 5, fill=SEL_PURPLE, outline="#ffffff", width=1.5)

            # Neu dang chon 1 moc thoi gian -> hien gia tri ngay tren cot tim + nhan truc X + the TX/RX song song!
            if sel_idx is not None:
                sx = to_x(sel_idx)
                sel_val = data[sel_idx][1]
                sel_y_top = min(to_y(sel_val), to_y(data[sel_idx - 1][1]) if sel_idx > 0 else to_y(sel_val))
                badge_y = max(pad_t + 12, sel_y_top - 16)
                val_txt = f"{fmt.format(sel_val)} {unit}"
                c.create_rectangle(sx - 40, badge_y - 10, sx + 40, badge_y + 10, fill=SEL_PURPLE, outline="#ffffff", width=1.2)
                c.create_text(sx, badge_y, text=val_txt, fill="#ffffff", font=(FONT_SEMI, 8))
                c.create_rectangle(sx - 30, h - pad_b + 3, sx + 30, h - 2, fill=SEL_PURPLE, outline=SEL_PURPLE)
                c.create_text(sx, h - 12, text=data[sel_idx][0], fill="#ffffff", font=(FONT_SEMI, 8))
            if self.selected_sid is not None and self.selected_sid in self.sample_snapshots:
                snap = self.sample_snapshots[self.selected_sid]
                bw_txt = f"{snap['bw'] / 1000:g} kHz"
                pkt_txt = "220B ECG" if snap["pkt"] == 2 else "32B Vitals"
                mission_txt = snap.get("mission", f"M{self.active_preset}")
                bat_txt = snap.get("bat_mode", "NORMAL")
                box_bg = "#2e1065" if self.theme_name == "dark" else "#f3e8ff"
                box_fg = "#f5f3ff" if self.theme_name == "dark" else "#3b0764"
                head_fg = "#e9d5ff" if self.theme_name == "dark" else "#6b21a8"
                bx1, bx2 = pad_l + 6, min(w - pad_r - 8, pad_l + 610)
                c.create_rectangle(bx1, 42, bx2, 98, fill=box_bg, outline=SEL_PURPLE, width=1.5)
                c.create_text(bx1 + 10, 54,
                              text=f"MOC {snap['ts']}  |  {mission_txt}  •  PIN: {bat_txt}  |  SF{snap['sf']} • {bw_txt} • CR 4/{snap['cr']} • Pre {snap['pre']}",
                              fill=head_fg, anchor="w", font=(FONT_SEMI, 8))
                mid_x = (bx1 + bx2) / 2
                c.create_line(mid_x, 65, mid_x, 94, fill=SEL_PURPLE, width=1)
                c.create_text(bx1 + 10, 74, text=f"TX (F412): +{snap['tx_pwr']} dBm  /  {snap['tx_ocp']} mA",
                              fill="#fdba74" if self.theme_name == "dark" else "#c2410c", anchor="w", font=(FONT_SEMI, 8))
                c.create_text(bx1 + 10, 88, text=f"Goi: {pkt_txt}  •  Period: {snap['tx_per']} ms",
                              fill=box_fg, anchor="w", font=(FONT_UI, 8))
                c.create_text(mid_x + 10, 74, text=f"RX (F103): ACK +{snap['rx_pwr']} dBm  /  {snap['rx_ocp']} mA",
                              fill="#93c5fd" if self.theme_name == "dark" else "#1d4ed8", anchor="w", font=(FONT_SEMI, 8))
                c.create_text(mid_x + 10, 88, text=f"Timeout: {snap['rx_to']} ms",
                              fill=box_fg, anchor="w", font=(FONT_UI, 8))

            # Purple Moving Average curve (SMA 10 - giong duong tim anh TradingView)
            sma_pts: List[float] = []
            win = 10
            for i in range(n):
                s_i = max(0, i - win + 1)
                avg_v = sum(data[j][1] for j in range(s_i, i + 1)) / float(i - s_i + 1)
                sma_pts.extend([to_x(i), to_y(avg_v)])
            if len(sma_pts) >= 4:
                sma_col = "#7c6df0" if self.theme_name == "dark" else "#6d28d9"
                c.create_line(*sma_pts, fill=sma_col, width=2.0, smooth=True)
                last_sma = sum(data[j][1] for j in range(max(0, n - win), n)) / float(min(n, win))
                c.create_text(pad_l + 6, 28, text=f"SMA {min(n, win)}  {fmt.format(last_sma)}", fill=sma_col, anchor="w", font=(FONT_SEMI, 8))

            # Nut gia tri hien tai ben truc phai
            cur_y = to_y(cur)
            cur_col = self._trend_color(key, (data[-1][1] - data[-2][1]) if n >= 2 else 0.0)
            c.create_line(pad_l, cur_y, w - pad_r, cur_y, fill=cur_col, dash=(4, 4), width=1)
            c.create_rectangle(w - pad_r + 4, cur_y - 10, w - 2, cur_y + 10, fill=cur_col, outline=cur_col)
            c.create_text(w - pad_r + 8, cur_y, text=fmt.format(cur), fill="#ffffff", anchor="w", font=(FONT_SEMI, 8))

            # Crosshair live Y-value & X-timestamp pills
            if self._hover_xy:
                hx, hy = self._hover_xy
                if pad_l <= hx <= w - pad_r and pad_t <= hy <= h - pad_b:
                    hv = y_to_val(hy)
                    c.create_rectangle(w - pad_r + 2, hy - 9, w - 2, hy + 9, fill=T["panel2"], outline=T["border"])
                    c.create_text(w - pad_r + 6, hy, text=fmt.format(hv), fill=T["fg"], anchor="w", font=(FONT_SEMI, 8))
                    idx = int(round(((hx - pad_l) / max(1.0, pw)) * max(0, n - 1)))
                    idx = max(0, min(n - 1, idx))
                    c.create_rectangle(hx - 28, h - pad_b + 3, hx + 28, h - 2, fill=T["panel2"], outline=T["border"])
                    c.create_text(hx, h - 12, text=data[idx][0], fill=T["fg"], font=(FONT_SEMI, 7))

        # Render user drawings (always on top)
        all_draws = list(self.drawings[key])
        if self._drag_drawing:
            all_draws.append(self._drag_drawing)
        for dr in all_draws:
            pts = [(px * w, py * h) for (px, py) in dr["pts"]]
            if dr["tool"] == "hline" and len(pts) == 2:
                c.create_line(0, pts[0][1], w - pad_r, pts[0][1], fill=T["draw"], width=1.8, dash=(6, 3))
            elif len(pts) >= 2:
                flat = [coord for p in pts for coord in p]
                c.create_line(*flat, fill=T["draw"], width=2.0, capstyle="round", joinstyle="round")

        # Crosshair hover
        if self._hover_xy:
            hx, hy = self._hover_xy
            if pad_l <= hx <= w - pad_r and pad_t <= hy <= h - pad_b:
                c.create_line(hx, pad_t, hx, h - pad_b, fill=T["muted"], dash=(2, 4), width=1)
                c.create_line(pad_l, hy, w - pad_r, hy, fill=T["muted"], dash=(2, 4), width=1)

    # ------------------------------------------------------------------ RF & COM
    def refresh_ports(self) -> None:
        if not HAS_SERIAL or serial is None:
            self.port_devices = []
            self.port_cb["values"] = []
            self.port_var.set("Khong co pyserial")
            self.port2_cb["values"] = ["Khong dung"]
            self.port2_var.set("Khong dung")
            if not self.worker.connected:
                self.status_lbl.configure(text="Khong COM (UI san sang)", fg=self.T["warn"])
            return
        try:
            ports = list(serial.tools.list_ports.comports())
        except Exception as exc:
            ports = []
            self._append_log("ERR", f"[{time.strftime('%H:%M:%S')}] Loi quet COM: {exc}")
        self.port_devices = [p.device for p in ports]
        labels = [f"{p.device} - {p.description}" for p in ports]
        self.port_cb["values"] = labels
        if labels:
            if not self.port_var.get() or self.port_var.get() not in labels:
                self.port_cb.current(0)
        else:
            self.port_var.set("Chua co cong COM")
            if not self.worker.connected:
                self.status_lbl.configure(text="Khong COM (UI san sang)", fg=self.T["warn"])
        p2_vals = ["Khong dung"] + self.port_devices
        self.port2_cb["values"] = p2_vals
        if self.port2_var.get() not in p2_vals:
            self.port2_var.set("Khong dung")

    def _parse_rf_split(self) -> Dict[str, int]:
        bw_map = {"62.5 kHz": 62500, "125 kHz": 125000, "250 kHz": 250000, "500 kHz": 500000}
        sf = int(self.rf_sf_var.get())
        bw = bw_map.get(self.rf_bw_var.get(), 125000)
        cr = int(self.rf_cr_var.get().split("/")[1])
        pre = int(self.rf_pre_var.get())
        tx_pwr = int(self.tx_pwr_var.get())
        tx_ocp = int(self.tx_ocp_var.get())
        tx_pkt_str = self.tx_pkt_var.get()
        pkt = 2 if tx_pkt_str.startswith("220") else (3 if tx_pkt_str.startswith("8") else 1)
        try:
            tx_per = max(400, min(30000, int(self.tx_per_var.get().strip())))
        except Exception:
            tx_per = 4500
        rx_pwr = int(self.rx_pwr_var.get())
        rx_ocp = int(self.rx_ocp_var.get())
        try:
            rx_to = max(4000, min(61500, int(self.rx_to_var.get().strip())))
        except Exception:
            rx_to = tx_per * 2 + 1500
        try:
            tx_bat_mah = max(100, min(50000, int(self.tx_bat_mah_var.get().strip())))
        except Exception:
            tx_bat_mah = 900
        return {
            "sf": sf, "bw": bw, "cr": cr, "pre": pre,
            "tx_pwr": tx_pwr, "tx_ocp": tx_ocp, "pkt": pkt, "tx_per": tx_per,
            "rx_pwr": rx_pwr, "rx_ocp": rx_ocp, "rx_to": rx_to,
            "tx_bat_mah": tx_bat_mah,
        }

    def _update_rf_preview(self, commit: bool = False) -> None:
        cfg = self._parse_rf_split()
        pkt_bytes = 220 if cfg["pkt"] == 2 else (8 if cfg["pkt"] == 3 else 32)
        m_tx = calc_lora_metrics(cfg["sf"], cfg["bw"], cfg["cr"], pkt_bytes, cfg["tx_pwr"], cfg["pre"], cfg["tx_per"])
        m_rx = calc_lora_metrics(cfg["sf"], cfg["bw"], cfg["cr"], 8, cfg["rx_pwr"], cfg["pre"], cfg["tx_per"])
        if not commit:
            # Chi hien canh bao chua ap dung; KHONG cap nhat bang stats/bieu do cho toi khi bam GUI CAU HINH TX/RX!
            if not m_tx["period_ok"]:
                self.sum_warn_lbl.configure(text=f"CANH BAO: Period < {m_tx['min_period_ms']} ms!")
            else:
                self.sum_warn_lbl.configure(text="* Da sua nhap — bam GUI TX / RX / DONG BO de ap dung")
            return

        self.last_rf_metrics = m_tx
        bat_mah = cfg.get("tx_bat_mah", 900)
        rem_h_tx = round((bat_mah * 0.85) / max(0.01, float(m_tx["i_tot_ma"])), 1)
        m_tx["tx_bat_mah"] = bat_mah
        m_tx["rem_h_tx"] = rem_h_tx
        self._stat_cells["pwr"][0].configure(text=f"+{cfg['tx_pwr']}/{cfg['tx_ocp']}")
        self._stat_cells["pwr"][1].configure(text=f"+{cfg['rx_pwr']}/{cfg['rx_ocp']}")
        self._stat_cells["toa"][0].configure(text=f"{m_tx['toa_ms']} ms")
        self._stat_cells["toa"][1].configure(text=f"{m_tx['toa_ack_ms']} ms")
        self._stat_cells["lb"][0].configure(text=f"{m_tx['link_budget_db']} dB")
        self._stat_cells["lb"][1].configure(text=f"{m_rx['link_budget_db']} dB")
        self._stat_cells["sens"][0].configure(text=f"{pkt_bytes}B/{cfg['tx_per']}")
        self._stat_cells["sens"][1].configure(text=f"{m_tx['sens_dbm']}/{m_tx['snr_limit']}")
        self._stat_cells["rate"][0].configure(text=f"{m_tx['duty_pct']}%")
        self._stat_cells["rate"][1].configure(text=f"{m_tx['rb_bps']} bps")
        self._stat_cells["bat"][0].configure(text=f"~{m_tx['i_tot_ma']} mA")
        self._stat_cells["bat"][1].configure(text=f"{rem_h_tx}h/{bat_mah}")
        if m_tx["period_ok"]:
            self.sum_warn_lbl.configure(text="")
        else:
            self.sum_warn_lbl.configure(text=f"CANH BAO: Period < {m_tx['min_period_ms']} ms!")
        # Chi day gia tri moi len bieu do khi nguoi dung da bam GUI CAU HINH TX/RX (hoac DONG BO)
        if not self.worker.connected:
            ts = datetime.now().strftime("%H:%M:%S")
            changed = any(
                (not self.series[k] or abs(self.series[k][-1][1] - float(v)) > 1e-6)
                for k, v in [("toa_ms", m_tx["toa_ms"]), ("sens_dbm", m_tx["sens_dbm"]),
                             ("lb_db", m_tx["link_budget_db"]), ("duty_pct", m_tx["duty_pct"]),
                             ("i_ma", m_tx["i_tot_ma"]), ("rem_h", rem_h_tx)]
            )
            if changed:
                sid = self._new_sample_snapshot(f"M{self.active_preset}" if self.worker.custom_th is None else "CUSTOM", ts)
                for k, v in [("toa_ms", m_tx["toa_ms"]), ("sens_dbm", m_tx["sens_dbm"]),
                             ("lb_db", m_tx["link_budget_db"]), ("duty_pct", m_tx["duty_pct"]),
                             ("i_ma", m_tx["i_tot_ma"]), ("rem_h", rem_h_tx)]:
                    self._push_metric(k, v, ts, sid)
            self._refresh_watchlist()
            self._draw_main_chart()

    def _apply_matrix_profile(self, mode: int, bat_name: str, send_serial: bool = True) -> None:
        old_cfg = self._parse_rf_split()
        bm = BATTERY_MATRIX.get(bat_name, BATTERY_MATRIX["Khong gioi han (Raw)"])
        pr = bm.get(mode, bm[1])
        bw_lbl = {62500: "62.5 kHz", 125000: "125 kHz", 250000: "250 kHz", 500000: "500 kHz"}[pr["bw"]]
        self.rf_sf_var.set(str(pr["sf"]))
        self.rf_bw_var.set(bw_lbl)
        self.rf_cr_var.set(f"4/{pr['cr']}")
        self.rf_pre_var.set(str(pr["pre"]))
        self.tx_pwr_var.set(str(pr["pwr"]))
        self.tx_ocp_var.set(str(pr["ocp"]))
        self.tx_pkt_var.set("220B ECG" if pr["pkt"] == 2 else ("8B Status" if pr["pkt"] == 3 else "32B Vitals"))
        self.tx_per_var.set(str(pr["per"]))
        self.rx_to_var.set(str(pr["per"] * 2 + 1500))
        self._update_rf_preview(commit=send_serial)

        cfg = self._parse_rf_split()
        changed_keys = [k for k in ("sf", "bw", "cr", "pre", "tx_pwr", "tx_ocp", "pkt", "tx_per", "rx_to") if old_cfg.get(k) != cfg.get(k)]
        if changed_keys:
            self._flash_changed_fields(changed_keys)
        short_bm = bat_name.split(" ")[0]
        label = f"M{mode} [{short_bm}]"
        self._record_cfg_history(label, cfg)
        if send_serial:
            if bat_name == "Khong gioi han (Raw)":
                self._send_cmd(str(mode))
                self._send_to_second_port(str(mode))
            else:
                tx_cmd = f"\nCFG:{cfg['sf']},{cfg['bw']},{cfg['cr']},{cfg['tx_pwr']},{cfg['tx_ocp']},{cfg['pre']},{cfg['tx_per']},{cfg['pkt']}\n"
                if self._send_to_second_port(tx_cmd):
                    rx_per = max(400, min(30000, int((cfg["rx_to"] - 1500) / 2)))
                    rx_cmd = f"\nCFG:{cfg['sf']},{cfg['bw']},{cfg['cr']},{cfg['rx_pwr']},{cfg['rx_ocp']},{cfg['pre']},{rx_per},{cfg['pkt']}\n"
                    self._send_cmd(rx_cmd)
                else:
                    self._send_cmd(tx_cmd)

    def _on_battery_mode_select(self) -> None:
        if self.tx_auto_bat_on:
            self._append_log("INFO", f"[{time.strftime('%H:%M:%S')}] Dang bat Auto Pin — da khoa chinh tay Mode pin.")
            return
        self._apply_matrix_profile(self.active_preset, self.tx_bat_mode_var.get(), send_serial=True)

    def _send_to_tx_preferred(self, cmd: str) -> None:
        if not self._send_to_second_port(cmd):
            self._send_cmd(cmd)

    def _refresh_tx_flag_buttons(self) -> None:
        T = self.T
        if self.tx_auto_bat_on:
            self.auto_bat_btn.configure(text="Auto Pin: ON (a)", bg=T["up"], fg="#ffffff", activebackground=T["up"], activeforeground="#ffffff")
            self.auto_lock_lbl.configure(text="🔒 Auto Pin ON: da khoa Mode pin & thong so (*)")
        else:
            self.auto_bat_btn.configure(text="Auto Pin: OFF (a)", bg=T["btn_bg"], fg=T["muted"], activebackground=T["sel_bg"], activeforeground=T["fg"])
            self.auto_lock_lbl.configure(text="")
        if self.tx_ecg_alert_on:
            self.ecg_alert_btn.configure(text="ECG Alert: ON (e)", bg=T["down"], fg="#ffffff", activebackground=T["down"], activeforeground="#ffffff")
        else:
            self.ecg_alert_btn.configure(text="ECG Alert: OFF (e)", bg=T["btn_bg"], fg=T["muted"], activebackground=T["sel_bg"], activeforeground=T["fg"])
        # Cap nhat 2 khung Adaptive Embedded & Energy-Aware (phan anh TRUNG THUC trang thai that tu TX!)
        if hasattr(self, "adr_toggle_btn"):
            if self.tx_adr_on:
                if self.tx_adr_hw_confirmed is True:
                    self.adr_toggle_btn.configure(text="Auto ADR: ON ✓ (TX)", bg=T["accent"], fg="#ffffff")
                else:
                    self.adr_toggle_btn.configure(text="Auto ADR: ⏳ DONG BO", bg=T["warn"], fg="#ffffff")
            else:
                if self.tx_adr_hw_confirmed is True:
                    self.adr_toggle_btn.configure(text="Auto ADR: ⏳ TAT TX", bg=T["warn"], fg="#ffffff")
                else:
                    self.adr_toggle_btn.configure(text="Auto ADR: OFF (d)", bg=T["btn_bg"], fg=T["muted"])
            stop_active = self.tx_stop_on or (self.tx_auto_bat_on and not self.tx_ecg_alert_on)
            self.stop_toggle_btn.configure(
                text=f"STOP: {'ON' if stop_active else 'OFF'} (p)",
                bg=T["up"] if stop_active else T["btn_bg"],
                fg="#ffffff" if stop_active else T["muted"],
            )
            self.lo_toggle_btn.configure(
                text=f"LO±: {'ON' if self.tx_auto_lo_on else 'OFF'} (l)",
                bg=T["warn"] if self.tx_auto_lo_on else T["btn_bg"],
                fg="#ffffff" if self.tx_auto_lo_on else T["muted"],
            )
            bm_short = self.tx_bat_mode_var.get().split(" ")[0]
            if self.tx_ecg_alert_on:
                bm_short = "ALERT"
            mcu_s = "STOP (~45µA)" if stop_active else "Idle __WFI (~6mA)"
            ecg_s = "OFF (<1µA)" if bm_short in ("POWER_SAVE", "CRITICAL") else "Duty/ON"
            cfg_now = self._parse_rf_split()
            mah_now = cfg_now.get("tx_bat_mah", 900)
            i_now = float(self.last_rf_metrics.get("i_tot_ma", 0.0) or 0.0)
            rem_s = f"{(mah_now * 0.85) / i_now:.1f}h" if i_now > 0.01 else "--"
            self.en_info_lbl.configure(
                text=f"Pin: {bm_short} ({mah_now}mAh ≈ {rem_s})  •  MCU: {mcu_s}  •  LoRa: Sleep  •  ECG: {ecg_s}"
            )
            # Mau sac truc quan theo trang thai ADR & quyen dieu khien hien tai
            st_colors = {
                "S0_ULTRA_LOW": "#64748b",
                "S1_NORMAL":    T["up"],
                "S2_ADAPTIVE":  T["info"],
                "S3_ROBUST":    T["warn"],
                "S4_RECOVERY":  T["down"],
            }
            base_st = self.adr_state_str.split(" ")[0]
            st_col = T["down"] if "ROLLBACK" in self.adr_state_str else st_colors.get(base_st, T["info"])
            self.adr_state_lbl.configure(text=self.adr_state_str, fg="#ffffff", bg=st_col)
            self.adr_card.configure(highlightbackground=st_col)
            self.adr_info_lbl.configure(text=self.adr_metrics_str)
            self.adr_trans_lbl.configure(text=self.adr_last_trans, fg=st_col)

            en_col = T["down"] if bm_short == "ALERT" else (T["warn"] if bm_short in ("POWER_SAVE", "CRITICAL") else T["up"])
            self.en_card.configure(highlightbackground=en_col)
            ctrls = []
            if self.tx_adr_on:
                ctrls.append("AUTO ADR")
            if self.tx_auto_bat_on:
                ctrls.append("AUTO PIN")
            if self.tx_ecg_alert_on:
                ctrls.append("ALERT")
            ctrl_txt = " + ".join(ctrls) if ctrls else "THU CONG"
            self.en_ctrl_lbl.configure(text=f"Dieu khien: {ctrl_txt}  •  Muc tieu: min E_success, giu PDR10", fg=en_col)
        # Khoa/mo khoa toan bo Mode pin va thong so thiet ke ben phai khi bat Auto Pin HOAC Auto ADR
        lock_design = self.tx_auto_bat_on or self.tx_adr_on
        if lock_design:
            who = "Auto ADR + Pin" if (self.tx_adr_on and self.tx_auto_bat_on) else ("Auto ADR" if self.tx_adr_on else "Auto Pin")
            self.auto_lock_lbl.configure(text=f"🔒 {who} ON: da khoa chinh tay thong so (*)")
        else:
            self.auto_lock_lbl.configure(text="")
        cb_state = "disabled" if lock_design else "readonly"
        w_state = "disabled" if lock_design else "normal"
        for cb in self._bat_lock_combos:
            cb.configure(state=cb_state)
        for w in self._bat_lock_widgets:
            w.configure(state=w_state)
        for pb in self._preset_btns.values():
            pb.configure(state=w_state)

    def _build_tx_ctrl_flags(self) -> int:
        flags = 0
        if self.tx_adr_on:
            flags |= 0x01  # CFG_CTRL_ADR
        if self.tx_auto_bat_on:
            flags |= 0x02  # CFG_CTRL_AUTO_BAT
        if self.tx_ecg_alert_on:
            flags |= 0x04  # CFG_CTRL_ALERT
        if self.tx_stop_on:
            flags |= 0x08  # CFG_CTRL_STOP
        if self.tx_auto_lo_on:
            flags |= 0x10  # CFG_CTRL_AUTO_LO
        return flags

    def _send_tx_ctrl_ota(self, single_char: str) -> None:
        # Neu co COM phu noi thang TX -> gui phim don truc tiep; nguoc lai gui OTA CTRL:<flags> qua RX!
        if self._send_to_second_port(single_char):
            return
        flags = self._build_tx_ctrl_flags()
        self._send_cmd(f"\nCTRL:{flags}\n")

    def _toggle_tx_auto_bat(self) -> None:
        self.tx_auto_bat_on = not self.tx_auto_bat_on
        self._update_rf_preview(commit=True)
        self._refresh_tx_flag_buttons()
        cfg = self._parse_rf_split()
        self._record_cfg_history(f"AUTO PIN {'ON' if self.tx_auto_bat_on else 'OFF'} [{cfg['tx_bat_mah']}mAh]", cfg)
        self._send_tx_ctrl_ota("a")
        self._append_log("INFO", f"[{time.strftime('%H:%M:%S')}] Auto Battery Manager: {'ON' if self.tx_auto_bat_on else 'OFF'} (OTA CTRL -> TX)")

    def _toggle_tx_ecg_alert(self) -> None:
        self.tx_ecg_alert_on = not self.tx_ecg_alert_on
        self._update_rf_preview(commit=True)
        self._refresh_tx_flag_buttons()
        cfg = self._parse_rf_split()
        self._record_cfg_history(f"ALERT {'ON' if self.tx_ecg_alert_on else 'OFF'} [{cfg['tx_bat_mah']}mAh]", cfg)
        self._send_tx_ctrl_ota("e")
        self._append_log("INFO", f"[{time.strftime('%H:%M:%S')}] ECG Alert: {'ON' if self.tx_ecg_alert_on else 'OFF'} (OTA CTRL -> TX)")

    def _toggle_tx_adr(self) -> None:
        self.tx_adr_on = not self.tx_adr_on
        if self.tx_adr_on:
            self._last_adr_hist_state = ""
        self._update_rf_preview(commit=True)
        self._refresh_tx_flag_buttons()
        cfg = self._parse_rf_split()
        self._record_cfg_history(f"ADR {'ON' if self.tx_adr_on else 'OFF'} [{cfg['tx_bat_mah']}mAh]", cfg)
        self._send_tx_ctrl_ota("d")
        self._append_log("INFO", f"[{time.strftime('%H:%M:%S')}] Adaptive ADR Engine (S0..S4): {'ON' if self.tx_adr_on else 'OFF'} (OTA CTRL -> TX)")

    def _toggle_tx_stop(self) -> None:
        self.tx_stop_on = not self.tx_stop_on
        self._refresh_tx_flag_buttons()
        cfg = self._parse_rf_split()
        self._record_cfg_history(f"STOP {'ON' if self.tx_stop_on else 'OFF'}", cfg)
        self._send_tx_ctrl_ota("p")
        self._append_log("INFO", f"[{time.strftime('%H:%M:%S')}] STOP Mode (RTC LSI): {'ON' if self.tx_stop_on else 'OFF'} (OTA CTRL -> TX)")

    def _toggle_tx_auto_lo(self) -> None:
        self.tx_auto_lo_on = not self.tx_auto_lo_on
        self._refresh_tx_flag_buttons()
        cfg = self._parse_rf_split()
        self._record_cfg_history(f"LO± {'ON' if self.tx_auto_lo_on else 'OFF'}", cfg)
        self._send_tx_ctrl_ota("l")
        self._append_log("INFO", f"[{time.strftime('%H:%M:%S')}] Auto Lead-Off (PC0/PC14): {'ON' if self.tx_auto_lo_on else 'OFF'} (OTA CTRL -> TX)")

    def _auto_set_period(self) -> None:
        if self.tx_auto_bat_on:
            return
        cfg = self._parse_rf_split()
        m = calc_lora_metrics(cfg["sf"], cfg["bw"], cfg["cr"], 220 if cfg["pkt"] == 2 else (8 if cfg["pkt"] == 3 else 32), cfg["tx_pwr"], cfg["pre"], cfg["tx_per"])
        self.tx_per_var.set(str(m["min_period_ms"]))
        self.rx_to_var.set(str(m["min_period_ms"] * 2 + 1500))
        self._update_rf_preview()

    def _record_cfg_history(self, target: str, cfg: Dict[str, int]) -> None:
        pkt_txt = "220B ECG" if cfg["pkt"] == 2 else ("8B Status" if cfg["pkt"] == 3 else "32B Vitals")
        bw_txt = f"{cfg['bw'] / 1000:g} kHz"
        if target.startswith("RX"):
            tag = "hist_rx"
        elif target.startswith("TX"):
            tag = "hist_tx"
        else:
            tag = "hist_both"
        ota_init = "⏳ Cho TX..." if self.worker.connected else "--"
        if self.worker.connected:
            tag = "ota_pending"
        self._last_hist_item = self.hist_tree.insert("", 0, values=(
            time.strftime("%H:%M:%S"), target, ota_init, f"SF{cfg['sf']}", bw_txt, f"4/{cfg['cr']}",
            cfg["pre"], f"+{cfg['tx_pwr']}", f"+{cfg['rx_pwr']}", pkt_txt, f"{cfg['tx_per']}ms", f"{cfg['rx_to']}ms",
        ), tags=(tag,))
        if self.rec_active:
            self._write_rec_row(f"CFG:{target}", None)
        kids = self.hist_tree.get_children()
        if len(kids) > 200:
            self.hist_tree.delete(kids[-1])

    def _send_to_second_port(self, cmd: str) -> bool:
        if not HAS_SERIAL or serial is None:
            return False
        p2 = self.port2_var.get()
        if not p2 or p2 == "Khong dung" or p2 == self.worker.port_name:
            return False
        try:
            with serial.Serial(p2, 115200, timeout=0.2) as s2:
                s2.write(cmd.encode("ascii"))
                s2.flush()
            self._append_log("INFO", f"[{time.strftime('%H:%M:%S')}] Gui COM phu {p2}: {cmd.strip()}")
            return True
        except Exception as exc:
            self._append_log("ERR", f"[{time.strftime('%H:%M:%S')}] Loi COM phu {p2}: {exc}")
            return False

    def _refresh_preset_buttons(self) -> None:
        T = self.T
        for m, b in self._preset_btns.items():
            if m == self.active_preset:
                b.configure(bg=T["accent"], fg="#ffffff", activebackground=T["accent"], activeforeground="#ffffff")
            else:
                b.configure(bg=T["btn_bg"], fg=T["btn_fg"], activebackground=T["sel_bg"], activeforeground=T["fg"])

    def _select_preset(self, mode: int) -> None:
        self.worker.custom_th = None
        self.active_preset = mode
        self._refresh_preset_buttons()
        self._refresh_tx_flag_buttons()
        # M1/M2/M3 luon bi gioi han ben trong Mode pin dang chon!
        self._apply_matrix_profile(mode, self.tx_bat_mode_var.get(), send_serial=True)

    def _update_custom_th(self, cfg: Dict[str, int]) -> None:
        pkt_bytes = 220 if cfg["pkt"] == 2 else 32
        m = calc_lora_metrics(cfg["sf"], cfg["bw"], cfg["cr"], pkt_bytes, cfg["tx_pwr"], cfg["pre"], cfg["tx_per"])
        self.worker.custom_th = {
            "name": f"CUSTOM SF{cfg['sf']}/{cfg['bw'] / 1000:g}k/4_{cfg['cr']}",
            "rssi_sens": m["sens_dbm"],
            "rssi_stable": round(m["sens_dbm"] + 12.0, 1),
            "snr_limit": m["snr_limit"],
            "snr_stable": round(m["snr_limit"] + 8.0, 1),
            "pdr_stable": 95.0,
            "crc_max_pct": 2.0,
            "max_gap_ms": cfg["rx_to"],
        }

    def _apply_tx_rf(self) -> None:
        cfg = self._parse_rf_split()
        m = calc_lora_metrics(cfg["sf"], cfg["bw"], cfg["cr"], 220 if cfg["pkt"] == 2 else (8 if cfg["pkt"] == 3 else 32), cfg["tx_pwr"], cfg["pre"], cfg["tx_per"])
        if not m["period_ok"]:
            cfg["tx_per"] = m["min_period_ms"]
            self.tx_per_var.set(str(cfg["tx_per"]))
        self._update_custom_th(cfg)
        self._update_rf_preview(commit=True)
        self._record_cfg_history("TX (F412)", cfg)
        cmd = f"\nCFG:{cfg['sf']},{cfg['bw']},{cfg['cr']},{cfg['tx_pwr']},{cfg['tx_ocp']},{cfg['pre']},{cfg['tx_per']},{cfg['pkt']}\n"
        if not self._send_to_second_port(cmd):
            self._send_cmd(cmd)

    def _apply_rx_rf(self) -> None:
        cfg = self._parse_rf_split()
        rx_per = max(400, min(30000, int((cfg["rx_to"] - 1500) / 2)))
        self._update_custom_th(cfg)
        self._update_rf_preview(commit=True)
        self._record_cfg_history("RX (F103)", cfg)
        cmd = f"\nCFG:{cfg['sf']},{cfg['bw']},{cfg['cr']},{cfg['rx_pwr']},{cfg['rx_ocp']},{cfg['pre']},{rx_per},{cfg['pkt']}\n"
        self._send_cmd(cmd)

    def _apply_both_rf(self) -> None:
        cfg = self._parse_rf_split()
        m = calc_lora_metrics(cfg["sf"], cfg["bw"], cfg["cr"], 220 if cfg["pkt"] == 2 else (8 if cfg["pkt"] == 3 else 32), cfg["tx_pwr"], cfg["pre"], cfg["tx_per"])
        if not m["period_ok"]:
            cfg["tx_per"] = m["min_period_ms"]
            self.tx_per_var.set(str(cfg["tx_per"]))
        rx_per = max(400, min(30000, int((cfg["rx_to"] - 1500) / 2)))
        self._update_custom_th(cfg)
        self._update_rf_preview(commit=True)
        self._record_cfg_history("CA HAI", cfg)
        tx_cmd = f"\nCFG:{cfg['sf']},{cfg['bw']},{cfg['cr']},{cfg['tx_pwr']},{cfg['tx_ocp']},{cfg['pre']},{cfg['tx_per']},{cfg['pkt']}\n"
        rx_cmd = f"\nCFG:{cfg['sf']},{cfg['bw']},{cfg['cr']},{cfg['rx_pwr']},{cfg['rx_ocp']},{cfg['pre']},{rx_per},{cfg['pkt']}\n"
        if self._send_to_second_port(tx_cmd):
            self._send_cmd(rx_cmd)
        else:
            self._send_cmd(tx_cmd)

    def _rx_pref_path(self) -> str:
        return os.path.join(LOG_DIR, "rx_port_pref.json")

    def _load_rx_pref(self) -> Dict[str, str]:
        try:
            with open(self._rx_pref_path(), "r", encoding="utf-8") as f:
                d = json.load(f)
            return d if isinstance(d, dict) else {}
        except Exception:
            return {}

    def _save_rx_pref(self, port_dev: str) -> None:
        if not HAS_SERIAL or serial is None or not port_dev:
            return
        try:
            for p in serial.tools.list_ports.comports():
                if p.device == port_dev:
                    pref = {"device": p.device, "serial": str(getattr(p, "serial_number", "") or ""), "hwid": str(getattr(p, "hwid", "") or "")}
                    with open(self._rx_pref_path(), "w", encoding="utf-8") as f:
                        json.dump(pref, f, ensure_ascii=False, indent=2)
                    break
        except Exception:
            pass

    def _detect_rx_port(self) -> Tuple[Optional[str], Optional[str]]:
        """Tu dong quet & nhan dien dung cong tram RX (STM32F103), tranh chon nham TX (STM32F412)."""
        if not HAS_SERIAL or serial is None:
            return None, None
        ports = list(serial.tools.list_ports.comports())
        if not ports:
            return None, None
        pref = self._load_rx_pref()
        pref_ser = pref.get("serial", "")
        # 1) Khop ngay theo USB Serial Number da luu cua tram RX (nhanh < 5 ms)
        if pref_ser:
            rx_match = next((p.device for p in ports if str(getattr(p, "serial_number", "") or "") == pref_ser), None)
            if rx_match:
                tx_other = next((p.device for p in ports if p.device != rx_match and "0483:5740" in str(getattr(p, "hwid", ""))), None)
                return rx_match, tx_other
        # 2) Neu co tu 1 cong STM32 tro len -> do nhanh \nINFO\n (0.45s/cong) de phan biet RX vs TX
        rx_found: Optional[str] = None
        tx_found: Optional[str] = None
        for p in ports:
            try:
                s = serial.Serial(p.device, 115200, timeout=0.15, write_timeout=0.3)
                try:
                    s.dtr = False
                    time.sleep(0.03)
                    s.dtr = True
                    s.rts = True
                    s.reset_input_buffer()
                    s.write(b"\nINFO\n")
                    t0 = time.monotonic()
                    buf_lines: List[str] = []
                    while time.monotonic() - t0 < 0.45:
                        raw = s.readline()
                        if raw:
                            txt = raw.decode("utf-8", errors="replace").strip()
                            if txt:
                                buf_lines.append(txt)
                            if "@OTA" in txt or "@LORA" in txt or "[F103 RX]" in txt:
                                rx_found = p.device
                                break
                            if "[F412 TX]" in txt:
                                tx_found = p.device
                                break
                finally:
                    s.close()
            except Exception:
                continue
        if rx_found:
            return rx_found, tx_found
        # 3) Fallback: neu chi co 1 cong duy nhat va khong phai TX -> dung cong do
        if len(ports) == 1 and tx_found is None:
            return ports[0].device, None
        return None, tx_found

    def _on_connect(self, auto: bool = False) -> None:
        if not HAS_SERIAL or serial is None:
            self.status_lbl.configure(text="Khong COM (thieu pyserial)", fg=self.T["warn"])
            self._append_log("INFO", f"[{time.strftime('%H:%M:%S')}] Chua cai pyserial - van dung duoc giao dien & thiet ke RF.")
            return
        # 1 nut Ket noi thong minh: tu dong quet COM + tu dong nhan dien dung cong RX!
        self.refresh_ports()
        if not self.port_devices:
            self.status_lbl.configure(text="Khong COM (UI san sang)", fg=self.T["warn"])
            if not auto:
                self._append_log("INFO", f"[{time.strftime('%H:%M:%S')}] Chua cam COM - hay cam cap USB tram RX roi bam Ket noi.")
            return
        rx_port, tx_port = self._detect_rx_port()
        if rx_port and rx_port in self.port_devices:
            port = rx_port
            self.port_cb.current(self.port_devices.index(rx_port))
            if tx_port and tx_port in self.port_devices and self.port2_var.get() == "Khong dung":
                self.port2_var.set(tx_port)
        elif tx_port and not rx_port:
            # Chi cam TX, chua cam RX!
            self.status_lbl.configure(text=f"Chi thay TX ({tx_port}), chua thay RX!", fg=self.T["warn"])
            self._append_log("ERR", f"[{time.strftime('%H:%M:%S')}] ⚠ Phat hien {tx_port} la mach TX, CHUA thay cong USB cua tram RX! Hay cam cap USB tram RX roi bam Ket noi.")
            return
        else:
            idx = self.port_cb.current()
            if idx < 0 or idx >= len(self.port_devices):
                idx = 0
                self.port_cb.current(0)
            port = self.port_devices[idx]
        self._user_disconnected = False
        self._auto_reconn_left = 0
        ok, info = self.worker.connect(port, 115200)
        if ok:
            self._last_connected_port = port
            self._last_rx_seq = None
            self.worker.send_cmd("\nINFO\n")  # Hoi RX V2.2 cau hinh dang chay de dong bo UI ngay
            self.root.after(3500, self._check_rx_silent_after_connect)
        else:
            self.status_lbl.configure(text="Loi mo COM", fg=self.T["down"])
            self._append_log("ERR", f"[{time.strftime('%H:%M:%S')}] Khong mo duoc {port}: {info}")

    def _check_rx_silent_after_connect(self) -> None:
        if self.worker.connected and getattr(self.worker, "_rx_lines_since_connect", 0) == 0:
            self.worker.pulse_dtr_wake()

    def _on_disconnect(self) -> None:
        self._user_disconnected = True
        self._auto_reconn_left = 0
        self.worker.disconnect()

    def _try_auto_reconnect(self) -> None:
        if self._user_disconnected or self.worker.connected or self._auto_reconn_left <= 0:
            return
        self._auto_reconn_left -= 1
        self.refresh_ports()
        target = self._last_connected_port
        if target and target in self.port_devices:
            idx = self.port_devices.index(target)
            self.port_cb.current(idx)
            ok, _info = self.worker.connect(target, 115200)
            if ok:
                self._auto_reconn_left = 0
                self._last_rx_seq = None
                self.worker.send_cmd("\nINFO\n")
                self.root.after(3500, self._check_rx_silent_after_connect)
                self._append_log("INFO", f"[{time.strftime('%H:%M:%S')}] ✓ Tu dong ket noi lai {target} thanh cong!")
                return
        if self._auto_reconn_left > 0:
            self.root.after(2500, self._try_auto_reconnect)

    def _on_retry_link(self) -> None:
        # Nut Retry THUC (khong phong bat):
        #  - Neu dang ket noi COM: gui lenh \nRETRY\n xuong RX de reset mem SX1278 (LNA/AGC/FIFO) ngay lap tuc
        #  - Neu mat cong COM: tu dong quet lai COM va ket noi lai trong 1 cu bam!
        if self.worker.connected and self.worker.ser is not None:
            ok, err = self.worker.send_cmd("\nRETRY\n")
            if ok:
                ts = time.strftime("%H:%M:%S")
                self.foot_lbl.configure(text=f"↻ [{ts}] Da gui RETRY -> RX dang reset mem SX1278 & bat lai song...")
                self._append_log("INFO", f"[{ts}] ↻ RETRY: Gui lenh RE-ARM SX1278 xuong RX (giu nguyen cau hinh)")
                return
            self._append_log("ERR", f"[{time.strftime('%H:%M:%S')}] COM bi ngat ({err}) -> tu dong quet & ket noi lai...")
            self.worker.disconnect()
        self.refresh_ports()
        if self.port_devices:
            self._on_connect()
        else:
            self._append_log("ERR", f"[{time.strftime('%H:%M:%S')}] ↻ RETRY: Khong tim thay cong COM nao — kiem tra cap USB RX!")

    def _send_cmd(self, cmd: str) -> None:
        ok, err = self.worker.send_cmd(cmd)
        if not ok:
            self._append_log("ERR", f"[{time.strftime('%H:%M:%S')}] {err}")

    # ------------------------------------------------------------------ Session Recorder (Start / Stop)
    def _toggle_recording(self) -> None:
        if self.rec_active:
            self._stop_recording()
        else:
            self._start_recording()

    def _start_recording(self) -> None:
        stamp = datetime.now().strftime("%Y%m%d_%H%M%S")
        self.rec_path = os.path.join(LOG_DIR, f"session_{stamp}.csv")
        try:
            self._rec_file = open(self.rec_path, "w", newline="", encoding="utf-8")
            self._rec_writer = csv.writer(self._rec_file)
            self._rec_writer.writerow([
                "timestamp", "elapsed_s", "event", "sf", "bw_hz", "cr", "preamble",
                "tx_pwr_dbm", "rx_pwr_dbm", "pkt_type", "period_ms", "timeout_ms",
                "toa_ms", "sens_dbm", "link_budget_db", "duty_pct",
                "seq", "grade", "rssi_dbm", "snr_db", "link_margin_db", "pdr_pct",
                "delta_ms", "i_avg_ma", "rem_h", "pc_bat_pct",
            ])
            self._rec_file.flush()
        except Exception as exc:
            messagebox.showerror("Loi ghi phien", f"Khong tao duoc file CSV:\n{exc}")
            return

        self.rec_active = True
        self.rec_start_ts = time.time()
        self.rec_rows = 0
        self._rec_rssi_vals = []
        self._rec_pdr_vals = []
        self._append_log("INFO", f"[{time.strftime('%H:%M:%S')}] BAT DAU GHI PHIEN -> {os.path.basename(self.rec_path)}")
        self.csv_lbl.configure(text=f"REC: {os.path.basename(self.rec_path)}")
        self._write_rec_row("START", None)
        self._tick_recording()

    def _write_rec_row(self, event: str, pkt: Optional[Dict[str, Any]]) -> None:
        if not self.rec_active or not self._rec_writer or not self._rec_file:
            return
        cfg = self._parse_rf_split()
        m = self.last_rf_metrics or {}
        elapsed = round(time.time() - self.rec_start_ts, 2)
        if pkt is not None:
            is_no = pkt.get("err") == "NO_LORA"
            rssi = "" if is_no else pkt.get("rssi", "")
            snr = "" if is_no else pkt.get("snr", "")
            lm = "" if is_no else pkt.get("link_margin_db", "")
            pdr = "" if is_no else pkt.get("pdr", "")
            if not is_no and isinstance(pkt.get("rssi"), (int, float)):
                self._rec_rssi_vals.append(float(pkt["rssi"]))
            if not is_no and isinstance(pkt.get("pdr"), (int, float)):
                self._rec_pdr_vals.append(float(pkt["pdr"]))
            seq = pkt.get("seq", "")
            grade = "NO_LORA" if is_no else pkt.get("link_grade", "")
            delta = pkt.get("delta_ms", "")
            i_ma = pkt.get("i_ma", "")
            rem_h = pkt.get("rem_h", "")
        else:
            seq = grade = rssi = snr = lm = pdr = delta = ""
            i_ma = m.get("i_tot_ma", "")
            rem_h = m.get("rem_h_80wh", "")

        self._rec_writer.writerow([
            datetime.now().isoformat(timespec="milliseconds"),
            elapsed, event, f"SF{cfg['sf']}", cfg["bw"], f"4/{cfg['cr']}", cfg["pre"],
            cfg["tx_pwr"], cfg["rx_pwr"], "220B" if cfg["pkt"] == 2 else "32B", cfg["tx_per"], cfg["rx_to"],
            m.get("toa_ms", ""), m.get("sens_dbm", ""), m.get("link_budget_db", ""), m.get("duty_pct", ""),
            seq, grade, rssi, snr, lm, pdr, delta, i_ma, rem_h,
            self.pc_bat_pct if self.pc_bat_pct is not None else "",
        ])
        self._rec_file.flush()
        self.rec_rows += 1

    def _tick_recording(self) -> None:
        if not self.rec_active:
            return
        sec = int(time.time() - self.rec_start_ts)
        mm, ss = divmod(sec, 60)
        self.rec_btn.configure(text=f"■ Stop  {mm:02d}:{ss:02d}", bg="#b91c1c", fg="#ffffff")
        # Khi chua cam COM -> tu chup snapshot moi giay de luu duoc duong thoi gian RF designer
        if not self.worker.connected:
            self._write_rec_row("SNAP", None)
        self._rec_timer_id = self.root.after(1000, self._tick_recording)

    def _stop_recording(self) -> None:
        if not self.rec_active:
            return
        if self._rec_timer_id:
            try:
                self.root.after_cancel(self._rec_timer_id)
            except Exception:
                pass
            self._rec_timer_id = None
        self._write_rec_row("STOP", None)
        dur = max(0.0, time.time() - self.rec_start_ts)
        self.rec_active = False
        if self._rec_file:
            try:
                self._rec_file.flush()
                self._rec_file.close()
            except Exception:
                pass
        self._rec_file = None
        self._rec_writer = None
        self.rec_btn.configure(text="● REC Start", bg=self.T["down"], fg="#ffffff")
        self.csv_lbl.configure(text=f"CSV: {os.path.basename(self.rec_path)}")

        extra = ""
        if self._rec_rssi_vals:
            avg_rssi = sum(self._rec_rssi_vals) / len(self._rec_rssi_vals)
            extra += f"\nRSSI TB: {avg_rssi:.1f} dBm"
        if self._rec_pdr_vals:
            avg_pdr = sum(self._rec_pdr_vals) / len(self._rec_pdr_vals)
            extra += f"\nPDR TB: {avg_pdr:.1f} %"
        msg = f"Da luu phien ghi: {os.path.basename(self.rec_path)}\nThoi luong: {dur:.1f}s | So dong: {self.rec_rows}{extra}"
        self._append_log("INFO", f"[{time.strftime('%H:%M:%S')}] DUNG GHI -> {os.path.basename(self.rec_path)} ({dur:.1f}s, {self.rec_rows} dong)")
        messagebox.showinfo("Da luu phien ghi thong so", msg)

    def _open_log_dir(self) -> None:
        try:
            os.startfile(LOG_DIR)
        except Exception as exc:
            messagebox.showinfo("Logs", f"{LOG_DIR}\n({exc})")

    def _append_log(self, level: str, text: str) -> None:
        self.log_text.configure(state="normal")
        self.log_text.insert("end", text + "\n", level)
        lines = int(self.log_text.index("end-1c").split(".")[0])
        if lines > 200:
            self.log_text.delete("1.0", f"{lines - 180}.0")
        self.log_text.see("end")
        self.log_text.configure(state="disabled")

    def _reset_tx_battery_clock(self) -> None:
        cfg = self._parse_rf_split()
        cap = float(cfg.get("tx_bat_mah", 900))
        self._tx_bat_cap_ref = cap
        self._tx_rem_mah = cap * 0.85
        self._update_tx_battery_clock_ui()

    def _calc_live_tx_current_ma(self) -> float:
        m = self.last_rf_metrics or {}
        base_ma = float(m.get("i_tot_ma", 0.0) or 0.0)
        if base_ma <= 0.01:
            return 0.01
        cfg = self._parse_rf_split()
        per_ms = max(100.0, float(cfg.get("tx_per", 4500)))
        toa_ms = float(m.get("toa_ms", 0.0) or 0.0)
        toa_ack = float(m.get("toa_ack_ms", 0.0) or 0.0)
        active_ms = min(per_ms, toa_ms + min(per_ms, toa_ack + 25.0))
        sleep_frac = max(0.0, (per_ms - active_ms) / per_ms)
        stop_active = self.tx_stop_on or (self.tx_auto_bat_on and not self.tx_ecg_alert_on)
        # Bu chenh lech dong MCU: Idle __WFI (6.0 mA) vs STOP Mode (0.045 mA)
        adj_ma = base_ma - (sleep_frac * (6.0 - 0.045) if stop_active else 0.0)
        bm_short = self.tx_bat_mode_var.get().split(" ")[0]
        if bm_short in ("POWER_SAVE", "CRITICAL") and not self.tx_ecg_alert_on:
            adj_ma = max(0.5, adj_ma - 0.169)  # AD8232 SDN=LOW (<1 uA)
        return max(0.2, adj_ma)

    def _update_tx_battery_clock_ui(self) -> None:
        if not hasattr(self, "bat_clock_lbl"):
            return
        cfg = self._parse_rf_split()
        cap = float(cfg.get("tx_bat_mah", 900))
        # Neu doi dung luong pin -> co gian theo cung % con lai
        if abs(cap - self._tx_bat_cap_ref) > 0.5 and self._tx_bat_cap_ref > 0:
            pct_old = max(0.0, min(1.0, self._tx_rem_mah / (self._tx_bat_cap_ref * 0.85)))
            self._tx_bat_cap_ref = cap
            self._tx_rem_mah = cap * 0.85 * pct_old
        usable = max(1.0, cap * 0.85)
        pct = max(0.0, min(100.0, (self._tx_rem_mah / usable) * 100.0))
        i_now = self._calc_live_tx_current_ma()
        rem_sec = int(max(0.0, (self._tx_rem_mah / i_now) * 3600.0))
        hh, rem = divmod(rem_sec, 3600)
        mm, ss = divmod(rem, 60)
        link_active = bool(self.worker.connected) and (self.last_grade not in ("CHO DU LIEU", "NO_LORA", "--", ""))
        T = self.T
        if link_active:
            col = T["up"] if pct > 30.0 else (T["warn"] if pct > 15.0 else T["down"])
            self.bat_clock_lbl.configure(text=f"⏱ {hh:02d}:{mm:02d}:{ss:02d} ({pct:.0f}%)", fg="#ffffff", bg=col)
        else:
            self.bat_clock_lbl.configure(text=f"⏸ {hh:02d}:{mm:02d}:{ss:02d} ({pct:.0f}%)", fg=T["muted"], bg=T["panel2"])
        self.bat_rst_btn.configure(bg=T["btn_bg"], fg=T["fg"])

    def _tick_tx_battery_countdown(self) -> None:
        link_active = bool(self.worker.connected) and (self.last_grade not in ("CHO DU LIEU", "NO_LORA", "--", ""))
        if link_active:
            i_now = self._calc_live_tx_current_ma()
            self._tx_rem_mah = max(0.0, self._tx_rem_mah - (i_now / 3600.0))
        self._update_tx_battery_clock_ui()
        self.root.after(1000, self._tick_tx_battery_countdown)

    def _update_pc_battery(self) -> None:
        info = get_pc_battery_status()
        if info["has_battery"] and info["pct"] is not None:
            self.pc_bat_pct = int(info["pct"])
            self._push_metric("pc_bat", float(self.pc_bat_pct))
            self._refresh_watchlist()
            if self.active_metric == "pc_bat":
                self._draw_main_chart()
        self.root.after(3000, self._update_pc_battery)

    def _handle_ota_status(self, ota: Dict[str, Any]) -> None:
        st = str(ota.get("state", "")).upper()
        sf = ota.get("sf", "?")
        bw_hz = int(ota.get("bw", 125000))
        bw_txt = f"{bw_hz / 1000:g}k"
        cr = ota.get("cr", "?")
        pwr = ota.get("pwr", "?")
        pkt = int(ota.get("pkt", 1))
        pkt_txt = "220B" if pkt == 2 else ("8B" if pkt == 3 else "32B")
        desc = f"SF{sf}/{bw_txt}/4_{cr}/+{pwr}dBm/{pkt_txt}"
        ts = time.strftime("%H:%M:%S")
        if st == "PENDING":
            self.ota_status_lbl.configure(text=f"⏳ [{ts}] Dang cho TX xac nhan: {desc}", fg=self.T["warn"])
            self.foot_lbl.configure(text=f"OTA PENDING ({desc}) — dang cho goi tin tiep theo tu TX...")
            self._update_hist_ota("⏳ Dang cho TX", "ota_pending", ota)
        elif st == "OK":
            self.ota_status_lbl.configure(text=f"✓ [{ts}] TX DA XAC NHAN: {desc}", fg=self.T["up"])
            self.foot_lbl.configure(text=f"OTA SYNC OK: TX & RX da chuyen sang {desc}")
            self._append_log("INFO", f"[{ts}] ✓ XAC NHAN: TX da chuyen thanh cong sang {desc}")
            self._update_hist_ota("✓ TX XAC NHAN", "ota_ok", ota)
        elif st == "TX_AUTO":
            # TX tu doi thong so qua Adaptive ADR / Auto Pin -> dong bo ngay len Frontend, nhap nhay xanh & ghi Lich su!
            old_cfg = self._parse_rf_split()
            bw_lbl = {62500: "62.5 kHz", 125000: "125 kHz", 250000: "250 kHz", 500000: "500 kHz"}.get(bw_hz, "125 kHz")
            pkt_lbl = "220B ECG" if pkt == 2 else ("8B Status" if pkt == 3 else "32B Vitals")
            per_ms = int(ota.get("per", old_cfg["tx_per"]))
            self.rf_sf_var.set(str(sf))
            self.rf_bw_var.set(bw_lbl)
            self.rf_cr_var.set(f"4/{cr}")
            self.tx_pwr_var.set(str(pwr))
            try:
                pwr_i = int(pwr)
                auto_ocp = "240" if pwr_i >= 18 else ("180" if pwr_i >= 14 else ("140" if pwr_i >= 10 else "100"))
                self.tx_ocp_var.set(auto_ocp)
            except Exception:
                pass
            if ota.get("pre") is not None:
                self.rf_pre_var.set(str(ota.get("pre")))
            self.tx_per_var.set(str(per_ms))
            self.rx_to_var.set(str(per_ms * 2 + 1500))
            self.tx_pkt_var.set(pkt_lbl)
            new_cfg = self._parse_rf_split()
            changed_keys = [k for k in ("sf", "bw", "cr", "pre", "tx_pwr", "tx_ocp", "pkt", "tx_per") if old_cfg.get(k) != new_cfg.get(k)]
            self._update_rf_preview(commit=True)
            lbl_map = {"sf": "SF", "bw": "BW", "cr": "CR", "pre": "Pre", "tx_pwr": "Pwr", "tx_ocp": "OCP", "pkt": "Goi", "tx_per": "Per"}
            chg_txt = ",".join(lbl_map[k] for k in changed_keys) if changed_keys else "ADR"
            self._record_cfg_history(f"AUTO ADR [{chg_txt}]", new_cfg)
            self._update_hist_ota("✓ TX TU CHUYEN", "ota_ok", ota)
            self._flash_changed_fields(changed_keys or ["sf", "tx_pwr", "tx_per"])
            self.ota_status_lbl.configure(text=f"⚡ [{ts}] TX TU CHUYEN (ADR): {desc}", fg=self.T["info"])
            self.foot_lbl.configure(text=f"AUTO ADR: TX & RX da tu chuyen sang {desc}")
            self._append_log("INFO", f"[{ts}] ⚡ AUTO ADR: TX tu dong doi sang {desc} (thay doi: {chg_txt})")
        elif st in ("RX_CFG", "RX_FALLBACK"):
            # Dong bo cau hinh RF hien tai cua RX (tu lenh INFO hoac RX tu fallback ve SF12)
            bw_lbl = {62500: "62.5 kHz", 125000: "125 kHz", 250000: "250 kHz", 500000: "500 kHz"}.get(bw_hz, "125 kHz")
            pkt_lbl = "220B ECG" if pkt == 2 else ("8B Status" if pkt == 3 else "32B Vitals")
            old_cfg = self._parse_rf_split()
            per_ms = int(ota.get("per", old_cfg["tx_per"]))
            self.rf_sf_var.set(str(sf))
            self.rf_bw_var.set(bw_lbl)
            self.rf_cr_var.set(f"4/{cr}")
            self.tx_pwr_var.set(str(pwr))
            if ota.get("pre") is not None:
                self.rf_pre_var.set(str(ota.get("pre")))
            self.tx_per_var.set(str(per_ms))
            self.rx_to_var.set(str(per_ms * 2 + 1500))
            self.tx_pkt_var.set(pkt_lbl)
            self._update_rf_preview(commit=True)
            if st == "RX_FALLBACK":
                self.ota_status_lbl.configure(text=f"↻ [{ts}] RX TU FALLBACK DO SONG: {desc}", fg=self.T["warn"])
                self._append_log("INFO", f"[{ts}] ↻ RX AUTO-FALLBACK -> {desc}")
            else:
                self._append_log("INFO", f"[{ts}] ℹ Dong bo cau hinh RX hien tai: {desc}")
        elif st == "FAIL":
            self.ota_status_lbl.configure(text=f"✗ [{ts}] OTA THAT BAI — giu mode cu ({desc})", fg=self.T["down"])
            self.foot_lbl.configure(text=f"OTA FAIL: TX khong tra loi CKA1 sau 3 lan thu, giu nguyen {desc}")
            self._append_log("ERR", f"[{ts}] ✗ OTA THAT BAI — RX giu nguyen {desc}")
            self._update_hist_ota("✗ OTA THAT BAI", "ota_fail", ota)

    def _update_hist_ota(self, status_txt: str, tag: str, ota: Dict[str, Any]) -> None:
        item = self._last_hist_item
        if item and self.hist_tree.exists(item):
            vals = list(self.hist_tree.item(item, "values"))
            if len(vals) >= 3:
                vals[2] = status_txt
                self.hist_tree.item(item, values=tuple(vals), tags=(tag,))
                return
        # Neu chua co dong nao trong Lich su -> chen moi truc tiep
        bw_hz = int(ota.get("bw", 125000))
        bw_txt = f"{bw_hz / 1000:g} kHz"
        pkt = int(ota.get("pkt", 1))
        pkt_txt = "220B ECG" if pkt == 2 else ("8B Status" if pkt == 3 else "32B Vitals")
        per = int(ota.get("per", 4500))
        self._last_hist_item = self.hist_tree.insert("", 0, values=(
            time.strftime("%H:%M:%S"), "OTA", status_txt,
            f"SF{ota.get('sf', '?')}", bw_txt, f"4/{ota.get('cr', '?')}",
            ota.get("pre", "?"), f"+{ota.get('pwr', '?')}", f"+{ota.get('pwr', '?')}",
            pkt_txt, f"{per}ms", f"{per * 2 + 1500}ms",
        ), tags=(tag,))

    def _handle_packet(self, d: Dict[str, Any]) -> None:
        is_no_lora = d.get("err") == "NO_LORA"
        ts = d.get("ts", datetime.now().strftime("%H:%M:%S"))[:8]
        th = d.get("th") or THRESHOLDS[1]
        self.last_grade = "NO_LORA" if is_no_lora else d.get("link_grade", "--")
        self.last_pkt_info = f"{d.get('valid', 0)} / {d.get('lost', 0)} / {d.get('rf_err', 0)}"
        pkt_rec = dict(d)
        pkt_rec["epoch"] = time.time()
        self.packet_history.append(pkt_rec)
        if self.active_view == "map":
            self.map_tab._update_range_preview()
        pkt_sid = self._new_sample_snapshot(f"PKT #{d.get('seq', '')}", ts)

        if not is_no_lora:
            self._push_metric("rssi", float(d.get("rssi", -130.0)), ts, pkt_sid)
            self._push_metric("snr", float(d.get("snr", -20.0)), ts, pkt_sid)
            self._push_metric("pdr", float(d.get("pdr", 0.0)), ts, pkt_sid)
            self._push_metric("delta_ms", float(d.get("delta_ms", 0)), ts, pkt_sid)
            self._push_metric("lm_db", float(d.get("link_margin_db", 0.0)), ts, pkt_sid)
            self._push_metric("sens_dbm", float(th["rssi_sens"]), ts, pkt_sid)
            if self.last_rf_metrics:
                self._push_metric("toa_ms", float(self.last_rf_metrics["toa_ms"]), ts, pkt_sid)
                self._push_metric("lb_db", float(self.last_rf_metrics["link_budget_db"]), ts, pkt_sid)
                delta_v = int(d.get("delta_ms", 0))
                if delta_v > 0:
                    duty_real = min(100.0, float(self.last_rf_metrics["toa_ms"]) / float(delta_v) * 100.0)
                    self._push_metric("duty_pct", duty_real, ts, pkt_sid)

        i_ma = d.get("i_ma")
        if i_ma is not None:
            self._push_metric("i_ma", float(i_ma), ts, pkt_sid)
        st_m1 = d.get("status")
        rst_cause = d.get("rst")
        if rst_cause:
            self.m1_last_rst = str(rst_cause)
        cur_seq_v = d.get("seq")
        if not is_no_lora and cur_seq_v is not None:
            s_int = int(cur_seq_v)
            if self._last_rx_seq is not None and ((s_int - self._last_rx_seq) & 0xFFFF) > 4096:
                self._append_log("ERR", f"[{ts}] ⚠ TX VUA KHOI DONG LAI (seq {self._last_rx_seq} -> {s_int}, nguyen nhan: {self.m1_last_rst})")
            self._last_rx_seq = s_int
        if st_m1 in ("ALIVE", "LEAD_OFF", "NO_PULSE", "UNKNOWN"):
            self.m1_status = str(st_m1)
            tx_bat_raw = d.get("tx_bat")
            self.m1_tx_bat = int(tx_bat_raw) if tx_bat_raw is not None else None
            self.m1_seq = int(d.get("seq", 0))
            self.m1_rssi = None if is_no_lora else float(d.get("rssi", 0.0))
            self.m1_snr = None if is_no_lora else float(d.get("snr", 0.0))
            self.m1_last_ts = ts
            self.m1_history.append((ts, self.m1_status, self.m1_tx_bat, self.m1_rssi, self.m1_snr, self.m1_seq))
            code = 2.0 if st_m1 == "ALIVE" else (1.0 if st_m1 == "LEAD_OFF" else (0.5 if st_m1 == "UNKNOWN" else 0.0))
            self._push_metric("m1_status", code, ts, pkt_sid)
        wave = d.get("wave")
        if isinstance(wave, list) and len(wave) > 1:
            now_t = time.monotonic()
            if self._ecg_last_pkt_t > 0.0:
                dt_pkt = now_t - self._ecg_last_pkt_t
                if 0.4 <= dt_pkt <= 12.0:
                    self._ecg_pkt_dt = 0.65 * self._ecg_pkt_dt + 0.35 * dt_pkt
            self._ecg_last_pkt_t = now_t
            self.last_wave = [float(x) for x in wave]
            self.last_wave_case = d.get("ecg_case", "LIVE AD8232")
            self.last_wave_hr = float(d.get("hr", 0.0) or 0.0)
            self.last_wave_seq = int(d.get("seq", 0) or 0)
            self.last_wave_ts = ts
            self._push_metric("ecg_wave", self.last_wave_hr, ts, pkt_sid)
            if len(self.ecg_ring) == 0:
                half = len(self.last_wave) // 2
                for v in self.last_wave[:half]:
                    self.ecg_ring.append(v)
                for v in self.last_wave[half:]:
                    self.ecg_pending.append(v)
            else:
                for v in self.last_wave:
                    self.ecg_pending.append(v)
            while len(self.ecg_pending) > 220:
                self.ecg_pending.popleft()
            if not self._ecg_anim_id:
                self._ecg_anim_id = self.root.after(50, self._tick_ecg_smooth)
        rem_h_raw = d.get("rem_h")
        rem_h_eff = None
        if rem_h_raw is not None:
            rem_h_eff = int(round(float(rem_h_raw) * (self.pc_bat_pct / 100.0))) if self.pc_bat_pct is not None else int(rem_h_raw)
            self._push_metric("rem_h", float(rem_h_eff), ts, pkt_sid)

        self.tree.insert("", 0, values=(
            ts, d.get("seq", ""),
            "NO_LORA" if is_no_lora else (d.get("status") or d.get("ecg_case", "--")),
            f"{d.get('len', 0)}B", self.last_grade,
            "--" if is_no_lora else d.get("rssi", ""),
            "--" if is_no_lora else f"{d.get('link_margin_db', 0):+.1f}dB",
            "--" if is_no_lora else d.get("snr", ""),
            "--" if is_no_lora else f"{d.get('pdr', 0)}%",
            f"{float(i_ma):.2f}mA" if i_ma is not None else "--",
            f"{rem_h_eff}h" if rem_h_eff is not None else "--",
        ))
        kids = self.tree.get_children()
        if len(kids) > 120:
            self.tree.delete(kids[-1])

        if self.rec_active:
            self._write_rec_row("PKT", d)

        # Closed-Loop ADR Reconciliation: doc trang thai ADR THAT tu chip TX (adr_on) tren MOI goi tin!
        # Neu App dang bat ON nhung TX bao OFF (do TX vua reboot / mat goi OTA) -> tu dong gui lai CTRL OTA!
        if not is_no_lora and d.get("adr_on") is not None:
            hw_adr_on = bool(d.get("adr_on"))
            prev_hw = self.tx_adr_hw_confirmed
            self.tx_adr_hw_confirmed = hw_adr_on
            if hw_adr_on != self.tx_adr_on:
                now_m = time.monotonic()
                if now_m - self._last_adr_resync_t >= 10.0:
                    self._last_adr_resync_t = now_m
                    self._send_tx_ctrl_ota("d")
                    want_s = "ON" if self.tx_adr_on else "OFF"
                    got_s = "ON" if hw_adr_on else "OFF"
                    self._append_log(
                        "INFO",
                        f"[{ts}] ↻ ADR LECH TRANG THAI (App={want_s}, TX={got_s}) -> Tu dong gui lai OTA CTRL de dong bo TX!",
                    )
            elif prev_hw is not hw_adr_on and hw_adr_on == self.tx_adr_on:
                self._append_log("INFO", f"[{ts}] ✓ XAC NHAN PHAN CUNG TX: Auto ADR dang {'CHAY (ON)' if hw_adr_on else 'TAT (OFF)'}")

        # Cap nhat live the ADAPTIVE EMBEDDED SYSTEM (ADR) ngay ca khi chi cam 1 cap USB o RX!
        if not is_no_lora:
            r_now = float(d.get("rssi", 0.0))
            s_now = float(d.get("snr", 0.0))
            if self._adr_ewma_rssi is None:
                self._adr_ewma_rssi = r_now
                self._adr_ewma_snr = s_now
            else:
                self._adr_ewma_rssi = 0.75 * self._adr_ewma_rssi + 0.25 * r_now
                self._adr_ewma_snr = 0.75 * self._adr_ewma_snr + 0.25 * s_now
            lost_tot = int(d.get("lost", 0) or 0)
            if lost_tot > self._adr_last_lost_total:
                for _ in range(min(5, lost_tot - self._adr_last_lost_total)):
                    self._adr_win.append(0)
            self._adr_last_lost_total = lost_tot
            self._adr_win.append(1 if d.get("ok", False) else 0)
            pdr10 = (100.0 * sum(self._adr_win) / len(self._adr_win)) if self._adr_win else 0.0
            dt_s = max(0.4, min(30.0, float(d.get("delta_ms", 0) or 0) / 1000.0))
            i_cur = float(i_ma) if i_ma is not None else float(self.last_rf_metrics.get("i_tot_ma", 0.0) or 0.0)
            e_ok = i_cur * dt_s
            self.adr_metrics_str = f"EWMA: {self._adr_ewma_rssi:.1f} dBm / {self._adr_ewma_snr:+.1f} dB  •  PDR10: {pdr10:.0f}%  •  E_ok: {e_ok:.1f} mAs/pkt"
            adr_st_raw = d.get("adr_st")
            if adr_st_raw is not None:
                st_names = ("S0_ULTRA_LOW", "S1_NORMAL", "S2_ADAPTIVE", "S3_ROBUST", "S4_RECOVERY")
                idx_st = int(adr_st_raw)
                if 0 <= idx_st < len(st_names):
                    new_st = st_names[idx_st]
                    if new_st != self._last_adr_hist_state:
                        prev_st = self._last_adr_hist_state or "INIT"
                        self._last_adr_hist_state = new_st
                        cfg_adr = self._parse_rf_split()
                        self.adr_last_trans = f"Chuyen gan nhat: {prev_st} -> {new_st}  ({ts})"
                        if hasattr(self, "adr_tree"):
                            self.adr_tree.insert("", 0, values=(
                                ts, prev_st, new_st,
                                f"EWMA {self._adr_ewma_rssi:.1f}dBm/{self._adr_ewma_snr:+.1f}dB • PDR10 {pdr10:.0f}% • E_ok {e_ok:.1f}mAs",
                                f"{cfg_adr['tx_bat_mah']} mAh",
                            ))
                            kids_a = self.adr_tree.get_children()
                            if len(kids_a) > 150:
                                self.adr_tree.delete(kids_a[-1])
                    self.adr_state_str = new_st
            self._refresh_tx_flag_buttons()

        self._refresh_watchlist()
        if self.active_metric == "ecg_wave" and self.chart_canvas.find_withtag("ecg_line"):
            self._update_ecg_header(self.T, len(self.ecg_ring) or len(self.last_wave))
            banners = self.chart_canvas.find_withtag("ecg_banner")
            if banners:
                self.chart_canvas.itemconfigure(
                    banners[0],
                    text=f"● LIVE AD8232 • Goi #{self.last_wave_seq} ({self.last_wave_ts}) • {self.last_wave_case}",
                )
        else:
            self._draw_main_chart()

    def _poll_queue(self) -> None:
        try:
            while True:
                ev = self.event_q.get_nowait()
                t = ev.get("type")
                if t == "status":
                    conn = ev.get("connected", False)
                    port = ev.get("port", "")
                    csv_name = ev.get("csv", "")
                    self.status_lbl.configure(
                        text=f"Dang thu: {port}" if conn else "Khong COM (UI san sang)",
                        fg=self.T["up"] if conn else self.T["warn"],
                    )
                    self.csv_lbl.configure(text=f"CSV: {csv_name}" if csv_name else "CSV: --")
                    if not conn and not self._user_disconnected and self._last_connected_port and self._auto_reconn_left == 0:
                        self._auto_reconn_left = 4
                        self._append_log("INFO", f"[{time.strftime('%H:%M:%S')}] ↻ Mat COM {self._last_connected_port} bat ngo -> tu dong ket noi lai sau 2.5s...")
                        self.root.after(2500, self._try_auto_reconnect)
                elif t == "log":
                    msg = str(ev.get("msg", ""))
                    # Phat hien TX tu doi cau hinh (Auto ADR / Auto Pin) -> cap nhat UI, ghi lich su & nhap nhay xanh!
                    if "[F412 TX]" in msg and "/BW" in msg and "dBm/" in msg and "T=" in msg:
                        import re
                        mm = re.search(r"SF(\d+)/BW([\d.]+)k/CR4_(\d+)/\+(\d+)dBm/OCP(\d+)mA/Pre(\d+)/T=(\d+)ms/Pkt=(\S+)", msg)
                        if mm:
                            old_cfg = self._parse_rf_split()
                            nsf, nbw_k, ncr, npwr, nocp, npre, nper, npkt_s = mm.groups()
                            bw_int = int(round(float(nbw_k) * 1000))
                            bw_lbl = {62500: "62.5 kHz", 125000: "125 kHz", 250000: "250 kHz", 500000: "500 kHz"}.get(bw_int, "125 kHz")
                            pkt_lbl = "220B ECG" if "220" in npkt_s else ("8B Status" if "8B" in npkt_s else "32B Vitals")
                            self.rf_sf_var.set(nsf)
                            self.rf_bw_var.set(bw_lbl)
                            self.rf_cr_var.set(f"4/{ncr}")
                            self.tx_pwr_var.set(npwr)
                            self.tx_ocp_var.set(nocp)
                            self.rf_pre_var.set(npre)
                            self.tx_per_var.set(nper)
                            self.tx_pkt_var.set(pkt_lbl)
                            new_cfg = self._parse_rf_split()
                            changed_keys = [k for k in ("sf", "bw", "cr", "pre", "tx_pwr", "tx_ocp", "pkt", "tx_per") if old_cfg.get(k) != new_cfg.get(k)]
                            self._update_rf_preview(commit=True)
                            if changed_keys:
                                lbl_map = {"sf": "SF", "bw": "BW", "cr": "CR", "pre": "Pre", "tx_pwr": "Pwr", "tx_ocp": "OCP", "pkt": "Goi", "tx_per": "Per"}
                                chg_txt = ",".join(lbl_map[k] for k in changed_keys)
                                self._record_cfg_history(f"AUTO [{chg_txt}]", new_cfg)
                                self._flash_changed_fields(changed_keys)
                    if "[ADR]" in msg:
                        parts = [p.strip() for p in msg.split("[ADR]", 1)[1].split("|")]
                        if parts and parts[0]:
                            new_st = parts[0]
                            detail_txt = "  •  ".join(parts[1:]) if len(parts) >= 2 else ""
                            if new_st != self._last_adr_hist_state:
                                prev_st = self._last_adr_hist_state or "INIT"
                                self._last_adr_hist_state = new_st
                                cfg_adr = self._parse_rf_split()
                                ts_now = time.strftime("%H:%M:%S")
                                self.adr_last_trans = f"Chuyen gan nhat: {prev_st} -> {new_st}  ({ts_now})"
                                self._record_cfg_history(f"ADR {new_st} [{cfg_adr['tx_bat_mah']}mAh]", cfg_adr)
                                if hasattr(self, "adr_tree"):
                                    self.adr_tree.insert("", 0, values=(
                                        ts_now, prev_st, new_st, detail_txt or "--", f"{cfg_adr['tx_bat_mah']} mAh",
                                    ))
                                    kids = self.adr_tree.get_children()
                                    if len(kids) > 150:
                                        self.adr_tree.delete(kids[-1])
                            self.adr_state_str = new_st
                            if detail_txt:
                                self.adr_metrics_str = detail_txt
                        self._refresh_tx_flag_buttons()
                    self._append_log(ev.get("level", "INFO"), f"[{ev.get('ts', '')}] {msg}")
                elif t == "ota":
                    if self.worker.port_name:
                        self._save_rx_pref(self.worker.port_name)
                    self._handle_ota_status(ev["data"])
                elif t == "pkt":
                    if self.worker.port_name:
                        self._save_rx_pref(self.worker.port_name)
                    self._handle_packet(ev["data"])
        except queue.Empty:
            pass
        self.root.after(60, self._poll_queue)

    def _on_close(self) -> None:
        if self.rec_active:
            self.rec_active = False
            if self._rec_file:
                try:
                    self._rec_file.flush()
                    self._rec_file.close()
                except Exception:
                    pass
        self.worker.disconnect()
        self.root.destroy()


def main() -> None:
    try:
        # Bat High-DPI tren Windows de chu va duong ve sac net, khong bi mo
        try:
            ctypes.windll.shcore.SetProcessDpiAwareness(1)
        except Exception:
            try:
                ctypes.windll.user32.SetProcessDPIAware()
            except Exception:
                pass
        root = tk.Tk()
        LoraLoggerDesktopApp(root)
        root.mainloop()
    except Exception:
        import traceback
        crash = traceback.format_exc()
        try:
            with open(os.path.join(LOG_DIR, "ui_crash.log"), "w", encoding="utf-8") as f:
                f.write(crash)
        except Exception:
            pass
        messagebox.showerror("STM32 LoRa Terminal - Loi", crash[-1500:])
        raise


if __name__ == "__main__":
    main()
