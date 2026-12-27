"""
lora_core.py - Phan khong giao dien: nguong lien ket, ma tran cau hinh, mo hinh dong, doc/ghi Serial.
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
from datetime import datetime
from typing import Any, Dict, Optional, Tuple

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
    stop_mode: bool = False,
) -> Dict[str, Any]:
    cr = max(1, min(4, cr_denom - 4))
    t_sym = (2 ** sf / float(bw_hz)) * 1000.0
    de = 1 if 1000 // (bw_hz // 2 ** sf) > 16 else 0  # dung quy tac so nguyen cua driver TX va thu vien LoRa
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
    # Cung mo hinh va hang so dong voi updatePowerEstimate() trong firmware TX (uoc tinh, chua phai so do)
    period = max(1.0, float(period_ms))
    rx_ms = min(period, toa_ack + 25.0)
    active_ms = min(period, toa + rx_ms)
    i_sleep = 0.045 if stop_mode else 6.0
    i_tot = (toa * i_tx + rx_ms * 11.0 + active_ms * 35.0 + (period - active_ms) * i_sleep) / period + 0.17 + 1.5 + 2.5
    p_bat = (i_tot * 5.0) / 0.85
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
            "i_ma", "p_mw", "rem_h", "bat_wh", "pc_bat_pct", "patient_status", "tx_reset_cause",
        ])
        self._csv_file.flush()
        self._raw_file = open(raw_path, "w", encoding="utf-8")
        self._emit_log("INFO", f"Đang ghi CSV: {os.path.basename(self.csv_path)}")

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
            msg = "Chưa cài pyserial. Chạy lệnh: py -3 -m pip install pyserial"
            self._emit_log("ERR", msg)
            return False, msg
        try:
            self.ser = serial.Serial(port, baud, timeout=0.25)
            try:
                self.ser.dtr = True
                self.ser.rts = True
            except Exception:
                pass
        except Exception as exc:
            self._emit_log("ERR", f"Không mở được {port}: {exc}")
            return False, str(exc)

        self._open_log_files()
        self.connected = True
        self.port_name = port
        self._last_pkt_ts = 0.0
        self._stop.clear()
        self._thread = threading.Thread(target=self._serial_loop, daemon=True)
        self._thread.start()
        self._emit_log("INFO", f"Đã kết nối {port} @ {baud} baud")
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
            return False, "Chưa kết nối trạm RX"
        try:
            self.ser.write(cmd.encode("ascii"))
            self._emit_log("INFO", f"Gửi lệnh: {cmd.strip()}")
            return True, ""
        except Exception as exc:
            return False, str(exc)

    def _serial_loop(self) -> None:
        while not self._stop.is_set() and self.ser:
            try:
                raw = self.ser.readline()
                if not raw:
                    continue
                line = raw.decode("utf-8", errors="replace").strip()
                if not line:
                    continue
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
                        # Goi 8 B khong co truong "case": dung trang thai that thay vi mac dinh "Binh thuong"
                        case_name = ECG_CASE_NAMES.get(case_i, f"CASE_{case_i}") if "case" in obj else str(obj.get("status", "--"))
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
                                obj.get("status", ""), obj.get("rst", ""),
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
                self._emit_log("ERR", f"Mất kết nối Serial: {exc}")
                break

        self._close_log_files()
        self.connected = False
        self.q.put({"type": "status", "connected": False, "port": "", "csv": ""})
