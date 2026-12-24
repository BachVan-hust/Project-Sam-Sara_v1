#!/usr/bin/env python3
"""
range_leadoff_test.py - Cong cu do kiem Range RF 433 MHz, Dieu kien Mac ao & Thao dien cuc
Dung voi STM32F103_LoRa_LP_RX (nhan goi tu STM32F412_LoRa_LP_TX).

Tinh nang:
  - Tu dong ghi log CSV moi goi @LORA (Timestamp, Scenario, Mode, Seq, RSSI, SNR, PDR%,
    VBAT_mV, Bat_%, TX_Sleep_%, LO+, LO-, SDN_Gated, Wave_Vpp_mV, DPCM_Shift).
  - Bam phim so [1]..[8] ngay trong Terminal khi dang di chuyen / mac ao / thao dien cuc
    de gan nhan kich ban test tuc thi va thong ke bang so sanh PDR / RSSI / Nhieu co xat ao!
  - Phim [m]: Chuyen nong F103 RX giua Mode 1 (SF9/125kHz) va Mode 2 (SF7/500kHz).
  - Phim [r]: Reset bo dem cua chang do moi | [s]: In bang tong ket cac kich ban | [q]: Thoat & luu bao cao.
"""
from __future__ import annotations

import argparse
import csv
import datetime as dt
import json
import msvcrt
import os
import sys
import time
from collections import defaultdict
from typing import Any, Dict, List, Optional

import serial
import serial.tools.list_ports

SCENARIOS: Dict[str, str] = {
    "1": "TC1_LOS_10m_KhongChe",
    "2": "TC2_LOS_10m_MacAoCheMach",
    "3": "TC3_BodyShadow_QuayLung_10m",
    "4": "TC4_NLOS_Xuyen1Tuong_PhongBen",
    "5": "TC5_NLOS_Xuyen2Tuong_CuoiHanhLang",
    "6": "TC6_MacAo_DiBo_CoXatDienCuc",
    "7": "TC7_Thao1DienCuc_RA_hoac_LA",
    "8": "TC8_ThaoDienCuc_Tren30s_SDN_Sleep",
}


class ScenarioStats:
    def __init__(self) -> None:
        self.rx_count: int = 0
        self.first_seq: Optional[int] = None
        self.last_seq: Optional[int] = None
        self.rssi_sum: float = 0.0
        self.rssi_min: int = 0
        self.snr_sum: float = 0.0
        self.vpp_sum: float = 0.0
        self.vpp_cnt: int = 0
        self.lo_events: int = 0
        self.sdn_events: int = 0
        self.last_vbat: int = 0
        self.i_ma_sum: float = 0.0
        self.last_rem_h: int = 0

    def update(self, d: Dict[str, Any], wave_vpp: float) -> None:
        seq = int(d.get("seq", 0))
        rssi = int(d.get("rssi", 0))
        snr = float(d.get("snr", 0.0))
        if self.rx_count == 0:
            self.first_seq = seq
            self.rssi_min = rssi
        else:
            if rssi < self.rssi_min:
                self.rssi_min = rssi
        self.last_seq = seq
        self.rx_count += 1
        self.rssi_sum += rssi
        self.snr_sum += snr
        self.last_vbat = int(d.get("vbat_mv", 0))
        self.i_ma_sum += float(d.get("i_ma", 0.0))
        self.last_rem_h = int(d.get("rem_h", 0))
        if wave_vpp > 0:
            self.vpp_sum += wave_vpp
            self.vpp_cnt += 1
        if int(d.get("lead_off", 0)):
            self.lo_events += 1
        if int(d.get("sdn_gated", 0)):
            self.sdn_events += 1

    def pdr_pct(self) -> float:
        if self.first_seq is None or self.last_seq is None or self.last_seq < self.first_seq:
            return 100.0 if self.rx_count > 0 else 0.0
        expected = (self.last_seq - self.first_seq) + 1
        return min(100.0, (100.0 * self.rx_count) / max(1, expected))


def pick_serial_port(preferred: Optional[str]) -> str:
    if preferred:
        return preferred
    ports = list(serial.tools.list_ports.comports())
    if not ports:
        raise RuntimeError("Khong tim thay cong COM nao! Cam USB-TTL cua F103 RX hoac dung --demo.")
    print("Danh sach cong COM hien co:")
    for idx, p in enumerate(ports, 1):
        print(f"  [{idx}] {p.device:6s} - {p.description}")
    if len(ports) == 1:
        return ports[0].device
    choice = input(f"Chon cong COM cho STM32F103_LoRa_LP_RX [mac dinh {ports[0].device}]: ").strip()
    if not choice:
        return ports[0].device
    if choice.isdigit() and 1 <= int(choice) <= len(ports):
        return ports[int(choice) - 1].device
    return choice


def electrode_label(d: Dict[str, Any]) -> str:
    if int(d.get("sdn_gated", 0)):
        return "SDN_SLEEP(<1uA)"
    if int(d.get("lead_off", 0)):
        p = int(d.get("lo_p", 0))
        n = int(d.get("lo_n", 0))
        if p and n:
            return "THAO_RA+LA"
        if p:
            return "THAO_RA(LO+)"
        if n:
            return "THAO_LA(LO-)"
        return "LEAD_OFF"
    return "GAN_TOT(OK)"


def print_summary(stats_map: Dict[str, ScenarioStats]) -> None:
    print("\n" + "=" * 116)
    print(f"{'KICH BAN TEST (SCENARIO)':34s} | {'GOI':>5s} | {'PDR%':>6s} | {'RSSI TB':>8s} | {'SNR TB':>7s} | {'I_TB':>7s} | {'PIN CON':>9s} | {'LO/SDN':>7s} | {'VBAT':>6s}")
    print("-" * 116)
    for name, st in stats_map.items():
        if st.rx_count == 0:
            continue
        avg_rssi = st.rssi_sum / st.rx_count
        avg_snr = st.snr_sum / st.rx_count
        avg_i = st.i_ma_sum / st.rx_count
        lo_str = f"{st.lo_events}/{st.sdn_events}"
        rem_str = f"{st.last_rem_h}h"
        print(
            f"{name:34s} | {st.rx_count:5d} | {st.pdr_pct():5.1f}% | "
            f"{avg_rssi:7.1f} | {avg_snr:6.1f} | {avg_i:5.2f}mA | {rem_str:>9s} | {lo_str:>7s} | {st.last_vbat:4d}mV"
        )
    print("=" * 116 + "\n")


def print_banner(csv_path: str, cur_tag: str, rx_mode: int) -> None:
    print("\n" + "=" * 88)
    print("  CONG CU TEST RANGE RF 433MHz + MAC AO + THAO DIEN CUC (STM32F412 -> STM32F103)")
    print(f"  Log CSV : {csv_path}")
    print(f"  Kich ban: {cur_tag} | Che do thu F103: Mode {rx_mode}")
    print("  Phim tat: [1..8] Doi kich ban | [c] Nhap nhan tuy y | [m] Doi Mode 1/2 | [s] Bang tong ket | [q] Thoat")
    for k, v in SCENARIOS.items():
        print(f"    [{k}] {v}")
    print("=" * 88)


def main() -> None:
    ap = argparse.ArgumentParser()
    ap.add_argument("--port", help="Cong COM cua STM32F103_LoRa_LP_RX (vd: COM10)")
    ap.add_argument("--baud", type=int, default=115200)
    ap.add_argument("--tag", default=SCENARIOS["1"])
    args = ap.parse_args()

    base_dir = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
    log_dir = os.path.join(base_dir, "test_logs")
    os.makedirs(log_dir, exist_ok=True)
    ts_name = dt.datetime.now().strftime("%Y%m%d_%H%M%S")
    csv_path = os.path.join(log_dir, f"range_leadoff_{ts_name}.csv")

    port = pick_serial_port(args.port)
    ser = serial.Serial(port, args.baud, timeout=0.2)

    cur_tag = args.tag
    rx_mode = 2
    stats_map: Dict[str, ScenarioStats] = defaultdict(ScenarioStats)

    print_banner(csv_path, cur_tag, rx_mode)

    fields = [
        "time", "scenario", "seq", "pkt_mode", "len_b", "rssi_dbm", "snr_db",
        "pdr_scenario_pct", "hr_bpm", "vbat_mv", "bat_pct", "bat_src",
        "i_ma", "p_mw", "rem_h",
        "tx_sleep_pct", "electrode_state", "lo_p", "lo_n", "sdn_gated",
        "dpcm_shift", "wave_vpp_mv",
    ]

    with open(csv_path, "w", newline="", encoding="utf-8") as fcsv:
        writer = csv.DictWriter(fcsv, fieldnames=fields)
        writer.writeheader()

        try:
            while True:
                if msvcrt.kbhit():
                    ch = msvcrt.getwch()
                    if ch in SCENARIOS:
                        cur_tag = SCENARIOS[ch]
                        print(f"\n>>> Chuyen sang kich ban: {cur_tag}")
                    elif ch.lower() == "c":
                        custom = input("\nNhap ten kich ban / khoang cach (vd LOS_50m): ").strip()
                        if custom:
                            cur_tag = custom
                            print(f">>> Chuyen sang kich ban: {cur_tag}")
                    elif ch.lower() == "m":
                        rx_mode = 1 if rx_mode == 2 else 2
                        ser.write(str(rx_mode).encode("ascii"))
                        print(f"\n>>> Da gui lenh doi F103 RX sang Mode {rx_mode}")
                    elif ch.lower() == "r":
                        stats_map[cur_tag] = ScenarioStats()
                        ser.write(b"r")
                        print(f"\n>>> Da reset thong ke cua kich ban {cur_tag}")
                    elif ch.lower() == "s":
                        print_summary(stats_map)
                    elif ch.lower() == "q":
                        break

                raw = ser.readline()
                if not raw:
                    continue
                line = raw.decode("utf-8", errors="replace").strip()
                if not line:
                    continue
                if not line.startswith("@LORA "):
                    if line.startswith("#"):
                        print(line)
                    continue

                try:
                    d = json.loads(line[6:])
                except json.JSONDecodeError:
                    continue

                wave: List[int] = d.get("wave", []) or []
                wave_vpp = float(max(wave) - min(wave)) if len(wave) >= 2 else 0.0
                st = stats_map[cur_tag]
                st.update(d, wave_vpp)

                now_str = dt.datetime.now().strftime("%H:%M:%S.%f")[:-3]
                el_state = electrode_label(d)
                pdr = st.pdr_pct()

                row = {
                    "time": now_str,
                    "scenario": cur_tag,
                    "seq": d.get("seq", 0),
                    "pkt_mode": d.get("mode", 0),
                    "len_b": d.get("len", 0),
                    "rssi_dbm": d.get("rssi", 0),
                    "snr_db": d.get("snr", 0.0),
                    "pdr_scenario_pct": round(pdr, 2),
                    "hr_bpm": d.get("hr", 0.0),
                    "vbat_mv": d.get("vbat_mv", 0),
                    "bat_pct": d.get("bat_pct", 0),
                    "bat_src": d.get("bat_src", "VDDA"),
                    "i_ma": d.get("i_ma", 0.0),
                    "p_mw": d.get("p_mw", 0.0),
                    "rem_h": d.get("rem_h", 0),
                    "tx_sleep_pct": d.get("tx_sleep", 0.0),
                    "electrode_state": el_state,
                    "lo_p": d.get("lo_p", 0),
                    "lo_n": d.get("lo_n", 0),
                    "sdn_gated": d.get("sdn_gated", 0),
                    "dpcm_shift": d.get("shift", 0),
                    "wave_vpp_mv": round(wave_vpp, 1),
                }
                writer.writerow(row)
                fcsv.flush()

                rem_h = int(d.get("rem_h", 0))
                print(
                    f"[{now_str}] {cur_tag:28s} | #{d.get('seq',0):4d} | "
                    f"RSSI {int(d.get('rssi',0)):4d}dBm SNR {float(d.get('snr',0)):5.1f}dB | "
                    f"PDR {pdr:5.1f}% | HR {float(d.get('hr',0)):5.1f} | "
                    f"{el_state:15s} | I {float(d.get('i_ma',0)):5.2f}mA | "
                    f"Legion5 con {rem_h:4d}h({rem_h/24.0:4.1f}d) | "
                    f"Sleep {float(d.get('tx_sleep',0)):4.1f}%"
                )
        except KeyboardInterrupt:
            pass
        finally:
            ser.close()
            print_summary(stats_map)
            print(f"Da luu file CSV ket qua test tai: {csv_path}")


if __name__ == "__main__":
    main()
