#!/usr/bin/env python3
"""
campus_map_tab.py - MapLibre-faithful 2D/3D HUST Campus Map Tab for STM32 LoRa Logger.
Loads the exact 347-feature data/hust_campus_map.geojson from Web HUST, renders it with
true 3D perspective projection (pitch=42°, directional sunlight shading, 2x AA via Pillow),
exact MapLibre colors/badges/collision avoidance, and integrates LoRa click-to-pin +
custom time-range measurement & saving.
"""
from __future__ import annotations

import csv
import json
import math
import os
import time
import tkinter as tk
from datetime import datetime
from tkinter import filedialog, messagebox, ttk
from typing import Any, Callable, Dict, List, Optional, Tuple

from PIL import Image, ImageDraw, ImageTk

FONT_UI = "Segoe UI Variable Text"
FONT_SEMI = "Segoe UI Semibold"
FONT_MONO = "Consolas"

GEOJSON_PATH = os.path.join(os.path.dirname(os.path.abspath(__file__)), "hust_campus_map.geojson")

# Exact constants from Web HUST (HustCampusMap.tsx & hust.ts)
DEFAULT_CENTER = (105.8452, 21.0045)
DEFAULT_ZOOM = 15.85
DEFAULT_PITCH_3D = 42.0
DEFAULT_BEARING = 0.0

HUST_ZONES = [
    {"id": "all", "label": "Toàn trường",  "center": (105.8452, 21.0045), "zoom": 15.85},
    {"id": "C",   "label": "Khu C",        "center": (105.8435, 21.0060), "zoom": 17.2},
    {"id": "D",   "label": "Khu D",        "center": (105.8432, 21.0042), "zoom": 17.2},
    {"id": "TQB", "label": "Thư viện TQB", "center": (105.8440, 21.0043), "zoom": 17.7},
    {"id": "B",   "label": "Khu B",        "center": (105.8468, 21.0048), "zoom": 16.9},
    {"id": "TC",  "label": "Khu TC",       "center": (105.8467, 21.0028), "zoom": 17.1},
]

STREET_LABELS = [
    ("Đ. Đại Cồ Việt",     105.84510, 21.00756),
    ("Đ. Giải Phóng",      105.84130, 21.00560),
    ("Phố Trần Đại Nghĩa", 105.84582, 21.00535),
    ("Phố Tạ Quang Bửu",   105.84760, 21.00368),
    ("Phố Lê Thanh Nghị",  105.84680, 21.00178),
]

GOVERNED_BUILDINGS = {"C7", "B1", "D8"}
MAJOR_ACADEMIC_CODES = {"C1", "C2", "C7", "D3", "D3-5", "D5", "D6", "D7", "D8", "D9", "TQB", "B1", "TC", "T", "NTD"}
SECONDARY_ACADEMIC_CODES = {"C3", "C4", "C5", "C9", "C10", "C1B", "C3B", "C4B", "C10B", "D4", "B6_HALL", "ITIMS"}

BUILDING_SHORT_LABELS = {
    "B6_HALL": "HT B6", "NTD": "NTĐ", "T": "Nhà T",
    "B3": "KTX B3", "B4": "Nhà B4", "B5": "KTX B5", "B5B": "KTX B5b",
    "B6": "KTX B6", "B7": "KTX B7", "B7BIS": "KTX B7bis", "B8": "KTX B8",
    "B9": "KTX B9", "B10": "KTX B10", "B13": "KTX B13", "B13B": "KTX B13b",
}

GATE_LABELS = {
    "GATE_DCV_MAIN": "Cổng Chính Số 1 Đại Cồ Việt",
    "GATE_DCV_C2":   "Cổng Đại Cồ Việt (Cổng C2)",
    "GATE_PARABOL":  "Cổng Parabol (Giải Phóng)",
    "GATE_TDN":      "Cổng Trần Đại Nghĩa",
}


def hex_to_rgb(h: str) -> Tuple[int, int, int]:
    h = h.lstrip("#")
    return (int(h[0:2], 16), int(h[2:4], 16), int(h[4:6], 16))


def shade_rgb(rgb: Tuple[int, int, int], factor: float) -> Tuple[int, int, int]:
    return (
        max(0, min(255, int(rgb[0] * factor))),
        max(0, min(255, int(rgb[1] * factor))),
        max(0, min(255, int(rgb[2] * factor))),
    )


def haversine_m(lng1: float, lat1: float, lng2: float, lat2: float) -> float:
    r = 6371000.0
    p1, p2 = math.radians(lat1), math.radians(lat2)
    dp = math.radians(lat2 - lat1)
    dl = math.radians(lng2 - lng1)
    a = math.sin(dp / 2) ** 2 + math.cos(p1) * math.cos(p2) * math.sin(dl / 2) ** 2
    return 2.0 * r * math.atan2(math.sqrt(a), math.sqrt(1.0 - a))


def point_in_ring(lng: float, lat: float, ring: List[List[float]]) -> bool:
    inside = False
    n = len(ring)
    if n < 3:
        return False
    j = n - 1
    for i in range(n):
        xi, yi = ring[i][0], ring[i][1]
        xj, yj = ring[j][0], ring[j][1]
        if ((yi > lat) != (yj > lat)) and (lng < (xj - xi) * (lat - yi) / (yj - yi + 1e-12) + xi):
            inside = not inside
        j = i
    return inside


def ring_centroid(ring: List[List[float]]) -> Tuple[float, float]:
    if not ring:
        return DEFAULT_CENTER
    pts = ring[:-1] if len(ring) > 1 and ring[0] == ring[-1] else ring
    return (sum(p[0] for p in pts) / len(pts), sum(p[1] for p in pts) / len(pts))


def extract_rings(geom: Dict[str, Any]) -> List[List[List[float]]]:
    gtype = geom.get("type")
    coords = geom.get("coordinates") or []
    if gtype == "Polygon" and coords:
        return [coords[0]]
    if gtype == "MultiPolygon":
        return [poly[0] for poly in coords if poly]
    return []


def extract_lines(geom: Dict[str, Any]) -> List[List[List[float]]]:
    gtype = geom.get("type")
    coords = geom.get("coordinates") or []
    if gtype == "LineString":
        return [coords]
    if gtype == "MultiLineString":
        return list(coords)
    return []


def parse_hms_to_today_epoch(hms: str, ref_ts: Optional[float] = None) -> Optional[float]:
    s = hms.strip()
    if not s:
        return None
    parts = s.split(":")
    try:
        if len(parts) == 3:
            hh, mm, ss = int(parts[0]), int(parts[1]), float(parts[2])
        elif len(parts) == 2:
            hh, mm, ss = int(parts[0]), int(parts[1]), 0.0
        else:
            return None
        if not (0 <= hh <= 23 and 0 <= mm <= 59 and 0.0 <= ss < 60.0):
            return None
        base = datetime.fromtimestamp(ref_ts if ref_ts is not None else time.time())
        dt = base.replace(hour=hh, minute=mm, second=int(ss), microsecond=int((ss % 1.0) * 1e6))
        return dt.timestamp()
    except Exception:
        return None


def aggregate_packets(
    packets: List[Dict[str, Any]],
    rf_cfg: Dict[str, Any],
    rf_metrics: Dict[str, Any],
    t_start: float,
    t_end: float,
) -> Dict[str, Any]:
    """Filter packets in [t_start, t_end] and compute summary statistics."""
    matched = [p for p in packets if t_start <= float(p.get("epoch", 0.0)) <= t_end]
    valid_rf = [p for p in matched if p.get("err") != "NO_LORA"]

    def _avg(vals: List[float]) -> Optional[float]:
        return round(sum(vals) / len(vals), 2) if vals else None

    rssis = [float(p["rssi"]) for p in valid_rf if isinstance(p.get("rssi"), (int, float))]
    snrs = [float(p["snr"]) for p in valid_rf if isinstance(p.get("snr"), (int, float))]
    pdrs = [float(p["pdr"]) for p in valid_rf if isinstance(p.get("pdr"), (int, float))]
    lms = [float(p["link_margin_db"]) for p in valid_rf if isinstance(p.get("link_margin_db"), (int, float))]
    deltas = [float(p["delta_ms"]) for p in valid_rf if isinstance(p.get("delta_ms"), (int, float)) and float(p["delta_ms"]) > 0]
    imas = [float(p["i_ma"]) for p in matched if isinstance(p.get("i_ma"), (int, float))]
    grades = [str(p.get("link_grade", "")) for p in valid_rf if p.get("link_grade")]

    if not valid_rf:
        grade = "RF_OFFLINE"
    elif "KHONG_ON_DINH" in grades:
        grade = "KHONG_ON_DINH"
    elif "CANH_BAO" in grades:
        grade = "CANH_BAO"
    else:
        grade = "ON_DINH"

    return {
        "t_start": datetime.fromtimestamp(t_start).strftime("%H:%M:%S"),
        "t_end": datetime.fromtimestamp(t_end).strftime("%H:%M:%S"),
        "duration_s": round(max(0.0, t_end - t_start), 1),
        "pkt_count": len(matched),
        "valid_rf_count": len(valid_rf),
        "grade": grade,
        "rssi_avg": _avg(rssis),
        "rssi_min": round(min(rssis), 1) if rssis else None,
        "rssi_max": round(max(rssis), 1) if rssis else None,
        "snr_avg": _avg(snrs),
        "pdr_avg": _avg(pdrs),
        "lm_avg": _avg(lms),
        "delta_avg": _avg(deltas),
        "i_ma_avg": _avg(imas) if imas else rf_metrics.get("i_tot_ma"),
        "toa_ms": rf_metrics.get("toa_ms"),
        "sens_dbm": rf_metrics.get("sens_dbm"),
        "link_budget_db": rf_metrics.get("link_budget_db"),
        "duty_pct": rf_metrics.get("duty_pct"),
        "rf_cfg": dict(rf_cfg),
    }


def _building_colors(code: str, is_academic: bool, is_selected: bool) -> Tuple[str, str, str]:
    """Exact architectural palette from HustCampusMap.tsx."""
    if is_selected:
        return ("#C02135", "#8F1525", "#FFFFFF")
    if code == "TQB":
        return ("#BBD6EC", "#5A85AB", "#19AB4F")
    if code in GOVERNED_BUILDINGS:
        return ("#B4DFC7", "#2F7D57", "#19AB4F")
    if is_academic:
        return ("#CCE7D6", "#4E946C", "#19AB4F")
    return ("#E7E4DC", "#C4BEB2", "#94A3B8")


class CampusMapTab(tk.Frame):
    """MapLibre-faithful 2D/3D HUST campus map tab embedded inside LoraLoggerDesktopApp."""

    def __init__(
        self,
        parent: tk.Widget,
        log_dir: str,
        get_packets: Callable[[], List[Dict[str, Any]]],
        get_rf_state: Callable[[], Tuple[Dict[str, Any], Dict[str, Any]]],
        on_back: Callable[[], None],
        on_log: Callable[[str, str], None],
        theme: Dict[str, str],
    ) -> None:
        super().__init__(parent)
        self.log_dir = log_dir
        self.get_packets = get_packets
        self.get_rf_state = get_rf_state
        self.on_back = on_back
        self.on_log = on_log
        self.T = theme

        self.save_path = os.path.join(self.log_dir, "map_survey_points.json")
        self.raw_geojson = self._load_geojson()
        self._parse_layers()

        # Camera state (matching HustCampusMap.tsx)
        self.center_lng, self.center_lat = DEFAULT_CENTER
        self.zoom = DEFAULT_ZOOM
        self.pitch = DEFAULT_PITCH_3D
        self.bearing = DEFAULT_BEARING
        self.mode_3d = True
        self.active_zone = "all"

        self.rx_origin: Optional[Tuple[float, float, str]] = None  # (lng, lat, label)
        self.selected_lnglat: Optional[Tuple[float, float]] = None
        self.selected_bldg: Optional[Dict[str, Any]] = None
        self.selected_point_id: Optional[str] = None
        self.saved_points: List[Dict[str, Any]] = []

        # Live timed capture state
        self._live_active = False
        self._live_start_ts = 0.0
        self._live_target_s = 15.0
        self._live_timer_id: Optional[str] = None

        # Interaction & rendering state
        self._drag_down: Optional[Tuple[int, int, float, float, str]] = None
        self._dragged = False
        self._is_interacting = False
        self._hq_after_id: Optional[str] = None
        self._bg_cache_key: Optional[Tuple[Any, ...]] = None
        self._bg_tk_img: Optional[ImageTk.PhotoImage] = None
        self._tk_img: Optional[ImageTk.PhotoImage] = None
        self._marker_hits: List[Tuple[float, float, str]] = []
        self._bldg_pin_hits: List[Tuple[float, float, float, float, Dict[str, Any]]] = []

        self._zone_btns: Dict[str, tk.Button] = {}
        self.loc_name_var = tk.StringVar(value="Chưa chọn vị trí")
        self.loc_note_var = tk.StringVar(value="")
        self.live_sec_var = tk.StringVar(value="15")
        self.from_time_var = tk.StringVar(value="")
        self.to_time_var = tk.StringVar(value="")

        self._load_saved_points()
        self._build_ui()
        self.apply_theme(self.T)
        self._set_quick_range(60)
        self._refresh_saved_tree()

    # ------------------------------------------------------------------ Load GeoJSON
    def _load_geojson(self) -> Dict[str, Any]:
        with open(GEOJSON_PATH, "r", encoding="utf-8") as f:
            return json.load(f)

    def _parse_layers(self) -> None:
        self.boundaries: List[List[List[float]]] = []
        self.courtyards: List[Tuple[List[List[float]], str]] = []
        self.waters: List[List[List[float]]] = []
        self.walkways: List[Tuple[List[List[float]], str]] = []
        self.roads: List[Tuple[List[List[float]], str]] = []
        self.buildings: List[Dict[str, Any]] = []
        self.gates: List[Tuple[str, float, float]] = []
        self.landmarks: List[Tuple[str, float, float]] = []

        for ft in self.raw_geojson.get("features", []):
            props = ft.get("properties") or {}
            geom = ft.get("geometry") or {}
            ftype = str(props.get("feature_type") or props.get("feature_kind") or props.get("kind") or "")

            if ftype == "campus_boundary":
                for ring in extract_rings(geom):
                    self.boundaries.append(ring)
            elif ftype == "courtyard":
                gk = str(props.get("green_kind") or "courtyard")
                for ring in extract_rings(geom):
                    self.courtyards.append((ring, gk))
            elif ftype == "landmark":
                if props.get("landmark_kind") == "water":
                    for ring in extract_rings(geom):
                        self.waters.append(ring)
                else:
                    for ring in extract_rings(geom):
                        self.courtyards.append((ring, "courtyard"))
            elif ftype == "walkway":
                wc = str(props.get("walkway_class") or "")
                for line in extract_lines(geom):
                    self.walkways.append((line, wc))
            elif ftype in ("road", "street"):
                rc = str(props.get("road_class") or "tertiary")
                for line in extract_lines(geom):
                    self.roads.append((line, rc))
            elif ftype == "gate" and geom.get("type") == "Point":
                coords = geom.get("coordinates") or []
                if len(coords) >= 2:
                    code = str(props.get("code") or "").upper()
                    lbl = GATE_LABELS.get(code, str(props.get("name_vi") or "Cổng trường"))
                    self.gates.append((lbl, float(coords[0]), float(coords[1])))
            elif ftype == "landmark_label" and geom.get("type") == "Point":
                coords = geom.get("coordinates") or []
                if len(coords) >= 2:
                    lbl = str(props.get("name_vi") or props.get("name_en") or "")
                    if lbl:
                        self.landmarks.append((lbl, float(coords[0]), float(coords[1])))
            elif ftype == "building":
                rings = extract_rings(geom)
                if not rings:
                    continue
                code = str(props.get("code") or "").upper()
                if not code:
                    continue
                is_acad = bool(props.get("is_academic"))
                height_m = float(props.get("height_m") or max(7.6, float(props.get("floors") or 4) * 3.8))
                base_h = float(props.get("base_height_m") or 0.0)
                cx, cy = ring_centroid(rings[0])
                lng = float(props.get("lng") or cx)
                lat = float(props.get("lat") or cy)
                raw_lbl = props.get("display_label")
                if isinstance(raw_lbl, str):
                    disp = raw_lbl.strip()
                else:
                    disp = BUILDING_SHORT_LABELS.get(code, code.replace("_", " "))
                self.buildings.append({
                    "code": code,
                    "display_label": disp,
                    "name_vi": str(props.get("name_vi") or f"Tòa {code}"),
                    "zone": str(props.get("zone") or ""),
                    "is_academic": is_acad,
                    "height_m": height_m,
                    "base_height_m": base_h,
                    "lng": lng,
                    "lat": lat,
                    "rings": rings,
                })

    def _load_saved_points(self) -> None:
        if not os.path.exists(self.save_path):
            return
        try:
            with open(self.save_path, "r", encoding="utf-8") as f:
                raw = json.load(f)
            if isinstance(raw, dict):
                # Keep only GPS-based points (lng/lat)
                self.saved_points = [p for p in raw.get("points", []) if "lng" in p and "lat" in p]
                rx = raw.get("rx_origin")
                if isinstance(rx, list) and len(rx) == 3 and 100.0 < float(rx[0]) < 110.0:
                    self.rx_origin = (float(rx[0]), float(rx[1]), str(rx[2]))
        except Exception:
            self.saved_points = []

    def _persist_saved_points(self) -> None:
        payload = {
            "map_name": "Bản đồ khuôn viên ĐHBK Hà Nội (HUST GeoJSON)",
            "updated_at": datetime.now().isoformat(timespec="seconds"),
            "rx_origin": list(self.rx_origin) if self.rx_origin else None,
            "points": self.saved_points,
        }
        try:
            with open(self.save_path, "w", encoding="utf-8") as f:
                json.dump(payload, f, ensure_ascii=False, indent=2)
        except Exception as exc:
            self.on_log("ERR", f"Loi luu map_survey_points.json: {exc}")

    # ------------------------------------------------------------------ UI Build
    def _build_ui(self) -> None:
        self.hdr = tk.Frame(self, padx=12, pady=7, highlightthickness=1)
        self.hdr.pack(fill="x")
        self.back_btn = tk.Button(
            self.hdr, text="← Quay lại Terminal", command=self.on_back,
            relief="flat", cursor="hand2", padx=10, pady=4, font=(FONT_SEMI, 9),
        )
        self.back_btn.pack(side="left", padx=(0, 12))
        self.title_lbl = tk.Label(self.hdr, text="Bản đồ khuôn viên ĐHBK Hà Nội", font=("Segoe UI", 12, "bold"))
        self.title_lbl.pack(side="left")
        self.hint_lbl = tk.Label(
            self.hdr,
            text="Click chọn vị trí • Kéo trái để di chuyển • Kéo phải để xoay 3D • Cuộn chuột để zoom",
            font=(FONT_UI, 8),
        )
        self.hint_lbl.pack(side="left", padx=14)
        self.export_cfg_btn = tk.Button(
            self.hdr, text="Xuất GeoJSON Map", command=self._export_map_config,
            relief="flat", cursor="hand2", padx=9, pady=4, font=(FONT_SEMI, 8),
        )
        self.export_cfg_btn.pack(side="right", padx=3)
        self.export_csv_btn = tk.Button(
            self.hdr, text="Xuất CSV Đo đạc", command=self._export_csv,
            relief="flat", cursor="hand2", padx=9, pady=4, font=(FONT_SEMI, 8),
        )
        self.export_csv_btn.pack(side="right", padx=3)

        self.main_wrap = tk.Frame(self)
        self.main_wrap.pack(fill="both", expand=True)

        # ---- Left Map Container ----
        self.map_box = tk.Frame(self.main_wrap, highlightthickness=1)
        self.map_box.pack(side="left", fill="both", expand=True, padx=(8, 4), pady=8)

        self.canvas = tk.Canvas(self.map_box, bg="#F4F5F7", highlightthickness=0, cursor="crosshair")
        self.canvas.pack(fill="both", expand=True)
        self.canvas.bind("<Configure>", lambda _e: (self.redraw(hq=False), self._schedule_hq_redraw()))
        self.canvas.bind("<ButtonPress-1>", lambda e: self._on_mouse_down(e, "pan"))
        self.canvas.bind("<B1-Motion>", self._on_mouse_drag)
        self.canvas.bind("<ButtonRelease-1>", self._on_mouse_up)
        self.canvas.bind("<ButtonPress-3>", lambda e: self._on_mouse_down(e, "rotate"))
        self.canvas.bind("<B3-Motion>", self._on_mouse_drag)
        self.canvas.bind("<ButtonRelease-3>", self._on_mouse_up)
        self.canvas.bind("<MouseWheel>", self._on_wheel)

        # Top-left Zone Chips (exact Web HUST layout)
        self.zone_bar = tk.Frame(self.canvas, bg="#FFFFFF", highlightthickness=1, highlightbackground="#D0D5DD", padx=4, pady=4)
        for z in HUST_ZONES:
            zid = z["id"]
            b = tk.Button(
                self.zone_bar, text=z["label"], command=lambda k=zid: self._select_zone(k),
                relief="flat", cursor="hand2", padx=9, pady=3, font=(FONT_SEMI, 8),
            )
            b.pack(side="left", padx=2)
            self._zone_btns[zid] = b
        self.zone_bar.place(x=14, y=14)

        # Top-right 3D / Reset Chips (exact Web HUST layout)
        self.ctrl_bar = tk.Frame(self.canvas, bg="#FFFFFF", highlightthickness=1, highlightbackground="#D0D5DD", padx=4, pady=4)
        self.btn_3d = tk.Button(
            self.ctrl_bar, text="⬡ 3D", command=self._toggle_3d,
            relief="flat", cursor="hand2", padx=9, pady=3, font=(FONT_SEMI, 8),
        )
        self.btn_3d.pack(side="left", padx=2)
        self.btn_reset = tk.Button(
            self.ctrl_bar, text="⌖ Đặt lại", command=self._reset_view,
            relief="flat", cursor="hand2", padx=9, pady=3, font=(FONT_SEMI, 8),
            bg="#FFFFFF", fg="#1F2937", activebackground="#F1F5F9",
        )
        self.btn_reset.pack(side="left", padx=2)
        self.ctrl_bar.place(relx=1.0, x=-14, y=14, anchor="ne")

        # Bottom-right NavigationControl (+ / - / Compass)
        self.zoom_bar = tk.Frame(self.canvas, bg="#FFFFFF", highlightthickness=1, highlightbackground="#D0D5DD")
        for txt, cmd in [("+", lambda: self._zoom_by(0.4)), ("−", lambda: self._zoom_by(-0.4)), ("▲", self._reset_bearing)]:
            tk.Button(
                self.zoom_bar, text=txt, command=cmd, relief="flat", cursor="hand2",
                width=3, pady=2, font=(FONT_SEMI, 10), bg="#FFFFFF", fg="#1F2937",
                activebackground="#E2E8F0",
            ).pack(fill="x")
        self.zoom_bar.place(relx=1.0, rely=1.0, x=-14, y=-14, anchor="se")

        # Bottom-left Architectural Legend (exact Web HUST colors)
        self.legend_bar = tk.Frame(self.canvas, bg="#FFFFFF", highlightthickness=1, highlightbackground="#D0D5DD", padx=10, pady=5)
        tk.Label(self.legend_bar, text="🧭 Bản đồ ĐHBK Hà Nội", bg="#FFFFFF", fg="#111827", font=(FONT_SEMI, 8)).pack(side="left", padx=(0, 10))
        for color, lbl in [("#CCE7D6", "Khu giảng đường"), ("#BBD6EC", "Thư viện TQB"), ("#C02135", "Đang chọn"), ("#16A34A", "LoRa Ổn định")]:
            tk.Label(self.legend_bar, text="■", bg="#FFFFFF", fg=color, font=(FONT_SEMI, 9)).pack(side="left")
            tk.Label(self.legend_bar, text=lbl, bg="#FFFFFF", fg="#374151", font=(FONT_UI, 8)).pack(side="left", padx=(2, 8))
        self.legend_bar.place(x=14, rely=1.0, y=-14, anchor="sw")

        # ---- Right Info & Measurement Panel ----
        self.right = tk.Frame(self.main_wrap, width=356, highlightthickness=1)
        self.right.pack(side="right", fill="y", padx=(4, 8), pady=8)
        self.right.pack_propagate(False)

        # Section 1: Selected Position
        self.sec_loc = tk.Frame(self.right, padx=10, pady=8, highlightthickness=1)
        self.sec_loc.pack(fill="x", padx=8, pady=(8, 6))
        self.sec_loc_title = tk.Label(self.sec_loc, text="1. VỊ TRÍ ĐANG CHỌN TRÊN BẢN ĐỒ", font=(FONT_SEMI, 8), anchor="w")
        self.sec_loc_title.pack(fill="x", pady=(0, 4))

        r_name = tk.Frame(self.sec_loc)
        r_name.pack(fill="x", pady=2)
        self._loc_name_lbl = tk.Label(r_name, text="Tên điểm:", font=(FONT_UI, 8), width=9, anchor="w")
        self._loc_name_lbl.pack(side="left")
        self.loc_name_entry = tk.Entry(r_name, textvariable=self.loc_name_var, relief="solid", bd=1, font=(FONT_SEMI, 9))
        self.loc_name_entry.pack(side="left", fill="x", expand=True)

        r_note = tk.Frame(self.sec_loc)
        r_note.pack(fill="x", pady=2)
        self._loc_note_lbl = tk.Label(r_note, text="Ghi chú:", font=(FONT_UI, 8), width=9, anchor="w")
        self._loc_note_lbl.pack(side="left")
        self.loc_note_entry = tk.Entry(r_note, textvariable=self.loc_note_var, relief="solid", bd=1, font=(FONT_UI, 8))
        self.loc_note_entry.pack(side="left", fill="x", expand=True)

        self.coord_lbl = tk.Label(self.sec_loc, text="Click vào bản đồ để chọn vị trí đo", font=(FONT_UI, 8), anchor="w")
        self.coord_lbl.pack(fill="x", pady=(4, 4))

        rx_row = tk.Frame(self.sec_loc)
        rx_row.pack(fill="x")
        self.set_rx_btn = tk.Button(
            rx_row, text="📡 Đặt làm Trạm RX (gốc)", command=self._set_rx_origin,
            relief="flat", cursor="hand2", padx=8, pady=4, font=(FONT_SEMI, 8),
        )
        self.set_rx_btn.pack(side="left", fill="x", expand=True, padx=(0, 3))
        self.clr_rx_btn = tk.Button(
            rx_row, text="Bỏ mốc RX", command=self._clear_rx_origin,
            relief="flat", cursor="hand2", padx=8, pady=4, font=(FONT_UI, 8),
        )
        self.clr_rx_btn.pack(side="left")
        self._loc_rows = [r_name, r_note, rx_row]

        # Section 2: Custom Time-Range Measurement & Save
        self.sec_time = tk.Frame(self.right, padx=10, pady=8, highlightthickness=1)
        self.sec_time.pack(fill="x", padx=8, pady=(0, 6))
        self.sec_time_title = tk.Label(self.sec_time, text="2. LƯU THÔNG SỐ THEO MIỀN THỜI GIAN TỰ CHỌN", font=(FONT_SEMI, 8), anchor="w")
        self.sec_time_title.pack(fill="x", pady=(0, 6))

        live_row = tk.Frame(self.sec_time)
        live_row.pack(fill="x", pady=(0, 6))
        self._live_lbl = tk.Label(live_row, text="Đo trực tiếp (giây):", font=(FONT_UI, 8))
        self._live_lbl.pack(side="left")
        self.live_sec_entry = tk.Entry(live_row, textvariable=self.live_sec_var, width=6, relief="solid", bd=1, font=(FONT_MONO, 9), justify="center")
        self.live_sec_entry.pack(side="left", padx=6)
        self.live_btn = tk.Button(
            live_row, text="▶ Bắt đầu đo tại điểm này", command=self._toggle_live_capture,
            relief="flat", cursor="hand2", padx=8, pady=4, font=(FONT_SEMI, 8),
        )
        self.live_btn.pack(side="right", fill="x", expand=True)

        q_row = tk.Frame(self.sec_time)
        q_row.pack(fill="x", pady=(2, 4))
        self._quick_lbl = tk.Label(q_row, text="Chọn nhanh:", font=(FONT_UI, 8))
        self._quick_lbl.pack(side="left", padx=(0, 4))
        self._quick_btns: List[tk.Button] = []
        for lbl, secs in [("30s", 30), ("1p", 60), ("5p", 300), ("Tất cả", 0)]:
            qb = tk.Button(
                q_row, text=lbl, command=lambda s=secs: self._set_quick_range(s),
                relief="flat", cursor="hand2", padx=6, pady=2, font=(FONT_SEMI, 8),
            )
            qb.pack(side="left", padx=2)
            self._quick_btns.append(qb)

        t_row = tk.Frame(self.sec_time)
        t_row.pack(fill="x", pady=3)
        self._from_lbl = tk.Label(t_row, text="Từ:", font=(FONT_UI, 8))
        self._from_lbl.pack(side="left")
        self.from_entry = tk.Entry(t_row, textvariable=self.from_time_var, width=10, relief="solid", bd=1, font=(FONT_MONO, 9))
        self.from_entry.pack(side="left", padx=(4, 8))
        self._to_lbl = tk.Label(t_row, text="Đến:", font=(FONT_UI, 8))
        self._to_lbl.pack(side="left")
        self.to_entry = tk.Entry(t_row, textvariable=self.to_time_var, width=10, relief="solid", bd=1, font=(FONT_MONO, 9))
        self.to_entry.pack(side="left", padx=(4, 0))
        self.from_entry.bind("<KeyRelease>", lambda _e: self._update_range_preview())
        self.to_entry.bind("<KeyRelease>", lambda _e: self._update_range_preview())

        self.range_preview_lbl = tk.Label(self.sec_time, text="", font=(FONT_UI, 8), anchor="w")
        self.range_preview_lbl.pack(fill="x", pady=(2, 5))

        self.save_range_btn = tk.Button(
            self.sec_time, text="💾 LƯU KẾT QUẢ THEO MIỀN THỜI GIAN", command=self._save_custom_range,
            relief="flat", cursor="hand2", pady=7, font=(FONT_SEMI, 9),
        )
        self.save_range_btn.pack(fill="x")
        self._time_rows = [live_row, q_row, t_row]

        # Section 3: Saved Points List & Detail
        self.sec_list = tk.Frame(self.right, padx=8, pady=6, highlightthickness=1)
        self.sec_list.pack(fill="both", expand=True, padx=8, pady=(0, 8))

        lh = tk.Frame(self.sec_list)
        lh.pack(fill="x", pady=(0, 4))
        self.sec_list_title = tk.Label(lh, text="3. ĐIỂM ĐO ĐÃ LƯU", font=(FONT_SEMI, 8))
        self.sec_list_title.pack(side="left")
        self.del_btn = tk.Button(
            lh, text="Xóa điểm", command=self._delete_selected_point,
            relief="flat", cursor="hand2", padx=7, pady=2, font=(FONT_UI, 8),
        )
        self.del_btn.pack(side="right")
        self._list_hdr = lh

        cols = ("loc", "win", "rssi", "pdr", "n")
        self.pts_tree = ttk.Treeview(self.sec_list, columns=cols, show="headings", height=7)
        for c, h, w in [("loc", "Vị trí", 118), ("win", "Miền TG", 88), ("rssi", "RSSI", 50), ("pdr", "PDR%", 44), ("n", "Gói", 32)]:
            self.pts_tree.heading(c, text=h)
            self.pts_tree.column(c, width=w, anchor="center" if c != "loc" else "w")
        sb = ttk.Scrollbar(self.sec_list, orient="vertical", command=self.pts_tree.yview)
        self.pts_tree.configure(yscrollcommand=sb.set)
        self.pts_tree.pack(side="top", fill="both", expand=True)
        self.pts_tree.bind("<<TreeviewSelect>>", self._on_tree_select)
        self.pts_tree.bind("<Delete>", lambda _e: self._delete_selected_point())

        self.detail_lbl = tk.Label(
            self.sec_list, text="Chọn 1 điểm đã lưu để xem thông số RF & kết quả chi tiết.",
            font=(FONT_UI, 8), justify="left", anchor="nw", wraplength=324, pady=6,
        )
        self.detail_lbl.pack(fill="x", pady=(4, 0))

        self._refresh_zone_buttons()

    # ------------------------------------------------------------------ Theme
    def apply_theme(self, T: Dict[str, str]) -> None:
        self.T = T
        self.configure(bg=T["bg"])
        self.hdr.configure(bg=T["panel"], highlightbackground=T["border"])
        self.main_wrap.configure(bg=T["bg"])
        self.map_box.configure(bg=T["panel"], highlightbackground=T["border"])
        self.right.configure(bg=T["panel"], highlightbackground=T["border"])
        self.title_lbl.configure(bg=T["panel"], fg=T["fg"])
        self.hint_lbl.configure(bg=T["panel"], fg=T["muted"])

        self.back_btn.configure(bg=T["info"], fg="#ffffff")
        self.export_cfg_btn.configure(bg=T["btn_bg"], fg=T["btn_fg"])
        self.export_csv_btn.configure(bg=T["up"], fg="#ffffff")

        for sec in (self.sec_loc, self.sec_time, self.sec_list):
            sec.configure(bg=T["panel2"], highlightbackground=T["border"])
        for r in self._loc_rows + self._time_rows + [self._list_hdr]:
            r.configure(bg=T["panel2"])

        for lbl, role in [
            (self.sec_loc_title, "info"), (self.sec_time_title, "info"), (self.sec_list_title, "info"),
            (self._loc_name_lbl, "muted"), (self._loc_note_lbl, "muted"), (self.coord_lbl, "fg"),
            (self._live_lbl, "muted"), (self._quick_lbl, "muted"), (self._from_lbl, "muted"),
            (self._to_lbl, "muted"), (self.range_preview_lbl, "warn"), (self.detail_lbl, "fg"),
        ]:
            lbl.configure(bg=T["panel2"], fg=T[role])

        for e in (self.loc_name_entry, self.loc_note_entry, self.live_sec_entry, self.from_entry, self.to_entry):
            e.configure(bg=T["entry_bg"], fg=T["entry_fg"], insertbackground=T["entry_fg"])

        self.set_rx_btn.configure(bg=T["tab_rx"], fg="#ffffff")
        self.clr_rx_btn.configure(bg=T["btn_bg"], fg=T["btn_fg"])
        self.live_btn.configure(bg=T["down"] if self._live_active else T["tab_tx"], fg="#ffffff")
        self.save_range_btn.configure(bg=T["up"], fg="#ffffff")
        self.del_btn.configure(bg=T["down"], fg="#ffffff")
        for qb in self._quick_btns:
            qb.configure(bg=T["btn_bg"], fg=T["btn_fg"])

        self._refresh_zone_buttons()
        self.redraw(hq=True)

    def _refresh_zone_buttons(self) -> None:
        for zid, b in self._zone_btns.items():
            if zid == self.active_zone:
                b.configure(bg="#FFF1F2", fg="#C02135", highlightbackground="#C02135", highlightthickness=1)
            else:
                b.configure(bg="#FFFFFF", fg="#1F2937", highlightthickness=0)
        if self.mode_3d:
            self.btn_3d.configure(text="⬡ 3D", bg="#FFF1F2", fg="#C02135", highlightthickness=1, highlightbackground="#FDA4AF")
        else:
            self.btn_3d.configure(text="▤ 2D", bg="#FFFFFF", fg="#374151", highlightthickness=0)

    # ------------------------------------------------------------------ 3D Perspective Projection (MapLibre-compatible)
    def _cam_params(self, w: float, h: float, ss: float = 1.0) -> Tuple[float, float, float, float, float, float, float, float]:
        cos_lat = math.cos(math.radians(self.center_lat))
        ppm = (512.0 * (2.0 ** self.zoom) * ss) / (40075016.686 * cos_lat)
        cam_dist = max(300.0 * ss, h * 1.50)
        p_rad = math.radians(self.pitch if self.mode_3d else 0.0)
        b_rad = math.radians(self.bearing)
        return (cos_lat, ppm, cam_dist, math.cos(p_rad), math.sin(p_rad), math.cos(b_rad), math.sin(b_rad), h * 0.50)

    def project(self, lng: float, lat: float, z_m: float, w: float, h: float, cam: Tuple[float, ...]) -> Tuple[float, float, float]:
        cos_lat, ppm, cam_dist, cos_p, sin_p, cos_b, sin_b, half_h = cam
        mx = (lng - self.center_lng) * 111320.0 * cos_lat
        my = (lat - self.center_lat) * 110540.0
        rx = mx * cos_b - my * sin_b
        ry = mx * sin_b + my * cos_b
        px_x = rx * ppm
        px_y = ry * ppm
        px_z = z_m * ppm
        cy = -px_y * cos_p - px_z * sin_p
        cz = cam_dist + px_y * sin_p - px_z * cos_p
        if cz < 30.0:
            cz = 30.0
        sc = cam_dist / cz
        return (w * 0.5 + px_x * sc, half_h + cy * sc, cz)

    def unproject(self, sx: float, sy: float) -> Tuple[float, float]:
        w = max(320.0, float(self.canvas.winfo_width()))
        h = max(240.0, float(self.canvas.winfo_height()))
        cos_lat, ppm, cam_dist, cos_p, sin_p, cos_b, sin_b, half_h = self._cam_params(w, h)
        dx = sx - w * 0.5
        dy = sy - half_h
        denom = cam_dist * cos_p + dy * sin_p
        if abs(denom) < 1e-4:
            denom = 1e-4
        px_y = (-dy * cam_dist) / denom
        cz = cam_dist + px_y * sin_p
        px_x = dx * cz / cam_dist
        rx = px_x / ppm
        ry = px_y / ppm
        mx = rx * cos_b + ry * sin_b
        my = -rx * sin_b + ry * cos_b
        lng = self.center_lng + mx / (111320.0 * cos_lat)
        lat = self.center_lat + my / 110540.0
        return (lng, lat)

    # ------------------------------------------------------------------ Map Controls
    def _select_zone(self, zid: str) -> None:
        self.active_zone = zid
        for z in HUST_ZONES:
            if z["id"] == zid:
                self.center_lng, self.center_lat = z["center"]
                self.zoom = float(z["zoom"])
                self.bearing = DEFAULT_BEARING
                break
        self._refresh_zone_buttons()
        self.redraw(hq=True)

    def _toggle_3d(self) -> None:
        self.mode_3d = not self.mode_3d
        self.pitch = DEFAULT_PITCH_3D if self.mode_3d else 0.0
        self._refresh_zone_buttons()
        self.redraw(hq=True)

    def _reset_view(self) -> None:
        self._select_zone("all")

    def _reset_bearing(self) -> None:
        self.bearing = 0.0
        self.redraw(hq=True)

    def _zoom_by(self, delta: float) -> None:
        self.zoom = max(14.8, min(19.2, self.zoom + delta))
        self.redraw(hq=True)

    def _on_wheel(self, ev) -> None:
        delta = 0.30 if ev.delta > 0 else -0.30
        lng1, lat1 = self.unproject(ev.x, ev.y)
        self.zoom = max(14.8, min(19.2, self.zoom + delta))
        lng2, lat2 = self.unproject(ev.x, ev.y)
        self.center_lng += (lng1 - lng2)
        self.center_lat += (lat1 - lat2)
        self.redraw(hq=False)
        self._schedule_hq_redraw()

    def _schedule_hq_redraw(self) -> None:
        if self._hq_after_id:
            try:
                self.after_cancel(self._hq_after_id)
            except Exception:
                pass
        self._hq_after_id = self.after(140, lambda: self.redraw(hq=True))

    def _on_mouse_down(self, ev, mode: str) -> None:
        if mode == "pan":
            self._drag_down = (ev.x, ev.y, self.center_lng, self.center_lat, "pan")
        else:
            self._drag_down = (ev.x, ev.y, self.bearing, self.pitch, "rotate")
        self._dragged = False

    def _on_mouse_drag(self, ev) -> None:
        if not self._drag_down:
            return
        x0, y0, v1, v2, mode = self._drag_down
        if abs(ev.x - x0) > 4 or abs(ev.y - y0) > 4:
            self._dragged = True
        if not self._dragged:
            return
        if mode == "pan":
            lng0, lat0 = self.unproject(x0, y0)
            lng1, lat1 = self.unproject(ev.x, ev.y)
            self.center_lng = v1 + (lng0 - lng1)
            self.center_lat = v2 + (lat0 - lat1)
            # Re-anchor smoothly
            self._drag_down = (ev.x, ev.y, self.center_lng, self.center_lat, "pan")
        else:
            self.bearing = (v1 + (ev.x - x0) * 0.35) % 360.0
            if self.mode_3d:
                self.pitch = max(10.0, min(60.0, v2 - (ev.y - y0) * 0.25))
        self.redraw(hq=False)

    def _on_mouse_up(self, ev) -> None:
        was_drag = self._dragged
        mode = self._drag_down[4] if self._drag_down else "pan"
        self._drag_down = None
        self._dragged = False
        if was_drag:
            self.redraw(hq=True)
            return
        if mode != "pan":
            return

        # 1) Check saved measurement pins
        for mx, my, pid in self._marker_hits:
            if math.hypot(ev.x - mx, ev.y - my) <= 13:
                self._select_saved_point(pid)
                return

        # 2) Check building label pins
        for x1, y1, x2, y2, bldg in self._bldg_pin_hits:
            if x1 <= ev.x <= x2 and y1 <= ev.y <= y2:
                self._select_building_point(bldg, bldg["lng"], bldg["lat"])
                return

        # 3) Otherwise unproject exact GPS point on ground plane
        lng, lat = self.unproject(ev.x, ev.y)
        hit_b = self._find_building_at(lng, lat)
        if hit_b:
            self._select_building_point(hit_b, lng, lat)
        else:
            self.selected_lnglat = (round(lng, 6), round(lat, 6))
            self.selected_bldg = None
            self.selected_point_id = None
            near = self._nearest_building(lng, lat)
            if near:
                d_near = haversine_m(lng, lat, near["lng"], near["lat"])
                self.loc_name_var.set(f"Gần {near['display_label'] or near['code']} ({d_near:.0f}m)")
            else:
                self.loc_name_var.set(f"Điểm ({lat:.5f}, {lng:.5f})")
            self._update_coord_label()
            self._update_range_preview()
            self.redraw(hq=True)

    def _select_building_point(self, bldg: Dict[str, Any], lng: float, lat: float) -> None:
        self.selected_lnglat = (round(lng, 6), round(lat, 6))
        self.selected_bldg = bldg
        self.selected_point_id = None
        self.loc_name_var.set(f"{bldg['name_vi']} ({bldg['code']})")
        self._update_coord_label()
        self._update_range_preview()
        self.redraw(hq=True)

    def _find_building_at(self, lng: float, lat: float) -> Optional[Dict[str, Any]]:
        for b in self.buildings:
            for ring in b["rings"]:
                if point_in_ring(lng, lat, ring):
                    return b
        return None

    def _nearest_building(self, lng: float, lat: float) -> Optional[Dict[str, Any]]:
        best, best_d = None, 1e9
        for b in self.buildings:
            d = haversine_m(lng, lat, b["lng"], b["lat"])
            if d < best_d:
                best, best_d = b, d
        return best

    def _distance_to_rx(self, lng: float, lat: float) -> Optional[float]:
        if not self.rx_origin:
            return None
        return round(haversine_m(lng, lat, self.rx_origin[0], self.rx_origin[1]), 1)

    def _update_coord_label(self) -> None:
        if not self.selected_lnglat:
            self.coord_lbl.configure(text="Click vào bản đồ để chọn vị trí đo")
            return
        lng, lat = self.selected_lnglat
        dist = self._distance_to_rx(lng, lat)
        dist_txt = f"  •  Cách RX: {dist:.1f} m" if dist is not None else ""
        self.coord_lbl.configure(text=f"GPS: {lat:.5f}, {lng:.5f}{dist_txt}")

    def _set_rx_origin(self) -> None:
        if not self.selected_lnglat:
            messagebox.showinfo("Trạm RX", "Hãy click chọn 1 vị trí trên bản đồ trước.")
            return
        lng, lat = self.selected_lnglat
        self.rx_origin = (lng, lat, self.loc_name_var.get().strip() or "Trạm RX")
        self._persist_saved_points()
        self._update_coord_label()
        self.redraw(hq=True)

    def _clear_rx_origin(self) -> None:
        self.rx_origin = None
        self._persist_saved_points()
        self._update_coord_label()
        self.redraw(hq=True)

    # ------------------------------------------------------------------ Time-Range & Live Capture
    def _set_quick_range(self, seconds: int) -> None:
        now = time.time()
        pkts = self.get_packets()
        if seconds == 0 and pkts:
            t0 = float(pkts[0].get("epoch", now - 60))
            t1 = float(pkts[-1].get("epoch", now))
        else:
            span = seconds if seconds > 0 else 60
            t0 = now - span
            t1 = now
        self.from_time_var.set(datetime.fromtimestamp(t0).strftime("%H:%M:%S"))
        self.to_time_var.set(datetime.fromtimestamp(t1).strftime("%H:%M:%S"))
        self._update_range_preview()

    def _update_range_preview(self) -> None:
        t0 = parse_hms_to_today_epoch(self.from_time_var.get())
        t1 = parse_hms_to_today_epoch(self.to_time_var.get())
        if t0 is None or t1 is None or t1 < t0:
            self.range_preview_lbl.configure(text="Định dạng thời gian: HH:MM:SS (Từ <= Đến)")
            return
        pkts = self.get_packets()
        cnt = sum(1 for p in pkts if t0 <= float(p.get("epoch", 0.0)) <= t1)
        if cnt > 0:
            self.range_preview_lbl.configure(text=f"Tìm thấy {cnt} gói tin trong [{self.from_time_var.get()} → {self.to_time_var.get()}]")
        else:
            self.range_preview_lbl.configure(text="0 gói COM trong khoảng này (sẽ lưu snapshot RF hiện tại)")

    def _toggle_live_capture(self) -> None:
        if self._live_active:
            self._finish_live_capture()
            return
        if not self.selected_lnglat:
            messagebox.showinfo("Chưa chọn vị trí", "Hãy click chọn 1 vị trí trên bản đồ trước khi bắt đầu đo.")
            return
        try:
            dur = max(3.0, min(3600.0, float(self.live_sec_var.get().strip())))
        except Exception:
            dur = 15.0
            self.live_sec_var.set("15")
        self._live_active = True
        self._live_start_ts = time.time()
        self._live_target_s = dur
        self.live_btn.configure(bg=self.T["down"], text=f"■ Dừng ({int(dur)}s)")
        self._tick_live_capture()

    def _tick_live_capture(self) -> None:
        if not self._live_active:
            return
        elapsed = time.time() - self._live_start_ts
        rem = max(0.0, self._live_target_s - elapsed)
        pkts = [p for p in self.get_packets() if float(p.get("epoch", 0.0)) >= self._live_start_ts]
        self.live_btn.configure(text=f"■ Dừng ({rem:.0f}s • {len(pkts)} gói)")
        self.from_time_var.set(datetime.fromtimestamp(self._live_start_ts).strftime("%H:%M:%S"))
        self.to_time_var.set(datetime.now().strftime("%H:%M:%S"))
        if elapsed >= self._live_target_s:
            self._finish_live_capture()
            return
        self._live_timer_id = self.after(300, self._tick_live_capture)

    def _finish_live_capture(self) -> None:
        if not self._live_active:
            return
        self._live_active = False
        if self._live_timer_id:
            try:
                self.after_cancel(self._live_timer_id)
            except Exception:
                pass
            self._live_timer_id = None
        self.live_btn.configure(bg=self.T["tab_tx"], text="▶ Bắt đầu đo tại điểm này")
        self._save_point_for_window(self._live_start_ts, time.time(), mode="LIVE_TIMER")

    def _save_custom_range(self) -> None:
        if not self.selected_lnglat:
            messagebox.showinfo("Chưa chọn vị trí", "Hãy click chọn 1 vị trí trên bản đồ trước khi lưu.")
            return
        t0 = parse_hms_to_today_epoch(self.from_time_var.get())
        t1 = parse_hms_to_today_epoch(self.to_time_var.get())
        if t0 is None or t1 is None or t1 < t0:
            messagebox.showerror("Miền thời gian không hợp lệ", "Vui lòng nhập Từ / Đến theo dạng HH:MM:SS (Từ <= Đến).")
            return
        self._save_point_for_window(t0, t1, mode="CUSTOM_RANGE")

    def _save_point_for_window(self, t0: float, t1: float, mode: str) -> None:
        if not self.selected_lnglat:
            return
        lng, lat = self.selected_lnglat
        rf_cfg, rf_metrics = self.get_rf_state()
        stats = aggregate_packets(self.get_packets(), rf_cfg, rf_metrics, t0, t1)
        pid = f"P{int(time.time() * 1000) % 10000000}"
        pt = {
            "id": pid,
            "saved_at": datetime.now().strftime("%Y-%m-%d %H:%M:%S"),
            "capture_mode": mode,
            "name": self.loc_name_var.get().strip() or f"Điểm ({lat:.5f}, {lng:.5f})",
            "note": self.loc_note_var.get().strip(),
            "building": self.selected_bldg["code"] if self.selected_bldg else "",
            "zone": self.selected_bldg["zone"] if self.selected_bldg else "",
            "lng": lng,
            "lat": lat,
            "dist_rx_m": self._distance_to_rx(lng, lat),
            **stats,
        }
        self.saved_points.insert(0, pt)
        self.selected_point_id = pid
        self._persist_saved_points()
        self._refresh_saved_tree()
        self._show_point_detail(pt)
        self.redraw(hq=True)
        self.on_log("INFO", f"[MAP] Đã lưu điểm '{pt['name']}' ({pt['t_start']}→{pt['t_end']}, {pt['pkt_count']} gói, RSSI={pt['rssi_avg']})")

    # ------------------------------------------------------------------ Saved List & Export
    def _refresh_saved_tree(self) -> None:
        for item in self.pts_tree.get_children():
            self.pts_tree.delete(item)
        for pt in self.saved_points:
            rssi_s = f"{pt['rssi_avg']:.0f}" if pt.get("rssi_avg") is not None else "--"
            pdr_s = f"{pt['pdr_avg']:.0f}" if pt.get("pdr_avg") is not None else "--"
            win_s = f"{pt.get('t_start', '')[:5]}-{pt.get('t_end', '')[:5]}"
            self.pts_tree.insert("", "end", iid=pt["id"], values=(pt["name"], win_s, rssi_s, pdr_s, pt.get("pkt_count", 0)))

    def _on_tree_select(self, _ev) -> None:
        sel = self.pts_tree.selection()
        if sel:
            self._select_saved_point(sel[0])

    def _select_saved_point(self, pid: str) -> None:
        self.selected_point_id = pid
        for pt in self.saved_points:
            if pt["id"] == pid:
                self.selected_lnglat = (float(pt["lng"]), float(pt["lat"]))
                self.selected_bldg = self._find_building_at(pt["lng"], pt["lat"])
                self.loc_name_var.set(pt["name"])
                self.loc_note_var.set(pt.get("note", ""))
                self._update_coord_label()
                self._show_point_detail(pt)
                try:
                    self.pts_tree.selection_set(pid)
                except Exception:
                    pass
                break
        self.redraw(hq=False)
        self._schedule_hq_redraw()

    def _show_point_detail(self, pt: Dict[str, Any]) -> None:
        rf = pt.get("rf_cfg") or {}
        bw_k = f"{rf.get('bw', 125000) / 1000:g}k" if rf.get("bw") else "--"
        dist_s = f" | Cách RX: {pt['dist_rx_m']}m" if pt.get("dist_rx_m") is not None else ""
        rssi_s = f"{pt['rssi_avg']} dBm ({pt['rssi_min']}..{pt['rssi_max']})" if pt.get("rssi_avg") is not None else "--"
        snr_s = f"{pt['snr_avg']} dB" if pt.get("snr_avg") is not None else "--"
        pdr_s = f"{pt['pdr_avg']}%" if pt.get("pdr_avg") is not None else "--"
        txt = (
            f"{pt['name']}  [{pt['grade']}]{dist_s}\n"
            f"Miền TG: {pt['t_start']} → {pt['t_end']} ({pt['duration_s']}s • {pt['pkt_count']} gói)\n"
            f"RSSI: {rssi_s} | SNR: {snr_s} | PDR: {pdr_s}\n"
            f"RF: SF{rf.get('sf', '?')} / {bw_k} / 4/{rf.get('cr', '?')} / TX +{rf.get('tx_pwr', '?')}dBm / ToA {pt.get('toa_ms', '--')}ms"
        )
        if pt.get("note"):
            txt += f"\nGhi chú: {pt['note']}"
        self.detail_lbl.configure(text=txt)

    def _delete_selected_point(self) -> None:
        pid = self.selected_point_id
        if not pid:
            sel = self.pts_tree.selection()
            if sel:
                pid = sel[0]
        if not pid:
            self.detail_lbl.configure(text="Hãy chọn 1 điểm đo trong danh sách (hoặc bấm vào ghim trên bản đồ) rồi nhấn 'Xóa điểm'.")
            return
        target = next((p for p in self.saved_points if p["id"] == pid), None)
        if not target:
            self.selected_point_id = None
            self._refresh_saved_tree()
            self.detail_lbl.configure(text="Không tìm thấy điểm đo đã chọn.")
            return
        self.saved_points = [p for p in self.saved_points if p["id"] != pid]
        self.selected_point_id = None
        self.selected_lnglat = None
        self.selected_bldg = None
        self.loc_name_var.set("")
        self.loc_note_var.set("")
        self._update_coord_label()
        self._persist_saved_points()
        self._refresh_saved_tree()
        self.detail_lbl.configure(text=f"Đã xóa điểm đo '{target.get('name', pid)}'.")
        self.on_log("INFO", f"[MAP] Đã xóa điểm '{target.get('name', pid)}'")
        self.redraw(hq=False)
        self._schedule_hq_redraw()

    def _export_csv(self) -> None:
        if not self.saved_points:
            messagebox.showinfo("Xuất CSV", "Chưa có điểm đo nào được lưu trên bản đồ.")
            return
        stamp = datetime.now().strftime("%Y%m%d_%H%M%S")
        out_path = os.path.join(self.log_dir, f"map_survey_{stamp}.csv")
        fields = [
            "id", "saved_at", "name", "building", "zone", "lat", "lng", "dist_rx_m", "note",
            "capture_mode", "t_start", "t_end", "duration_s", "pkt_count", "grade",
            "rssi_avg", "rssi_min", "rssi_max", "snr_avg", "pdr_avg", "lm_avg",
            "delta_avg", "i_ma_avg", "toa_ms", "sens_dbm", "link_budget_db", "duty_pct",
            "sf", "bw", "cr", "tx_pwr", "rx_pwr", "tx_per",
        ]
        with open(out_path, "w", newline="", encoding="utf-8") as f:
            w = csv.writer(f)
            w.writerow(fields)
            for pt in self.saved_points:
                rf = pt.get("rf_cfg") or {}
                row = [pt.get(k, "") for k in fields[:-6]] + [
                    rf.get("sf", ""), rf.get("bw", ""), rf.get("cr", ""),
                    rf.get("tx_pwr", ""), rf.get("rx_pwr", ""), rf.get("tx_per", ""),
                ]
                w.writerow(row)
        self.on_log("INFO", f"[MAP] Đã xuất CSV: {os.path.basename(out_path)}")
        messagebox.showinfo("Xuất CSV thành công", f"Đã lưu {len(self.saved_points)} điểm đo:\n{out_path}")

    def _export_map_config(self) -> None:
        path = filedialog.asksaveasfilename(
            title="Xuất bản đồ HUST GeoJSON",
            defaultextension=".geojson",
            initialfile="hust_campus_map_export.geojson",
            filetypes=[("GeoJSON files", "*.geojson"), ("JSON files", "*.json")],
        )
        if not path:
            return
        out = dict(self.raw_geojson)
        out["rx_origin"] = list(self.rx_origin) if self.rx_origin else None
        out["survey_points"] = self.saved_points
        with open(path, "w", encoding="utf-8") as f:
            json.dump(out, f, ensure_ascii=False, indent=2)
        messagebox.showinfo("Xuất GeoJSON thành công", f"Đã xuất nguyên bản đồ GeoJSON + điểm đo:\n{path}")

    # ------------------------------------------------------------------ High-Quality 3D Render (PIL 2x AA + Canvas Pills)
    def _draw_pill(
        self, x: float, y: float, text: str, bg: str, fg: str, border: str,
        dot: Optional[str] = None, font_size: int = 8, italic: bool = False,
    ) -> Tuple[float, float, float, float]:
        c = self.canvas
        pad_x = 6
        dot_w = 9 if dot else 0
        tw = max(24, len(text) * (font_size * 0.68)) + pad_x * 2 + dot_w
        th = font_size + 10
        x1, y1, x2, y2 = x - tw / 2, y - th / 2, x + tw / 2, y + th / 2
        c.create_rectangle(x1, y1, x2, y2, fill=bg, outline=border, width=1)
        tx = x + (dot_w / 2)
        if dot:
            dx = x1 + 8
            c.create_oval(dx - 2.8, y - 2.8, dx + 2.8, y + 2.8, fill=dot, outline="")
        fnt = (FONT_SEMI, font_size, "italic") if italic else (FONT_SEMI, font_size)
        c.create_text(tx, y, text=text, fill=fg, font=fnt)
        return (x1, y1, x2, y2)

    def redraw(self, hq: bool = True) -> None:
        c = self.canvas
        w = max(320, int(c.winfo_width()))
        h = max(240, int(c.winfo_height()))
        sel_code = self.selected_bldg["code"] if self.selected_bldg else None
        ss = 2 if hq else 1
        cache_key = (
            w, h, round(self.center[0], 6), round(self.center[1], 6),
            round(self.zoom, 3), round(self.pitch, 1), round(self.bearing, 1),
            bool(self.mode_3d), sel_code, ss,
        )
        # Tai su dung anh nen 3D da render neu camera khong doi (chon/xoa/luu diem -> 0.5ms, het giat lag!)
        if self._bg_cache_key != cache_key or self._bg_tk_img is None:
            rw, rh = w * ss, h * ss
            cam = self._cam_params(float(rw), float(rh), float(ss))

            img = Image.new("RGB", (rw, rh), (244, 245, 247))  # #F4F5F7
            draw = ImageDraw.Draw(img, "RGBA")

            def proj_ring(ring: List[List[float]], z: float = 0.0) -> List[Tuple[float, float]]:
                return [self.project(p[0], p[1], z, rw, rh, cam)[:2] for p in ring]

            # 1. Campus boundary (#FAF8F4 / #D0D5DD)
            for ring in self.boundaries:
                pts = proj_ring(ring)
                if len(pts) >= 3:
                    draw.polygon(pts, fill=(250, 248, 244, 245), outline=(208, 213, 221, 255))

            # 2. Courtyards & Stadium
            green_fills = {
                "stadium": (207, 227, 201, 235),
                "pitch":   (207, 227, 201, 235),
                "plaza":   (239, 236, 228, 235),
            }
            for ring, gk in self.courtyards:
                pts = proj_ring(ring)
                if len(pts) >= 3:
                    fill = green_fills.get(gk, (220, 234, 215, 235))
                    out = (220, 215, 203, 255) if gk == "plaza" else (184, 212, 176, 255)
                    draw.polygon(pts, fill=fill, outline=out)

            # 3. Water (Hồ Tiền, Fountain, Pool)
            for ring in self.waters:
                pts = proj_ring(ring)
                if len(pts) >= 3:
                    draw.polygon(pts, fill=(174, 214, 241, 242), outline=(127, 179, 213, 255))

            # 4. Real GeoJSON campus roads (project 1 lan duy nhat)
            wk_proj = [(proj_ring(line), wc) for line, wc in self.walkways if wc in ("main_avenue", "campus_road")]
            for pts, wc in wk_proj:
                if len(pts) >= 2:
                    if wc == "main_avenue":
                        draw.line(pts, fill=(138, 145, 155, 255), width=max(3, int(6.6 * ss)), joint="curve")
                    else:
                        draw.line(pts, fill=(168, 174, 184, 255), width=max(2, int(3.8 * ss)), joint="curve")
            for pts, wc in wk_proj:
                if len(pts) >= 2:
                    if wc == "main_avenue":
                        draw.line(pts, fill=(176, 182, 190, 255), width=max(2, int(4.8 * ss)), joint="curve")
                    else:
                        draw.line(pts, fill=(196, 201, 208, 255), width=max(1, int(2.4 * ss)), joint="curve")

            # 5. Real GeoJSON outer roads (project 1 lan duy nhat)
            road_w = {"primary": (12.5, 9.8), "secondary": (10.0, 7.6), "tertiary": (8.5, 6.2)}
            rd_proj = [(proj_ring(line), rc) for line, rc in self.roads]
            for pts, rc in rd_proj:
                if len(pts) >= 2:
                    cw_r, _ = road_w.get(rc, (8.5, 6.2))
                    draw.line(pts, fill=(120, 128, 140, 255), width=max(2, int(cw_r * ss)), joint="curve")
            for pts, rc in rd_proj:
                if len(pts) >= 2:
                    _, core_r = road_w.get(rc, (8.5, 6.2))
                    draw.line(pts, fill=(164, 170, 180, 255), width=max(1, int(core_r * ss)), joint="curve")

            # 6. 3D Extruded Buildings (sorted back-to-front by camera depth cz)
            lx, ly = math.sin(math.radians(210.0)), math.cos(math.radians(210.0))
            b_rad = math.radians(self.bearing)
            cos_b, sin_b = math.cos(b_rad), math.sin(b_rad)

            bldg_order = []
            for b in self.buildings:
                _, _, cz = self.project(b["lng"], b["lat"], 0.0, rw, rh, cam)
                bldg_order.append((cz, b))
            bldg_order.sort(key=lambda item: item[0], reverse=True)

            for _, b in bldg_order:
                is_sel = (sel_code == b["code"])
                fill_hex, stroke_hex, _ = _building_colors(b["code"], b["is_academic"], is_sel)
                base_rgb = hex_to_rgb(fill_hex)
                stroke_rgb = hex_to_rgb(stroke_hex)
                h_m = b["height_m"] if self.mode_3d else 0.0
                bh_m = b["base_height_m"] if self.mode_3d else 0.0

                for ring in b["rings"]:
                    base_pts = [self.project(p[0], p[1], bh_m, rw, rh, cam) for p in ring]
                    top_pts = [self.project(p[0], p[1], h_m, rw, rh, cam) for p in ring] if h_m > bh_m else base_pts

                    if self.mode_3d and h_m > bh_m:
                        walls = []
                        n = len(ring) - 1
                        for i in range(n):
                            p0, p1 = base_pts[i], base_pts[i + 1]
                            t0, t1 = top_pts[i], top_pts[i + 1]
                            avg_cz = (p0[2] + p1[2]) * 0.5
                            dx = ring[i + 1][0] - ring[i][0]
                            dy = ring[i + 1][1] - ring[i][1]
                            ln = math.hypot(dx, dy) + 1e-12
                            nx, ny = dy / ln, -dx / ln
                            rnx = nx * cos_b - ny * sin_b
                            rny = nx * sin_b + ny * cos_b
                            ndotl = max(-1.0, min(1.0, rnx * lx + rny * ly))
                            shade = 0.72 + 0.22 * (ndotl * 0.5 + 0.5)
                            wcol = shade_rgb(base_rgb, shade)
                            quad = [(p0[0], p0[1]), (p1[0], p1[1]), (t1[0], t1[1]), (t0[0], t0[1])]
                            walls.append((avg_cz, quad, wcol))
                        walls.sort(key=lambda item: item[0], reverse=True)
                        for _, quad, wcol in walls:
                            draw.polygon(quad, fill=(*wcol, 240), outline=(*stroke_rgb, 150))

                    roof_xy = [(p[0], p[1]) for p in top_pts]
                    if len(roof_xy) >= 3:
                        roof_col = shade_rgb(base_rgb, 1.03) if self.mode_3d else base_rgb
                        draw.polygon(roof_xy, fill=(*roof_col, 242), outline=(*stroke_rgb, 255))

            if ss > 1:
                # BILINEAR nhanh hon ~5x so voi LANCZOS, chat luong chong rang cua van min
                img = img.resize((w, h), Image.Resampling.BILINEAR)

            self._bg_tk_img = ImageTk.PhotoImage(img)
            self._bg_cache_key = cache_key

        # Render onto Tkinter Canvas (background tu cache!)
        c.delete("all")
        self._tk_img = self._bg_tk_img
        c.create_image(0, 0, anchor="nw", image=self._tk_img)

        # 1x camera for crisp vector overlays & labels
        cam1 = self._cam_params(float(w), float(h))
        self._marker_hits = []
        self._bldg_pin_hits = []

        # 7. Dashed red link lines from RX origin to saved/selected points
        if self.rx_origin:
            rx_sx, rx_sy, _ = self.project(self.rx_origin[0], self.rx_origin[1], 12.0 if self.mode_3d else 0.0, w, h, cam1)
            for pt in self.saved_points:
                px, py, _ = self.project(pt["lng"], pt["lat"], 12.0 if self.mode_3d else 0.0, w, h, cam1)
                c.create_line(rx_sx, rx_sy, px, py, fill="#C02135", dash=(6, 4), width=1.8)
            if self.selected_lnglat:
                px, py, _ = self.project(self.selected_lnglat[0], self.selected_lnglat[1], 12.0 if self.mode_3d else 0.0, w, h, cam1)
                c.create_line(rx_sx, rx_sy, px, py, fill="#C02135", dash=(6, 4), width=2.4)
                dist = self._distance_to_rx(self.selected_lnglat[0], self.selected_lnglat[1])
                if dist is not None and dist > 2:
                    self._draw_pill((rx_sx + px) / 2, (rx_sy + py) / 2, f"{dist:.0f} m", "#FFF1F2", "#C02135", "#FDA4AF", font_size=7)

        # 8. Street labels (exact HustCampusMap.tsx positions)
        for name, lng, lat in STREET_LABELS:
            sx, sy, _ = self.project(lng, lat, 0.0, w, h, cam1)
            if 10 < sx < w - 10 and 10 < sy < h - 10:
                self._draw_pill(sx, sy, name, "#FFFFFF", "#4B5563", "#CBD5E1", font_size=7)

        # 9. Priority-based collision-avoiding badges (exact HustCampusMap.tsx logic!)
        managed: List[Tuple[int, float, str, float, float, str, Optional[Dict[str, Any]]]] = []
        for lbl, lng, lat in self.gates:
            managed.append((850, 15.2, "gate", lng, lat, lbl, None))
        for lbl, lng, lat in self.landmarks:
            managed.append((300, 15.6, "landmark", lng, lat, lbl, None))
        for b in self.buildings:
            lbl = b["display_label"]
            if not lbl:
                continue
            code = b["code"]
            is_sel = (sel_code == code)
            prio = 1000 if is_sel else (700 if code in MAJOR_ACADEMIC_CODES else (500 if code in SECONDARY_ACADEMIC_CODES else (400 if b["is_academic"] else 150)))
            min_z = 14.5 if is_sel else (15.0 if code in MAJOR_ACADEMIC_CODES else (16.0 if code in SECONDARY_ACADEMIC_CODES else (16.4 if b["is_academic"] else 17.0)))
            managed.append((prio, min_z, "bldg", b["lng"], b["lat"], lbl, b))

        managed.sort(key=lambda item: item[0], reverse=True)
        placed: List[Tuple[float, float, float, float]] = []

        for _prio, min_z, kind, lng, lat, lbl, bldg in managed:
            if self.zoom < min_z:
                continue
            z_off = (bldg["height_m"] * 0.65) if (bldg and self.mode_3d) else 0.0
            sx, sy, _ = self.project(lng, lat, z_off, w, h, cam1)
            if not (20 < sx < w - 20 and 45 < sy < h - 45):
                continue
            est_w = max(38.0, len(lbl) * 6.4 + 18.0)
            est_h = 20.0
            box = (sx - est_w / 2 - 4, sy - est_h / 2 - 3, sx + est_w / 2 + 4, sy + est_h / 2 + 3)
            if any(not (box[2] < pb[0] or box[0] > pb[2] or box[3] < pb[1] or box[1] > pb[3]) for pb in placed):
                continue
            placed.append(box)
            if kind == "gate":
                self._draw_pill(sx, sy, lbl, "#FEF3C7", "#78350F", "#D97706", font_size=8)
            elif kind == "landmark":
                self._draw_pill(sx, sy, lbl, "#FFFFFF", "#2B5B84", "#CBD5E1", font_size=7, italic=True)
            elif kind == "bldg" and bldg:
                is_sel = (sel_code == bldg["code"])
                _, _, dot_col = _building_colors(bldg["code"], bldg["is_academic"], is_sel)
                if is_sel:
                    rect = self._draw_pill(sx, sy, lbl, "#C02135", "#FFFFFF", "#8F1525", dot="#FFFFFF", font_size=8)
                else:
                    rect = self._draw_pill(sx, sy, lbl, "#FFFFFF", "#1F2937", "#CBD5E1", dot=dot_col, font_size=8)
                self._bldg_pin_hits.append((*rect, bldg))

        # 10. RX Origin Beacon
        if self.rx_origin:
            rx_sx, rx_sy, _ = self.project(self.rx_origin[0], self.rx_origin[1], 12.0 if self.mode_3d else 0.0, w, h, cam1)
            c.create_oval(rx_sx - 9, rx_sy - 9, rx_sx + 9, rx_sy + 9, fill="#2563EB", outline="#FFFFFF", width=2)
            self._draw_pill(rx_sx, rx_sy - 18, "RX", "#2563EB", "#FFFFFF", "#1D4ED8", font_size=7)

        # 11. Saved LoRa Survey Pins
        grade_col = {"ON_DINH": "#16A34A", "CANH_BAO": "#F59E0B", "KHONG_ON_DINH": "#DC2626", "RF_OFFLINE": "#2563EB"}
        for pt in self.saved_points:
            px, py, _ = self.project(pt["lng"], pt["lat"], 14.0 if self.mode_3d else 0.0, w, h, cam1)
            col = grade_col.get(pt.get("grade", ""), "#2563EB")
            is_sel = (pt["id"] == self.selected_point_id)
            r = 8 if is_sel else 6
            c.create_oval(px - r, py - r, px + r, py + r, fill=col, outline="#FFFFFF", width=2)
            self._marker_hits.append((px, py, pt["id"]))
            tag = f"{pt['rssi_avg']:.0f} dBm" if pt.get("rssi_avg") is not None else pt["name"][:12]
            self._draw_pill(px, py - 18, tag, "#0F172A" if is_sel else "#FFFFFF", "#FFFFFF" if is_sel else "#0F172A", col, font_size=7)

        # 12. Active Clicked Pin (not yet saved)
        if self.selected_lnglat and not self.selected_point_id:
            px, py, _ = self.project(self.selected_lnglat[0], self.selected_lnglat[1], 14.0 if self.mode_3d else 0.0, w, h, cam1)
            c.create_oval(px - 10, py - 10, px + 10, py + 10, outline="#C02135", width=2)
            c.create_oval(px - 4, py - 4, px + 4, py + 4, fill="#C02135", outline="#FFFFFF", width=1.5)
