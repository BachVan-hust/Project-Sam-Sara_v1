#!/usr/bin/env python3
"""
image_map_tab.py - Ban do 2D sieu muot dung nguyen anh HUST MAP (da cat vien do).
- Zoom chi phong to (zoom in 1.0x -> 5.0x); zoom out max = dung khit toan bo anh.
- Pan bi gioi han trong khung anh.
- Giu day du tinh nang: chon vi tri, dat moc RX, do theo mien thoi gian, luu diem,
  xoa diem (nut / phim Delete), xuat CSV, ve duong noi RX <-> TX.
"""
from __future__ import annotations

import csv
import json
import math
import os
import time
import tkinter as tk
from datetime import datetime
from tkinter import messagebox, simpledialog, ttk
from typing import Any, Callable, Dict, List, Optional, Tuple

from PIL import Image, ImageTk

FONT_UI = "Segoe UI Variable Text"
FONT_SEMI = "Segoe UI Semibold"
FONT_MONO = "Consolas"

MAP_IMG_PATH = os.path.join(os.path.dirname(os.path.abspath(__file__)), "hust_map_2d.png")


def _parse_hhmmss(s: str) -> Optional[float]:
    s = (s or "").strip()
    if not s:
        return None
    parts = s.split(":")
    if len(parts) not in (2, 3):
        return None
    try:
        hh = int(parts[0])
        mm = int(parts[1])
        ss = int(parts[2]) if len(parts) == 3 else 0
    except ValueError:
        return None
    now = datetime.now()
    dt = now.replace(hour=hh, minute=mm, second=ss, microsecond=0)
    return dt.timestamp()


def _fmt_hhmmss(epoch: float) -> str:
    return datetime.fromtimestamp(epoch).strftime("%H:%M:%S")


def _avg(vals: List[float]) -> Optional[float]:
    return round(sum(vals) / len(vals), 2) if vals else None


def summarize_packets(
    pkts: List[Dict[str, Any]],
    t_start: float,
    t_end: float,
    rf_cfg: Dict[str, Any],
    rf_metrics: Dict[str, Any],
) -> Dict[str, Any]:
    in_win = [p for p in pkts if t_start <= float(p.get("epoch", 0.0)) <= t_end]
    valid_rf = [p for p in in_win if p.get("err") != "NO_LORA" and p.get("rssi") is not None]
    rssis = [float(p["rssi"]) for p in valid_rf]
    snrs = [float(p["snr"]) for p in valid_rf if p.get("snr") is not None]
    pdrs = [float(p["pdr"]) for p in valid_rf if p.get("pdr") is not None]
    lms = [float(p["link_margin_db"]) for p in valid_rf if p.get("link_margin_db") is not None]
    imas = [float(p["i_ma"]) for p in in_win if p.get("i_ma") is not None]
    deltas = [float(p["delta_ms"]) for p in valid_rf if p.get("delta_ms") is not None]
    # Tinh so goi loi CRC & mat goi trong mien thoi gian
    crc_vals = [int(p.get("rf_err", 0)) for p in in_win if p.get("rf_err") is not None]
    lost_vals = [int(p.get("lost", 0)) for p in in_win if p.get("lost") is not None]
    crc_cnt = (max(0, crc_vals[-1] - crc_vals[0]) if len(crc_vals) >= 2 else (crc_vals[0] if crc_vals else 0))
    lost_cnt = (max(0, lost_vals[-1] - lost_vals[0]) if len(lost_vals) >= 2 else (lost_vals[0] if lost_vals else 0))
    if not valid_rf:
        grade = "RF_OFFLINE"
    elif (sum(pdrs) / len(pdrs) if pdrs else 0.0) >= 95.0 and (sum(lms) / len(lms) if lms else 0.0) >= 12.0:
        grade = "ON_DINH"
    elif (sum(lms) / len(lms) if lms else -1.0) >= 0.0:
        grade = "CHAP_CHON"
    else:
        grade = "MAT_SONG"
    return {
        "pkt_count": len(in_win),
        "valid_rf_count": len(valid_rf),
        "crc_err_count": crc_cnt,
        "lost_count": lost_cnt,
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


class ImageMapTab(tk.Frame):
    """Ban do 2D anh tinh sieu muot, chi cho phep zoom in tu 1.0x -> 5.0x."""

    def __init__(
        self,
        parent: tk.Widget,
        log_dir: str,
        get_packets: Callable[[], List[Dict[str, Any]]],
        get_rf_state: Callable[[], Tuple[Dict[str, Any], Dict[str, Any]]],
        on_log: Callable[[str, str], None],
        theme: Dict[str, str],
    ) -> None:
        super().__init__(parent)
        self.log_dir = log_dir
        self.store_path = os.path.join(log_dir, "map_survey_points_2d.json")
        self.get_packets = get_packets
        self.get_rf_state = get_rf_state
        self.on_log = on_log
        self.T = theme

        # Load original cropped map image once (untouched pixels)
        self.base_img = Image.open(MAP_IMG_PATH).convert("RGB")
        self.img_w, self.img_h = self.base_img.size

        # Camera state in normalized image coords [0..1]
        # zoom = 1.0 -> full map fits inside canvas (MAX zoom out!)
        self.zoom = 1.0
        self.cx = 0.5
        self.cy = 0.5
        self._last_view_box = (0.0, 0.0, 1.0, 1.0)  # (x0, y0, x1, y1) in image pixels
        self._last_draw_rect = (0, 0, 100, 100)     # (ox, oy, dw, dh) on canvas
        self._tk_img: Optional[ImageTk.PhotoImage] = None
        self._render_key: Optional[Tuple[Any, ...]] = None
        self._resize_after: Optional[str] = None

        # Pan / click state
        self._drag_start: Optional[Tuple[int, int, float, float]] = None
        self._drag_moved = False

        # Survey state (u, v normalized 0..1 on image) - multi-sheet support
        self.sheets: Dict[str, Dict[str, Any]] = {}
        self.active_sheet_name = "Mặc định"
        self.rx_origin: Optional[Tuple[float, float]] = None
        self.selected_uv: Optional[Tuple[float, float]] = None
        self.selected_point_id: Optional[str] = None
        self.saved_points: List[Dict[str, Any]] = []
        self._marker_hits: List[Tuple[float, float, str]] = []
        self._suppress_tree_select = False

        # Live capture timer
        self._live_timer_id: Optional[str] = None
        self._live_start_epoch = 0.0
        self._live_target_sec = 15

        # Form vars
        self.loc_name_var = tk.StringVar(value="")
        self.loc_note_var = tk.StringVar(value="")
        self.sheet_var = tk.StringVar(value="Mặc định")
        self.live_dur_var = tk.StringVar(value="15")
        now_e = time.time()
        self.t_start_var = tk.StringVar(value=_fmt_hhmmss(now_e - 60))
        self.t_end_var = tk.StringVar(value=_fmt_hhmmss(now_e))

        self._load_saved_points()
        self._build_ui()
        self.apply_theme(theme)

    # ------------------------------------------------------------------ Storage (Multi-Sheet)
    @staticmethod
    def _default_sheet_name() -> str:
        now = datetime.now()
        h = now.hour
        buoi = "Sáng" if 5 <= h < 12 else ("Chiều" if 12 <= h < 18 else "Tối")
        return f"{buoi} {now.strftime('%d-%m-%Y')}"

    def _sync_active_to_sheets(self) -> None:
        self.sheets[self.active_sheet_name] = {
            "rx_origin": {"u": round(self.rx_origin[0], 5), "v": round(self.rx_origin[1], 5)} if self.rx_origin else None,
            "points": self.saved_points,
        }

    def _load_active_from_sheets(self) -> None:
        sh = self.sheets.get(self.active_sheet_name) or {"rx_origin": None, "points": []}
        rx = sh.get("rx_origin")
        self.rx_origin = (float(rx["u"]), float(rx["v"])) if (isinstance(rx, dict) and "u" in rx and "v" in rx) else None
        pts = sh.get("points", [])
        self.saved_points = list(pts) if isinstance(pts, list) else []
        self.selected_uv = None
        self.selected_point_id = None

    def _load_saved_points(self) -> None:
        self.sheets = {"Mặc định": {"rx_origin": None, "points": []}}
        self.active_sheet_name = "Mặc định"
        if os.path.exists(self.store_path):
            try:
                with open(self.store_path, "r", encoding="utf-8") as f:
                    data = json.load(f)
                if isinstance(data.get("sheets"), dict) and data["sheets"]:
                    self.sheets = data["sheets"]
                    act = data.get("active_sheet")
                    self.active_sheet_name = act if act in self.sheets else next(iter(self.sheets.keys()))
                else:
                    # Tu dong chuyen dinh dang cu (1 sheet) sang multi-sheet
                    self.sheets = {
                        "Mặc định": {
                            "rx_origin": data.get("rx_origin"),
                            "points": data.get("points", []) if isinstance(data.get("points"), list) else [],
                        }
                    }
                    self.active_sheet_name = "Mặc định"
            except Exception:
                pass
        self._load_active_from_sheets()

    def _persist_saved_points(self) -> None:
        os.makedirs(self.log_dir, exist_ok=True)
        self._sync_active_to_sheets()
        payload = {
            "map_name": "HUST 2D Map (hust_map_2d.png)",
            "updated_at": datetime.now().isoformat(timespec="seconds"),
            "active_sheet": self.active_sheet_name,
            "sheets": self.sheets,
        }
        with open(self.store_path, "w", encoding="utf-8") as f:
            json.dump(payload, f, ensure_ascii=False, indent=2)

    def _refresh_sheet_combo(self) -> None:
        names = list(self.sheets.keys())
        self.sheet_cb["values"] = names
        self.sheet_var.set(self.active_sheet_name)

    def _on_sheet_change(self, _ev=None) -> None:
        target = self.sheet_var.get()
        if not target or target == self.active_sheet_name or target not in self.sheets:
            return
        self._sync_active_to_sheets()
        self.active_sheet_name = target
        self._load_active_from_sheets()
        self.loc_name_var.set("")
        self.loc_note_var.set("")
        self._update_coord_label()
        self._persist_saved_points()
        self._refresh_saved_tree()
        self.detail_lbl.configure(text=f"Đang xem bản đồ '{target}' ({len(self.saved_points)} điểm).")
        self.redraw()

    def _create_new_sheet(self) -> None:
        suggest = self._default_sheet_name()
        name = simpledialog.askstring(
            "Tạo bản đồ mới (New Sheet)",
            "Nhập tên bản đồ mới (ví dụ: Sáng 26-12-2026):",
            initialvalue=suggest,
            parent=self,
        )
        if not name:
            return
        name = name.strip()
        if not name:
            return
        # Tranh trung ten
        if name in self.sheets:
            i = 2
            while f"{name} ({i})" in self.sheets:
                i += 1
            name = f"{name} ({i})"
        self._sync_active_to_sheets()
        self.sheets[name] = {"rx_origin": None, "points": []}
        self.active_sheet_name = name
        self._load_active_from_sheets()
        self.loc_name_var.set("")
        self.loc_note_var.set("")
        self._update_coord_label()
        self._persist_saved_points()
        self._refresh_sheet_combo()
        self._refresh_saved_tree()
        self.detail_lbl.configure(text=f"Đã tạo bản đồ mới '{name}'. Click lên bản đồ để bắt đầu đo.")
        self.on_log("INFO", f"[MAP 2D] Tạo sheet mới: '{name}'")
        self.redraw()

    def _delete_current_sheet(self) -> None:
        if len(self.sheets) <= 1:
            messagebox.showinfo("Xóa sheet", "Phải giữ lại ít nhất 1 bản đồ.")
            return
        cur = self.active_sheet_name
        if not messagebox.askyesno("Xóa bản đồ", f"Xóa toàn bộ điểm trong bản đồ '{cur}'?"):
            return
        del self.sheets[cur]
        self.active_sheet_name = next(iter(self.sheets.keys()))
        self._load_active_from_sheets()
        self.loc_name_var.set("")
        self.loc_note_var.set("")
        self._update_coord_label()
        self._persist_saved_points()
        self._refresh_sheet_combo()
        self._refresh_saved_tree()
        self.detail_lbl.configure(text=f"Đã xóa sheet '{cur}'. Đang xem '{self.active_sheet_name}'.")
        self.redraw()

    # ------------------------------------------------------------------ UI
    def _build_ui(self) -> None:
        # Header bar
        self.hdr = tk.Frame(self, padx=10, pady=6, highlightthickness=1)
        self.hdr.pack(fill="x")
        self.hdr_title = tk.Label(self.hdr, text="Bản đồ ĐHBK", font=(FONT_SEMI, 10))
        self.hdr_title.pack(side="left", padx=(0, 8))
        self.sheet_lbl = tk.Label(self.hdr, text="Buổi đo", font=(FONT_SEMI, 9))
        self.sheet_lbl.pack(side="left", padx=(4, 2))
        self.sheet_cb = ttk.Combobox(self.hdr, textvariable=self.sheet_var, state="readonly", width=18, font=(FONT_UI, 9))
        self.sheet_cb.pack(side="left", padx=2)
        self.sheet_cb.bind("<<ComboboxSelected>>", self._on_sheet_change)
        self.new_sheet_btn = tk.Button(self.hdr, text="Buổi đo mới", command=self._create_new_sheet,
                                       relief="flat", cursor="hand2", padx=8, pady=4, font=(FONT_SEMI, 9))
        self.new_sheet_btn.pack(side="left", padx=(4, 2))
        self.del_sheet_btn = tk.Button(self.hdr, text="Xóa buổi này", command=self._delete_current_sheet,
                                       relief="flat", cursor="hand2", padx=7, pady=4, font=(FONT_UI, 9))
        self.del_sheet_btn.pack(side="left", padx=2)
        self.hdr_hint = tk.Label(self.hdr, text="Bấm để chọn điểm, cuộn để phóng to", font=(FONT_UI, 9))
        self.hdr_hint.pack(side="left", padx=(8, 0))
        self.export_btn = tk.Button(self.hdr, text="Xuất CSV", command=self._export_csv,
                                    relief="flat", cursor="hand2", padx=10, pady=4, font=(FONT_SEMI, 9))
        self.export_btn.pack(side="right", padx=2)

        # Body split
        self.body = tk.Frame(self)
        self.body.pack(fill="both", expand=True)

        # Left map canvas (fixed viewport, zoom-in only)
        self.map_wrap = tk.Frame(self.body)
        self.map_wrap.pack(side="left", fill="both", expand=True)

        self.canvas = tk.Canvas(self.map_wrap, highlightthickness=0, cursor="crosshair", bg="#1e2430")
        self.canvas.pack(fill="both", expand=True)
        self.canvas.bind("<Configure>", self._on_resize)
        self.canvas.bind("<MouseWheel>", self._on_wheel)
        self.canvas.bind("<Button-4>", lambda e: self._zoom_at(1.25, e.x, e.y))
        self.canvas.bind("<Button-5>", lambda e: self._zoom_at(0.8, e.x, e.y))
        self.canvas.bind("<ButtonPress-1>", self._on_down)
        self.canvas.bind("<B1-Motion>", self._on_drag)
        self.canvas.bind("<ButtonRelease-1>", self._on_up)

        # Floating zoom controls (+ / - / Reset 1x)
        self.zoom_box = tk.Frame(self.canvas, highlightthickness=1)
        self.z_in_btn = tk.Button(self.zoom_box, text="+", width=3, relief="flat", cursor="hand2",
                                  font=(FONT_SEMI, 10), command=lambda: self._zoom_center(1.3))
        self.z_in_btn.pack(fill="x")
        self.z_out_btn = tk.Button(self.zoom_box, text="−", width=3, relief="flat", cursor="hand2",
                                   font=(FONT_SEMI, 10), command=lambda: self._zoom_center(1 / 1.3))
        self.z_out_btn.pack(fill="x")
        self.z_rst_btn = tk.Button(self.zoom_box, text="1x", width=3, relief="flat", cursor="hand2",
                                   font=(FONT_SEMI, 9), command=self._reset_view)
        self.z_rst_btn.pack(fill="x")
        self.zoom_box.place(relx=0.985, rely=0.97, anchor="se")

        self.zoom_lbl = tk.Label(self.canvas, text="1.0x (Toàn bản đồ)", font=(FONT_SEMI, 9), padx=8, pady=3)
        self.zoom_lbl.place(x=10, y=10, anchor="nw")

        # Right panel (same 3 sections as previous map)
        px = self._px = lambda n: int(n * max(1.0, self.winfo_fpixels("1i") / 96.0))
        self.right = tk.Frame(self.body, width=px(392), highlightthickness=1)
        self.right.pack(side="right", fill="y")
        self.right.pack_propagate(False)

        # Section 1: Selected point
        self.sec_loc = tk.Frame(self.right, padx=10, pady=8, highlightthickness=1)
        self.sec_loc.pack(fill="x", padx=8, pady=(8, 6))
        self.sec1_title = tk.Label(self.sec_loc, text="1. Vị trí đang chọn", font=(FONT_SEMI, 11, "bold"))
        self.sec1_title.pack(anchor="w", pady=(0, 4))

        r1 = tk.Frame(self.sec_loc)
        r1.pack(fill="x", pady=2)
        self.loc_lbl1 = tk.Label(r1, text="Tên điểm:", font=(FONT_UI, 9), width=9, anchor="w")
        self.loc_lbl1.pack(side="left")
        self.loc_name_entry = tk.Entry(r1, textvariable=self.loc_name_var, relief="solid", bd=1, font=(FONT_UI, 9))
        self.loc_name_entry.pack(side="left", fill="x", expand=True)

        r2 = tk.Frame(self.sec_loc)
        r2.pack(fill="x", pady=2)
        self.loc_lbl2 = tk.Label(r2, text="Ghi chú:", font=(FONT_UI, 9), width=9, anchor="w")
        self.loc_lbl2.pack(side="left")
        self.loc_note_entry = tk.Entry(r2, textvariable=self.loc_note_var, relief="solid", bd=1, font=(FONT_UI, 9))
        self.loc_note_entry.pack(side="left", fill="x", expand=True)

        self.coord_lbl = tk.Label(self.sec_loc, text="Click vào bản đồ để chọn vị trí đo", font=(FONT_UI, 9), anchor="w")
        self.coord_lbl.pack(fill="x", pady=(3, 4))

        rx_row = tk.Frame(self.sec_loc)
        rx_row.pack(fill="x")
        self.set_rx_btn = tk.Button(rx_row, text="Đặt làm Trạm RX (gốc)", command=self._set_rx_origin,
                                    relief="flat", cursor="hand2", padx=8, pady=4, font=(FONT_SEMI, 9))
        self.set_rx_btn.pack(side="left", fill="x", expand=True, padx=(0, 3))
        self.clr_rx_btn = tk.Button(rx_row, text="Bỏ mốc RX", command=self._clear_rx_origin,
                                    relief="flat", cursor="hand2", padx=8, pady=4, font=(FONT_UI, 9))
        self.clr_rx_btn.pack(side="left")
        self._sec1_rows = [r1, r2, rx_row]

        # Section 2: Time-window measurement
        self.sec_time = tk.Frame(self.right, padx=10, pady=8, highlightthickness=1)
        self.sec_time.pack(fill="x", padx=8, pady=(0, 6))
        self.sec2_title = tk.Label(self.sec_time, text="2. Đo trong khoảng thời gian", font=(FONT_SEMI, 11, "bold"))
        self.sec2_title.pack(anchor="w", pady=(0, 4))

        live_row = tk.Frame(self.sec_time)
        live_row.pack(fill="x", pady=2)
        self.live_lbl = tk.Label(live_row, text="Đo trực tiếp (giây):", font=(FONT_UI, 9), anchor="w")
        self.live_lbl.pack(side="left")
        self.live_entry = tk.Entry(live_row, textvariable=self.live_dur_var, width=5, relief="solid", bd=1, font=(FONT_MONO, 9), justify="center")
        self.live_entry.pack(side="left", padx=4)
        self.live_btn = tk.Button(live_row, text="Bắt đầu đo", command=self._toggle_live_capture,
                                  relief="flat", cursor="hand2", padx=8, pady=4, font=(FONT_SEMI, 9))
        self.live_btn.pack(side="left", fill="x", expand=True)

        q_row = tk.Frame(self.sec_time)
        q_row.pack(fill="x", pady=3)
        self.q_lbl = tk.Label(q_row, text="Chọn nhanh:", font=(FONT_UI, 9), anchor="w")
        self.q_lbl.pack(side="left", padx=(0, 4))
        self._q_btns: List[tk.Button] = []
        for label, secs in [("30s", 30), ("1p", 60), ("5p", 300), ("Tất cả", 0)]:
            b = tk.Button(q_row, text=label, command=lambda s=secs: self._set_quick_range(s),
                          relief="flat", cursor="hand2", padx=6, pady=2, font=(FONT_UI, 9))
            b.pack(side="left", padx=2)
            self._q_btns.append(b)

        t_row = tk.Frame(self.sec_time)
        t_row.pack(fill="x", pady=2)
        self.tf_lbl = tk.Label(t_row, text="Từ:", font=(FONT_UI, 9))
        self.tf_lbl.pack(side="left")
        self.t_start_entry = tk.Entry(t_row, textvariable=self.t_start_var, width=9, relief="solid", bd=1, font=(FONT_MONO, 9), justify="center")
        self.t_start_entry.pack(side="left", padx=(2, 8))
        self.tt_lbl = tk.Label(t_row, text="Đến:", font=(FONT_UI, 9))
        self.tt_lbl.pack(side="left")
        self.t_end_entry = tk.Entry(t_row, textvariable=self.t_end_var, width=9, relief="solid", bd=1, font=(FONT_MONO, 9), justify="center")
        self.t_end_entry.pack(side="left", padx=2)
        self.t_start_entry.bind("<KeyRelease>", lambda _e: self._update_range_preview())
        self.t_end_entry.bind("<KeyRelease>", lambda _e: self._update_range_preview())

        self.range_preview_lbl = tk.Label(self.sec_time, text="0 gói COM trong khoảng này", font=(FONT_UI, 9), anchor="w", justify="left", wraplength=px(346))
        self.range_preview_lbl.pack(fill="x", pady=(2, 5))

        self.save_range_btn = tk.Button(self.sec_time, text="Lưu kết quả đo",
                                        command=self._save_custom_range, relief="flat", cursor="hand2", pady=7, font=(FONT_SEMI, 9))
        self.save_range_btn.pack(fill="x")
        self._time_rows = [live_row, q_row, t_row]

        # Section 3: Saved points list
        self.sec_list = tk.Frame(self.right, padx=8, pady=6, highlightthickness=1)
        self.sec_list.pack(fill="both", expand=True, padx=8, pady=(0, 8))

        lh = tk.Frame(self.sec_list)
        lh.pack(fill="x", pady=(0, 4))
        self.sec_list_title = tk.Label(lh, text="3. Điểm đo đã lưu", font=(FONT_SEMI, 11, "bold"))
        self.sec_list_title.pack(side="left")
        self.del_btn = tk.Button(lh, text="Xóa điểm", command=self._delete_selected_point,
                                 relief="flat", cursor="hand2", padx=7, pady=2, font=(FONT_UI, 9))
        self.del_btn.pack(side="right")
        self._list_hdr = lh

        tree_wrap = tk.Frame(self.sec_list)
        tree_wrap.pack(fill="both", expand=True)
        cols = ("loc", "win", "rssi", "pdr", "n")
        self.pts_tree = ttk.Treeview(tree_wrap, columns=cols, show="headings", height=6)
        for c, h, w in [("loc", "Vị trí", 118), ("win", "Giờ đo", 92), ("rssi", "RSSI", 50), ("pdr", "Nhận %", 60), ("n", "Gói", 42)]:
            self.pts_tree.heading(c, text=h)
            self.pts_tree.column(c, width=px(w), anchor="center" if c != "loc" else "w")
        sb = ttk.Scrollbar(tree_wrap, orient="vertical", command=self.pts_tree.yview)
        self.pts_tree.configure(yscrollcommand=sb.set)
        self.pts_tree.pack(side="left", fill="both", expand=True)
        sb.pack(side="right", fill="y")
        self.pts_tree.bind("<<TreeviewSelect>>", self._on_tree_select)
        self.pts_tree.bind("<Delete>", lambda _e: self._delete_selected_point())

        self.detail_lbl = tk.Label(
            self.sec_list, text="Chọn một điểm đã lưu để xem kết quả chi tiết.",
            font=(FONT_UI, 9), justify="left", anchor="nw", wraplength=px(346), pady=5, height=5,
        )
        self.detail_lbl.pack(fill="x", pady=(4, 0))
        self._refresh_sheet_combo()
        self._refresh_saved_tree()

    # ------------------------------------------------------------------ Theme
    def _tk_controls(self, w: tk.Misc) -> List[Any]:
        out: List[Any] = [w] if w.winfo_class() in ("Button", "Entry") else []
        for ch in w.winfo_children():
            out += self._tk_controls(ch)
        return out

    def apply_theme(self, T: Dict[str, str]) -> None:
        self.T = T
        self.configure(bg=T["bg"])
        self.body.configure(bg=T["bg"])
        self.map_wrap.configure(bg=T["canvas"])
        self.canvas.configure(bg=T["canvas"])
        self.hdr.configure(bg=T["panel"], highlightbackground=T["border"])
        self.hdr_title.configure(bg=T["panel"], fg=T["fg"])
        self.sheet_lbl.configure(bg=T["panel"], fg=T["muted"])
        self.hdr_hint.configure(bg=T["panel"], fg=T["muted"])
        self.new_sheet_btn.configure(bg=T["btn_bg"], fg=T["btn_fg"])
        self.del_sheet_btn.configure(bg=T["btn_bg"], fg=T["btn_fg"])
        self.export_btn.configure(bg=T["btn_bg"], fg=T["btn_fg"])
        self.zoom_box.configure(bg=T["panel"], highlightbackground=T["border"])
        for zb in (self.z_in_btn, self.z_out_btn, self.z_rst_btn):
            zb.configure(bg=T["panel2"], fg=T["fg"])
        self.zoom_lbl.configure(bg=T["panel2"], fg=T["fg"])
        self.right.configure(bg=T["panel"], highlightbackground=T["border"])
        for w in self._tk_controls(self):  # bo vien trang mac dinh cua tk
            w.configure(highlightthickness=1 if isinstance(w, tk.Entry) else 0, bd=0, relief="flat")
            if isinstance(w, tk.Entry):
                w.configure(highlightbackground=T["border"], highlightcolor=T["info"])
            else:
                w.configure(activebackground=T["btn_hi"], activeforeground=T["fg"])
        is_dark = T.get("bg", "").lower().startswith("#0") or T.get("bg", "").lower().startswith("#1")
        if hasattr(self, "pts_tree"):
            if is_dark:
                self.pts_tree.tag_configure("grade_ok",   background="#064e3b", foreground="#a7f3d0")
                self.pts_tree.tag_configure("grade_warn", background="#451a03", foreground="#fde68a")
                self.pts_tree.tag_configure("grade_off",  background="#450a0a", foreground="#fecaca")
            else:
                self.pts_tree.tag_configure("grade_ok",   background="#dcfce7", foreground="#166534")
                self.pts_tree.tag_configure("grade_warn", background="#fef3c7", foreground="#92400e")
                self.pts_tree.tag_configure("grade_off",  background="#fee2e2", foreground="#991b1b")

        for sec in (self.sec_loc, self.sec_time, self.sec_list):
            sec.configure(bg=T["panel"], highlightbackground=T["border"])
        for row in (*self._sec1_rows, *self._time_rows, self._list_hdr):
            row.configure(bg=T["panel"])
        for lbl, fg in [
            (self.sec1_title, T["fg"]), (self.sec2_title, T["fg"]), (self.sec_list_title, T["fg"]),
            (self.loc_lbl1, T["muted"]), (self.loc_lbl2, T["muted"]), (self.coord_lbl, T["muted"]),
            (self.live_lbl, T["muted"]), (self.q_lbl, T["muted"]), (self.tf_lbl, T["muted"]),
            (self.tt_lbl, T["muted"]), (self.range_preview_lbl, T["muted"]), (self.detail_lbl, T["fg"]),
        ]:
            lbl.configure(bg=T["panel"], fg=fg)
        for ent in (self.loc_name_entry, self.loc_note_entry, self.live_entry, self.t_start_entry, self.t_end_entry):
            ent.configure(bg=T["entry_bg"], fg=T["entry_fg"], insertbackground=T["entry_fg"])
        self.set_rx_btn.configure(bg=T["btn_bg"], fg=T["btn_fg"])
        self.clr_rx_btn.configure(bg=T["btn_bg"], fg=T["btn_fg"])
        self.live_btn.configure(bg=T["btn_bg"], fg=T["btn_fg"])
        self.save_range_btn.configure(bg=T["accent"], fg="#ffffff", activebackground=T["accent_hi"], activeforeground="#ffffff")
        self.del_btn.configure(bg=T["btn_bg"], fg=T["down"])
        for b in self._q_btns:
            b.configure(bg=T["btn_bg"], fg=T["btn_fg"])

    # ------------------------------------------------------------------ Zoom / Pan (1.0x -> 5.0x ONLY)
    def _clamp_cam(self) -> None:
        self.zoom = max(1.0, min(5.0, self.zoom))
        half = 0.5 / self.zoom
        self.cx = max(half, min(1.0 - half, self.cx))
        self.cy = max(half, min(1.0 - half, self.cy))

    def _on_resize(self, _ev) -> None:
        if self._resize_after:
            try:
                self.after_cancel(self._resize_after)
            except Exception:
                pass
        self._resize_after = self.after(40, self.redraw)

    def _reset_view(self) -> None:
        self.zoom = 1.0
        self.cx = 0.5
        self.cy = 0.5
        self.redraw()

    def _zoom_center(self, factor: float) -> None:
        self.zoom *= factor
        self._clamp_cam()
        self.redraw()

    def _zoom_at(self, factor: float, sx: float, sy: float) -> None:
        # Keep the image pixel under cursor anchored while zooming
        uv = self._screen_to_uv(sx, sy)
        new_z = max(1.0, min(5.0, self.zoom * factor))
        if abs(new_z - self.zoom) < 1e-4:
            return
        self.zoom = new_z
        if uv is not None:
            ox, oy, dw, dh = self._last_draw_rect
            fx = (sx - ox) / max(1.0, dw)
            fy = (sy - oy) / max(1.0, dh)
            span = 1.0 / self.zoom
            self.cx = uv[0] + (0.5 - fx) * span
            self.cy = uv[1] + (0.5 - fy) * span
        self._clamp_cam()
        self.redraw()

    def _on_wheel(self, ev) -> None:
        factor = 1.2 if ev.delta > 0 else (1.0 / 1.2)
        self._zoom_at(factor, ev.x, ev.y)

    def _on_down(self, ev) -> None:
        self._drag_start = (ev.x, ev.y, self.cx, self.cy)
        self._drag_moved = False

    def _on_drag(self, ev) -> None:
        if not self._drag_start:
            return
        sx0, sy0, cx0, cy0 = self._drag_start
        dx, dy = ev.x - sx0, ev.y - sy0
        if abs(dx) + abs(dy) > 4:
            self._drag_moved = True
        if self._drag_moved and self.zoom > 1.0:
            _ox, _oy, dw, dh = self._last_draw_rect
            span = 1.0 / self.zoom
            self.cx = cx0 - (dx / max(1.0, dw)) * span
            self.cy = cy0 - (dy / max(1.0, dh)) * span
            self._clamp_cam()
            self.redraw()

    def _on_up(self, ev) -> None:
        was_drag = self._drag_moved
        self._drag_start = None
        self._drag_moved = False
        if was_drag:
            return
        # Hit saved pins first
        for mx, my, pid in self._marker_hits:
            if math.hypot(ev.x - mx, ev.y - my) <= 14:
                self._select_saved_point(pid)
                return
        uv = self._screen_to_uv(ev.x, ev.y)
        if uv is not None:
            self.selected_uv = uv
            self.selected_point_id = None
            cur_name = self.loc_name_var.get().strip()
            if (not cur_name) or cur_name.startswith("Điểm ("):
                self.loc_name_var.set(f"Điểm ({uv[0]*100:.0f}%, {uv[1]*100:.0f}%)")
            self._update_coord_label()
            self.redraw()

    def _screen_to_uv(self, sx: float, sy: float) -> Optional[Tuple[float, float]]:
        ox, oy, dw, dh = self._last_draw_rect
        if dw <= 0 or dh <= 0:
            return None
        if not (ox <= sx <= ox + dw and oy <= sy <= oy + dh):
            return None
        x0, y0, x1, y1 = self._last_view_box
        ix = x0 + ((sx - ox) / dw) * (x1 - x0)
        iy = y0 + ((sy - oy) / dh) * (y1 - y0)
        return (max(0.0, min(1.0, ix / self.img_w)), max(0.0, min(1.0, iy / self.img_h)))

    def _uv_to_screen(self, u: float, v: float) -> Tuple[float, float]:
        ox, oy, dw, dh = self._last_draw_rect
        x0, y0, x1, y1 = self._last_view_box
        ix, iy = u * self.img_w, v * self.img_h
        sx = ox + ((ix - x0) / max(1e-6, x1 - x0)) * dw
        sy = oy + ((iy - y0) / max(1e-6, y1 - y0)) * dh
        return (sx, sy)

    # ------------------------------------------------------------------ Render (Ultra Fast!)
    def redraw(self) -> None:
        c = self.canvas
        cw = max(200, int(c.winfo_width()))
        ch = max(200, int(c.winfo_height()))
        self._clamp_cam()

        # Fit full image aspect ratio strictly inside canvas at zoom=1.0
        scale = min(cw / float(self.img_w), ch / float(self.img_h))
        dw = max(1, int(round(self.img_w * scale)))
        dh = max(1, int(round(self.img_h * scale)))
        ox = (cw - dw) // 2
        oy = (ch - dh) // 2
        self._last_draw_rect = (ox, oy, dw, dh)

        half_w = (self.img_w * 0.5) / self.zoom
        half_h = (self.img_h * 0.5) / self.zoom
        x0 = max(0.0, self.cx * self.img_w - half_w)
        y0 = max(0.0, self.cy * self.img_h - half_h)
        x1 = min(float(self.img_w), x0 + 2.0 * half_w)
        y1 = min(float(self.img_h), y0 + 2.0 * half_h)
        self._last_view_box = (x0, y0, x1, y1)

        rkey = (ox, oy, dw, dh, int(x0), int(y0), int(x1), int(y1))
        if self._render_key != rkey or self._tk_img is None:
            crop = self.base_img.crop((int(x0), int(y0), max(int(x0) + 1, int(x1)), max(int(y0) + 1, int(y1))))
            resized = crop.resize((dw, dh), Image.Resampling.BILINEAR)
            self._tk_img = ImageTk.PhotoImage(resized)
            self._render_key = rkey
            c.delete("bg")
            c.create_image(ox, oy, anchor="nw", image=self._tk_img, tags="bg")
            c.tag_lower("bg")

        # Chi xoa & ve lai lop ghim/duong noi (< 0.1ms), KHONG bao gio ve lai anh nen khi chon/xoa diem!
        c.delete("ov")
        self.zoom_lbl.configure(text=f"{self.zoom:.1f}x (Toàn bản đồ)" if self.zoom <= 1.01 else f"{self.zoom:.1f}x")

        # Dashed link lines from RX origin
        if self.rx_origin:
            rx_x, rx_y = self._uv_to_screen(*self.rx_origin)
            for pt in self.saved_points:
                px, py = self._uv_to_screen(float(pt["u"]), float(pt["v"]))
                c.create_line(rx_x, rx_y, px, py, fill="#dc2626", dash=(6, 4), width=2, tags="ov")
            if self.selected_uv and not self.selected_point_id:
                sx, sy = self._uv_to_screen(*self.selected_uv)
                c.create_line(rx_x, rx_y, sx, sy, fill="#f59e0b", dash=(4, 4), width=2, tags="ov")
            c.create_rectangle(rx_x - 8, rx_y - 8, rx_x + 8, rx_y + 8, fill="#2563eb", outline="#ffffff", width=2, tags="ov")
            c.create_text(rx_x, rx_y - 16, text="RX (Gốc)", fill="#1d4ed8", font=(FONT_SEMI, 9), tags="ov")

        # Danh so thu tu theo dung mien thoi gian (cu -> moi: #1 .. #N) de khop 1:1 voi bao cao Word
        chron_pts = sorted(self.saved_points, key=lambda p: (str(p.get("saved_at", "")), str(p.get("id", ""))))
        seq_by_id = {p["id"]: idx for idx, p in enumerate(chron_pts, 1)}

        # Saved pins: vong tron danh so #1..#N theo thoi gian + nhan RSSI | SNR; click -> hien popup PDR/CRC/Margin
        self._marker_hits = []
        selected_popup: Optional[Tuple[float, float, Dict[str, Any]]] = None
        for pt in chron_pts:
            px, py = self._uv_to_screen(float(pt["u"]), float(pt["v"]))
            is_sel = (pt["id"] == self.selected_point_id)
            grade = pt.get("grade", "")
            col = "#00c087" if grade == "ON_DINH" else ("#f59e0b" if grade == "CHAP_CHON" else ("#ef4444" if grade in ("MAT_SONG", "RF_OFFLINE") else "#38bdf8"))
            r = 12 if is_sel else 10
            c.create_oval(px - r, py - r, px + r, py + r, fill=col, outline="#ffffff" if not is_sel else "#a855f7", width=2.5 if is_sel else 1.8, tags="ov")
            seq_no = seq_by_id.get(pt["id"], 0)
            c.create_text(px, py, text=str(seq_no), fill="#ffffff", font=(FONT_SEMI, 8 if is_sel else 7, "bold"), tags="ov")

            rssi_v = pt.get("rssi_avg")
            snr_v = pt.get("snr_avg")
            rssi_txt = f"{rssi_v:.0f}" if rssi_v is not None else "--"
            snr_txt = f"{snr_v:+.1f}" if snr_v is not None else "--"
            badge_txt = f"RSSI {rssi_txt} | SNR {snr_txt}"
            saved_t = str(pt.get("saved_at", ""))[-8:-3] if pt.get("saved_at") else ""
            raw_nm = pt.get("name", "")
            nm_txt = raw_nm if raw_nm.startswith("#") else f"#{seq_no:02d} • {saved_t}" if saved_t else f"#{seq_no:02d} {raw_nm}"
            box_w = max(124, len(badge_txt) * 6.3 + 12, len(nm_txt) * 6.3 + 12)
            by2 = py - r - 4
            by1 = by2 - 28
            bx1 = max(4, min(cw - box_w - 4, px - box_w / 2))
            bx2 = bx1 + box_w
            c.create_rectangle(bx1, by1, bx2, by2, fill="#0f172a", outline="#a855f7" if is_sel else col, width=1.6, tags="ov")
            c.create_text((bx1 + bx2) / 2, by1 + 8, text=nm_txt, fill="#f8fafc", font=(FONT_SEMI, 9), tags="ov")
            c.create_text((bx1 + bx2) / 2, by1 + 20, text=badge_txt, fill=col, font=(FONT_MONO, 7, "bold"), tags="ov")
            self._marker_hits.append((px, py, pt["id"]))
            if is_sel:
                selected_popup = (px, py, pt)

        # Popup khi click vao diem: tren = chat luong duong truyen truc tiep (PDR, CRC/Lost, Margin), duoi = thong so ban dau
        if selected_popup is not None:
            px, py, pt = selected_popup
            pdr_v = pt.get("pdr_avg")
            lm_v = pt.get("lm_avg")
            crc_v = pt.get("crc_err_count", 0)
            lost_v = pt.get("lost_count", 0)
            pdr_txt = f"{pdr_v:.1f}%" if pdr_v is not None else "--"
            lm_txt = f"{lm_v:+.1f} dB" if lm_v is not None else "--"
            rf = pt.get("rf_cfg") or {}
            bw_k = f"{rf.get('bw', 125000)/1000:g}k" if rf.get("bw") else "--"
            srx_v = pt.get("sens_dbm")
            toa_v = pt.get("toa_ms")
            ima_v = pt.get("i_ma_avg")
            pop_w, pop_h = 205, 112
            # Dat popup ben phai/duoi ghim de KHONG de len the RSSI/SNR phia tren
            lx1 = px + 14 if (px + 14 + pop_w < cw - 6) else max(6, px - 14 - pop_w)
            ly1 = min(ch - pop_h - 6, max(6, py + 2))
            lx2, ly2 = lx1 + pop_w, ly1 + pop_h
            c.create_rectangle(lx1, ly1, lx2, ly2, fill="#1e1b4b", outline="#a855f7", width=1.8, tags="ov")
            c.create_text(lx1 + 10, ly1 + 13, text=f"PDR       : {pdr_txt}", fill="#4ade80" if (pdr_v or 0) >= 95 else "#e2e8f0", anchor="w", font=(FONT_MONO, 8, "bold"), tags="ov")
            c.create_text(lx1 + 10, ly1 + 29, text=f"CRC/Lost  : {crc_v} / {lost_v}", fill="#fbbf24" if (crc_v or lost_v) else "#e2e8f0", anchor="w", font=(FONT_MONO, 8, "bold"), tags="ov")
            c.create_text(lx1 + 10, ly1 + 45, text=f"Margin    : {lm_txt}", fill="#38bdf8" if (lm_v is not None and lm_v >= 0) else "#f87171", anchor="w", font=(FONT_MONO, 8, "bold"), tags="ov")
            c.create_line(lx1 + 8, ly1 + 57, lx2 - 8, ly1 + 57, fill="#4c1d95", width=1, tags="ov")
            c.create_text(lx1 + 10, ly1 + 69, text=f"RF  : SF{rf.get('sf','?')}/{bw_k}/+{rf.get('tx_pwr','?')}dBm", fill="#c4b5fd", anchor="w", font=(FONT_MONO, 7), tags="ov")
            c.create_text(lx1 + 10, ly1 + 84, text=f"S_RX: {srx_v:.1f}dBm | ToA: {toa_v:.0f}ms" if (srx_v is not None and toa_v is not None) else "S_RX: -- | ToA: --", fill="#cbd5e1", anchor="w", font=(FONT_MONO, 7), tags="ov")
            c.create_text(lx1 + 10, ly1 + 99, text=f"I_avg: {ima_v:.1f} mA" if ima_v is not None else "I_avg: --", fill="#cbd5e1", anchor="w", font=(FONT_MONO, 7), tags="ov")

        # Active unselected click pin
        if self.selected_uv and not self.selected_point_id:
            sx, sy = self._uv_to_screen(*self.selected_uv)
            c.create_oval(sx - 7, sy - 7, sx + 7, sy + 7, fill="#dc2626", outline="#ffffff", width=2, tags="ov")

    # ------------------------------------------------------------------ Actions
    def _update_coord_label(self) -> None:
        if not self.selected_uv:
            self.coord_lbl.configure(text="Click vào bản đồ để chọn vị trí đo")
            return
        u, v = self.selected_uv
        self.coord_lbl.configure(text=f"Vị trí ảnh: X={u*100:.1f}%, Y={v*100:.1f}%")

    def _set_rx_origin(self) -> None:
        if not self.selected_uv:
            messagebox.showinfo("Trạm RX", "Hãy click chọn 1 vị trí trên bản đồ trước.")
            return
        self.rx_origin = self.selected_uv
        self._persist_saved_points()
        self.redraw()

    def _clear_rx_origin(self) -> None:
        self.rx_origin = None
        self._persist_saved_points()
        self.redraw()

    def _set_quick_range(self, secs: int) -> None:
        now_e = time.time()
        pkts = self.get_packets()
        if secs == 0 and pkts:
            self.t_start_var.set(_fmt_hhmmss(float(pkts[0].get("epoch", now_e - 60))))
            self.t_end_var.set(_fmt_hhmmss(float(pkts[-1].get("epoch", now_e))))
        else:
            dur = secs if secs > 0 else 60
            self.t_start_var.set(_fmt_hhmmss(now_e - dur))
            self.t_end_var.set(_fmt_hhmmss(now_e))
        self._update_range_preview()

    def _update_range_preview(self) -> None:
        ts = _parse_hhmmss(self.t_start_var.get())
        te = _parse_hhmmss(self.t_end_var.get())
        if ts is None or te is None or te < ts:
            self.range_preview_lbl.configure(text="Định dạng giờ chưa hợp lệ (HH:MM:SS)")
            return
        pkts = self.get_packets()
        cnt = sum(1 for p in pkts if ts <= float(p.get("epoch", 0.0)) <= te)
        if cnt > 0:
            self.range_preview_lbl.configure(text=f"{cnt} gói COM trong khoảng này")
        else:
            self.range_preview_lbl.configure(text="Chưa có gói nào trong khoảng này. Nếu lưu, điểm chỉ kèm cấu hình hiện tại.")

    def _toggle_live_capture(self) -> None:
        if self._live_timer_id:
            try:
                self.after_cancel(self._live_timer_id)
            except Exception:
                pass
            self._live_timer_id = None
            self.live_btn.configure(text="Bắt đầu đo")
            return
        if not self.selected_uv:
            messagebox.showinfo("Đo trực tiếp", "Hãy click chọn 1 vị trí trên bản đồ trước.")
            return
        try:
            self._live_target_sec = max(3, min(3600, int(self.live_dur_var.get().strip())))
        except ValueError:
            self._live_target_sec = 15
        self._live_start_epoch = time.time()
        self.t_start_var.set(_fmt_hhmmss(self._live_start_epoch))
        self._tick_live_capture()

    def _tick_live_capture(self) -> None:
        elapsed = time.time() - self._live_start_epoch
        remain = max(0, int(math.ceil(self._live_target_sec - elapsed)))
        self.t_end_var.set(_fmt_hhmmss(time.time()))
        self._update_range_preview()
        if remain <= 0:
            self._live_timer_id = None
            self.live_btn.configure(text="Bắt đầu đo")
            self._save_custom_range()
            return
        self.live_btn.configure(text=f"Đang đo... ({remain}s)")
        self._live_timer_id = self.after(1000, self._tick_live_capture)

    def _save_custom_range(self) -> None:
        if not self.selected_uv:
            messagebox.showinfo("Lưu điểm", "Hãy click chọn 1 vị trí trên bản đồ trước.")
            return
        ts = _parse_hhmmss(self.t_start_var.get())
        te = _parse_hhmmss(self.t_end_var.get())
        if ts is None or te is None or te < ts:
            messagebox.showerror("Lỗi miền thời gian", "Kiểm tra lại giờ Từ / Đến (HH:MM:SS).")
            return
        rf_cfg, rf_metrics = self.get_rf_state()
        pkts = self.get_packets()
        summary = summarize_packets(pkts, ts, te, rf_cfg, rf_metrics)
        # Neu khoang gio cu khong co goi nhung dang co goi COM moi -> tu quet 60s gan nhat
        if summary["pkt_count"] == 0 and pkts:
            now_e = time.time()
            ts2, te2 = now_e - 60.0, now_e
            s2 = summarize_packets(pkts, ts2, te2, rf_cfg, rf_metrics)
            if s2["pkt_count"] > 0:
                ts, te, summary = ts2, te2, s2
                self.t_start_var.set(_fmt_hhmmss(ts))
                self.t_end_var.set(_fmt_hhmmss(te))
        u, v = self.selected_uv
        name = self.loc_name_var.get().strip() or f"Điểm ({u*100:.0f}%, {v*100:.0f}%)"
        pid = f"P{int(time.time() * 100) % 10000000}"
        pt = {
            "id": pid,
            "saved_at": datetime.now().strftime("%Y-%m-%d %H:%M:%S"),
            "name": name,
            "note": self.loc_note_var.get().strip(),
            "u": round(u, 5),
            "v": round(v, 5),
            "t_start": self.t_start_var.get().strip(),
            "t_end": self.t_end_var.get().strip(),
            "duration_s": round(te - ts, 1),
            **summary,
        }
        self.saved_points.insert(0, pt)
        self.selected_point_id = pid
        self._persist_saved_points()
        self._refresh_saved_tree()
        self._show_point_detail(pt)
        self.redraw()
        self.on_log("INFO", f"[MAP 2D] Đã lưu '{name}' ({pt['t_start']}→{pt['t_end']}, {pt['pkt_count']} gói)")

    def _refresh_saved_tree(self) -> None:
        self._suppress_tree_select = True
        try:
            for item in self.pts_tree.get_children():
                self.pts_tree.delete(item)
            chron_pts = sorted(self.saved_points, key=lambda p: (str(p.get("saved_at", "")), str(p.get("id", ""))))
            for idx, pt in enumerate(chron_pts, 1):
                rssi_s = f"{pt['rssi_avg']:.0f}" if pt.get("rssi_avg") is not None else "--"
                pdr_s = f"{pt['pdr_avg']:.0f}" if pt.get("pdr_avg") is not None else "--"
                win_s = f"{pt.get('t_start', '')[:5]}-{pt.get('t_end', '')[:5]}"
                g = pt.get("grade", "")
                tag = "grade_ok" if g == "ON_DINH" else ("grade_warn" if g == "CHAP_CHON" else ("grade_off" if g in ("RF_OFFLINE", "MAT_SONG") else ""))
                nm = pt.get("name", "")
                if not nm.startswith("#"):
                    nm = f"#{idx:02d} • {nm}"
                self.pts_tree.insert("", "end", iid=pt["id"], values=(nm, win_s, rssi_s, pdr_s, pt.get("pkt_count", 0)), tags=(tag,) if tag else ())
        finally:
            self._suppress_tree_select = False

    def _on_tree_select(self, _ev) -> None:
        if self._suppress_tree_select:
            return
        sel = self.pts_tree.selection()
        if sel and sel[0] != self.selected_point_id:
            self._select_saved_point(sel[0], from_tree=True)

    def _select_saved_point(self, pid: str, from_tree: bool = False) -> None:
        self.selected_point_id = pid
        for pt in self.saved_points:
            if pt["id"] == pid:
                self.selected_uv = (float(pt["u"]), float(pt["v"]))
                self.loc_name_var.set(pt.get("name", ""))
                self.loc_note_var.set(pt.get("note", ""))
                self._update_coord_label()
                self._show_point_detail(pt)
                if not from_tree:
                    self._suppress_tree_select = True
                    try:
                        if self.pts_tree.selection() != (pid,):
                            self.pts_tree.selection_set(pid)
                    except Exception:
                        pass
                    finally:
                        self._suppress_tree_select = False
                break
        self.redraw()

    def _show_point_detail(self, pt: Dict[str, Any]) -> None:
        rf = pt.get("rf_cfg") or {}
        bw_k = f"{rf.get('bw', 125000) / 1000:g}k" if rf.get("bw") else "--"
        rssi_s = f"{pt['rssi_avg']} dBm ({pt['rssi_min']}..{pt['rssi_max']})" if pt.get("rssi_avg") is not None else "--"
        snr_s = f"{pt['snr_avg']} dB" if pt.get("snr_avg") is not None else "--"
        pdr_s = f"{pt['pdr_avg']}%" if pt.get("pdr_avg") is not None else "--"
        txt = (
            f"{pt['name']}  [{pt.get('grade', '')}]\n"
            f"Miền TG: {pt['t_start']} → {pt['t_end']} ({pt['duration_s']}s • {pt['pkt_count']} gói)\n"
            f"RSSI: {rssi_s} | SNR: {snr_s} | PDR: {pdr_s}\n"
            f"RF: SF{rf.get('sf', '?')} / {bw_k} / 4/{rf.get('cr', '?')} / TX +{rf.get('tx_pwr', '?')}dBm"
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
            self.detail_lbl.configure(text="Hãy chọn 1 điểm đo trong danh sách (hoặc bấm ghim trên bản đồ) rồi nhấn 'Xóa điểm'.")
            return
        target = next((p for p in self.saved_points if p["id"] == pid), None)
        if not target:
            self.selected_point_id = None
            self._refresh_saved_tree()
            return
        self.saved_points = [p for p in self.saved_points if p["id"] != pid]
        self.selected_point_id = None
        self.selected_uv = None
        self.loc_name_var.set("")
        self.loc_note_var.set("")
        self._update_coord_label()
        self._persist_saved_points()
        self._refresh_saved_tree()
        self.detail_lbl.configure(text=f"Đã xóa điểm đo '{target.get('name', pid)}'.")
        self.on_log("INFO", f"[MAP 2D] Đã xóa '{target.get('name', pid)}'")
        self.redraw()

    def _export_csv(self) -> None:
        if not self.saved_points:
            messagebox.showinfo("Xuất CSV", "Chưa có điểm đo nào được lưu.")
            return
        stamp = datetime.now().strftime("%Y%m%d_%H%M%S")
        safe_sheet = "".join(ch if ch.isalnum() or ch in ("-", "_") else "_" for ch in self.active_sheet_name).strip("_") or "sheet"
        out_path = os.path.join(self.log_dir, f"map_2d_{safe_sheet}_{stamp}.csv")
        fields = [
            "id", "saved_at", "name", "u", "v", "note",
            "t_start", "t_end", "duration_s", "pkt_count", "grade",
            "rssi_avg", "rssi_min", "rssi_max", "snr_avg", "pdr_avg",
            "lm_avg", "delta_avg", "i_ma_avg", "toa_ms", "sens_dbm", "link_budget_db", "duty_pct",
            "sf", "bw", "cr", "tx_pwr", "rx_pwr", "tx_per",
        ]
        with open(out_path, "w", newline="", encoding="utf-8") as f:
            w = csv.writer(f)
            w.writerow(fields)
            for pt in self.saved_points:
                rf = pt.get("rf_cfg") or {}
                w.writerow([pt.get(k, "") for k in fields[:-6]] + [
                    rf.get("sf", ""), rf.get("bw", ""), rf.get("cr", ""),
                    rf.get("tx_pwr", ""), rf.get("rx_pwr", ""), rf.get("tx_per", ""),
                ])
        messagebox.showinfo("Đã xuất CSV", f"Đã lưu:\n{out_path}")
