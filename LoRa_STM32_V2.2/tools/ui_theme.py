"""
ui_theme.py - He mau, chu va style ttk dung chung. Moi mau trong app lay tu day.
Bo goc duoc ve bang Pillow (da co san vi tab Ban do), khong can thu vien giao dien nao them.
"""
from __future__ import annotations

import tkinter as tk
from tkinter import font as tkfont
from tkinter import ttk
from typing import Dict, List, Tuple

from PIL import Image, ImageDraw, ImageTk

# Quy uoc: xanh la / vang / do CHI dung cho trang thai. Hanh dong dung "accent" (xanh duong).
THEMES: Dict[str, Dict[str, str]] = {
    "dark": {
        "bg": "#0b1220", "panel": "#131c2e", "panel2": "#1a2539", "canvas": "#131c2e",
        "grid": "#1e2a40", "border": "#2a3850", "fg": "#e8eef7", "muted": "#9aa9bf",
        "up": "#4ade80", "warn": "#fbbf24", "down": "#f87171", "info": "#60a5fa",
        "accent": "#2563eb", "accent_hi": "#3b76f0", "danger": "#b91c1c", "danger_hi": "#dc2626",
        "btn_bg": "#223049", "btn_hi": "#2c3d5b", "btn_fg": "#e8eef7", "sel_bg": "#1d3357",
        "entry_bg": "#0e1626", "entry_fg": "#e8eef7", "draw": "#fbbf24", "pick": "#c084fc",
        "tint_ok": "#10291f", "tint_warn": "#2f240c", "tint_crit": "#3b1518", "tint_idle": "#1a2539", "tint_info": "#14284a",
    },
    "light": {
        "bg": "#eef2f7", "panel": "#ffffff", "panel2": "#f3f6fa", "canvas": "#ffffff",
        "grid": "#e6ebf2", "border": "#d3dce8", "fg": "#0f172a", "muted": "#51617a",
        "up": "#15803d", "warn": "#a14b06", "down": "#b91c1c", "info": "#1d4ed8",
        "accent": "#2563eb", "accent_hi": "#1d4fd0", "danger": "#b91c1c", "danger_hi": "#991b1b",
        "btn_bg": "#e7edf5", "btn_hi": "#d9e2ee", "btn_fg": "#0f172a", "sel_bg": "#dbe8ff",
        "entry_bg": "#ffffff", "entry_fg": "#0f172a", "draw": "#b45309", "pick": "#7e22ce",
        "tint_ok": "#e9f9ef", "tint_warn": "#fff5df", "tint_crit": "#fdecec", "tint_idle": "#ffffff", "tint_info": "#e8f0ff",
    },
}
# tone trang thai -> (khoa mau chu/vien, khoa mau nen)
TONES: Dict[str, Tuple[str, str]] = {
    "ok": ("up", "tint_ok"), "warn": ("warn", "tint_warn"), "crit": ("down", "tint_crit"),
    "idle": ("muted", "tint_idle"), "info": ("info", "tint_info"),
}


class Theme:
    def __init__(self, root: tk.Tk) -> None:
        self.root = root
        self.scale = max(1.0, root.winfo_fpixels("1i") / 96.0)
        fams = set(tkfont.families(root))
        self.font = next((f for f in ("Segoe UI Variable Text", "Segoe UI", "Inter") if f in fams), "TkDefaultFont")
        self.mono = next((f for f in ("Cascadia Mono", "Consolas", "DejaVu Sans Mono") if f in fams), "TkFixedFont")
        self.style = ttk.Style(root)
        self.style.theme_use("clam")
        self._img: List[ImageTk.PhotoImage] = []
        self._icons: Dict[Tuple[str, str], ImageTk.PhotoImage] = {}
        for name in THEMES:
            self._make_elements(name)
        self.name = "dark"
        self.T = THEMES["dark"]

    def px(self, n: float) -> int:
        return int(round(n * self.scale))

    def f(self, size: int = 10, bold: bool = False) -> Tuple[str, ...]:
        return (self.font, size, "bold") if bold else (self.font, size)

    # -------------------------------------------------- Hinh ve
    def _rr(self, fill: str, outline: str, bg: str, r: int = 8, lw: float = 1.0, bar: str = "", mid: int = 60) -> ImageTk.PhotoImage:
        k, r = 4, self.px(r)
        n = 2 * r + 9
        im = Image.new("RGB", (n * k, n * k), bg)
        d = ImageDraw.Draw(im)
        d.rounded_rectangle((0, 0, n * k - 1, n * k - 1), r * k, fill=outline)
        w = max(1, int(lw * self.scale * k))
        d.rounded_rectangle((w, w, n * k - 1 - w, n * k - 1 - w), r * k - w, fill=fill)
        if bar:
            d.rectangle((0, (n - self.px(3)) * k, n * k, n * k), fill=bar)
        # ttk lat gach phan giua anh: phan giua be thi khung lon phai ve hang chuc nghin manh -> keo gian san
        small, e, N = im.resize((n, n), Image.LANCZOS), r + 3, 2 * (r + 3) + self.px(mid)
        big = Image.new("RGB", (N, N))
        cut, pos = (0, e, n - e, n), (0, e, N - e, N)
        for i in range(3):
            for j in range(3):
                big.paste(small.crop((cut[i], cut[j], cut[i + 1], cut[j + 1])).resize((pos[i + 1] - pos[i], pos[j + 1] - pos[j])), (pos[i], pos[j]))
        ph = ImageTk.PhotoImage(big)
        self._img.append(ph)
        return ph

    def _switch(self, on: bool, T: Dict[str, str], track: str, knob: str) -> ImageTk.PhotoImage:
        k, w, h = 4, self.px(38), self.px(22)
        im = Image.new("RGB", (w * k, h * k), T["panel"])
        d = ImageDraw.Draw(im)
        d.rounded_rectangle((0, k, w * k - 1, (h - 1) * k), h * k // 2, fill=track)
        m = 3 * k * max(1, int(self.scale))
        x = (w - h) * k if on else 0
        d.ellipse((x + m, k + m, x + h * k - m - 1, (h - 1) * k - m), fill=knob)
        ph = ImageTk.PhotoImage(im.resize((w, h), Image.LANCZOS))
        self._img.append(ph)
        return ph

    def icon(self, kind: str, color_key: str, bg_key: str, size: int = 44) -> ImageTk.PhotoImage:
        """Bieu tuong trang thai co HINH DANG khac nhau, khong chi khac mau."""
        key = (f"{self.name}/{kind}/{size}", f"{color_key}/{bg_key}")
        if key in self._icons:
            return self._icons[key]
        n, k = self.px(size), 4
        s = n * k
        c, b = self.T[color_key], self.T[bg_key]
        im = Image.new("RGB", (s, s), b)
        d = ImageDraw.Draw(im)
        lw = max(2, int(s * 0.085))

        def P(*v: float) -> List[Tuple[float, float]]:
            return [(v[i] * s, v[i + 1] * s) for i in range(0, len(v), 2)]
        if kind == "heart":          # co nhip: tron dac + duong ECG
            d.ellipse((0, 0, s - 1, s - 1), fill=c)
            d.line(P(.16, .54, .36, .54, .45, .26, .57, .76, .66, .54, .84, .54), fill=b, width=lw, joint="curve")
        elif kind == "alarm":        # bat giac + dau !
            d.polygon(P(.3, 0, .7, 0, 1, .3, 1, .7, .7, 1, .3, 1, 0, .7, 0, .3), fill=c)
            d.rounded_rectangle((.44 * s, .2 * s, .56 * s, .6 * s), lw / 2, fill=b)
            d.ellipse((.43 * s, .68 * s, .57 * s, .82 * s), fill=b)
        elif kind == "warn":         # tam giac + dau !
            d.polygon(P(.5, .04, .98, .92, .02, .92), fill=c)
            d.rounded_rectangle((.45 * s, .34 * s, .55 * s, .64 * s), lw / 2, fill=b)
            d.ellipse((.44 * s, .71 * s, .56 * s, .83 * s), fill=b)
        elif kind == "nosignal":     # cot song bi gach
            for i, hh in enumerate((.3, .5, .7, .9)):
                d.rounded_rectangle(((.08 + i * .23) * s, (1 - hh) * s, (.08 + i * .23 + .14) * s, .95 * s), lw / 3, fill=c)
            d.line(P(.04, .08, .96, .96), fill=b, width=lw * 3)
            d.line(P(.04, .08, .96, .96), fill=c, width=lw)
        else:                        # chua biet: vong rong + dau hoi
            d.ellipse((lw / 2, lw / 2, s - lw / 2, s - lw / 2), outline=c, width=lw)
            d.arc((.34 * s, .22 * s, .66 * s, .54 * s), 180, 80, fill=c, width=lw)
            d.line(P(.5, .52, .5, .62), fill=c, width=lw)
            d.ellipse((.44 * s, .7 * s, .56 * s, .82 * s), fill=c)
        ph = ImageTk.PhotoImage(im.resize((n, n), Image.LANCZOS))
        self._icons[key] = ph
        return ph

    # -------------------------------------------------- Phan tu ttk (tao 1 lan cho moi theme)
    def _make_elements(self, name: str) -> None:
        T, st, b = THEMES[name], self.style, self.px(8) + 3

        def el(n: str, base: ImageTk.PhotoImage, *states) -> None:
            st.element_create(f"{name}.{n}", "image", base, *states, border=b, sticky="nsew", width=b, height=b, padding=0)  # width/height: kich thuoc toi thieu

        def btn(n: str, fill: str, hi: str, line: str, bg: str = "panel") -> None:
            el(n, self._rr(fill, line, T[bg]),
               ("disabled", self._rr(T["panel2"], T["border"], T[bg])),
               ("pressed", self._rr(fill, T["fg"], T[bg])),
               ("focus", self._rr(hi, T["info"], T[bg], lw=2)),
               ("active", self._rr(hi, hi, T[bg])))
        el("card", self._rr(T["panel"], T["border"], T["bg"], 8, mid=500))
        el("choice", self._rr(T["panel"], T["border"], T["panel"], 8, mid=160))
        el("choicesel", self._rr(T["tint_info"], T["info"], T["panel"], 8, 2, mid=160))
        for tone, (c, t) in TONES.items():
            el(f"hero_{tone}", self._rr(T[t], T["border"] if tone == "idle" else T[c], T["bg"], 8, 1 if tone == "idle" else 1.6, mid=240))
        btn("primary", T["accent"], T["accent_hi"], T["accent"])
        btn("danger", T["danger"], T["danger_hi"], T["danger"])
        btn("default", T["btn_bg"], T["btn_hi"], T["btn_bg"])
        sel = self._rr(T["btn_bg"], T["btn_bg"], T["panel"], 6)
        el("seg", self._rr(T["panel"], T["panel"], T["panel"], 6), ("selected", sel),
           ("focus", self._rr(T["panel"], T["info"], T["panel"], 6, 2)), ("active", self._rr(T["panel2"], T["panel2"], T["panel"], 6)))
        nav = self._rr(T["panel"], T["panel"], T["panel"], 6)
        el("nav", nav, ("selected", self._rr(T["panel"], T["panel"], T["panel"], 6, bar=T["info"])),
           ("focus", self._rr(T["panel"], T["info"], T["panel"], 6, 2)), ("active", self._rr(T["panel2"], T["panel2"], T["panel"], 6)))
        off = self._switch(False, T, T["border"] if name == "dark" else "#94a3b8", "#ffffff")
        st.element_create(f"{name}.switch", "image", off,
                          ("disabled", "selected", self._switch(True, T, T["border"], T["panel"])),
                          ("disabled", self._switch(False, T, T["border"], T["panel"])),
                          ("selected", self._switch(True, T, T["accent"], "#ffffff")), sticky="w")

    def apply(self, name: str) -> Dict[str, str]:
        self.name, self.T = name, THEMES[name]
        T, st, px = self.T, self.style, self.px
        body, bold = self.f(10), self.f(10, True)
        st.configure(".", background=T["panel"], foreground=T["fg"], font=body, bordercolor=T["border"],
                     lightcolor=T["border"], darkcolor=T["border"], troughcolor=T["panel2"], focuscolor=T["info"])
        # Khung
        st.configure("TFrame", background=T["panel"])
        st.configure("Page.TFrame", background=T["bg"])
        for s, e, bg in [("Card.TFrame", "card", "panel"), ("Choice.TFrame", "choice", "panel"), ("ChoiceSel.TFrame", "choicesel", "tint_info")] + \
                        [(f"{t}.Hero.TFrame", f"hero_{t}", TONES[t][1]) for t in TONES]:
            st.layout(s, [(f"{name}.{e}", {"sticky": "nsew"})])
            st.configure(s, background=T[bg])
        for t, (_c, tint) in TONES.items():
            st.configure(f"{t}.HeroIn.TFrame", background=T[tint])
        # Chu
        lab = [("TLabel", "fg", body), ("Muted.TLabel", "muted", self.f(9)), ("H2.TLabel", "fg", self.f(11, True)),
               ("B.TLabel", "fg", bold), ("Kpi.TLabel", "fg", self.f(19, True)), ("Cap.TLabel", "muted", self.f(9, True))]
        for s, fg, ft in lab:
            st.configure(s, background=T["panel"], foreground=T[fg], font=ft)
        for t, (c, tint) in TONES.items():
            st.configure(f"{t}.TLabel", background=T["panel"], foreground=T[c], font=self.f(9, True))
            st.configure(f"{t}.Row.TLabel", background=T["panel"], foreground=T[c], font=body)
            st.configure(f"{t}.Kpi.TLabel", background=T["panel"], foreground=T[c], font=self.f(19, True))
            st.configure(f"{t}.HeroT.TLabel", background=T[tint], foreground=T["fg"] if t == "idle" else T[c], font=self.f(20, True))
            st.configure(f"{t}.HeroS.TLabel", background=T[tint], foreground=T["fg"], font=self.f(10))
            st.configure(f"{t}.HeroM.TLabel", background=T[tint], foreground=T["muted"], font=self.f(9))
        st.configure("Page.TLabel", background=T["bg"], foreground=T["muted"], font=self.f(9))
        for s, bg in [("Choice", "panel"), ("ChoiceSel", "tint_info")]:
            st.configure(f"{s}B.TLabel", background=T[bg], foreground=T["fg"], font=bold)
            st.configure(f"{s}M.TLabel", background=T[bg], foreground=T["muted"], font=self.f(9))
        # Nut
        for s, e, fg in [("TButton", "default", T["btn_fg"]), ("Primary.TButton", "primary", "#ffffff"), ("Danger.TButton", "danger", "#ffffff")]:
            st.layout(s, [(f"{name}.{e}", {"sticky": "nsew", "children": [("Button.padding", {"sticky": "nsew", "children": [("Button.label", {"sticky": "nsew"})]})]})])
            st.configure(s, foreground=fg, background=T["panel"], font=bold, padding=(px(14), px(7)), anchor="center")
            st.map(s, foreground=[("disabled", T["muted"])], background=[])
        st.configure("Small.TButton", font=self.f(9, True), padding=(px(10), px(4)))
        st.layout("Small.TButton", st.layout("TButton"))
        for s, e in [("Seg.TRadiobutton", "seg"), ("Nav.TRadiobutton", "nav")]:
            st.layout(s, [(f"{name}.{e}", {"sticky": "nsew", "children": [("Radiobutton.padding", {"sticky": "nsew", "children": [("Radiobutton.label", {"sticky": "nsew"})]})]})])
            st.configure(s, font=bold, padding=(px(14), px(7)), foreground=T["muted"], background=T["panel"])
            st.map(s, foreground=[("selected", T["fg"]), ("active", T["fg"])], background=[])
        st.layout("Switch.TCheckbutton", [("Checkbutton.focus", {"sticky": "w", "children": [(f"{name}.switch", {"side": "left", "sticky": "w"})]})])
        st.configure("Switch.TCheckbutton", background=T["panel"])
        st.map("Switch.TCheckbutton", background=[])
        st.configure("Tool.TMenubutton", font=self.f(9, True), background=T["btn_bg"], foreground=T["btn_fg"], padding=(px(10), px(4)),
                     arrowcolor=T["muted"], relief="flat", bordercolor=T["btn_bg"], lightcolor=T["btn_bg"], darkcolor=T["btn_bg"])
        st.map("Tool.TMenubutton", background=[("active", T["btn_hi"])])
        # O nhap
        for s in ("TCombobox", "TEntry"):
            st.configure(s, fieldbackground=T["entry_bg"], foreground=T["entry_fg"], background=T["btn_bg"], arrowcolor=T["muted"], insertcolor=T["entry_fg"],
                         bordercolor=T["border"], lightcolor=T["entry_bg"], darkcolor=T["entry_bg"], padding=px(5), arrowsize=px(13), selectbackground=T["sel_bg"], selectforeground=T["fg"])
            st.map(s, bordercolor=[("invalid", T["down"]), ("focus", T["info"])], lightcolor=[("focus", T["entry_bg"])],
                   fieldbackground=[("disabled", T["panel2"]), ("readonly", T["entry_bg"])], foreground=[("disabled", T["muted"]), ("readonly", T["entry_fg"])],
                   background=[("active", T["btn_hi"]), ("disabled", T["panel2"])], selectbackground=[("readonly", T["entry_bg"])], selectforeground=[("readonly", T["entry_fg"])])
        for k, v in (("background", T["panel2"]), ("foreground", T["fg"]), ("selectBackground", T["accent"]), ("selectForeground", "#ffffff"), ("borderWidth", 0)):
            self.root.option_add(f"*TCombobox*Listbox.{k}", v)
        self.root.option_add("*TCombobox*Listbox.font", body)
        # Bang & thanh cuon
        st.layout("Treeview", [("Treeview.treearea", {"sticky": "nsew"})])
        st.configure("Treeview", background=T["panel"], fieldbackground=T["panel"], foreground=T["fg"], rowheight=px(28), borderwidth=0, font=body)
        st.configure("Treeview.Heading", background=T["panel2"], foreground=T["muted"], font=self.f(9, True), relief="flat", padding=(px(8), px(6)))
        st.map("Treeview.Heading", background=[("active", T["panel2"])])
        st.map("Treeview", background=[("selected", T["sel_bg"])], foreground=[("selected", T["fg"])])
        for o in ("Vertical", "Horizontal"):
            st.layout(f"{o}.TScrollbar", [(f"{o}.Scrollbar.trough", {"sticky": "nsew", "children": [(f"{o}.Scrollbar.thumb", {"expand": "1", "sticky": "nsew"})]})])
        st.configure("TScrollbar", background=T["border"], troughcolor=T["panel"], bordercolor=T["panel"], lightcolor=T["border"], darkcolor=T["border"], arrowsize=px(10), width=px(10), gripcount=0)
        st.map("TScrollbar", background=[("active", T["muted"]), ("disabled", T["panel"])])
        st.configure("TSeparator", background=T["border"])
        return T
