"""ShearRig 메인 창 (계획2 §5).

머리 막대: 앱 이름 · 모드 · 장치 상태 칩 · 실행 상태 · STOP
기록 막대: 저장 폴더 · 이름 · Start logging
왼쪽: Jog · Align · TCP 자세      가운데: Sensor area(3점) · Sites(2×3) · Parameters      오른쪽: 그래프 · 현재값 · 실행 · 이벤트
Parameters 카드의 Recipe 줄: 힘 기준 파라미터 · 안전 한계를 YAML로 저장 / 불러오기 (core/recipe.py). 평면은 넣지 않는다.

장치는 별도 프로세스 (core/rig_process.py). 이 창은 RigProxy.call()로 명령을 보내고 30 Hz 타이머에서 poll()로
알림·그래프 데이터를 받는다. 이 창에는 다른 스레드가 없다. 화면 글은 영어.
"""

from __future__ import annotations

import json
import pathlib
import time

import numpy as np
import pyqtgraph as pg
from PySide6.QtCore import QSettings, Qt, QTimer, QUrl
from PySide6.QtGui import QColor, QDesktopServices, QKeySequence, QShortcut
from PySide6.QtWidgets import (QCheckBox, QDoubleSpinBox, QFileDialog, QFrame, QGridLayout, QHBoxLayout, QLabel,
                               QLineEdit, QListWidget, QListWidgetItem, QMainWindow, QMessageBox, QRadioButton,
                               QSpinBox, QVBoxLayout, QWidget)

from core import recipe
from core.experiment import ABORTED, DONE, ERROR, ESTOP, IDLE, PAUSED, RUNNING
from core.frames import base_to_uv, tilt_from_normal_deg, tilt_from_vertical_deg
from gui import theme
from gui.site_view import SiteView
from gui.theme import C

DIRS = ("+u", "-u", "+v", "-v")
STATE_TEXT = {IDLE: "Idle", RUNNING: "Running", PAUSED: "Paused", ESTOP: "E-STOP", DONE: "Done",
              ABORTED: "Aborted", ERROR: "Error"}
STATE_CHIP = {IDLE: "idle", RUNNING: "info", PAUSED: "warn", ESTOP: "bad", DONE: "ok", ABORTED: "warn", ERROR: "bad"}
EVENT_SKIP = {"MOVE", "BIAS", "APPROACH", "PRESS", "PRESSED", "HOLD", "TAN", "LIFT", "RETURN", "RETRACT", "IDLE"}
EVENT_COLOR = {"TRIP": C["danger"], "ESTOP": C["danger"], "ERROR": C["danger"], "WARN": C["warn"],
               "RUN_DONE": C["ok"], "RECOVERED": C["ok"], "PLANE": C["ok"], "SITE_DONE": C["text2"],
               "F_MAX_REACHED": C["warn"], "DEPTH_LIMIT": C["warn"]}
PLOT_S = 20.0            # 그래프 창 [s]


def _spin(val: float, lo: float, hi: float, step: float, dec: int = 2, suffix: str = "") -> QDoubleSpinBox:
    s = QDoubleSpinBox()
    s.setRange(lo, hi)
    s.setDecimals(dec)
    s.setSingleStep(step)
    s.setValue(val)
    if suffix:
        s.setSuffix(" " + suffix)
    s.setMinimumWidth(90)
    return s


class MainWindow(QMainWindow):
    def __init__(self, rig, cfg: dict, mock: bool = True):
        super().__init__()
        self.rig, self.cfg, self.mock = rig, cfg, mock
        self.settings = QSettings("ShearRig", "ShearRig")
        self.jog_speed = float((cfg.get("gui") or {}).get("jog_speed", 0.005))
        self.plane_T, self.v_sign = None, 1.0
        self.can_resume = False
        self._plan_len = 0
        self.t_plot, self.fz_plot, self.lat_plot = [], [], []
        self.setWindowTitle("ShearRig")
        root = QWidget()
        root.setObjectName("root")
        self.setCentralWidget(root)
        v = QVBoxLayout(root)
        v.setContentsMargins(0, 0, 0, 0)
        v.setSpacing(0)
        v.addWidget(self._header())
        body = QWidget()
        bl = QVBoxLayout(body)
        bl.setContentsMargins(12, 10, 12, 10)
        bl.setSpacing(10)
        bl.addWidget(self._logbar())
        cols = QHBoxLayout()
        cols.setSpacing(10)
        cols.addWidget(self._left(), 2)
        cols.addWidget(self._middle(), 3)
        cols.addWidget(self._right(), 4)
        bl.addLayout(cols, 1)
        v.addWidget(body, 1)
        self.statusBar().showMessage("Ready")
        QShortcut(QKeySequence(Qt.Key_Space), self, activated=self.stop_now)
        self.rig.on_message = self._on_message
        self.timer = QTimer(self)
        self.timer.timeout.connect(self._refresh)
        self.timer.start(33)
        self._show_log(self.rig.log)
        self._update_buttons()
        self.rig.call("plane_status", cb=lambda ok, st: ok and self._show_plane(st))

    # ── 머리 막대 ──
    def _header(self) -> QWidget:
        f = QFrame()
        f.setObjectName("header")
        h = QHBoxLayout(f)
        h.setContentsMargins(16, 6, 12, 6)
        h.setSpacing(10)
        name = QVBoxLayout()
        name.setSpacing(0)
        name.addWidget(theme.label("ShearRig", "appName"))
        name.addWidget(theme.elided("Press-and-shear repeat test · UR5e + RFT", "appSub"))
        h.addLayout(name, 1)
        h.addWidget(theme.chip("SIMULATION" if self.mock else "HARDWARE", "sim" if self.mock else "hw"))
        self.chip_robot, self.chip_rft, self.chip_plane, self.chip_log = (
            theme.chip("Robot"), theme.chip("RFT"), theme.chip("Plane"), theme.chip("Logging · off"))
        for c in (self.chip_log, self.chip_robot, self.chip_rft, self.chip_plane):
            h.addWidget(c)
        h.addSpacing(10)
        self.lbl_state = QLabel("Idle")
        self.lbl_state.setObjectName("stateBadge")
        self.lbl_state.setProperty("chip", "idle")
        self.lbl_state.setMinimumWidth(96)
        self.lbl_state.setAlignment(Qt.AlignCenter)
        h.addWidget(self.lbl_state)
        self.btn_stop = theme.button("STOP", "danger", "Emergency stop (Space)")
        self.btn_stop.setObjectName("stop")
        self.btn_stop.setMinimumHeight(36)
        self.btn_stop.clicked.connect(self.stop_now)
        h.addWidget(self.btn_stop)
        h.addWidget(theme.label("Space", "hint"))
        return f

    # ── 기록 막대 ──
    def _logbar(self) -> QWidget:
        f = QFrame()
        f.setObjectName("card")
        h = QHBoxLayout(f)
        h.setContentsMargins(12, 6, 10, 6)
        h.setSpacing(8)
        h.addWidget(theme.label("CSV LOGGING", "cardTitle"))
        self.lbl_log_state = theme.label("Not logging", "section")
        self.lbl_log_state.setMinimumWidth(92)
        h.addWidget(self.lbl_log_state)
        h.addWidget(theme.label("Save to", "kvKey"))
        root = self.rig.log.get("root", "runs")
        self.ed_log_root = QLineEdit(str(self.settings.value("log_root", root) or root))
        h.addWidget(self.ed_log_root, 3)
        b = theme.button("Browse…")
        b.clicked.connect(self.browse_log_root)
        h.addWidget(b)
        h.addWidget(theme.label("Name", "kvKey"))
        name = self.rig.log.get("name", "session")
        self.ed_log_name = QLineEdit(str(self.settings.value("log_name", name) or name))
        self.ed_log_name.setMaximumWidth(170)
        h.addWidget(self.ed_log_name, 1)
        self.btn_log = theme.button("●  Start logging", "primary")
        self.btn_log.setMinimumWidth(130)
        self.btn_log.clicked.connect(self.toggle_logging)
        h.addWidget(self.btn_log)
        self.lbl_log_stats = theme.elided("", "hint")
        h.addWidget(self.lbl_log_stats, 2)
        b = theme.button("Open folder", "ghost")
        b.clicked.connect(self.open_log_folder)
        h.addWidget(b)
        return f

    # ── 왼쪽: 로봇 ──
    def _left(self) -> QWidget:
        w = QWidget()
        v = QVBoxLayout(w)
        v.setContentsMargins(0, 0, 0, 0)
        v.setSpacing(10)

        jog, jl = theme.card("Jog")
        row = QHBoxLayout()
        row.addWidget(theme.label("Step", "kvKey"))
        seg, self.grp_step, btns = theme.segmented(["0.1 mm", "1 mm", "5 mm"])
        btns[1].setChecked(True)
        row.addWidget(seg)
        row.addStretch(1)
        row.addWidget(theme.label("Frame", "kvKey"))
        seg2, self.grp_frame, btns2 = theme.segmented(["Base", "Sensor"])
        btns2[0].setChecked(True)
        row.addWidget(seg2)
        jl.addLayout(row)
        g = QGridLayout()
        g.setSpacing(6)
        for i, ax in enumerate("XYZ"):
            for j, sgn in enumerate((-1, 1)):
                b = theme.button(("−" if sgn < 0 else "+") + ax)
                b.setProperty("jog", "1")
                b.clicked.connect(lambda _=False, i=i, s=sgn: self.jog(i, s))
                g.addWidget(b, i, j)
        jl.addLayout(g)
        jl.addWidget(theme.label("Sensor frame: ±X → ±u, ±Y → ±v, ±Z → ±n (normal)", "hint", wrap=True))
        v.addWidget(jog)

        al, all_ = theme.card("Align")
        b = theme.button("Vertical to robot base", "", "Rotate the tool so tool Z = base −Z (position unchanged)")
        b.clicked.connect(lambda: self.submit("align", mode="vertical"))
        all_.addWidget(b)
        self.btn_align_plane = theme.button("Parallel to sensor plane", "",
                                            "Tilt the indenter face parallel to the P1–P3 plane, as during the run "
                                            "(position and yaw unchanged)")
        self.btn_align_plane.clicked.connect(lambda: self.submit("align", mode="plane"))
        all_.addWidget(self.btn_align_plane)
        kv = QGridLayout()
        kv.addWidget(theme.label("Tilt from vertical", "kvKey"), 0, 0)
        self.lbl_tilt = theme.label("— °", "kvVal")
        kv.addWidget(self.lbl_tilt, 0, 1)
        kv.addWidget(theme.label("Tilt from plane normal", "kvKey"), 1, 0)
        self.lbl_tilt_n = theme.label("— °", "kvVal")
        kv.addWidget(self.lbl_tilt_n, 1, 1)
        all_.addLayout(kv)
        v.addWidget(al)

        pc, pl = theme.card("TCP pose (base)")
        g2 = QGridLayout()
        self.lbl_pose = {}
        for i, k in enumerate(("x", "y", "z", "rx", "ry", "rz")):
            g2.addWidget(theme.label(k, "kvKey"), i % 3, (i // 3) * 2)
            lab = theme.label("—", "kvVal")
            g2.addWidget(lab, i % 3, (i // 3) * 2 + 1)
            self.lbl_pose[k] = lab
        pl.addLayout(g2)
        pl.addWidget(theme.label("mm · rotation vector (rad)", "hint"))
        v.addWidget(pc)
        v.addStretch(1)
        return w

    # ── 가운데: 시험 설정 ──
    def _middle(self) -> QWidget:
        w = QWidget()
        v = QVBoxLayout(w)
        v.setContentsMargins(0, 0, 0, 0)
        v.setSpacing(10)

        sa, sl = theme.card("Sensor area · 3-point plane (indenter centered on sites)")
        g = QGridLayout()
        g.setHorizontalSpacing(10)
        self.lbl_pt = []
        nu = self.rig.info.get("nu", 3)
        for i, k in enumerate((1, nu, nu + 1)):     # 압자(자리 한 칸 크기)를 그 자리 중심에 놓고 기록
            b = theme.button(f"Record P{i + 1}")
            b.clicked.connect(lambda _=False, i=i: self.record_point(i))
            g.addWidget(b, i, 0)
            g.addWidget(theme.label(f"indenter on site {k}", "kvKey"), i, 1)
            lab = theme.label("not recorded", "kvVal")
            g.addWidget(lab, i, 2)
            self.lbl_pt.append(lab)
        g.setColumnStretch(2, 1)
        sl.addLayout(g)
        self.lbl_plane = theme.label("Plane: not built", "hint", wrap=True)
        sl.addWidget(self.lbl_plane)
        v.addWidget(sa)

        sc, scl = theme.card("Sites (order 1 → 6 · click to enable / disable)")
        nu, nv = self.rig.info.get("nu", 3), self.rig.info.get("nv", 2)
        self.sites = SiteView(25.0, 18.0, nu, nv)
        scl.addWidget(self.sites, 1)
        v.addWidget(sc, 1)

        pa, pl = theme.card("Parameters")
        row0 = QHBoxLayout()
        row0.addWidget(theme.label("Recipe", "kvKey"))
        self.btn_rload = theme.button("Load…", "", "Load force-based parameters and safety limits from a recipe file. "
                                                   "Every logged run leaves its recipe.yaml in its folder.")
        self.btn_rload.clicked.connect(self.load_recipe)
        self.btn_rsave = theme.button("Save…", "", "Save the parameters and safety limits as a recipe file "
                                                   "(the plane P1–P3 is setup, not part of the recipe)")
        self.btn_rsave.clicked.connect(self.save_recipe)
        row0.addWidget(self.btn_rload)
        row0.addWidget(self.btn_rsave)
        self.lbl_recipe = theme.elided(str(self.settings.value("recipe_name", "") or ""), "hint")
        row0.addWidget(self.lbl_recipe, 1)
        pl.addLayout(row0)
        g3 = QGridLayout()
        g3.setHorizontalSpacing(10)
        g3.setVerticalSpacing(6)
        d = self.cfg.get("params") or {}
        self.par = {}
        items = [
            ("f_start", "Target force start", _spin(d.get("f_start", 2.0), 0.1, 50, 0.5, 1, "N")),
            ("f_step", "Target force step", _spin(d.get("f_step", 2.0), 0.1, 50, 0.5, 1, "N")),
            ("f_end", "Target force end", _spin(d.get("f_end", 16.0), 0.1, 50, 0.5, 1, "N")),
            ("f_max", "Stop site at Fz ≥", _spin(d.get("f_max", 20.0), 0.5, 50, 0.5, 1, "N")),
            ("depth_max", "Depth limit", _spin(d.get("depth_max", 3.0), 0.1, 10, 0.1, 1, "mm")),
            ("f_shear", "Shear to |F lat| =", _spin(d.get("f_shear", 1.0), 0.05, 50, 0.1, 2, "N")),
            ("tan_max", "Max shear distance", _spin(d.get("tan_max", 2.0), 0.1, 10, 0.5, 1, "mm")),
            ("v_press", "Press speed", _spin(d.get("v_press", 0.2), 0.01, 10, 0.05, 2, "mm/s")),
            ("v_tan", "Tangential speed", _spin(d.get("v_tan", 0.2), 0.01, 10, 0.05, 2, "mm/s")),
            ("a_tan", "Tangential accel", _spin(d.get("a_tan", 2.0), 0.1, 100, 0.5, 1, "mm/s²")),
            ("lift", "Lift height", _spin(d.get("lift", 1.0), 0.2, 10, 0.5, 1, "mm")),
            ("hold_s", "Hold", _spin(d.get("hold_s", 1.0), 0.0, 30, 0.5, 1, "s")),
        ]
        for i, (key, txt, sp) in enumerate(items):
            r, c = i % 6, (i // 6) * 2
            g3.addWidget(theme.label(txt, "kvKey"), r, c)
            g3.addWidget(sp, r, c + 1)
            self.par[key] = sp
        pl.addLayout(g3)
        row4 = QHBoxLayout()
        row4.addWidget(theme.label("Repeats", "kvKey"))
        self.sp_repeats = QSpinBox()
        self.sp_repeats.setRange(1, 100)
        self.sp_repeats.setValue(int(d.get("repeats", 1)))
        row4.addWidget(self.sp_repeats)
        row4.addSpacing(12)
        row4.addWidget(theme.label("Directions", "kvKey"))
        self.cb_dir = {}
        for dd in DIRS:
            cb = QCheckBox(dd.replace("-", "−"))
            cb.setChecked(True)
            row4.addWidget(cb)
            self.cb_dir[dd] = cb
        row4.addStretch(1)
        pl.addLayout(row4)
        row5 = QHBoxLayout()
        row5.addWidget(theme.label("Return to center", "kvKey"))
        self.rb_lift = QRadioButton("lift, then return")
        self.rb_lift.setChecked(True)
        self.rb_pressed = QRadioButton("stay pressed, return at tangential speed")
        row5.addWidget(self.rb_lift)
        row5.addWidget(self.rb_pressed)
        row5.addStretch(1)
        pl.addLayout(row5)
        row6 = QHBoxLayout()
        row6.addWidget(theme.label("Safety", "section"))
        lim = self.rig.info.get("limits", {})
        self.lim = {}
        for key, txt, sp in (("f_stop", "F stop", _spin(lim.get("f_stop", 25.0), 1, 100, 1, 1, "N")),
                             ("f_lat", "Lateral", _spin(lim.get("f_lat", 15.0), 0.5, 100, 1, 1, "N")),
                             ("t_max", "Torque", _spin(lim.get("t_max", 0.5), 0.05, 5, 0.05, 2, "N·m"))):
            row6.addWidget(theme.label(txt, "kvKey"))
            row6.addWidget(sp)
            self.lim[key] = sp
        self.btn_limits = theme.button("Apply")
        self.btn_limits.clicked.connect(self.apply_limits)
        row6.addWidget(self.btn_limits)
        row6.addStretch(1)
        pl.addLayout(row6)
        v.addWidget(pa)
        self._load_params()
        return w

    # ── 오른쪽: 실시간 ──
    def _right(self) -> QWidget:
        w = QWidget()
        v = QVBoxLayout(w)
        v.setContentsMargins(0, 0, 0, 0)
        v.setSpacing(10)
        lim = self.rig.info.get("limits", {})

        gc, gl = theme.card("Load cell")
        self.plot_fz = pg.PlotWidget()
        theme.plot_style(self.plot_fz, "Fz (press)", "N")
        self.plot_fz.setMinimumHeight(170)
        self.plot_fz.setYRange(0, lim.get("f_stop", 25.0) * 1.2)
        self.line_fmax = self.plot_fz.addLine(y=self.par["f_max"].value(), pen=pg.mkPen(C["warn_fill"], style=Qt.DashLine))
        self.line_fstop = self.plot_fz.addLine(y=lim.get("f_stop", 25.0), pen=pg.mkPen(C["danger"], style=Qt.DashLine))
        self.curve_fz = self.plot_fz.plot(pen=pg.mkPen(C["series_force"], width=1.5))
        gl.addWidget(self.plot_fz)
        self.plot_lat = pg.PlotWidget()
        theme.plot_style(self.plot_lat, "|F lateral|", "N")
        self.plot_lat.setMinimumHeight(140)
        self.plot_lat.setYRange(0, lim.get("f_lat", 15.0) * 1.3)
        self.line_flat = self.plot_lat.addLine(y=lim.get("f_lat", 15.0), pen=pg.mkPen(C["danger"], style=Qt.DashLine))
        self.curve_lat = self.plot_lat.plot(pen=pg.mkPen(C["series_cap"], width=1.5))
        gl.addWidget(self.plot_lat)
        self.par["f_max"].valueChanged.connect(self.line_fmax.setValue)
        v.addWidget(gc, 2)

        lc, ll = theme.card("Now")
        g = QGridLayout()
        g.setHorizontalSpacing(16)
        self.now = {}
        for i, (key, txt, unit) in enumerate((("fz", "Fz", "N"), ("lat", "|F lat|", "N"), ("depth", "Depth", "mm"),
                                               ("site", "Site", ""), ("dir", "Direction", ""))):
            col = QVBoxLayout()
            col.setSpacing(0)
            col.addWidget(theme.label(txt, "kvKey"))
            h = QHBoxLayout()
            h.setSpacing(4)
            m = theme.label("—", "metric")
            h.addWidget(m)
            if unit:
                h.addWidget(theme.label(unit, "metricUnit"), 0, Qt.AlignBottom)
            h.addStretch(1)
            col.addLayout(h)
            g.addLayout(col, 0, i)
            self.now[key] = m
        ll.addLayout(g)
        self.lbl_progress = theme.label("Cycle — · site —/— · target — N · depth — mm", "hint")
        ll.addWidget(self.lbl_progress)
        v.addWidget(lc)

        rc, rl = theme.card("Run")
        row = QHBoxLayout()
        self.btn_start = theme.button("▶  Start", "primary")
        self.btn_start.clicked.connect(lambda: self.start_run(False))
        self.btn_pause = theme.button("⏸  Pause", "", "Finish the current site, then wait above it", checkable=True)
        self.btn_pause.toggled.connect(self.toggle_pause)
        self.btn_recover = theme.button("Recover", "", "Release the protective stop and back off 2 mm")
        self.btn_recover.clicked.connect(self.recover)
        self.btn_resume = theme.button("Resume", "", "Continue with the sites that are not done yet")
        self.btn_resume.clicked.connect(lambda: self.start_run(True))
        for b in (self.btn_start, self.btn_pause, self.btn_recover, self.btn_resume):
            row.addWidget(b)
        row.addStretch(1)
        rl.addLayout(row)
        v.addWidget(rc)

        ec, el = theme.card("Events")
        self.log = QListWidget()
        self.log.setObjectName("log")
        el.addWidget(self.log)
        v.addWidget(ec, 1)
        return w

    # ── 파라미터 ──
    def _load_params(self):
        for k, sp in self.par.items():
            val = self.settings.value(f"par/{k}")
            if val is not None:
                sp.setValue(float(val))
        self.sp_repeats.setValue(int(self.settings.value("par/repeats", self.sp_repeats.value())))
        if self.settings.value("par/return_mode", "lift") == "pressed":
            self.rb_pressed.setChecked(True)

    def params(self) -> dict:
        p = {k: sp.value() for k, sp in self.par.items()}
        for k in recipe.MM:
            p[k] *= 1e-3
        p["repeats"] = self.sp_repeats.value()
        p["dirs"] = [d for d, cb in self.cb_dir.items() if cb.isChecked()]
        p["return_mode"] = "pressed" if self.rb_pressed.isChecked() else "lift"
        p["sites"] = self.sites.selected()
        for k, sp in self.par.items():
            self.settings.setValue(f"par/{k}", sp.value())
        self.settings.setValue("par/repeats", p["repeats"])
        self.settings.setValue("par/return_mode", p["return_mode"])
        return p

    # ── 레시피 ──
    def _recipe_dir(self) -> str:
        return str(self.settings.value("recipe_dir", "") or self.ed_log_root.text())

    def _set_recipe_label(self, path: str, note: str = ""):
        txt = pathlib.Path(path).parent.name + "/" + pathlib.Path(path).name + (f" · {note}" if note else "")
        self.lbl_recipe.setText(txt)
        self.settings.setValue("recipe_name", txt)
        self.settings.setValue("recipe_dir", str(pathlib.Path(path).parent))

    def save_recipe(self):
        path, _ = QFileDialog.getSaveFileName(self, "Save recipe", str(pathlib.Path(self._recipe_dir()) / "recipe.yaml"),
                                              "Recipe (*.yaml *.yml)")
        if not path:
            return
        r = recipe.make(self.params(), {k: sp.value() for k, sp in self.lim.items()})
        try:
            pathlib.Path(path).write_text(recipe.dump(r), encoding="utf-8")
        except OSError as e:
            QMessageBox.warning(self, "Recipe", f"Could not save {path}:\n{e}")
            return
        self._set_recipe_label(path)
        self._add_line("RECIPE", f"saved {path}")

    def load_recipe(self):
        path, _ = QFileDialog.getOpenFileName(self, "Load recipe", self._recipe_dir(), "Recipe (*.yaml *.yml)")
        if not path:
            return
        try:
            r = recipe.load(pathlib.Path(path).read_text(encoding="utf-8"), len(self.sites.enabled))
            self._apply_recipe(r)
        except Exception as e:
            QMessageBox.warning(self, "Recipe", f"Could not load {path}:\n{e}")
            return
        self._set_recipe_label(path, r["note"])
        self._add_line("RECIPE", f"loaded {path}")

    def _apply_recipe(self, r: dict):
        """레시피 값을 화면에 넣는다. 칸이 받을 수 없는 값(범위 밖, 소수 자릿수 초과)이면 아무것도 바꾸지 않고 ValueError:
        칸이 조용히 잘라 버리면 다른 시험이 되기 때문."""
        p, lim = r["params"], r.get("safety")
        boxes = [(k, sp, p[k]) for k, sp in self.par.items()] + [("repeats", self.sp_repeats, p["repeats"])]
        if lim:
            boxes += [(f"safety.{k}", sp, lim[k]) for k, sp in self.lim.items()]
        for k, sp, val in boxes:
            dec = sp.decimals() if isinstance(sp, QDoubleSpinBox) else 0
            if not sp.minimum() <= val <= sp.maximum() or abs(round(val, dec) - val) > 1e-9:
                raise ValueError(f"{k} = {val} does not fit the GUI field ({sp.minimum():g}–{sp.maximum():g}, "
                                 f"{dec} decimals)")
        for k, sp, val in boxes:
            sp.setValue(val)
        for d, cb in self.cb_dir.items():
            cb.setChecked(d in p["dirs"])
        (self.rb_pressed if p["return_mode"] == "pressed" else self.rb_lift).setChecked(True)
        on = set(recipe.to_params(p)["sites"])
        self.sites.enabled = [k in on for k in range(len(self.sites.enabled))]
        self.sites.update()
        if lim:
            self.apply_limits()

    def apply_limits(self):
        kw = {k: sp.value() for k, sp in self.lim.items()}

        def done(ok, val):
            if ok:
                self.line_fstop.setValue(val["f_stop"])
                self.line_flat.setValue(val["f_lat"])
                self.plot_fz.setYRange(0, val["f_stop"] * 1.2)
                self.plot_lat.setYRange(0, val["f_lat"] * 1.3)
                self._add_line("SET_LIMITS", ", ".join(f"{k} {v:g}" for k, v in kw.items()))
            else:
                QMessageBox.warning(self, "Limits", str(val))
        self.rig.call("set_limits", cb=done, **kw)

    # ── 명령 ──
    def submit(self, name: str, **kw) -> bool:
        if not self.rig.alive:
            QMessageBox.critical(self, "Devices", "The device process is not running: restart the program")
            return False
        self.rig.call(name, cb=lambda ok, res, name=name: self._on_job(name, ok, res), **kw)
        self._update_buttons()
        return True

    def _on_job(self, name: str, ok: bool, res):
        if not ok:
            self._add_line("ERROR", f"{name}: {res}")
            self.statusBar().showMessage(f"{name} failed: {res}", 8000)
            if name == "run":
                self.can_resume = True
            self._update_buttons()
            return
        if name == "run":
            st = res["status"]
            self.can_resume = st in (ESTOP, ERROR, ABORTED) and len(res["done"]) < self._plan_len
            self.statusBar().showMessage(f"Run {st.lower()} · {len(res['done'])} site-cycles in {res['elapsed_s']:.0f} s"
                                         + (f" · {res['message']}" if res["message"] else ""), 15000)
            self.sites.set_progress(None, [k for _, k in res["done"]])
        elif name == "align":
            self.statusBar().showMessage(f"Aligned: rotated {res['rotated_deg']:.2f}°", 5000)
        elif name == "recover":
            self.statusBar().showMessage("Recovered", 5000)
        self._update_buttons()

    def jog(self, axis: int, sgn: int):
        step = (0.0001, 0.001, 0.005)[max(0, self.grp_step.checkedId())]
        d = [0.0, 0.0, 0.0]
        d[axis] = sgn * step
        frame = "sensor" if self.grp_frame.checkedId() == 1 else "base"
        if frame == "sensor" and self.plane_T is None:
            QMessageBox.information(self, "Jog", "No plane yet: record P1–P3 first")
            return
        self.submit("jog", delta=d, v=self.jog_speed, frame=frame)

    def record_point(self, i: int):
        def done(ok, pose):
            if not ok:
                QMessageBox.warning(self, "Record", str(pose))
                return
            self.rig.call("plane_status", cb=lambda ok, st: ok and self._show_plane(st, build=True))
        self.rig.call("record_point", cb=done, i=i)

    def _show_plane(self, st: dict, build: bool = False):
        for i, p in enumerate(st["points"]):
            if p is not None:
                self.lbl_pt[i].setText("  ".join(f"{x * 1e3:8.2f}" for x in p[:3]) + "  mm")
        if build and all(p is not None for p in st["points"]):
            self.rig.call("build_plane", cb=self._plane_built)
        elif st.get("built"):
            self._plane_built(True, {"check": st["check"], "plane_T": st["plane_T"], "v_sign": st["v_sign"]})

    def _plane_built(self, ok: bool, res):
        if not ok:
            self.lbl_plane.setText(f"Plane: {res}")
            return
        c = res["check"]
        self.plane_T, self.v_sign = np.asarray(res["plane_T"]), res["v_sign"]
        self.sites.set_size(c["long_mm"], c["short_mm"])
        warn = []
        if abs(c["angle_deg"] - 90) > 3:
            warn.append(f"P1–P2 / P1–P3 angle {c['angle_deg']:.1f}°")
        if c["tilt_deg"] > 2:
            warn.append(f"plane tilt {c['tilt_deg']:.1f}°")
        self.lbl_plane.setText(f"Plane: long {c['long_mm']:.2f} mm · short {c['short_mm']:.2f} mm · "
                               f"angle {c['angle_deg']:.1f}° · tilt {c['tilt_deg']:.2f}°"
                               + (f"   ⚠ {', '.join(warn)}" if warn else "   ✓"))
        theme.set_chip(self.chip_plane, "Plane", "warn" if warn else "ok")
        self._update_buttons()

    def _ready(self) -> bool:
        if self.plane_T is None:
            QMessageBox.information(self, "Run", "Record P1–P3 to build the plane first")
            return False
        if not self.sites.selected():
            QMessageBox.information(self, "Run", "Enable at least one site")
            return False
        f = {k: self.par[k].value() for k in ("f_start", "f_end", "f_max")}
        f_stop = self.lim["f_stop"].value()
        if not (f["f_start"] <= f["f_end"] < f["f_max"] < f_stop):
            QMessageBox.information(self, "Run", f"Need target start ≤ target end < stop-site Fz < F stop ({f_stop:.1f} N)")
            return False
        half = min(self.sites.long_mm / self.sites.nu, self.sites.short_mm / self.sites.nv) / 2
        if self.par["tan_max"].value() > half:
            QMessageBox.information(self, "Run", f"Max shear distance must be ≤ {half:.1f} mm (half a site)")
            return False
        f_lat = self.lim["f_lat"].value()
        if any(cb.isChecked() for cb in self.cb_dir.values()) and self.par["f_shear"].value() >= f_lat:
            QMessageBox.information(self, "Run", f"Shear force target must be < lateral safety limit ({f_lat:.1f} N)")
            return False
        return True

    def start_run(self, resume: bool):
        if not self._ready():
            return
        p = self.params()
        self._plan_len = len(p["sites"]) * p["repeats"]

        def go():
            self.can_resume = False
            self.submit("run", params=p, resume=resume)

        if self.logging_on():
            go()
            return
        r = QMessageBox.question(self, "CSV logging is off", "Start logging before the run?",
                                 QMessageBox.Yes | QMessageBox.No | QMessageBox.Cancel, QMessageBox.Yes)
        if r == QMessageBox.Yes:
            self.start_logging(then=go)
        elif r == QMessageBox.No:
            go()

    def toggle_pause(self, on: bool):
        self.rig.call("pause" if on else "resume")

    def stop_now(self):
        self.rig.stop()
        self.btn_pause.setChecked(False)

    def recover(self):
        if QMessageBox.question(self, "Recover", "Release the protective stop and back the tool off 2 mm?\n"
                                "Check the robot and the sensor first.") != QMessageBox.Yes:
            return
        self.submit("recover")

    # ── 기록 ──
    def logging_on(self) -> bool:
        return bool(self.rig.log.get("recording"))

    def browse_log_root(self):
        d = QFileDialog.getExistingDirectory(self, "Save to", self.ed_log_root.text())
        if d:
            self.ed_log_root.setText(d)

    def toggle_logging(self):
        if self.logging_on():
            self.rig.call("log_stop", cb=lambda ok, st: self._show_log(st) if ok else None)
        else:
            self.start_logging()

    def start_logging(self, then=None):
        root, name = self.ed_log_root.text().strip(), self.ed_log_name.text().strip()
        self.settings.setValue("log_root", root)
        self.settings.setValue("log_name", name)

        def done(ok, st):
            if not ok:
                QMessageBox.warning(self, "Logging", str(st))
                return
            self._show_log(st)
            if then:
                then()
        self.rig.call("log_start", cb=done, root=root, name=name)

    def open_log_folder(self):
        d = self.rig.log.get("dir") or self.ed_log_root.text()
        if d and pathlib.Path(d).exists():
            QDesktopServices.openUrl(QUrl.fromLocalFile(str(d)))

    def _show_log(self, st: dict):
        on = bool(st.get("recording"))
        self.lbl_log_state.setText("Logging" if on else "Not logging")
        self.btn_log.setText("■  Stop logging" if on else "●  Start logging")
        if self.btn_log.property("variant") != ("danger" if on else "primary"):
            self.btn_log.setProperty("variant", "danger" if on else "primary")
            theme.restyle(self.btn_log)
        theme.set_chip(self.chip_log, "Logging · on" if on else "Logging · off", "ok" if on else "idle")
        rows = st.get("rows", {})
        if on:
            self.lbl_log_stats.setText(f"{st.get('elapsed_s', 0):.0f} s · ft {rows.get('ft', 0)} · robot {rows.get('robot', 0)} rows")
        elif st.get("dir"):
            self.lbl_log_stats.setText(f"Saved · {st['dir']}")

    # ── 장치 알림 ──
    def _on_message(self, m):
        kind = m[0]
        if kind == "event":
            row = m[1]
            name = row[1]
            if name in EVENT_SKIP:
                return
            note = row[8]
            if note.startswith("{"):                       # events.csv의 note는 JSON: 화면에는 값만
                try:
                    note = "; ".join(f"{k}: {v}" if k != "note" else str(v) for k, v in json.loads(note).items())
                except ValueError:
                    pass
            txt = " ".join(x for x in (f"site {row[2]}" if row[2] else "", f"cycle {row[3]}" if row[3] else "",
                                       f"target {row[4]} N" if row[4] else "", f"{row[5]} mm" if row[5] else "",
                                       row[6], f"Fz {row[7]} N" if row[7] else "", note) if x)
            self._add_line(name, txt)
        elif kind == "trip":
            self._add_line("TRIP", m[1])
            self.statusBar().showMessage(f"STOPPED: {m[1]}")
            self.btn_pause.setChecked(False)
        elif kind == "warn":
            self._add_line("WARN", f"Fz {m[1]:.2f} N ≥ {m[2]:.1f} N")
        elif kind == "log":
            self._add_line("LOG", m[1])
        elif kind == "progress":
            self._on_progress(m[1])
        elif kind == "dead":
            self._add_line("ERROR", "Device process ended")
        self._update_buttons()

    def _on_progress(self, p: dict):
        site = p.get("site")
        self.sites.set_progress(site, [k for _, k in p.get("done", [])])
        self.now["site"].setText(f"{site + 1}" if site is not None else "—")
        self.now["dir"].setText((p.get("dir") or "—").replace("-", "−"))
        f, d = p.get("f_target"), p.get("depth_mm")
        self.lbl_progress.setText(f"Cycle {p.get('cycle', 0) + 1} · site {p.get('i', 0) + 1}/{p.get('n', 0)} · "
                                  f"target {'—' if f is None else f'{f:.1f}'} N · "
                                  f"depth {'—' if d is None else f'{d:.2f}'} mm"
                                  + (f" · peak {p['fz_peak']:.2f} N" if p.get("fz_peak") is not None else ""))

    def _add_line(self, name: str, txt: str):
        it = QListWidgetItem(f"{time.strftime('%H:%M:%S')}  {name:<14} {txt}")
        col = EVENT_COLOR.get(name)
        if col:
            it.setForeground(QColor(col))
        self.log.addItem(it)
        if self.log.count() > 500:
            self.log.takeItem(0)
        self.log.scrollToBottom()

    def _update_buttons(self):
        st, estop = self.rig.state, self.rig.estop
        busy = st in (RUNNING, PAUSED)
        idle = not busy and not estop
        self.btn_start.setEnabled(idle and self.plane_T is not None)
        self.btn_pause.setEnabled(busy)
        self.btn_recover.setEnabled(estop and not busy)
        self.btn_resume.setEnabled(idle and self.can_resume and self.plane_T is not None)
        self.btn_limits.setEnabled(not busy)
        self.btn_rload.setEnabled(not busy)
        self.btn_align_plane.setEnabled(idle and self.plane_T is not None)
        for sp in self.par.values():
            sp.setEnabled(not busy)
        theme.set_chip(self.lbl_state, "E-STOP" if estop else STATE_TEXT.get(st, st),
                       "bad" if estop else STATE_CHIP.get(st, "idle"))

    # ── 30 Hz 갱신 ──
    def _refresh(self):
        r = self.rig
        r.poll()
        if r.ft:
            new = [r.ft.popleft() for _ in range(len(r.ft))]
            self.t_plot.extend(x[0] for x in new)
            self.fz_plot.extend(x[1] for x in new)
            self.lat_plot.extend(x[2] for x in new)
            cut = self.t_plot[-1] - PLOT_S
            k = 0
            while k < len(self.t_plot) and self.t_plot[k] < cut:
                k += 1
            if k:
                del self.t_plot[:k], self.fz_plot[:k], self.lat_plot[:k]
            t = np.asarray(self.t_plot) - self.t_plot[-1]
            self.curve_fz.setData(t, self.fz_plot)
            self.curve_lat.setData(t, self.lat_plot)
            self.now["fz"].setText(f"{self.fz_plot[-1]:.2f}")
            self.now["lat"].setText(f"{self.lat_plot[-1]:.2f}")
        if r.pose:
            for k, val in zip(("x", "y", "z"), r.pose[:3]):
                self.lbl_pose[k].setText(f"{val * 1e3:.2f}")
            for k, val in zip(("rx", "ry", "rz"), r.pose[3:]):
                self.lbl_pose[k].setText(f"{val:.4f}")
            self.lbl_tilt.setText(f"{tilt_from_vertical_deg(r.pose[3:]):.2f} °")
            if self.plane_T is not None:
                self.lbl_tilt_n.setText(f"{tilt_from_normal_deg(r.pose[3:], self.plane_T):.2f} °")
                u, v, h = base_to_uv(self.plane_T, r.pose, self.v_sign)
                self.now["depth"].setText(f"{-h:.2f}")
                self.sites.set_marker((u, v))
        rs = r.extra.get("robot", {}) or {}
        robot_bad = bool(rs.get("protective") or rs.get("estop"))
        if rs.get("connected") is False:             # 펜던트 Local 등: 다음 작업(Resume · 조그) 때 다시 붙인다
            theme.set_chip(self.chip_robot, "Robot · disconnected", "bad")
        else:
            theme.set_chip(self.chip_robot, "Robot · stopped" if robot_bad else "Robot", "bad" if robot_bad else "ok")
        age = r.extra.get("rx_age", 9.0)
        fresh = age < 0.2 and time.perf_counter() - r.t_rx < 1.0
        theme.set_chip(self.chip_rft, "RFT" if fresh else "RFT · no data", "ok" if fresh else "bad")
        if r.log.get("recording"):
            self._show_log(r.log)
        self._update_buttons()

    def closeEvent(self, ev):
        if self.rig.state in (RUNNING, PAUSED):
            if QMessageBox.question(self, "Close", "A run is in progress. Stop the robot and close?") != QMessageBox.Yes:
                ev.ignore()
                return
        self.timer.stop()
        self.rig.close()
        ev.accept()
