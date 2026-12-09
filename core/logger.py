"""측정 기록 (CapChar core/logger.py 축소판).

모든 스레드는 put()만 하고 디스크에는 로거 스레드 하나가 100 ms마다 모아서 쓴다.
기록은 켜고 끌 수 있다 (GUI 'Start / Stop logging'). 켤 때마다 저장 폴더 아래에 새 폴더를 만든다:

<저장 폴더>/<날짜_시각>_<이름>/
  meta.json    설정, 평면(3점·T·자리 중심), 파라미터, 안전 한계
  recipe.yaml  이 실행을 그대로 다시 돌리는 레시피 (core/recipe.py, 실행을 시작할 때)
  ft.csv       t, fx … tz, overload, site, phase           (RFT 샘플마다, 1 kHz)
  robot.csv    t, t_ctrl, t_sync, x … rz, vx, vy, vz, q0 … q5, su, sv, sh   (제어기 샘플마다, UR5e 500 Hz)
               t = PC가 읽은 시각, t_ctrl = 제어기 시각, t_sync = 그 자세였던 PC 시각 (core/clock.py)
               su, sv, sh [mm] = 평면 좌표 (평면을 만든 뒤부터)
  events.csv   t, event, site, cycle, f_target, depth_mm, dir, fz_peak, note
               f_target [N] = 그 단계의 목표 힘, depth_mm = 목표 힘에 닿아 멈춘 깊이 (평면 기준)
  ati.csv      t, fx … tz   (2차: ATI nano17. 지금은 머리만)
모든 t는 같은 PC 시계 time.perf_counter()다.
"""

from __future__ import annotations

import csv
import json
import pathlib
import queue
import threading
import time
from typing import Optional

KEEP_META = ("plane_T", "plane_points", "plane_check", "sites_base")   # 다음 기록 폴더에도 이어 적는 값


class RunLogger(threading.Thread):
    STREAMS = {
        "ft":     ["t", "fx", "fy", "fz", "tx", "ty", "tz", "overload", "site", "phase"],
        "robot":  ["t", "t_ctrl", "t_sync", "x", "y", "z", "rx", "ry", "rz", "vx", "vy", "vz",
                   *[f"q{i}" for i in range(6)], "su", "sv", "sh"],
        "events": ["t", "event", "site", "cycle", "f_target", "depth_mm", "dir", "fz_peak", "note"],
        "ati":    ["t", "fx", "fy", "fz", "tx", "ty", "tz"],
    }

    def __init__(self, root, meta: Optional[dict] = None, name: Optional[str] = None,
                 flush_period: float = 0.1, robot_latency_s: float = 0.0, autostart: bool = False):
        super().__init__(name="run-logger", daemon=True)
        self.root = pathlib.Path(root)
        self.name_ = name
        self.base_meta = dict(meta or {})
        self.meta = dict(self.base_meta)
        self.flush_period = flush_period
        self.q: "queue.SimpleQueue" = queue.SimpleQueue()
        self.files, self.out = {}, {}
        self.rows = {k: 0 for k in self.STREAMS}
        self.dir: Optional[pathlib.Path] = None
        self.recording = False
        self.t_started: Optional[float] = None
        self.state = {"site": "", "phase": "IDLE"}   # 실행 스레드가 통째로 바꾼다
        self.event_listeners = []
        self.T = None                                   # 평면 (set_plane)
        self.v_sign = 1.0
        self.robot_latency_s = robot_latency_s
        self.clock = None
        self._lock = threading.Lock()
        self._halt = threading.Event()
        self._rec_stop = threading.Event()
        self._recorders = []
        if autostart:
            self.start_recording()

    # ── 기록 켜고 끄기 ──
    @staticmethod
    def _new_dir(root: pathlib.Path, name: Optional[str]) -> pathlib.Path:
        stamp = time.strftime("%Y-%m-%d_%H%M%S")
        safe = "".join(c if c.isalnum() or c in "-_." else "_" for c in (name or "")).strip("_")
        base = f"{stamp}_{safe}" if safe else stamp
        d, k = root / base, 1
        while True:
            try:
                d.mkdir(parents=True, exist_ok=False)
                return d
            except FileExistsError:
                k += 1
                d = root / f"{base}_{k}"

    def start_recording(self, root=None, name: Optional[str] = None) -> pathlib.Path:
        with self._lock:
            if self.recording:
                return self.dir
            if root is not None:
                self.root = pathlib.Path(root)
            if name is not None:
                self.name_ = name
            d = self._new_dir(self.root, self.name_)
            kept = {k: self.meta[k] for k in KEEP_META if k in self.meta}
            self.meta = {**self.base_meta, **kept, "created": time.strftime("%Y-%m-%d %H:%M:%S"),
                         "clock": "time.perf_counter()"}
            self.dir = d
            self._write_meta()
            self.rows = {k: 0 for k in self.STREAMS}
            if self.ident is None:
                self._open_files(d)
            else:
                self.q.put(("_open", d))
            self.t_started = time.perf_counter()
            self.recording = True
        self.event("LOG_START", note=str(d))
        return d

    def stop_recording(self):
        with self._lock:
            if not self.recording:
                return None
            self.event("LOG_STOP", note=str(self.dir))
            self.recording = False
            d = self.dir
            if self.ident is None or not self.is_alive():
                self._drain()
                self._close_files()
            else:
                done = threading.Event()
                self.q.put(("_close", done))
                done.wait(10.0)
            if self.clock is not None:
                self.meta["sync"] = {**self.meta.get("sync", {}), **self.clock.stats()}
            self._write_meta_to(d)
        return d

    def status(self) -> dict:
        return {"recording": self.recording, "dir": str(self.dir) if self.dir else "", "root": str(self.root),
                "name": self.name_ or "", "rows": dict(self.rows),
                "elapsed_s": time.perf_counter() - self.t_started if self.recording and self.t_started else 0.0}

    # ── 쓰기 요청 (어느 스레드에서든, 바로 반환) ──
    def put(self, stream: str, row):
        if self.recording and not self._halt.is_set():
            self.q.put((stream, row))

    def ft(self, t, ft, overload=0):
        if not self.recording:
            return
        st = self.state
        self.put("ft", [f"{t:.6f}", *(f"{v:.4f}" for v in ft), overload, st["site"], st["phase"]])

    def event(self, name: str, site="", cycle="", f_target="", depth_mm="", dir_="", fz_peak="", **note):
        num = lambda x: f"{x:.3f}" if isinstance(x, float) else ("" if x is None else x)
        row = [f"{time.perf_counter():.6f}", name, site, cycle, num(f_target), num(depth_mm), dir_, num(fz_peak),
               json.dumps(note, ensure_ascii=False) if note else ""]
        self.put("events", row)
        for fn in self.event_listeners:
            try:
                fn(row)
            except Exception:
                pass

    def phase(self, name: str, site="", cycle="", f_target="", depth_mm="", dir_="", fz_peak="", **note):
        self.state = {"site": site, "phase": name}
        self.event(name, site, cycle, f_target, depth_mm, dir_, fz_peak, **note)

    def set_plane(self, T, v_sign: float = 1.0):
        self.T = None if T is None else [list(map(float, r)) for r in T]
        self.v_sign = v_sign

    def _plane_cols(self, pose):
        if self.T is None:
            return ["", "", ""]
        import numpy as np
        from core.frames import base_to_uv
        return [f"{x:.4f}" for x in base_to_uv(np.asarray(self.T), pose, self.v_sign)]

    def update_meta(self, **kv):
        self.meta.update(kv)
        if self.recording:
            self._write_meta()

    def save_text(self, name: str, text: str):
        """기록 중이면 기록 폴더에 파일 하나를 쓴다 (recipe.yaml 등)."""
        if self.recording and self.dir is not None:
            (self.dir / name).write_text(text, encoding="utf-8")

    def _write_meta_to(self, d):
        (d / "meta.json").write_text(json.dumps(self.meta, indent=2, ensure_ascii=False, default=str),
                                     encoding="utf-8")

    def _write_meta(self):
        if self.dir is not None:
            self._write_meta_to(self.dir)

    # ── 로봇 상태 기록 스레드 ──
    def attach_robot(self, robot, poll_hz: float = 2000.0):
        """robot.state()로 제어기 샘플이 새로 들어올 때마다 robot.csv에 한 줄 (UR5e 500 Hz).
        시계 맞추기(ClockMap)는 기록이 꺼져 있어도 계속 돈다."""
        from core.clock import ClockMap
        self.clock = clock = ClockMap(robot_latency_s=self.robot_latency_s)
        period = 1.0 / poll_hz
        self.update_meta(sync={"robot": "controller timestamp → PC clock (2 s sliding minimum)",
                               "robot_latency_s": self.robot_latency_s})

        def loop():
            last_ts = None
            while not self._rec_stop.is_set():
                t = time.perf_counter()
                try:
                    ts, p, v, q = robot.state()
                    t = time.perf_counter()
                    if ts == last_ts:
                        time.sleep(period)
                        continue
                    last_ts = ts
                    t_sync = clock.update(t, ts)
                    if self.recording:
                        row = [f"{t:.6f}", f"{ts:.6f}", f"{t_sync:.6f}", *(f"{x:.7f}" for x in p),
                               *(f"{x:.6f}" for x in v[:3]), *([f"{x:.6f}" for x in q] if q else [""] * 6),
                               *self._plane_cols(p)]
                        self.put("robot", row)
                except Exception:
                    pass
                time.sleep(max(0.0, period - (time.perf_counter() - t)))

        th = threading.Thread(target=loop, name="robot-recorder", daemon=True)
        th.start()
        self._recorders.append(th)

    # ── 로거 스레드 ──
    def _open_files(self, d: pathlib.Path):
        self._close_files()
        self.files = {k: open(d / f"{k}.csv", "w", newline="", encoding="utf-8") for k in self.STREAMS}
        self.out = {k: csv.writer(f) for k, f in self.files.items()}
        for k, cols in self.STREAMS.items():
            self.out[k].writerow(cols)

    def _close_files(self):
        for f in self.files.values():
            f.close()
        self.files, self.out = {}, {}

    def _drain(self):
        while True:
            try:
                stream, row = self.q.get_nowait()
            except queue.Empty:
                return
            if stream == "_open":
                self._open_files(row)
            elif stream == "_close":
                self._close_files()
                row.set()
            elif stream in self.out:
                self.out[stream].writerow(row)
                self.rows[stream] += 1

    def run(self):
        while True:
            halted = self._halt.is_set()
            time.sleep(0 if halted else self.flush_period)
            self._drain()
            for f in self.files.values():
                f.flush()
            if halted:
                break
        self._close_files()

    def close(self):
        self._rec_stop.set()
        for th in self._recorders:
            th.join(timeout=1.0)
        if self.recording:
            self.stop_recording()
        self._halt.set()
        if self.ident is None:
            self.run()
        elif self.is_alive():
            self.join(timeout=5.0)
