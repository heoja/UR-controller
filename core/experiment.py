"""시험 실행 (계획2 §3). CapChar core/experiment.py의 골격(실행 스레드 · _tick · _move · 조그 · 정렬 · 복구)을 가져오고
시퀀스는 새로 짰다. 힘 제어와 접촉 탐색은 없다: 위치(깊이) 제어만 하고 RFT는 종료 판정과 안전 정지에만 쓴다.

실행 스레드 하나가 작업 큐에서 일을 받아 처리한다. 로봇에 명령을 보내는 곳은 여기뿐이다.
작업이 없을 때도 RTDE watchdog을 kick한다. 매 제어 주기 _tick()에서 E-STOP을 확인한다.

자리 하나 (깊이 단계마다):
    APPROACH(중심 위 lift) → PRESS(평면 − n·depth) → HOLD → [f_max?] → 방향마다 TAN → HOLD → 복귀 → LIFT → 다음 깊이
    복귀 모드 "lift":    LIFT → RETURN(중심 위) → PRESS(다시 depth)   (마지막 방향 뒤에는 PRESS 생략)
    복귀 모드 "pressed": RETURN(중심, 누른 채, v_tan)
"""

from __future__ import annotations

import math
import queue
import threading
import time
from concurrent.futures import Future
from dataclasses import asdict, dataclass, field
from typing import Callable, List, Optional, Sequence, Set, Tuple

import numpy as np

from core import frames
from drivers.ur_robot import RobotStoppedError, rot_angle

IDLE, RUNNING, PAUSED, ESTOP, DONE, ABORTED, ERROR = "IDLE", "RUNNING", "PAUSED", "ESTOP", "DONE", "ABORTED", "ERROR"
DIRS = {"+u": (1, 0), "-u": (-1, 0), "+v": (0, 1), "-v": (0, -1)}
F_TOUCH = 1.0          # 이 힘 이상이면 "닿아 있다"고 보고 정렬을 거부 [N]


class EStop(Exception):
    """E-STOP 이벤트가 켜짐. 로봇은 이미 안전 스레드가 세웠다."""


class Aborted(Exception):
    pass


class FMaxReached(Exception):
    """이동 중 Fz가 f_max에 닿아 멈춤."""


@dataclass
class MotionConfig:
    z_safe: float = 0.005          # 자리 사이 이동 높이 [m]
    v_travel: float = 0.02         # 공중 이동 [m/s]
    v_near: float = 0.002          # 접근 · 들어 올림 [m/s]
    a_move: float = 0.3            # 공중 이동 가속도 [m/s²]
    bias_settle_s: float = 0.3


@dataclass
class Params:
    f_max: float = 20.0            # 유지 · 이동 중 Fz 최대가 이 값 이상이면 자리를 끝냄 [N]
    depth_start: float = 0.0002    # [m]
    depth_step: float = 0.0002
    depth_max: float = 0.003
    tan_dist: float = 0.002        # 접선 이동 거리 [m]
    v_press: float = 0.0002        # [m/s]
    v_tan: float = 0.0002
    a_tan: float = 0.002           # 접선 · 누름 가속도 [m/s²]
    lift: float = 0.001            # 들어 올리는 높이 [m]
    hold_s: float = 1.0
    repeats: int = 1
    dirs: Sequence[str] = ("+u", "-u", "+v", "-v")
    return_mode: str = "lift"      # lift | pressed
    sites: Sequence[int] = (0, 1, 2, 3, 4, 5)


@dataclass
class RunResult:
    status: str
    done: List[Tuple[int, int]] = field(default_factory=list)   # (회차, 자리)
    message: str = ""
    elapsed_s: float = 0.0


class Experiment:
    def __init__(self, robot, sensor, safety, log, motion: Optional[MotionConfig] = None, nu: int = 3, nv: int = 2):
        self.robot, self.sensor, self.safety, self.log = robot, sensor, safety, log
        self.motion = motion or MotionConfig()
        self.nu, self.nv = nu, nv
        self.points: List[Optional[list]] = [None, None, None]   # P1 · P2 · P3 (UR 자세)
        self.T: Optional[np.ndarray] = None
        self.check: Optional[frames.PlaneCheck] = None
        self.sites: List[np.ndarray] = []
        self.rotvec: Optional[np.ndarray] = None                  # 측정 자세 (평면을 만들 때의 툴 자세)
        self.n_press = np.array([0.0, 0.0, -1.0])
        self.state = IDLE
        self.progress: dict = {}                                  # 지금 (cycle, site, depth_mm, dir, fz_peak)
        self.done: Set[Tuple[int, int]] = set()
        self.on_state: Optional[Callable[[str], None]] = None
        self.on_progress: Optional[Callable[[dict], None]] = None
        self._pause = threading.Event()
        self._abort = threading.Event()
        self._jobs: "queue.Queue" = queue.Queue()
        self._worker: Optional[threading.Thread] = None
        self._alive = False
        self.busy = False

    # ── 실행 스레드 ──
    def start_worker(self):
        self._alive = True
        self._worker = threading.Thread(target=self._work, name="experiment", daemon=True)
        self._worker.start()

    def stop_worker(self, timeout: float = 5.0):
        """프로그램을 닫을 때. 작업 중이면 로봇부터 세운다 (RFT를 끊은 뒤 누른 채 남지 않게)."""
        self._alive = False
        if self.busy:
            if self.state == PAUSED:
                self.request_abort()
            else:
                self.safety.trip("Program closed during a job", "user")
        if self._worker:
            self._worker.join(timeout)
            if self._worker.is_alive():
                self.safety.trip("Program closed during a job", "user")
                self._worker.join(2.0)

    def submit(self, fn: Callable[["Experiment"], object]) -> Future:
        fut: Future = Future()
        self._jobs.put((fn, fut))
        return fut

    def _work(self):
        while self._alive:
            try:
                fn, fut = self._jobs.get(timeout=0.01)
            except queue.Empty:
                try:
                    self.robot.kick_watchdog()
                except Exception:
                    pass
                continue
            if not fut.set_running_or_notify_cancel():
                continue
            self.busy = True
            try:
                if not self.safety.estop.is_set():
                    if self.robot.ensure_running():
                        self.log.event("SCRIPT_REUPLOADED")
                fut.set_result(fn(self))
            except BaseException as e:
                self.log.event("ERROR", note=repr(e))
                fut.set_exception(e)
            finally:
                self.busy = False

    def _set_state(self, s: str):
        self.state = s
        if self.on_state:
            try:
                self.on_state(s)
            except Exception:
                pass

    def _set_progress(self, **kv):
        self.progress = {**self.progress, **kv, "done": sorted(self.done)}
        if self.on_progress:
            try:
                self.on_progress(dict(self.progress))
            except Exception:
                pass

    def request_pause(self):
        self._pause.set()

    def resume(self):
        self._pause.clear()

    def request_abort(self):
        self._abort.set()
        self._pause.clear()

    # ── 공통 동작 ──
    def _tick(self):
        if self.safety.estop.is_set():
            raise EStop(self.safety.last_reason)
        if not self.robot.kick_watchdog():
            raise RobotStoppedError("Robot control script is not running (watchdog kick refused)")

    def _wait(self, s: float, peak: Optional[list] = None):
        t_end = time.perf_counter() + s
        while time.perf_counter() < t_end:
            self._tick()
            if peak is not None:
                peak[0] = max(peak[0], self.sensor.fz_press())
            time.sleep(0.005)

    def _rezero(self):
        """끔 → 켬 바이어스. 로봇이 서 있고 닿지 않았을 때만. 그동안 안전 감시의 힘 판단을 쉰다."""
        with self.safety.zeroing():
            self.sensor.bias(False)
            try:
                self._wait(0.05)
            finally:
                self.sensor.bias(True)
            self._wait(0.1)

    def _move(self, pose, v: float, a: Optional[float] = None, f_max: Optional[float] = None,
              peak: Optional[list] = None):
        """moveL(비동기) + 도달 대기. f_max를 주면 이동 중 Fz가 그 이상일 때 감속 정지하고 FMaxReached."""
        start = self.robot.tcp_pose()
        dist = math.dist(start[:3], pose[:3])
        ang = rot_angle(start, pose)
        self.robot.move_l(pose, v, a if a is not None else self.motion.a_move)
        hit = []

        def tick():
            self._tick()
            if f_max is not None or peak is not None:
                fz = self.sensor.fz_press()
                if peak is not None:
                    peak[0] = max(peak[0], fz)
                if f_max is not None and fz >= f_max and not hit:
                    hit.append(fz)
                    self.robot.stop_motion(a if a is not None else self.motion.a_move)

        try:
            self.robot.wait_until_reached(pose, tick=tick, timeout=2.0 + 2.0 * (dist + ang) / v)
        except TimeoutError:
            if not hit:
                raise
        if hit:
            while self.robot.is_moving():
                self._tick()
                time.sleep(0.002)
            raise FMaxReached(f"Fz {hit[0]:.2f} N ≥ f_max")

    def _pose_at(self, p, h: float) -> List[float]:
        return frames.tool_pose(self.T, p, h, self.rotvec)

    def _guarded_move(self, pose, v: float):
        if self.safety.estop.is_set():
            raise EStop(self.safety.last_reason)
        self.safety.arm()
        try:
            self._move(list(pose), v=v)
        finally:
            self.safety.disarm()
        return list(pose)

    # ── 평면 (3점) ──
    def record_point(self, i: int) -> list:
        """지금 TCP 자세를 P1·P2·P3 중 하나로 기억한다 (이동 없음, 어느 스레드에서든)."""
        pose = self.robot.tcp_pose()
        self.points[i] = pose
        self.log.event("POINT", note=f"P{i + 1} {[round(x, 5) for x in pose]}")
        return pose

    def build_plane(self) -> dict:
        if any(p is None for p in self.points):
            raise RuntimeError("Record P1, P2 and P3 first")
        p1, p2, p3 = self.points
        self.T = frames.plane_frame(p1, p2, p3)
        self.check = frames.check_plane(p1, p2, p3)
        self.sites = frames.site_centers_base(self.T, self.check, self.nu, self.nv)
        self.rotvec = np.asarray(p1[3:6], float)          # 측정 자세 = P1을 기록할 때의 툴 자세
        self.n_press = -self.T[:3, 2]
        self.log.set_plane(self.T, self.check.v_sign)
        info = {"plane_T": self.T.tolist(), "plane_points": [list(map(float, p)) for p in self.points],
                "plane_check": self.check.to_dict(), "sites_base": [s.tolist() for s in self.sites]}
        self.log.update_meta(**info)
        self.log.event("PLANE", note=self.check.to_dict())
        return {"check": self.check.to_dict(), "tilt_tool_deg": frames.tilt_from_vertical_deg(self.rotvec),
                "plane_T": self.T.tolist(), "v_sign": self.check.v_sign}

    def plane_status(self) -> dict:
        return {"points": [None if p is None else list(map(float, p)) for p in self.points],
                "check": self.check.to_dict() if self.check else None, "built": self.T is not None,
                "plane_T": None if self.T is None else self.T.tolist(), "v_sign": self.check.v_sign if self.check else 1.0}

    # ── 시험 ──
    def check_reachable(self, pr: Params) -> List[int]:
        """도달할 수 없는 자리 번호(0부터)."""
        bad = []
        for k in pr.sites:
            p = self.sites[k]
            for h in (self.motion.z_safe, -pr.depth_max):
                if not self.robot.check_pose(self._pose_at(p, h)):
                    bad.append(k)
                    break
        return bad

    def run(self, pr: Params, resume: bool = False) -> RunResult:
        if self.T is None:
            raise RuntimeError("No plane: record P1–P3 and build the plane first")
        bad = self.check_reachable(pr)
        if bad:
            raise ValueError(f"Sites outside the robot's safety limits: {[k + 1 for k in bad]}")
        if not resume:
            self.done = set()
        self._abort.clear()
        plan = [(c, k) for c in range(pr.repeats) for k in pr.sites]
        t_start = time.perf_counter()
        self._set_state(RUNNING)
        self.log.update_meta(params=asdict(pr))
        self.log.event("RUN_START", note=f"{len(pr.sites)} sites × {pr.repeats} cycles, "
                                         f"{len(plan) - len(self.done)} remaining, return={pr.return_mode}")
        self.safety.arm()
        status, msg = DONE, ""
        try:
            for i, (c, k) in enumerate(plan):
                if (c, k) in self.done:
                    continue
                self._maybe_pause()
                if self._abort.is_set():
                    raise Aborted()
                self._set_progress(i=i, n=len(plan), cycle=c, site=k, depth_mm=None, dir="", fz_peak=None)
                self._site(k, c, pr)
                self.done.add((c, k))
            self.log.event("RUN_DONE")
        except EStop as e:
            status, msg = ESTOP, str(e)
            self.log.event("ESTOP", self.progress.get("site", ""), self.progress.get("cycle", ""), note=msg)
        except Aborted:
            status, msg = ABORTED, "Aborted by user"
            self.log.event("ABORTED")
        except Exception as e:
            status, msg = ERROR, repr(e)
            self.log.event("ERROR", note=msg)
        finally:
            self.safety.disarm()
            self.log.phase("IDLE")
        self._set_state(status)
        return RunResult(status, sorted(self.done), msg, time.perf_counter() - t_start)

    def _maybe_pause(self):
        if not self._pause.is_set():
            return
        self._set_state(PAUSED)
        self.log.phase("PAUSED")
        while self._pause.is_set() and not self._abort.is_set():
            self._wait(0.05)
        self.log.event("RESUME")
        self._set_state(RUNNING)

    def _site(self, k: int, c: int, pr: Params):
        m, log, p = self.motion, self.log, self.sites[k]
        site = k + 1
        log.phase("MOVE", site, c)
        self._move(self._pose_at(p, m.z_safe), m.v_travel)
        log.phase("BIAS", site, c)
        self._wait(m.bias_settle_s)
        self._rezero()
        depth = pr.depth_start
        n_steps = 0
        while depth <= pr.depth_max + 1e-9:
            self._set_progress(depth_mm=depth * 1e3, dir="", fz_peak=None)
            if self._press_step(k, c, pr, depth):               # True = f_max에 닿아 자리 끝
                break
            depth += pr.depth_step
            n_steps += 1
        log.phase("RETRACT", site, c)                           # E-STOP이면 여기 오지 않는다 (로봇은 이미 섰다)
        self._move(self._pose_at(p, m.z_safe), m.v_near)
        log.event("SITE_DONE", site, c, depth * 1e3, note=f"{n_steps} depth steps completed")

    def _press_step(self, k: int, c: int, pr: Params, depth: float) -> bool:
        """깊이 한 단계. f_max에 닿았으면 True."""
        m, log, p = self.motion, self.log, self.sites[k]
        site, d_mm = k + 1, depth * 1e3
        dirs = [d for d in pr.dirs if d in DIRS]

        def lift():
            log.phase("LIFT", site, c, d_mm)
            self._move(self._pose_at(p, pr.lift), m.v_near)

        def press():
            log.phase("PRESS", site, c, d_mm)
            self._move(self._pose_at(p, -depth), pr.v_press, pr.a_tan, f_max=pr.f_max)

        def hold(dir_=""):
            peak = [0.0]
            log.phase("HOLD", site, c, d_mm, dir_)
            self._wait(pr.hold_s, peak)
            self._set_progress(fz_peak=peak[0])
            log.event("HOLD_END", site, c, d_mm, dir_, peak[0])
            return peak[0]

        log.phase("APPROACH", site, c, d_mm)
        self._move(self._pose_at(p, pr.lift), m.v_near)
        try:
            press()
            if hold() >= pr.f_max:
                log.event("F_MAX_REACHED", site, c, d_mm, note="at hold")
                lift()
                return True
            for j, dir_ in enumerate(dirs):
                self._set_progress(dir=dir_)
                du, dv = DIRS[dir_]
                q = p + (du * self.T[:3, 0] + dv * self.T[:3, 1] * self.check.v_sign) * pr.tan_dist
                log.phase("TAN", site, c, d_mm, dir_)
                peak = [0.0]
                self._move(self._pose_at(q, -depth), pr.v_tan, pr.a_tan, f_max=pr.f_max, peak=peak)
                hold(dir_)
                last = j == len(dirs) - 1
                if pr.return_mode == "pressed":
                    log.phase("RETURN", site, c, d_mm, dir_)
                    self._move(self._pose_at(p, -depth), pr.v_tan, pr.a_tan, f_max=pr.f_max)
                    if last:
                        lift()
                else:
                    lift()
                    log.phase("RETURN", site, c, d_mm, dir_)
                    self._move(self._pose_at(p, pr.lift), m.v_near)
                    if not last:
                        press()
            if pr.return_mode == "pressed" and not dirs:
                lift()
            return False
        except FMaxReached as e:
            log.event("F_MAX_REACHED", site, c, d_mm, self.progress.get("dir", ""), note=str(e))
            lift()
            return True

    # ── 조그 · 정렬 · 복구 ──
    def jog(self, delta_xyz: Sequence[float], v: float = 0.005, frame: str = "base"):
        d = np.asarray(delta_xyz, float)
        if frame == "sensor":
            if self.T is None:
                raise RuntimeError("No plane yet: build the plane first")
            d = self.T[:3, :3] @ (d * [1.0, self.check.v_sign, 1.0])
        pose = self.robot.tcp_pose()
        pose[:3] = list(np.array(pose[:3]) + d)
        return self._guarded_move(pose, v)

    def align_vertical(self, v: float = 0.02) -> dict:
        """TCP 위치는 그대로, 툴 Z = 베이스 −Z. 닿아 있으면 거부."""
        if self.sensor.fz_press() > F_TOUCH:
            raise RuntimeError("Will not align while in contact: move up first")
        pose = self.robot.tcp_pose()
        rv = frames.vertical_rotvec(pose[3:])
        target = [*pose[:3], *map(float, rv)]
        deg = math.degrees(rot_angle(pose, target))
        self.log.event("ALIGN", note=f"vertical {deg:.3f}°")
        self._guarded_move(target, v)
        return {"rotated_deg": deg}

    def recover_and_retract(self, dist: float = 0.002, v: float = 0.002):
        """사람이 확인한 뒤에만: 보호정지 해제 → E-STOP 해제 → 법선 방향으로 후퇴."""
        self.robot.recover()
        with self.safety.backing_off(self.sensor.latest):
            self.safety.reset()
            pose = self.robot.tcp_pose()
            pose[:3] = list(np.array(pose[:3]) - dist * self.n_press)
            self.safety.arm()
            try:
                self._move(pose, v=v)
            finally:
                self.safety.disarm()
        self.log.event("RECOVERED")
        self._set_state(IDLE)
