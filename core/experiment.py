"""시험 실행 (계획2 §3). CapChar core/experiment.py의 골격(실행 스레드 · _tick · _move · 조그 · 정렬 · 복구)을 가져오고
시퀀스는 새로 짰다. 반복 기준은 힘이다: 단계마다 목표 힘(f_start, f_start + f_step, … f_end)에 닿을 때까지
법선으로 누르고 그 깊이에서 멈춘다. 그 뒤(유지 · 전단 · 복귀)는 그 깊이를 지키는 위치 제어다. 닫힌 루프 힘 제어는 없다:
전단 중 Fz는 재료에 따라 바뀌고 그대로 기록된다. RFT는 목표 힘 판정, f_max 종료, 안전 정지에 쓴다.

실행 스레드 하나가 작업 큐에서 일을 받아 처리한다. 로봇에 명령을 보내는 곳은 여기뿐이다.
작업이 없을 때도 RTDE watchdog을 kick한다. 매 제어 주기 _tick()에서 E-STOP을 확인한다.

측정 중 압자 면은 센서 평면과 평행 (툴 Z = −n, 요는 P1을 기록할 때 그대로). 이동은 모두 센서 좌표축 방향으로만:
법선 n으로 오르내리거나(누름 · 들어 올림) 평면과 나란히(접선 · 자리 사이). 베이스 좌표로 비스듬히 가는 이동은 없다.

시작 · 재개: 지금 위치가 이동 높이(max(z_safe, lift))보다 낮으면 그 자리에서 법선으로 올리고(LIFT_FIRST),
    압자가 평면과 평행이 아니면 그 높이에서 끝(TCP)을 중심으로 기울기만 맞춘다(LEVEL).
자리 하나 (목표 힘 F 단계마다):
    APPROACH(중심 위 lift) → PRESS(Fz ≥ F에서 멈춤, 그 깊이 d를 PRESSED로 기록) → HOLD
    → 방향마다 TAN(깊이 d 그대로 평면과 나란히, |F lat| ≥ f_shear에서 멈춤 = SHEARED, 못 닿고 tan_max면 SHEAR_LIMIT)
    → HOLD → 복귀 → LIFT → 다음 F
    복귀 모드 "lift":    LIFT(그 자리에서 법선으로) → RETURN(평면과 나란히 중심 위로) → PRESS (다시 F까지, 새 d)
                         (마지막 방향 뒤에는 PRESS 생략)
    복귀 모드 "pressed": RETURN(중심, 깊이 d 그대로, v_tan)
    자리 끝: F > f_end, 어느 때든 Fz ≥ f_max (FMaxReached), F에 못 닿고 depth_max에 이름 (DEPTH_LIMIT)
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
ROT_V = 0.02           # 제자리 회전(정렬 · LEVEL)의 moveL 속도 값 (CapChar align과 같음)
H_TOL = 5e-5           # 높이가 이만큼 안에서 같으면 법선 이동 없이 평면과 나란히만 옮긴다 [m]


class EStop(Exception):
    """E-STOP 이벤트가 켜짐. 로봇은 이미 안전 스레드가 세웠다."""


class Aborted(Exception):
    pass


class FMaxReached(Exception):
    """이동 중 Fz가 기준 힘(목표 힘 또는 f_max)에 닿아 멈춤."""


class ShearReached(Exception):
    """전단 중 횡력 크기가 목표(f_shear)에 닿아 멈춤."""


@dataclass
class MotionConfig:
    z_safe: float = 0.005          # 자리 사이 이동 높이 [m]
    v_travel: float = 0.02         # 공중 이동 [m/s]
    v_near: float = 0.002          # 접근 · 들어 올림 [m/s]
    a_move: float = 0.3            # 공중 이동 가속도 [m/s²]
    bias_settle_s: float = 0.3


@dataclass
class Params:
    f_start: float = 2.0           # 첫 목표 힘 [N]
    f_step: float = 2.0            # 목표 힘 간격 [N]
    f_end: float = 16.0            # 마지막 목표 힘 [N]
    f_max: float = 20.0            # 유지 · 전단 · 복귀 중 Fz가 이 값 이상이면 자리를 끝냄 [N] (f_end < f_max < 안전 f_stop)
    depth_max: float = 0.003       # 목표 힘에 못 닿고 이 깊이에 이르면 자리를 끝냄 [m]
    f_shear: float = 1.0           # 전단 목표: 횡력 크기 √(Fx²+Fy²)가 이 값에 닿으면 멈춤 [N] (< 안전 f_lat)
    tan_max: float = 0.002         # 전단 최대 거리: f_shear에 못 닿으면 여기서 멈춤 [m] (자리 반 폭 이하)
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
        self.points: List[Optional[list]] = [None, None, None]   # P1 · P2 · P3 = 자리 1 · nu · nu+1 중심 (UR 자세)
        self.T: Optional[np.ndarray] = None
        self.check: Optional[frames.PlaneCheck] = None
        self.sites: List[np.ndarray] = []
        self.rotvec: Optional[np.ndarray] = None                  # 측정 자세 (평면을 만들 때의 툴 자세)
        self.n_press = np.array([0.0, 0.0, -1.0])
        self.state = IDLE
        self.progress: dict = {}                                  # 지금 (cycle, site, f_target, depth_mm, dir, fz_peak)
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

    def submit(self, fn: Callable[["Experiment"], object], *, prepare_robot: bool = True) -> Future:
        """prepare_robot=False: 작업 전에 ensure_running()을 부르지 않는다 (Recover는 보호정지 상태에서도 돌아야 한다)."""
        fut: Future = Future()
        self._jobs.put((fn, fut, prepare_robot))
        return fut

    def _work(self):
        while self._alive:
            try:
                fn, fut, prepare_robot = self._jobs.get(timeout=0.01)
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
                if prepare_robot and not self.safety.estop.is_set():   # 끊긴 통신 · 멈춘 스크립트를 다시 붙인다 (이동 없음)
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
              peak: Optional[list] = None, lat_stop: Optional[float] = None):
        """moveL(비동기) + 도달 대기. f_max를 주면 이동 중 Fz가 그 이상일 때 감속 정지하고 FMaxReached,
        lat_stop을 주면 횡력 크기가 그 이상일 때 감속 정지하고 ShearReached."""
        self._tick()                                   # E-STOP · 끊긴 통신이면 명령을 보내기 전에 멈춘다
        start = self.robot.tcp_pose()
        dist = math.dist(start[:3], pose[:3])
        ang = rot_angle(start, pose)
        self.robot.move_l(pose, v, a if a is not None else self.motion.a_move)
        hit = []

        def tick():
            self._tick()
            if f_max is not None or peak is not None or lat_stop is not None:
                fz = self.sensor.fz_press()
                if peak is not None:
                    peak[0] = max(peak[0], fz)
                if hit:
                    return
                if f_max is not None and fz >= f_max:
                    hit.append(("fz", fz))
                elif lat_stop is not None and self.sensor.f_lat() >= lat_stop:
                    hit.append(("lat", self.sensor.f_lat()))
                if hit:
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
            kind, val = hit[0]
            if kind == "lat":
                raise ShearReached(f"|F lat| {val:.2f} N ≥ f_shear")
            raise FMaxReached(f"Fz {val:.2f} N ≥ f_max")

    def _pose_at(self, p, h: float) -> List[float]:
        return frames.tool_pose(self.T, p, h, self.rotvec)

    def _height(self, pose) -> float:
        """TCP가 평면(P1 · P2 · P3)에서 법선 방향으로 떨어진 높이 [m]. + = 위."""
        return float((np.asarray(pose[:3], float) - self.T[:3, 3]) @ self.T[:3, 2])

    def _travel_h(self, pr: Params) -> float:
        """자리 사이 이동 높이: z_safe와 lift 중 높은 쪽 (lift가 더 높으면 옮기기 전에 다시 내려가지 않게)."""
        return max(self.motion.z_safe, pr.lift)

    def _start_clear(self, pr: Params):
        """시작 · 재개 전: ① 이동 높이보다 낮으면 그 자리에서 법선을 따라 올린다 (자세 그대로).
        ② 압자 면이 평면과 평행이 아니면 그 높이에서 끝(TCP)을 중심으로 기울기만 맞춘다 (위치 그대로).
        압자가 표면에 닿아 있거나(P3 기록 직후) 눌린 채 멈춰 있으면(E-STOP 후 2 mm 후퇴만 한 경우, 오류 · 펜던트 조작 뒤)
        다음 자리로 곧장 moveL하면 비스듬히 가며 센서를 긁는다. 기울기도 표면에서 떨어진 뒤에 돌린다 (모서리가 닿지 않게)."""
        pose = self.robot.tcp_pose()
        up = self._travel_h(pr) - self._height(pose)
        if up > 1e-6:
            pose[:3] = list(np.asarray(pose[:3]) + up * self.T[:3, 2])
            self.log.phase("LIFT_FIRST", note=f"{up * 1e3:.2f} mm along the plane normal before travelling")
            self._move(pose, self.motion.v_near)
        pose = self.robot.tcp_pose()
        target = [*pose[:3], *map(float, self.rotvec)]
        deg = math.degrees(rot_angle(pose, target))
        if deg > 0.01:
            if self.sensor.fz_press() > F_TOUCH:
                raise RuntimeError("Will not tilt the indenter while in contact: move up first")
            self.log.phase("LEVEL", note=f"{deg:.3f}° about the tip: indenter face parallel to the plane")
            self._move(target, ROT_V)

    def _travel_to(self, p, h: float, v: float):
        """평면 위 점 p 위 높이 h로 간다. 비스듬히 가지 않게 법선 이동과 평면과 나란한 이동으로 나눈다:
        지금이 h보다 낮으면 그 자리에서 법선으로 올라간 뒤 옮기고, 높으면 그 높이로 옮긴 뒤 법선으로 내려간다."""
        here = self.robot.tcp_pose()
        h0 = self._height(here)
        if h0 < h - H_TOL:
            self._move(self._pose_at(frames.on_plane(self.T, here), h), self.motion.v_near)
        elif h0 > h + H_TOL:
            self._move(self._pose_at(p, h0), v)
            self._move(self._pose_at(p, h), self.motion.v_near)
            return
        self._move(self._pose_at(p, h), v)

    def _shear_dist(self, p) -> float:
        """지금 TCP가 자리 중심 p에서 평면과 나란히 떨어진 거리 [m]."""
        d = np.asarray(self.robot.tcp_pose()[:3], float) - p
        return float(np.linalg.norm(d - (d @ self.T[:3, 2]) * self.T[:3, 2]))

    def _lift_here(self, h: float, v: float):
        """지금 자리(평면에 내린 점)에서 법선을 따라 높이 h로. 눌린 채 옆으로 끌지 않는다."""
        self._move(self._pose_at(frames.on_plane(self.T, self.robot.tcp_pose()), h), v)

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
        self.T = frames.plane_frame(p1, p2, p3, self.nu, self.nv)
        self.check = frames.check_plane(p1, p2, p3, self.nu, self.nv)
        self.sites = frames.site_centers_base(self.T, self.check, self.nu, self.nv)
        self.rotvec = frames.normal_rotvec(p1[3:6], self.T)   # 측정 자세: 압자 면 ∥ 평면, 요는 P1을 기록할 때 그대로
        self.n_press = -self.T[:3, 2]
        self.log.set_plane(self.T, self.check.v_sign)
        info = {"plane_T": self.T.tolist(), "plane_points": [list(map(float, p)) for p in self.points],
                "plane_check": self.check.to_dict(), "sites_base": [s.tolist() for s in self.sites],
                "tool_rotvec": [float(x) for x in self.rotvec]}
        self.log.update_meta(**info)
        self.log.event("PLANE", note=self.check.to_dict())
        return {"check": self.check.to_dict(), "tilt_tool_deg": frames.tilt_from_vertical_deg(self.rotvec),
                "plane_T": self.T.tolist(), "v_sign": self.check.v_sign}

    def _save_recipe(self, pr: Params):
        """기록 중이면 이 실행을 다시 돌릴 수 있는 recipe.yaml을 기록 폴더에 남긴다 (core/recipe.py)."""
        from core import recipe
        try:
            r = recipe.make(asdict(pr), asdict(self.safety.lim))
            self.log.save_text("recipe.yaml", recipe.dump(r))
        except Exception as e:                       # 기록 실패로 시험을 멈추지는 않는다
            self.log.event("WARN", note=f"recipe.yaml not written: {e!r}")

    def plane_status(self) -> dict:
        return {"points": [None if p is None else list(map(float, p)) for p in self.points],
                "check": self.check.to_dict() if self.check else None, "built": self.T is not None,
                "plane_T": None if self.T is None else self.T.tolist(), "v_sign": self.check.v_sign if self.check else 1.0}

    # ── 시험 ──
    def _tan_point(self, p, dir_: str, pr: Params) -> np.ndarray:
        """자리 중심 p에서 dir_ 방향으로 tan_max 옮긴 평면 위 점 (전단을 끝까지 했을 때)."""
        du, dv = DIRS[dir_]
        return p + (du * self.T[:3, 0] + dv * self.T[:3, 1] * self.check.v_sign) * pr.tan_max

    def check_reachable(self, pr: Params) -> List[int]:
        """도달할 수 없는 자리 번호(0부터). 이동 높이 · lift · 가장 깊은 단계, 그리고 접선 이동 끝점까지 본다
        (누른 채 가는 접선 목표가 한계 밖이면 실행 도중 눌린 채로 멈추므로 시작 전에 거른다)."""
        bad = []
        for k in pr.sites:
            self.robot.kick_watchdog()               # 검사 한 번이 통신 왕복이라 사이사이 kick
            p = self.sites[k]
            targets = [(p, self._travel_h(pr)), (p, pr.lift), (p, -pr.depth_max)]
            for d in pr.dirs:
                if d in DIRS:
                    q = self._tan_point(p, d, pr)
                    targets += [(q, -pr.depth_max), (q, pr.lift)]
            if not all(self.robot.check_pose(self._pose_at(q, h)) for q, h in targets):
                bad.append(k)
        return bad

    def run(self, pr: Params, resume: bool = False) -> RunResult:
        if self.T is None:
            raise RuntimeError("No plane: record P1–P3 and build the plane first")
        if not (0 < pr.f_start <= pr.f_end < pr.f_max < self.safety.lim.f_stop) or pr.f_step <= 0:
            raise ValueError(f"Need 0 < f_start ≤ f_end < f_max < F stop ({self.safety.lim.f_stop:.1f} N) and f_step > 0")
        if pr.dirs and not 0 < pr.f_shear < self.safety.lim.f_lat:
            raise ValueError(f"Need 0 < shear force target < lateral safety limit ({self.safety.lim.f_lat:.1f} N)")
        bad = self.check_reachable(pr)
        if bad:
            raise ValueError(f"Sites outside the robot's safety limits: {[k + 1 for k in bad]}")
        if not resume:
            self.done = set()
        self._abort.clear()
        self._pause.clear()                          # 멈추기 전에 눌러 둔 Pause가 재개 직후에 걸리지 않게
        plan = [(c, k) for c in range(pr.repeats) for k in pr.sites]
        t_start = time.perf_counter()
        self._set_state(RUNNING)
        self.log.update_meta(params=asdict(pr))
        self.log.event("RUN_START", note=f"{len(pr.sites)} sites × {pr.repeats} cycles, "
                                         f"{len(plan) - len(self.done)} remaining, "
                                         f"F {pr.f_start:g}…{pr.f_end:g} step {pr.f_step:g} N, "
                                         f"shear to {pr.f_shear:g} N, return={pr.return_mode}")
        self._save_recipe(pr)
        self.safety.arm()
        status, msg = DONE, ""
        try:
            if any(ck not in self.done for ck in plan):
                self._start_clear(pr)
            for i, (c, k) in enumerate(plan):
                if (c, k) in self.done:
                    continue
                self._maybe_pause()
                if self._abort.is_set():
                    raise Aborted()
                self._set_progress(i=i, n=len(plan), cycle=c, site=k, f_target=None, depth_mm=None, dir="", fz_peak=None)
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
        self._travel_to(p, self._travel_h(pr), m.v_travel)
        log.phase("BIAS", site, c)
        self._wait(m.bias_settle_s)
        self._rezero()
        f = pr.f_start
        n_steps = 0
        while f <= pr.f_end + 1e-9:
            self._set_progress(f_target=f, depth_mm=None, dir="", fz_peak=None)
            if self._press_step(k, c, pr, f):                   # True = 자리 끝 (f_max · depth_max)
                break
            f += pr.f_step
            n_steps += 1
        log.phase("RETRACT", site, c)                           # E-STOP이면 여기 오지 않는다 (로봇은 이미 섰다)
        self._lift_here(self._travel_h(pr), m.v_near)           # 접선 중 f_max로 멈춘 자리여도 그 자리에서 곧장 위로
        log.event("SITE_DONE", site, c, note=f"{n_steps} force steps completed")

    def _press_step(self, k: int, c: int, pr: Params, f: float) -> bool:
        """목표 힘 f 한 단계. 자리를 끝내야 하면 True (f_max에 닿음, 또는 depth_max까지 눌러도 f에 못 닿음)."""
        m, log, p = self.motion, self.log, self.sites[k]
        site = k + 1
        dirs = [d for d in pr.dirs if d in DIRS]
        d_mm: Optional[float] = None                        # 이번 누름에서 f에 닿은 깊이 [mm]

        def lift():                                         # 지금 자리(접선 끝 q일 수도)에서 법선으로. 중심으로는 RETURN이
            log.phase("LIFT", site, c, f, d_mm)
            self._lift_here(pr.lift, m.v_near)

        def press() -> bool:
            """Fz ≥ f가 될 때까지 법선으로 누르고 그 깊이에서 멈춘다. depth_max까지 가도 못 닿으면 False."""
            nonlocal d_mm
            log.phase("PRESS", site, c, f)
            try:
                self._move(self._pose_at(p, -pr.depth_max), pr.v_press, pr.a_tan, f_max=f)
            except FMaxReached:                             # 감속 정지가 끝난 뒤의 깊이 = 유지 · 전단 깊이
                d_mm = -self._height(self.robot.tcp_pose()) * 1e3
                log.event("PRESSED", site, c, f, d_mm, fz_peak=self.sensor.fz_press())
                self._set_progress(depth_mm=d_mm)
                return True
            d_mm = pr.depth_max * 1e3
            log.event("DEPTH_LIMIT", site, c, f, d_mm, note=f"Fz {self.sensor.fz_press():.2f} N at depth max")
            return False

        def hold(dir_=""):
            peak = [0.0]
            log.phase("HOLD", site, c, f, d_mm, dir_)
            self._wait(pr.hold_s, peak)
            self._set_progress(fz_peak=peak[0])
            log.event("HOLD_END", site, c, f, d_mm, dir_, peak[0], fz_end=round(self.sensor.fz_press(), 3))
            return peak[0]

        log.phase("APPROACH", site, c, f)
        self._move(self._pose_at(p, pr.lift), m.v_near)
        try:
            if not press():
                lift()
                return True
            if hold() >= pr.f_max:
                log.event("F_MAX_REACHED", site, c, f, d_mm, note="at hold")
                lift()
                return True
            for j, dir_ in enumerate(dirs):
                self._set_progress(dir=dir_)
                depth = d_mm * 1e-3
                log.phase("TAN", site, c, f, d_mm, dir_)
                try:
                    self._move(self._pose_at(self._tan_point(p, dir_, pr), -depth), pr.v_tan, pr.a_tan,
                               f_max=pr.f_max, lat_stop=pr.f_shear)
                    log.event("SHEAR_LIMIT", site, c, f, d_mm, dir_, self.sensor.fz_press(),
                              f_lat=round(self.sensor.f_lat(), 3), shear_mm=round(pr.tan_max * 1e3, 3))
                except ShearReached:                        # 감속 정지가 끝난 뒤의 거리 = 실제 전단 거리
                    s_mm = self._shear_dist(p) * 1e3
                    log.event("SHEARED", site, c, f, d_mm, dir_, self.sensor.fz_press(),
                              f_lat=round(self.sensor.f_lat(), 3), shear_mm=round(s_mm, 3))
                    self._set_progress(shear_mm=s_mm)
                hold(dir_)
                last = j == len(dirs) - 1
                if pr.return_mode == "pressed":
                    log.phase("RETURN", site, c, f, d_mm, dir_)
                    self._move(self._pose_at(p, -depth), pr.v_tan, pr.a_tan, f_max=pr.f_max)
                    if last:
                        lift()
                else:
                    lift()
                    log.phase("RETURN", site, c, f, d_mm, dir_)
                    self._move(self._pose_at(p, pr.lift), m.v_near)
                    if not last and not press():            # 방향마다 다시 f까지 (재료가 풀려도 같은 힘에서 시작)
                        lift()
                        return True
            if not dirs:
                lift()
            return False
        except FMaxReached as e:
            log.event("F_MAX_REACHED", site, c, f, d_mm, self.progress.get("dir", ""), note=str(e))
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

    def align(self, mode: str = "vertical", v: float = ROT_V) -> dict:
        """TCP 위치는 그대로 두고 압자 기울기만 바꾼다 (요 유지). 닿아 있으면 거부.
        vertical: 툴 Z = 베이스 −Z (티칭 전 첫 설치용). plane: 압자 면 ∥ 센서 평면 (측정 때와 같은 기울기, 평면을 만든 뒤)."""
        if self.sensor.fz_press() > F_TOUCH:
            raise RuntimeError("Will not align while in contact: move up first")
        pose = self.robot.tcp_pose()
        if mode == "plane":
            if self.T is None:
                raise RuntimeError("No plane yet: record P1–P3 first")
            rv = frames.normal_rotvec(pose[3:], self.T)
        elif mode == "vertical":
            rv = frames.vertical_rotvec(pose[3:])
        else:
            raise ValueError(f"Unknown align mode: {mode}")
        target = [*pose[:3], *map(float, rv)]
        deg = math.degrees(rot_angle(pose, target))
        self.log.event("ALIGN", note=f"{mode} {deg:.3f}°")
        self._guarded_move(target, v)
        return {"mode": mode, "rotated_deg": deg}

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
