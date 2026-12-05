"""장치 프로세스: RFT 수신 · 안전 감시 · 실행 스레드 · 로거를 GUI와 다른 프로세스에서 돌린다 (CapChar 축소판).

왜: Qt가 창을 그리거나 파일 대화상자를 여는 동안 같은 프로세스의 Python 스레드가 수백 ms 멈춰
RFT 끊김 정지 · RTDE watchdog 정지가 났다. 장치를 별도 프로세스에 두면 GUI가 멈추거나 죽어도 안전 감시는 돈다.

통신
    cmd 파이프  GUI → 장치: ("cmd", 번호, 이름, kwargs)
                장치 → GUI: ("reply", 번호, ok, 값) · ("state", s, t) · ("progress", dict) · ("trip", 이유, t)
                            · ("warn", f, lim) · ("event", 행) · ("log", 글) · ("hello", 정보)
    tel 큐      장치 → GUI 30 Hz: [(t, fz, |f_lat|)] 200 Hz로 줄임, TCP 자세, 상태, E-STOP, 기록 상태, 제어기 상태
장치 쪽에서 파이프에 쓰는 스레드는 outbox 하나뿐이다. GUI 프로세스가 죽으면(파이프 EOF) 로봇을 세우고 닫는다.
"""

from __future__ import annotations

import collections
import math
import multiprocessing as mp
import pathlib
import queue
import threading
import time
import traceback
from dataclasses import asdict
from typing import Callable, Dict, Optional

QUICK = {"stop", "pause", "resume", "abort", "set_limits", "log_start", "log_stop", "log_status",
         "record_point", "build_plane", "plane_status", "ping", "close"}
QUIET_LOG = ("명령 전송", "바이어스")
BASE_LOG_EN = {
    "FT 센서 연결 해제": "RFT disconnected", "FT 센서 스트리밍 중지 중...": "RFT streaming stopping…",
    "FT 센서 스트리밍 중지 완료": "RFT streaming stopped", "FT 센서 스트리밍 시작": "RFT streaming started",
    "데이터 전송률 설정: ": "RFT output rate set: ", "센서가 연결되지 않았습니다.": "Sensor is not connected.",
    "이미 스트리밍 중입니다.": "Already streaming.", "체크섬 오류": "Checksum error", "종료 바이트 오류": "End-byte error",
    "응답 수신 오류: ": "Response error: ", "잘못된 응답 수신": "Unexpected response", "스트리밍 오류: ": "Streaming error: ",
    "데이터 읽기 실패": "Read failed", "데이터 읽기 오류: ": "Read error: ", "FT 센서 연결 성공: ": "RFT connected: ",
    "FT 센서 연결 실패: ": "RFT connection failed: ",
}


def build_rig(cfg: dict, hardware: bool, run_root, log=None):
    from core.rig import HardwareRig, MockRig
    auto = bool((cfg.get("logging") or {}).get("autostart", False))
    return (HardwareRig if hardware else MockRig)(run_root, cfg, log=log, log_autostart=auto)


def _job_run(e, params: dict, resume: bool = False):
    from core.experiment import Params
    return asdict(e.run(Params(**params), resume=resume))


JOBS: Dict[str, Callable] = {
    "jog": lambda e, delta, v, frame="base": e.jog(delta, v=v, frame=frame),
    "align": lambda e, mode="vertical", v=0.02: e.align(mode, v=v),
    "run": _job_run,
    "recover": lambda e, dist=0.002: e.recover_and_retract(dist=dist),
}


class _Server:
    def __init__(self, conn, telq, cfg, hardware, run_root):
        self.conn, self.telq = conn, telq
        self.out: "queue.SimpleQueue" = queue.SimpleQueue()
        self.ft = collections.deque(maxlen=4000)
        self._n = 0
        self.alive = True
        threading.Thread(target=self._outbox, name="rig-outbox", daemon=True).start()
        self.rig = r = build_rig(cfg, hardware, run_root, log=self._log)
        press = r.sensor.press_sign

        def on_ft(t, ft, ov):              # RFT 수신 스레드: deque에 넣기만 (200 Hz)
            self._n += 1
            if self._n % 5 == 0:
                self.ft.append((t, press * ft[2], math.hypot(ft[0], ft[1])))

        r.ft_listeners.append(on_ft)
        r.safety.add_listener(lambda info: self.out.put(("trip", info.reason, time.perf_counter())))
        r.safety.add_warn_listener(lambda f, lim: self.out.put(("warn", f, lim)))
        r.safety.add_listener(lambda info: setattr(r.safety, "warned", False))
        r.safety.always_on = bool(cfg.get("watch_idle", True))
        r.logger.event_listeners.append(lambda row: self.out.put(("event", list(row))))
        r.exp.on_state = lambda s: self.out.put(("state", s, time.perf_counter()))
        r.exp.on_progress = lambda d: self.out.put(("progress", d))
        r.start()
        self.out.put(("hello", {"mock": r.mock, "state": r.exp.state, "press_sign": press,
                                "limits": asdict(r.safety.lim), "motion": asdict(r.exp.motion),
                                "log": r.logger.status(), "nu": r.exp.nu, "nv": r.exp.nv}))
        threading.Thread(target=self._telemetry, name="rig-telemetry", daemon=True).start()

    def _log(self, msg: str):
        msg = str(msg)
        if msg.startswith(QUIET_LOG):
            return
        for ko, en in BASE_LOG_EN.items():
            if msg.startswith(ko):
                msg = en + msg[len(ko):]
                break
        print(msg, flush=True)
        self.out.put(("log", msg))

    def _outbox(self):
        while True:
            msg = self.out.get()
            if msg is None:
                return
            try:
                self.conn.send(msg)
            except (OSError, EOFError, BrokenPipeError):
                return

    def _telemetry(self, hz: float = 30.0):
        k, robot_st = 0, {}
        while self.alive:
            time.sleep(1.0 / hz)
            ft = [self.ft.popleft() for _ in range(len(self.ft))]
            r = self.rig
            try:
                pose = r.robot.tcp_pose()
            except Exception:
                pose = None
            if k % 6 == 0:
                try:
                    robot_st = r.robot.status()
                except Exception:
                    robot_st = {}
            k += 1
            msg = ("tel", time.perf_counter(), ft, pose, r.exp.state, r.safety.estop.is_set(), r.logger.status(),
                   {"rx_age": r.sensor.latest_age(), "robot": robot_st, "overload": r.sensor.last_overload})
            try:
                self.telq.put_nowait(msg)
            except queue.Full:
                pass

    def quick(self, name: str, kw: dict):
        r = self.rig
        if name == "stop":
            return r.safety.trip(kw.get("reason", "STOP pressed"), "user")
        if name == "pause":
            return r.exp.request_pause()
        if name == "resume":
            return r.exp.resume()
        if name == "abort":
            return r.exp.request_abort()
        if name == "set_limits":
            lim = r.safety.set_limits(**kw)
            r.logger.event("SET_LIMITS", **kw)
            r.logger.update_meta(safety=lim)
            return lim
        if name == "log_start":
            if r.logger.recording:
                return r.logger.status()
            root = kw.get("root") or None
            if root:
                pathlib.Path(root).mkdir(parents=True, exist_ok=True)
            r.logger.start_recording(root=root, name=kw.get("name"))
            return r.logger.status()
        if name == "log_stop":
            d = r.logger.stop_recording()
            return {"dir": str(d) if d else "", **r.logger.status()}
        if name == "log_status":
            return r.logger.status()
        if name == "record_point":
            return r.exp.record_point(int(kw["i"]))
        if name == "build_plane":
            return r.exp.build_plane()
        if name == "plane_status":
            return r.exp.plane_status()
        if name == "ping":
            return time.perf_counter()
        raise KeyError(name)

    def serve(self):
        try:
            while True:
                try:
                    msg = self.conn.recv()
                except (EOFError, OSError):
                    self._log("GUI connection lost: stopping the robot and shutting down")
                    self.rig.safety.trip("GUI process connection lost", "user")
                    return
                _, rid, name, kw = msg
                if name == "close":
                    self.out.put(("reply", rid, True, None))
                    return
                if name in QUICK:
                    try:
                        self.out.put(("reply", rid, True, self.quick(name, kw)))
                    except Exception as e:
                        self.out.put(("reply", rid, False, f"{type(e).__name__}: {e}"))
                    continue
                job = JOBS.get(name)
                if job is None:
                    self.out.put(("reply", rid, False, f"Unknown command: {name}"))
                    continue
                fut = self.rig.exp.submit(lambda e, job=job, kw=kw: job(e, **kw), prepare_robot=name != "recover")
                fut.add_done_callback(lambda f, rid=rid: self.out.put(
                    ("reply", rid, False, f"{type(f.exception()).__name__}: {f.exception()}") if f.exception()
                    else ("reply", rid, True, f.result())))
        finally:
            self.alive = False
            try:
                self.rig.close()
            finally:
                self.out.put(None)


def _raise_priority() -> str:
    """Windows: '높음' 우선순위. Linux: nice −10 (/etc/security/limits.d에서 허락해야 함, README). 실패하면 그대로."""
    import os
    import sys
    try:
        if sys.platform == "win32":
            import ctypes
            k32 = ctypes.windll.kernel32
            return "high" if k32.SetPriorityClass(k32.GetCurrentProcess(), 0x00000080) else "unchanged"
        os.setpriority(os.PRIO_PROCESS, 0, -10)      # 스레드가 물려받으므로 장치 스레드를 만들기 전에
        return "nice -10"
    except PermissionError:
        return "unchanged (nice -10 not permitted)"
    except Exception:
        return "unchanged"


def child_main(conn, telq, cfg, hardware, run_root):
    priority = _raise_priority() if cfg.get("device_priority", "high") == "high" else "unchanged"
    try:
        srv = _Server(conn, telq, cfg, hardware, run_root)
        srv.rig.logger.base_meta["device_process_priority"] = priority
    except Exception as e:
        traceback.print_exc()
        try:
            conn.send(("hello_error", f"{type(e).__name__}: {e}"))
        except Exception:
            pass
        return
    srv.serve()
    time.sleep(0.2)


# ── GUI 쪽 ──
class RigProxy:
    """GUI 프로세스에서 장치 프로세스를 다루는 객체. poll()을 30 Hz로 부르면 알림을 on_message(msg)로 넘기고
    응답이 오면 call()에 준 콜백을 부른다. 모든 콜백은 poll()을 부른 스레드에서 실행된다."""

    def __init__(self, cfg: dict, hardware: bool = False, run_root="runs"):
        ctx = mp.get_context("spawn")
        self.conn, child = ctx.Pipe(duplex=True)
        self.telq = ctx.Queue(maxsize=60)
        self.proc = ctx.Process(target=child_main, name="shearrig-rig",
                                args=(child, self.telq, cfg, hardware, str(pathlib.Path(run_root))))
        self._rid = 0
        self._cb: Dict[int, Callable] = {}
        self._replies: Dict[int, tuple] = {}
        self.on_message: Optional[Callable[[tuple], None]] = None
        self.info: dict = {}
        self.state = "IDLE"
        self.estop = False
        self.ft = collections.deque(maxlen=4000)     # (t, fz, |f_lat|) 200 Hz
        self.pose = None
        self.extra: dict = {}
        self.t_now = 0.0
        self.t_rx = 0.0
        self.log: dict = {}
        self._pending = []
        self._ev_t = 0.0

    def start(self, timeout: float = 60.0) -> "RigProxy":
        self.proc.start()
        t_end = time.perf_counter() + timeout
        while time.perf_counter() < t_end:
            if self.conn.poll(0.05):
                msg = self.conn.recv()
                if msg[0] == "hello":
                    self.info = msg[1]
                    self.state = self.info["state"]
                    self.log = self.info.get("log", {})
                    return self
                if msg[0] == "hello_error":
                    self.proc.join(5)
                    raise RuntimeError(msg[1])
                self._pending.append(msg)
            elif not self.proc.is_alive():
                raise RuntimeError("The device process exited right after starting (see the console output)")
        self.proc.kill()
        raise TimeoutError("The device process is not responding")

    @property
    def alive(self) -> bool:
        return self.proc.is_alive()

    def call(self, cmd: str, /, cb: Optional[Callable[[bool, object], None]] = None, **kw) -> int:
        self._rid += 1
        if cb:
            self._cb[self._rid] = cb
        self.conn.send(("cmd", self._rid, cmd, kw))
        return self._rid

    def call_sync(self, cmd: str, /, timeout: float = 5.0, **kw):
        rid = self.call(cmd, **kw)
        t_end = time.perf_counter() + timeout
        while rid not in self._replies:
            if time.perf_counter() > t_end:
                raise TimeoutError(f"No reply to '{cmd}'")
            self.poll(0.01)
        ok, val = self._replies.pop(rid)
        if not ok:
            raise RuntimeError(val)
        return val

    def stop(self, reason: str = "STOP pressed"):
        self.call("stop", reason=reason)

    def poll(self, wait: float = 0.0):
        msgs, self._pending = self._pending, []
        try:
            if self.conn.poll(wait):
                while self.conn.poll():
                    msgs.append(self.conn.recv())
        except (EOFError, OSError):
            msgs.append(("dead",))
        for m in msgs:
            self._handle(m)
        while True:
            try:
                tel = self.telq.get_nowait()
            except (queue.Empty, OSError, ValueError):
                break
            _, self.t_now, ft, self.pose, state, estop, self.log, self.extra = tel
            if self.t_now >= self._ev_t:
                self.state, self.estop = state, estop
            self.ft.extend(ft)
            self.t_rx = time.perf_counter()

    def _handle(self, m):
        kind = m[0]
        if kind == "reply":
            _, rid, ok, val = m
            cb = self._cb.pop(rid, None)
            if cb:
                cb(ok, val)
            else:
                self._replies[rid] = (ok, val)
            return
        if kind == "state":
            self.state = m[1]
            self._ev_t = max(self._ev_t, m[2])
        elif kind == "trip":
            self.estop = True
            self._ev_t = max(self._ev_t, m[2])
        if self.on_message:
            self.on_message(m)

    def close(self, timeout: float = 15.0):
        if self.proc.is_alive():
            try:
                self.call("close")
            except (OSError, EOFError):
                pass
            self.proc.join(timeout)
        if self.proc.is_alive():
            self.proc.kill()
            self.proc.join(2)
        try:
            self.telq.cancel_join_thread()
            self.telq.close()
        except Exception:
            pass
