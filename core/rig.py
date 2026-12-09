"""장치 배선: 실제 장비(HardwareRig)와 가짜 장치(MockRig)를 같은 모양으로 묶는다.
(CapChar core/hw_rig.py + sim/rig.py를 한 파일로)

둘 다 robot · sensor · safety · logger · exp · ft_listeners 를 가진다.
RFT 샘플마다: 안전 판단 → 로거 → listeners (GUI 텔레메트리).
"""

from __future__ import annotations

import math
import sys
import time
from dataclasses import asdict
from typing import Callable, List, Optional

from core.experiment import Experiment, MotionConfig
from core.logger import RunLogger
from core.safety import SafetyLimits, SafetyMonitor
from drivers.rft_sensor import RFTSensor
from drivers.ur_robot import URRobot


def serial_port(sec: dict) -> str:
    """Windows는 port (COM3), Linux는 port_linux (/dev/ttyUSB0)가 있으면 그것."""
    if sys.platform != "win32" and sec.get("port_linux"):
        return str(sec["port_linux"])
    return str(sec["port"])


class _Rig:
    def _wire(self, cfg: dict, press_sign: float, meta: dict, log, log_autostart: bool, sensor_kwargs: dict):
        lg = cfg.get("logging", {}) or {}
        sync = cfg.get("sync", {}) or {}
        self.logger = RunLogger(self.run_root, meta=meta, name=lg.get("name") or "session",
                                robot_latency_s=float(sync.get("robot_latency_s", 0.0)), autostart=log_autostart)
        self.ft_listeners: List[Callable] = []

        def on_sample(t, ft, ov):          # RFT 수신 스레드, 1 kHz
            self.safety.check(t, ft, ov)   # 안전 판단이 가장 먼저
            self.logger.ft(t, ft, ov)
            for fn in self.ft_listeners:
                fn(t, ft, ov)

        self.sensor = RFTSensor(press_sign=press_sign, on_sample=on_sample, log_callback=log, **sensor_kwargs)
        self.safety.add_listener(lambda info: self.logger.event("TRIP", note=f"{info.source}: {info.reason}"))
        sensor = cfg.get("sensor", {}) or {}
        self.exp = Experiment(self.robot, self.sensor, self.safety, self.logger, self.motion,
                              nu=int(sensor.get("nu", 3)), nv=int(sensor.get("nv", 2)))

    def start(self):
        self.logger.start()
        self.logger.attach_robot(self.robot)
        if not self.sensor.connect():
            raise RuntimeError(f"Could not open the RFT on {self.sensor.port}")
        with self.safety.zeroing():        # 바이어스 전 원래 값(툴 무게 · 예압)으로 정지시키지 않게
            self.sensor.start_streaming()
            if not self.sensor.wait_for_data(1.0):
                raise RuntimeError("No data from the RFT (check cable, power and port)")
            self.sensor.bias(True)
            time.sleep(0.1)
        self.safety.start_watchdog(lambda: self.sensor.last_rx)
        self.exp.start_worker()
        if self._watchdog_hz:
            self.robot.enable_watchdog(self._watchdog_hz)   # 실행 스레드가 이미 kick 중
        return self

    def close(self):
        self.exp.stop_worker()             # 작업 중이면 로봇부터 세운다
        self.safety.stop_watchdog()
        self.sensor.disconnect()
        self.logger.close()
        self.robot.disconnect()


class HardwareRig(_Rig):
    mock = False

    def __init__(self, run_root, cfg: dict, log=None, log_autostart: bool = False):
        ur, rft = cfg["ur"], cfg["rft"]
        self.run_root = run_root
        self.limits = SafetyLimits(**cfg.get("safety", {}))
        self.motion = MotionConfig(**cfg.get("motion", {}))
        self.robot = URRobot(ur["ip"], float(ur["freq"]), log=log)
        self.robot.setup(ur["tcp"], ur["payload_kg"], ur["cog"])
        self.safety = SafetyMonitor(self.limits, robot=self.robot, press_sign=rft["press_sign"], log=log)
        port = serial_port(rft)
        meta = {"mode": "hardware", "rft": {"port": port, "press_sign": rft["press_sign"], "rate_hz": rft.get("rate_hz")},
                "ur": {"ip": ur["ip"], "freq": ur["freq"], "tcp": ur["tcp"]},
                "safety": asdict(self.limits), "motion": asdict(self.motion)}
        self._wire(cfg, rft["press_sign"], meta, log, log_autostart,
                   dict(port=port, baud=int(rft.get("baud", 921600)), nominal_rate_hz=rft.get("rate_hz")))
        self._watchdog_hz = float(ur.get("watchdog_hz", 20))


class MockRig(_Rig):
    mock = True
    PRESS_SIGN = -1.0

    def __init__(self, run_root, cfg: dict, log=None, log_autostart: bool = False):
        from sim.mock_robot import MockURBackend
        from sim.mock_rft import MockRFTSerial
        from sim.surface import FlatSurface
        mock = cfg.get("mock", {}) or {}
        self.run_root = run_root
        self.surface = FlatSurface(point=(0.40, 0.0, 0.0), normal=(0.0, 0.0, 1.0),
                                   k_N_per_mm=float(mock.get("k_N_per_mm", 8.0)), mu=float(mock.get("mu", 0.3)),
                                   kt_N_per_mm=float(mock.get("kt_N_per_mm", 2.0)))
        start = (0.40, 0.0, 0.01, math.pi, 0.0, 0.0)
        self.backend = MockURBackend(start_pose=start, unlock_delay_s=float(mock.get("unlock_delay_s", 1.0)))
        self.arm = self.backend.arm
        self.rft = MockRFTSerial(arm=self.arm, surface=self.surface, press_sign=self.PRESS_SIGN, noise_N=0.01)
        self.robot = URRobot("SIM", 500.0, backend=self.backend, log=log)
        self.robot.setup([0, 0, 0.115, 0, 0, 0], 0.35, [0, 0, 0.045])
        self.limits = SafetyLimits(**cfg.get("safety", {}))
        self.motion = MotionConfig(**cfg.get("motion", {}))
        self.safety = SafetyMonitor(self.limits, robot=self.robot, press_sign=self.PRESS_SIGN, log=log)
        meta = {"mode": "mock", "rft": {"port": "SIM", "press_sign": self.PRESS_SIGN, "rate_hz": self.rft.rate_hz},
                "ur": {"freq": 500.0}, "safety": asdict(self.limits), "motion": asdict(self.motion),
                "mock": {"surface_point": list(self.surface.point), "k_N_per_mm": self.surface.k_N_per_mm, "mu": self.surface.mu}}
        self._wire(cfg, self.PRESS_SIGN, meta, log, log_autostart,
                   dict(port="SIM", settle_s=0, nominal_rate_hz=self.rft.rate_hz, serial_factory=self.rft.factory()))
        self._watchdog_hz = 20.0

    def close(self):
        super().close()
        self.backend.close()
