"""HardwareRig 코드 경로를 가짜 백엔드로 실행한다 (ur_rtde · 직렬 포트 없이).

실제 장비 배선(core/rig.py HardwareRig, drivers/ur_robot.py의 실제 경로)은 MockRig와 달라서 한 번도 돌지 않았다.
ur_rtde 로더와 직렬 포트 생성자만 가짜로 바꿔 나머지 코드를 그대로 돌린다.
    .venv/Scripts/python -m tests.test_hw_path
"""

from __future__ import annotations

import functools
import math
import pathlib
import sys

import yaml

ROOT = pathlib.Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))


def main() -> int:
    import core.rig as rig_mod
    import drivers.ur_robot as ur_mod
    from sim.mock_robot import MockURBackend
    from sim.mock_rft import MockRFTSerial
    from sim.surface import FlatSurface

    cfg = yaml.safe_load((ROOT / "config.yaml").read_text(encoding="utf-8"))
    backend = MockURBackend(start_pose=(0.40, 0.0, 0.01, math.pi, 0.0, 0.0), unlock_delay_s=0.5)
    surface = FlatSurface(point=(0.40, 0.0, 0.0))
    mock_rft = MockRFTSerial(arm=backend.arm, surface=surface, press_sign=cfg["rft"]["press_sign"], rate_hz=200.0)
    ur_mod.load_ur_rtde = lambda: backend                                   # 실제 ur_rtde 대신
    rig_mod.RFTSensor = functools.partial(rig_mod.RFTSensor, serial_factory=mock_rft.factory(), settle_s=0)

    log = []
    rig = rig_mod.HardwareRig(ROOT / "runs_test", cfg, log=log.append)
    print("port chosen:", rig.sensor.port, "| press_sign", rig.sensor.press_sign, "| tcp", rig.robot.tcp_offset)
    rig.start()
    e = rig.exp
    try:
        assert rig.sensor.is_streaming and rig.sensor.latest_age() < 0.1, "RFT not streaming"
        assert backend.arm.watchdog_hz == cfg["ur"]["watchdog_hz"], "watchdog not enabled"
        assert list(backend.arm.tcp_offset) == [float(x) for x in cfg["ur"]["tcp"]], "TCP not applied"
        e.submit(lambda e: e.jog([0, 0, -0.001], v=0.005)).result(10)
        assert abs(rig.robot.tcp_pose()[2] - 0.009) < 3e-4, "jog did not move"
        e.submit(lambda e: e.align("vertical")).result(10)
        rig.safety.trip("test trip", "user")
        try:
            e.submit(lambda e: e.jog([0, 0, 0.001], v=0.005)).result(10)
            raise AssertionError("jog should be refused during E-STOP")
        except Exception as ex:
            print("jog during E-STOP refused:", type(ex).__name__)
        e.submit(lambda e: e.recover_and_retract()).result(30)
        assert not rig.safety.estop.is_set(), "E-STOP still set after recover"
        print("recovered; pose z = %.4f" % rig.robot.tcp_pose()[2])
        print("OK")
        return 0
    finally:
        rig.close()
        print("log lines:", len(log))


if __name__ == "__main__":
    raise SystemExit(main())
