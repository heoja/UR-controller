"""GUI + 장치 프로세스로 전체 흐름: 조그 → P1·P2·P3(자리 1·3·4 중심) 기록 → 평면 → 기록 켬 → 실행 → DONE → STOP/복구 시험.
    .venv/Scripts/python -m tests.test_gui_flow            (약 2분, 끝나면 gui_flow.png 저장)
"""

from __future__ import annotations

import math
import pathlib
import sys
import time

import yaml

ROOT = pathlib.Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))


def main() -> int:
    from PySide6.QtWidgets import QApplication

    from core.rig_process import RigProxy
    from gui import theme
    from gui.main_window import MainWindow

    cfg = yaml.safe_load((ROOT / "config.yaml").read_text(encoding="utf-8"))
    app = QApplication(sys.argv)
    theme.apply(app)
    rig = RigProxy(cfg, hardware=False, run_root=ROOT / "runs_test")
    rig.start()
    win = MainWindow(rig, cfg, mock=True)
    win.resize(1600, 920)
    win.show()

    def pump(s: float):
        t_end = time.perf_counter() + s
        while time.perf_counter() < t_end:
            app.processEvents()
            time.sleep(0.01)

    def wait_state(states, timeout: float):
        t_end = time.perf_counter() + timeout
        while time.perf_counter() < t_end:
            app.processEvents()
            if rig.state in states:
                return True
            time.sleep(0.02)
        return False

    def move_abs(x, y, z, v=0.02):
        cur = rig.pose
        rig.call_sync("jog", timeout=30, delta=[x - cur[0], y - cur[1], z - cur[2]], v=v, frame="base")

    ok = True
    try:
        pump(0.5)
        # 1) 압자를 자리 1 · 3 · 4 중심에 닿게 놓고 기록 (가짜 표면 z = 0, 영역 25 × 18 mm, 모서리 (0.40, 0))
        for i, (x, y) in enumerate([(0.40 + 0.025 / 6, 0.0045), (0.40 + 0.025 * 5 / 6, 0.0045), (0.40 + 0.025 / 6, 0.0135)]):
            move_abs(x, y, 0.005)
            move_abs(x, y, 0.0, v=0.005)
            win.record_point(i)
            pump(0.6)
            move_abs(x, y, 0.005)
        pump(0.5)
        assert win.plane_T is not None, "plane not built"
        print("plane:", win.lbl_plane.text())
        # 2) 파라미터를 짧게, 자리 1·6만
        for k, val in dict(f_start=1.0, f_step=3.0, f_end=4.0, f_max=6.0, depth_max=0.8, f_shear=0.8, tan_max=2.0,
                           v_press=2.0, v_tan=2.0, a_tan=20.0, lift=1.0, hold_s=0.2).items():
            win.par[k].setValue(val)
        for k in (1, 2, 3, 4):
            win.sites.enabled[k] = False
        win.start_logging()
        pump(0.5)
        assert win.logging_on(), "logging did not start"
        p = win.params()
        win._plan_len = len(p["sites"]) * p["repeats"]
        win.submit("run", params=p, resume=False)
        assert wait_state({"RUNNING"}, 10), "did not start running"
        # 3) 도중에 STOP → E-STOP → Recover → Resume → DONE
        pump(8.0)
        win.stop_now()
        assert wait_state({"ESTOP"}, 10), f"no ESTOP after STOP (state {rig.state})"
        pump(1.0)
        print("after STOP:", rig.state, "estop", rig.estop, "done", rig.extra.get("robot"))
        win.submit("recover")
        t_end = time.perf_counter() + 20
        while time.perf_counter() < t_end and rig.estop:
            app.processEvents()
            time.sleep(0.05)
        assert not rig.estop, "recover failed"
        pump(0.5)
        assert win.btn_resume.isEnabled(), "Resume not enabled after recover"
        win.submit("run", params=p, resume=True)
        assert wait_state({"RUNNING"}, 10), "resume did not start"
        assert wait_state({"DONE", "ERROR", "ABORTED", "ESTOP"}, 180), "run did not finish"
        pump(0.5)
        print("final state:", rig.state, win.statusBar().currentMessage())
        assert rig.state == "DONE", rig.state
        # 4) 기록 폴더의 recipe.yaml을 불러오면 같은 설정으로 돌아오는지 (칸에 안 맞는 값이면 아무것도 바꾸지 않는지)
        from core import recipe
        r = recipe.load((pathlib.Path(rig.log["dir"]) / "recipe.yaml").read_text(encoding="utf-8"))
        assert "plane" not in r, "recipe must not hold jogged coordinates"
        before = win.params()
        win.par["f_shear"].setValue(5.0)
        win.cb_dir["+u"].setChecked(False)
        win.rb_pressed.setChecked(True)
        win.sites.enabled = [True] * len(win.sites.enabled)
        win._apply_recipe(r)
        assert win.params() == before, (win.params(), before)
        bad = {**r, "params": {**r["params"], "v_tan": 0.123}}          # 칸은 소수 둘째 자리까지
        try:
            win._apply_recipe(bad)
            raise AssertionError("accepted a value the field would round")
        except ValueError:
            pass
        assert win.params() == before
        print("recipe round trip OK")
        win.toggle_logging()
        pump(1.0)
        print("log:", win.lbl_log_stats.text())
        win.grab().save(str(ROOT / "gui_flow.png"))
    except Exception as e:
        ok = False
        print("FAILED:", repr(e))
        win.grab().save(str(ROOT / "gui_flow_failed.png"))
    finally:
        win.timer.stop()
        rig.close()
    print("OK" if ok else "FAIL")
    return 0 if ok else 1


if __name__ == "__main__":
    raise SystemExit(main())
