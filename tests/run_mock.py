"""가짜 장치로 티칭 → 시험 전체를 돌린다 (GUI 없이). python -m tests.run_mock"""
import math, pathlib, sys, time, yaml
sys.path.insert(0, str(pathlib.Path(__file__).resolve().parents[1]))
from core.experiment import Params
from core.rig import MockRig

cfg = yaml.safe_load(open("config.yaml", encoding="utf-8"))
rig = MockRig("runs_test", cfg, log=print)
rig.start()
e = rig.exp
try:
    rig.logger.start_recording(name="mock")
    # 사람이 압자를 자리 1 · 3 · 4 중심에 닿게 놓는 흉내: 표면 z=0, 영역 25 × 18 mm, 모서리 (0.40, 0)
    z = 0.0
    for i, (x, y) in enumerate([(0.40 + 0.025 / 6, 0.0045), (0.40 + 0.025 * 5 / 6, 0.0045), (0.40 + 0.025 / 6, 0.0135)]):
        e.submit(lambda e, p=[x, y, z + 0.005, math.pi, 0, 0]: e._guarded_move(p, 0.02)).result()
        e.submit(lambda e, p=[x, y, z, math.pi, 0, 0]: e._guarded_move(p, 0.005)).result()
        print("P%d" % (i + 1), e.record_point(i), "fz", round(rig.sensor.fz_press(), 3))
        e.submit(lambda e, p=[x, y, z + 0.005, math.pi, 0, 0]: e._guarded_move(p, 0.02)).result()
    print("plane", e.build_plane())
    pr = Params(f_start=1.0, f_step=2.0, f_end=5.0, f_max=7.0, depth_max=1.0e-3, f_shear=0.8, tan_max=2e-3,
                v_press=2e-3, v_tan=2e-3, a_tan=0.02, lift=1e-3, hold_s=0.2, sites=(0, 5), return_mode=sys.argv[1] if len(sys.argv) > 1 else "lift")
    e.on_progress = lambda d: print("  progress", d)
    t0 = time.perf_counter()
    res = e.submit(lambda e: e.run(pr)).result()
    print("result", res, "in %.1f s" % (time.perf_counter() - t0))
    d = rig.logger.stop_recording()
    print("dir", d)
finally:
    rig.close()
