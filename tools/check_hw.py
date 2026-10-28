"""실제 장비 사전 점검 (로봇을 움직이지 않는다). 우분투 실험 PC에서 GUI를 켜기 전에 한 번.

    .venv/bin/python -m tools.check_hw                 # RFT + UR(수신만)
    .venv/bin/python -m tools.check_hw --no-robot      # RFT만
    .venv/bin/python -m tools.check_hw --control       # UR 제어 인터페이스 연결까지 (Remote Control 모드 필요, 이동 없음)

확인하는 것
  RFT : 포트가 열리는지, 수신률 [Hz], 체크섬 오류, 묶음 간격(USB latency), 잡음, 과부하 바이트,
        손으로 눌렀을 때 Fz 부호 → config.yaml의 rft.press_sign 제안
  UR  : ping, RTDE 수신(자세 · 로봇 모드 · 안전 모드 · 보호정지), --control이면 제어 스크립트 업로드와 TCP 읽기
"""

from __future__ import annotations

import argparse
import pathlib
import statistics
import subprocess
import sys
import time

import yaml

ROOT = pathlib.Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))


def check_rft(cfg: dict, seconds: float) -> None:
    from core.rig import serial_port
    from drivers.rft_sensor import RFTSensor

    rft = cfg["rft"]
    port = serial_port(rft)
    print(f"\n[RFT] port {port} @ {rft.get('baud', 921600)} baud")
    samples = []
    s = RFTSensor(port, int(rft.get("baud", 921600)), press_sign=float(rft["press_sign"]),
                  on_sample=lambda t, ft, ov: samples.append((t, list(ft), ov)), nominal_rate_hz=rft.get("rate_hz"),
                  log_callback=lambda m: print("   ", m))
    if not s.connect():
        print("  FAIL: cannot open the port. Check: ls -l /dev/serial/by-id/ , groups (dialout), brltty")
        return
    try:
        s.start_streaming()
        if not s.wait_for_data(2.0):
            print("  FAIL: no data. Check cable, power, baud rate")
            return
        s.bias(True)
        time.sleep(0.3)
        samples.clear()
        print(f"  streaming {seconds:.0f} s, do not touch the sensor …")
        time.sleep(seconds)
        n = len(samples)
        rate = n / seconds
        t = [x[0] for x in samples]
        gaps = [b - a for a, b in zip(t, t[1:])]
        fz = [x[1][2] for x in samples]
        lat = [(x[1][0] ** 2 + x[1][1] ** 2) ** 0.5 for x in samples]
        st = s.stats
        print(f"  rate {rate:.0f} Hz (config rate_hz {rft.get('rate_hz')})  samples {n}")
        print(f"  gaps: median {statistics.median(gaps) * 1e3:.2f} ms, max {max(gaps) * 1e3:.1f} ms"
              f"  (> 8 ms → set FTDI latency_timer to 1, see README)")
        print(f"  bad frames {st.bad_frames}, dropped bytes {st.dropped_bytes}, other responses {st.other_responses}, "
              f"max chunk gap {st.max_chunk_gap_s * 1e3:.1f} ms")
        print(f"  overload byte {s.last_overload:#04x} (should be 0; otherwise fix safety.overload_mask)")
        print(f"  noise: Fz σ {statistics.pstdev(fz):.3f} N, |F lat| mean {statistics.mean(lat):.3f} N")
        if abs(statistics.mean(fz)) > 0.3:
            print(f"  WARN: Fz mean {statistics.mean(fz):.2f} N after bias — sensor still settling or touching something")
        input("  Now press the indenter DOWN by hand (a few N) and hold; press Enter …")
        samples.clear()
        time.sleep(1.0)
        fz_press = statistics.mean(x[1][2] for x in samples) if samples else 0.0
        sign = -1 if fz_press < 0 else 1
        print(f"  Fz while pressing: {fz_press:+.2f} N → press_sign should be {sign} "
              f"({'matches' if sign == int(rft['press_sign']) else 'DIFFERS FROM'} config.yaml rft.press_sign = {rft['press_sign']})")
    finally:
        s.disconnect()


def check_robot(cfg: dict, control: bool) -> None:
    ur = cfg["ur"]
    ip = ur["ip"]
    print(f"\n[UR] {ip}")
    ping = ["ping", "-n" if sys.platform == "win32" else "-c", "1", "-w" if sys.platform == "win32" else "-W", "1", ip]
    ok = subprocess.run(ping, capture_output=True).returncode == 0
    print(f"  ping: {'ok' if ok else 'FAIL (check cable, fixed IP on the same subnet, robot powered)'}")
    if not ok:
        return
    try:
        import rtde_receive
    except ImportError:
        print("  FAIL: ur_rtde is not installed (pip install ur_rtde)")
        return
    rr = rtde_receive.RTDEReceiveInterface(ip, float(ur["freq"]))
    try:
        p = rr.getActualTCPPose()
        print("  TCP pose [mm, rad]:", [round(x * 1e3, 1) for x in p[:3]], [round(x, 4) for x in p[3:]])
        print(f"  robot mode {rr.getRobotMode()} (7 = RUNNING), safety mode {rr.getSafetyMode()} (1 = NORMAL), "
              f"protective stop {rr.isProtectiveStopped()}, e-stop {rr.isEmergencyStopped()}")
        print(f"  joints [deg]: {[round(q * 57.2958, 1) for q in rr.getActualQ()]}")
        ts = [rr.getTimestamp()]
        time.sleep(0.5)
        ts.append(rr.getTimestamp())
        print(f"  controller time advancing: {ts[1] - ts[0]:.3f} s in 0.5 s")
    finally:
        rr.disconnect()
    if not control:
        print("  (run with --control to also test the control interface; needs Remote Control mode on the pendant)")
        return
    import rtde_control
    print("  connecting control interface (uploads the control script, no motion) …")
    rc = rtde_control.RTDEControlInterface(ip, float(ur["freq"]))
    try:
        print(f"  program running: {rc.isProgramRunning()}")
        tcp = rc.getTCPOffset()
        print(f"  TCP on robot [mm]: {[round(x * 1e3, 1) for x in tcp[:3]]}  config ur.tcp: "
              f"{[round(x * 1e3, 1) for x in ur['tcp'][:3]]}")
        if any(abs(a - b) > 1e-3 for a, b in zip(tcp[:3], ur["tcp"][:3])):
            print("  NOTE: config.yaml ur.tcp differs from the pendant TCP. The program sets its own TCP at start;"
                  " make sure config.yaml matches the real indenter tip.")
    finally:
        rc.stopScript()
        rc.disconnect()


def main(argv=None) -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("--config", default=str(ROOT / "config.yaml"))
    ap.add_argument("--no-rft", action="store_true")
    ap.add_argument("--no-robot", action="store_true")
    ap.add_argument("--control", action="store_true", help="UR 제어 인터페이스까지 연결 (이동 없음)")
    ap.add_argument("--seconds", type=float, default=5.0)
    a = ap.parse_args(argv)
    cfg = yaml.safe_load(pathlib.Path(a.config).read_text(encoding="utf-8"))
    print(f"config: {a.config}  platform: {sys.platform}  python: {sys.version.split()[0]}")
    if not a.no_rft:
        check_rft(cfg, a.seconds)
    if not a.no_robot:
        check_robot(cfg, a.control)
    print("\ndone")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
