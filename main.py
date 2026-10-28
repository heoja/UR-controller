"""ShearRig 시작점: 설정 읽기 → 장치 프로세스 시작 → GUI.

    python main.py                 # 가짜 장치 (하드웨어 없이 전체 흐름)
    python main.py --hardware      # config.yaml의 UR·RFT로 연결
    python main.py --screenshot out.png   # 창을 그려 PNG로 저장하고 종료

장치(RFT 수신 · 안전 감시 · 실행 스레드 · 로거)는 별도 프로세스에서 돈다 (core/rig_process.py).
"""

from __future__ import annotations

import argparse
import pathlib
import sys

ROOT = pathlib.Path(__file__).resolve().parent


def main(argv=None) -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("--hardware", action="store_true", help="실제 UR·RFT에 연결")
    ap.add_argument("--config", default=str(ROOT / "config.yaml"))
    ap.add_argument("--screenshot", default="")
    args = ap.parse_args(argv)

    import yaml
    from PySide6.QtCore import QTimer
    from PySide6.QtWidgets import QApplication, QMessageBox

    from core.rig_process import RigProxy
    from gui import theme
    from gui.main_window import MainWindow

    cfg = yaml.safe_load(pathlib.Path(args.config).read_text(encoding="utf-8"))
    app = QApplication(sys.argv)
    theme.apply(app)
    log_root = pathlib.Path((cfg.get("logging") or {}).get("root") or "runs")
    if not log_root.is_absolute():
        log_root = ROOT / log_root
    rig = RigProxy(cfg, hardware=args.hardware, run_root=log_root)
    try:
        rig.start()
    except Exception as e:
        QMessageBox.critical(None, "Could not start devices", f"{type(e).__name__}: {e}")
        rig.close()
        return 1
    win = MainWindow(rig, cfg, mock=not args.hardware)
    scr = app.primaryScreen().availableGeometry()
    if scr.width() >= 1700 and scr.height() >= 950:
        win.resize(1600, 920)
        win.show()
    else:
        win.showMaximized()
    if args.screenshot:
        QTimer.singleShot(1500, lambda: (win.grab().save(args.screenshot), app.quit()))
    try:
        return app.exec()
    finally:
        rig.close()


if __name__ == "__main__":
    raise SystemExit(main())
