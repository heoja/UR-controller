#!/usr/bin/env bash
# 가짜 장치로 ShearRig 실행 (Ubuntu). 실제 장비: ./run_gui.sh --hardware
cd "$(dirname "$0")" || exit 1
.venv/bin/python main.py "$@"
