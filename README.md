# ShearRig — UR5e 누름·접선 이동 반복 시험

UR5e 끝의 압자로 센서 표면을 깊이 단계별로 누르고, 누른 채 네 방향(+u −u +v −v)으로 옮기는 시험을 반복하는 제어 프로그램.
RFT 로드셀은 종료 판정(Fz ≥ f_max)과 안전 정지에만 쓰고, 로봇은 위치(깊이) 제어만 한다. 설계는 `../계획2.md`.

## 구조

```
main.py             시작점 (--hardware, --config, --screenshot)
config.yaml         UR IP·TCP, RFT 포트, 안전 한계, 이동 속도, 파라미터 기본값
gui/main_window.py  창 하나 (Jog · Align · 3점 평면 · 자리 · 파라미터 · 그래프 · Run · 이벤트)
gui/site_view.py    2×3 자리 그림
core/rig_process.py 장치 프로세스(RFT 수신 · 안전 · 실행 스레드 · 로거)와 GUI 쪽 RigProxy. GUI가 멈춰도 안전 정지는 돈다
core/experiment.py  시험 시퀀스 · 조그 · 정렬 · 복구
core/frames.py      3점 → 평면 · 자리 중심
core/safety.py      힘·횡력·토크·상승률·끊김 감시 → 보호정지
core/logger.py      ft.csv · robot.csv · events.csv · meta.json
core/rig.py         실제 장비(HardwareRig) / 가짜 장치(MockRig) 배선
drivers/            ur_rtde 래퍼, RFT 수신 (CapChar 그대로)
sim/                가짜 UR · 가짜 RFT · 가짜 표면 (하드웨어 없이 시험)
tests/run_mock.py        GUI 없이 전체 시퀀스
tests/test_gui_flow.py   GUI로 티칭 → 실행 → STOP → Recover → Resume → DONE
```

## 사용 순서

1. **Align → Vertical to robot base**: 압자를 연직 아래로. (평면을 만들기 전에)
2. **Jog**(또는 티치펜던트)로 센싱 영역 모서리 세 곳에 압자를 닿게 놓고 **Record P1 / P2 / P3**.
   P1 = 기준 모서리, P2 = 긴 변 끝, P3 = 짧은 변 끝. 세 점이 다 들어오면 평면을 만들고 측정한 변 길이·직각·기울기를 보여 준다.
3. **Sites**: 시험할 자리를 클릭으로 켜고 끈다 (순서 1→6 고정).
4. **Parameters**: f_max, 깊이 시작·간격·상한, 접선 거리·속도, 누름 속도, 유지 시간, 반복, 방향, 복귀 모드. 값은 기억된다.
5. **Start logging** → **▶ Start**. 기록이 꺼져 있으면 묻는다.
6. **STOP**(Space) → 원인 확인 → **Recover**(보호정지 해제 + 2 mm 후퇴) → **Resume**(끝나지 않은 자리부터).

## Windows (개발)

```
python -m venv .venv
.venv\Scripts\python -m pip install -r requirements.txt
run_gui.bat                 # 가짜 장치
```

## Ubuntu 22.04 (실험 PC)

```bash
sudo apt update
sudo apt install -y python3-venv python3-pip libxcb-cursor0 fonts-noto-cjk
python3 -m venv .venv
.venv/bin/python -m pip install --upgrade pip
.venv/bin/python -m pip install -r requirements.txt
# 직렬 포트 권한 + 장치 프로세스 우선순위 (로그아웃 후 다시 로그인)
sudo usermod -aG dialout $USER
echo "$USER - nice -10" | sudo tee /etc/security/limits.d/shearrig.conf
```

- `.venv`는 Windows 것을 복사하면 안 된다. Ubuntu에서 새로 만든다.
- RFT 포트: `ls -l /dev/serial/by-id/` 이름을 `config.yaml`의 `rft.port_linux`에 넣는다. 꽂자마자 `/dev/ttyUSB0`가 사라지면 `sudo apt remove brltty`.
- FTDI latency timer를 1 ms로: `echo 'ACTION=="add", SUBSYSTEM=="usb-serial", DRIVER=="ftdi_sio", ATTR{latency_timer}="1"' | sudo tee /etc/udev/rules.d/99-ftdi-latency.rules` 후 USB 다시 꽂기.
- UR 네트워크: 유선 랜에 같은 대역 고정 IP (예 192.168.10.100/24), `ping 192.168.10.2`. 펜던트는 Remote Control 모드.
- 실행: `./run_gui.sh` (가짜 장치), `./run_gui.sh --hardware` (실제 장비).

## 실제 장비 첫 시험 (단계별)

로봇은 **Remote Control 모드**, 하드웨어 비상정지 버튼은 손 닿는 곳에. 각 단계가 끝나야 다음으로.

| 단계 | 할 일 | 통과 기준 |
|---|---|---|
| 0 | `config.yaml`: `ur.ip`, `ur.tcp`(펜던트 TCP와 같게, 압자 끝), `ur.payload_kg`·`cog`, `rft.port_linux`, `rft.press_sign` | — |
| 1 | `.venv/bin/python -m tools.check_hw` (로봇을 움직이지 않음) | RFT 수신률 ≈ 200 Hz, 묶음 간격 < 8 ms, bad frames 0, 과부하 0, 손으로 눌렀을 때 press_sign 일치. UR ping·RTDE 수신·모드 RUNNING |
| 2 | `.venv/bin/python -m tools.check_hw --no-rft --control` | 제어 스크립트가 올라가고 TCP가 읽힘 (펜던트에 Remote Control 요구가 뜨면 허용) |
| 3 | `./run_gui.sh --hardware` → 머리 막대 Robot·RFT 칩이 초록. **Jog** 1 mm씩 ±Z (공중에서) | 로봇이 1 mm 움직이고 TCP 자세가 따라 바뀜. 이벤트 창에 TRIP 없음 |
| 4 | **Align → Vertical to robot base** (공중에서) | Tilt from vertical 0.0x° |
| 5 | 세 모서리 티칭: Jog로 센서 위 2–3 mm까지, 0.1 mm step으로 내려 Fz가 0.3–1 N 뜰 때 **Record P1/P2/P3** | 평면 카드에 long/short가 센서 치수와 ±1 mm, corner 90±3°, ✓ |
| 6 | 첫 실행: 자리 1만, `f_max` 3 N, `depth_start` 0.1, `depth_step` 0.1, `depth_max` 0.3 mm, `tan_dist` 1 mm, `hold` 1 s, 방향 +u만 | Fz 그래프가 깊이에 따라 계단으로 오르고 F_MAX 또는 depth_max에서 끝남. 횡력 크기를 기록해 둠 |
| 7 | `v_tan`을 0.05 · 0.1 · 0.2 · 0.5 mm/s로 바꿔 접선 이동을 눈과 Fz 그래프로 비교 | 떨림 없는 가장 느린 값 선택 |
| 8 | `safety.f_lat`을 6단계에서 본 횡력의 약 2배로, `f_max` 20 N·네 방향·6자리로 본 시험 | — |

STOP 뒤에는 **Recover**(보호정지 해제 + 2 mm 후퇴) → **Resume**. 펜던트에서 보호정지를 직접 풀었으면 Recover는 후퇴만 한다.

## 실제 장비 첫 시험 전 확인

- `config.yaml`: `ur.ip`, `ur.tcp`(펜던트 TCP와 같게), `ur.payload_kg`, `rft.port_linux`, `rft.press_sign`(압자를 손으로 눌렀을 때 Fz 부호).
- 첫 실행은 `f_max` 3 N, `depth_max` 0.5 mm, 자리 하나로.
- `v_tan`을 0.05 · 0.1 · 0.2 · 0.5 mm/s로 바꿔 보며 떨림 없는 가장 느린 값을 고른다.
- 접선 이동 중 횡력 크기를 보고 `safety.f_lat`을 정한다 (기본 15 N).

## 기록 파일

`<저장 폴더>/<날짜_시각>_<이름>/`
- `ft.csv`: t, fx…tz, overload, site, phase (1 kHz)
- `robot.csv`: t, t_ctrl, t_sync, x…rz, vx vy vz, q0…q5, su sv sh (제어기 샘플마다. su·sv·sh는 평면 좌표 mm)
- `events.csv`: t, event, site, cycle, depth_mm, dir, fz_peak, note
- `meta.json`: 평면 3점·T·자리 중심, 파라미터, 안전 한계, 장비 설정
- `ati.csv`: 2차 (ATI nano17), 지금은 머리만

시각 `t`는 모두 같은 PC 시계(`time.perf_counter`)다. 힘과 자세를 맞출 때는 `ft.csv`의 `t`와 `robot.csv`의 `t_sync`를 쓴다.
