# ShearRig — UR5e 누름·전단 반복 시험 (repeatable shear indentation)

UR5e 끝의 압자로 촉각 센서 표면을 **목표 힘까지 누르고, 누른 채 네 방향(+u −u +v −v)으로 목표 횡력까지 미는** 동작을
같은 조건으로 여러 번 반복하는 제어 프로그램입니다. 시험 조건은 힘으로만 정한 레시피 파일 하나로 저장·재실행합니다. 센서 특성 평가(재료별 힘–깊이, 전단 응답, 반복성)에 씁니다.

- 로봇: UR5e (`ur_rtde`로 제어)
- 힘 측정: Robotous RFT 로드셀 (USB 직렬)
- 실험 PC: Ubuntu 22.04. Windows에서는 가짜 장치로 개발·연습만 합니다.
- 상태: 가짜 장치로 전체 흐름 검증 완료. **실제 장비에서는 아직 시험 전**입니다 ([실제 장비 첫 시험](#실제-장비-첫-시험) 참고).

---

## 1. 시험 방식

### 왜 힘 기준인가

재료(실리콘 경도, 두께 등)가 바뀌면 같은 깊이를 눌러도 힘이 몇 배씩 달라집니다. 그래서 반복 기준을 **힘**으로 둡니다.
단계마다 정한 목표 힘에 닿을 때까지 누르고, 그때의 깊이를 결과로 기록합니다.
같은 목표 힘에서 재료마다 깊이가 얼마인지가 그대로 재료 특성이 됩니다.

### 제어 방식 (중요)

- **누름은 힘 기준**: 법선 방향으로 천천히 내려가다 RFT의 Fz가 목표 힘에 닿으면 멈춥니다.
- **전단도 힘 기준**: 그 깊이에서 평면과 나란히 밀다가 횡력 크기 √(Fx²+Fy²)가 `f_shear`에 닿으면 멈춥니다.
  거리는 결과로 기록되고(`SHEARED`), `tan_max`는 못 닿았을 때의 최대 거리일 뿐입니다(`SHEAR_LIMIT`).
- **그 사이는 위치 유지**: 유지·전단·복귀는 누름에서 멈춘 그 깊이를 지키며 움직입니다.
  닫힌 루프 힘 제어(전단 중 Fz를 목표값으로 보정)는 하지 않습니다.
  그래서 전단 중 Fz는 재료에 따라 변하고, 그 변화도 그대로 기록됩니다.
  - 이유: UR 내장 forceMode는 손목 F/T 센서를 써서 20 N 이하 시험에는 너무 거칩니다.
    RFT로 직접 루프를 닫으면 재료마다 게인 조정이 필요하고 진동 위험이 있습니다.
- 모든 이동은 센서 평면 기준입니다. 누름·들어 올림은 평면 **법선**으로, 전단·자리 사이 이동은 평면과 **나란히**만 움직입니다.
  비스듬한 이동은 없습니다. 측정 중 압자 면은 센서 평면과 평행합니다.

### 시퀀스

```
3점 티칭(P1·P2·P3 = 자리 1·3·4 중심) → 평면과 2×3 자리 중심 계산
반복 회차마다, 켠 자리 1→6 순서로:
  MOVE     자리 위 이동 높이로
  BIAS     로드셀 영점 (닿지 않은 상태)
  목표 힘 F = f_start, f_start+f_step, … ≤ f_end 마다:
    APPROACH  자리 중심 위 lift 높이
    PRESS     법선으로 v_press로 내려가다 Fz ≥ F에서 정지 → 그 깊이 d 기록 (PRESSED)
    HOLD      hold_s 유지
    방향(+u −u +v −v)마다:
      TAN       깊이 d 그대로 평면과 나란히 (v_tan), |F lat| ≥ f_shear에서 정지 → 그 거리 기록 (SHEARED)
                tan_max까지 가도 못 닿으면 거기서 정지 (SHEAR_LIMIT, 자리는 계속)
      HOLD
      복귀      "lift": 들어 올림 → 중심 위로 → 다시 F까지 PRESS (방향마다 같은 힘에서 시작)
                "pressed": 깊이 d 그대로 중심으로 돌아옴
    LIFT
  RETRACT  이동 높이로
```

자리가 일찍 끝나는 경우는 두 가지이고, 둘 다 이벤트로 남습니다.
- 유지·전단·복귀 중 Fz ≥ `f_max` → `F_MAX_REACHED`
- 목표 힘에 못 닿은 채 `depth_max`까지 내려감 → `DEPTH_LIMIT`

---

## 2. 설치

### Ubuntu 22.04 (실험 PC)

```bash
git clone https://github.com/heoja/UR-controller.git shearrig
cd shearrig
sudo apt update
sudo apt install -y python3-venv python3-pip libxcb-cursor0 fonts-noto-cjk
python3 -m venv .venv
.venv/bin/python -m pip install --upgrade pip
.venv/bin/python -m pip install -r requirements.txt
# 직렬 포트 권한 + 장치 프로세스 우선순위 (설정 후 로그아웃 → 다시 로그인)
sudo usermod -aG dialout $USER
echo "$USER - nice -10" | sudo tee /etc/security/limits.d/shearrig.conf
```

- `.venv`는 다른 PC나 Windows에서 복사하지 말고 그 PC에서 새로 만듭니다.
- **RFT 포트**: `ls -l /dev/serial/by-id/`에 보이는 고정 이름을 `config.yaml`의 `rft.port_linux`에 넣습니다.
  꽂자마자 `/dev/ttyUSB0`가 사라지면 `sudo apt remove brltty`.
- **FTDI 지연 1 ms**: 아래 명령 후 USB를 다시 꽂습니다.
  ```bash
  echo 'ACTION=="add", SUBSYSTEM=="usb-serial", DRIVER=="ftdi_sio", ATTR{latency_timer}="1"' | sudo tee /etc/udev/rules.d/99-ftdi-latency.rules
  ```
- **UR 네트워크**: 유선 랜에 같은 대역 고정 IP(예: `192.168.10.100/24`)를 주고 `ping 192.168.10.2`. 티치펜던트는 **Remote Control** 모드.

### Windows (개발·연습, 가짜 장치)

```powershell
git clone https://github.com/heoja/UR-controller.git shearrig
cd shearrig
python -m venv .venv
.venv\Scripts\python -m pip install -r requirements.txt
run_gui.bat
```

Python 3.10–3.12 (PySide6 6.7.3 기준). `ur_rtde`는 실제 로봇에 연결할 때만 필요합니다.

### 실행

| 명령 | 뜻 |
|---|---|
| `./run_gui.sh` / `run_gui.bat` | 가짜 장치 (가짜 UR·RFT·표면, 강성 8 N/mm). 하드웨어 없이 전체 흐름 연습 |
| `./run_gui.sh --hardware` | `config.yaml`의 실제 UR·RFT에 연결 |
| `.venv/bin/python -m tools.check_hw` | 장비 사전 점검 (로봇을 움직이지 않음) |

---

## 3. 사용 순서 (GUI)

1. **Align → Vertical to robot base**: 압자를 연직 아래로 돌립니다 (공중에서, 평면을 만들기 전에).
2. **Jog**(또는 티치펜던트)로 자리 한 칸(센싱 영역의 약 1/6)을 덮는 압자를 **자리 1 · 3 · 4번 칸 가운데**에 맞춰
   살짝 닿게 놓고 **Record P1 / P2 / P3**. 모서리 한 점에 맞추는 것보다 압자 면 전체로 닿아 덜 흔들립니다.
   - P1 = 자리 1 (기준 칸), P2 = 자리 3 (P1과 같은 줄, 긴 변 끝 칸), P3 = 자리 4 (P1 바로 옆 줄 첫 칸).
   - 세 점이 다 들어오면 평면을 만들고, 칸 간격으로 센싱 영역 크기(긴 변 = 1.5 × |P1P2|, 짧은 변 = 2 × P1P3)·직각·기울기를 보여 줍니다.
     원점은 자리 1 칸의 바깥 모서리로 잡습니다. 이 평면이 깊이 0입니다.
3. **Sites**: 시험할 자리를 클릭으로 켜고 끕니다 (2×3, 순서는 1→6 고정).
4. **Parameters**: 아래 표 참고. 값은 다음 실행 때도 기억됩니다.
5. **Start logging** → **▶ Start**. 기록이 꺼져 있으면 묻습니다.
6. 문제가 생기면 **STOP**(Space) → 원인 확인 → **Recover**(보호정지 해제 + 2 mm 후퇴) → **Resume**(끝나지 않은 자리부터).

### 파라미터

| 이름 (GUI) | 키 | 기본 | 뜻 |
|---|---|---|---|
| Target force start / step / end | `f_start` `f_step` `f_end` | 2 / 2 / 16 N | 목표 힘 계단. 2, 4, … 16 N |
| Stop site at Fz ≥ | `f_max` | 20 N | 유지·전단 중 이 힘을 넘으면 그 자리를 끝냄 |
| Depth limit | `depth_max` | 3 mm | 목표 힘에 못 닿고 이 깊이까지 가면 그 자리를 끝냄 |
| Shear to \|F lat\| = | `f_shear` | 1 N | 전단 목표 횡력. 닿으면 전단을 멈춤 (안전 `f_lat`보다 작게) |
| Max shear distance | `tan_max` | 2 mm | `f_shear`에 못 닿을 때의 최대 전단 거리 (자리 반 폭 이하) |
| Press speed | `v_press` | 0.2 mm/s | 누르는 속도 |
| Tangential speed / accel | `v_tan` `a_tan` | 0.2 mm/s, 2 mm/s² | 전단 속도·가속도. `a_tan`은 누름 정지 감속에도 씀 |
| Lift height | `lift` | 1 mm | 들어 올리는 높이 (평면 위) |
| Hold | `hold_s` | 1 s | 누름·전단 뒤 유지 시간 |
| Repeats | `repeats` | 1 | 전체(켠 자리 모두) 반복 횟수 |
| Directions | `dirs` | 네 방향 | 모두 끄면 순수 압입 (누름 → 유지 → 들기) |
| Return to center | `return_mode` | lift | 위 시퀀스의 복귀 방식 |

조건: `0 < f_start ≤ f_end < f_max < F stop(안전)`, 방향을 켰으면 `0 < f_shear < Lateral(안전 f_lat)`.
이 조건에 맞지 않으면 시작하지 않습니다.

**전단 목표 지나침**도 같은 이치로 대략 `접선 강성 × v_tan² / (2 · a_tan)`만큼 큽니다. 실제 멈춘 거리와 횡력은 `SHEARED`에 남습니다.
낮은 목표 힘에서는 재료가 `f_shear`보다 먼저 미끄러질 수 있고(횡력 ≈ 마찰계수 × Fz), 그러면 `SHEAR_LIMIT`이 됩니다.

**목표 힘 지나침**: 정지 신호 뒤 감속하는 동안 더 들어가므로 실제 Fz는 목표보다 조금 큽니다.
대략 `강성 × v_press² / (2 · a_tan)`이고, 기본값(0.2 mm/s, 2 mm/s²)이면 0.01 mm입니다.
아주 단단한 재료에서 지나침이 크면 `v_press`를 낮춥니다. 실제로 멈춘 깊이와 그때의 Fz는 `PRESSED` 이벤트에 남습니다.

### 레시피 (같은 시험 다시 돌리기)

Parameters 카드의 **Recipe → Save… / Load…** 로 시험 설정을 YAML 파일 하나로 저장하고 불러옵니다.

- 담는 것: 위 파라미터 전부(목표 Fz 계단, `f_shear`, 속도, 유지, 방향, 자리 번호, 반복)와 안전 한계 `f_stop`·`f_lat`·`t_max`.
- **담지 않는 것: 평면 P1–P3 같은 조그 좌표.** 평면은 장비 셋업 때 한 번 티칭하는 값이고,
  레시피는 힘으로만 정한 시험이라 어느 셋업에서 불러와도 같은 힘 조건으로 돕니다.
- 기록 중에 Start하면 그 실행의 `recipe.yaml`이 기록 폴더에 자동으로 남습니다. 그 파일을 Load하면 그 실행을 그대로 반복합니다.
- 오타 키, 범위 밖 값, GUI 칸이 반올림해 버릴 값(예: 0.123 mm/s)은 불러오지 않고 이유를 보여 줍니다 (조용히 다른 시험이 되지 않게).
- 파일 예:
  ```yaml
  recipe: 1
  note: silicone A           # 선택
  params:
    f_start: 2.0
    f_step: 2.0
    f_end: 16.0
    f_max: 20.0
    depth_max: 3.0
    f_shear: 1.0
    tan_max: 2.0
    v_press: 0.2
    v_tan: 0.2
    a_tan: 2.0
    lift: 1.0
    hold_s: 1.0
    repeats: 1
    dirs: [+u, -u, +v, -v]
    return_mode: lift
    sites: [1, 2, 3, 4, 5, 6]
  safety: {f_stop: 25.0, f_lat: 15.0, t_max: 0.5}
  ```
  `params`에서 빠진 키는 프로그램 기본값으로 채웁니다.

### 안전 한계 (`config.yaml`의 `safety`. `f_stop`·`f_lat`·`t_max`는 GUI의 Safety 줄에서도 바꿀 수 있음)

| 키 | 기본 | 넘으면 |
|---|---|---|
| `f_stop` | 25 N | 누르는 힘 → 보호정지 |
| `f_lat` | 15 N | 횡력 → 보호정지 (전단 중 정상 횡력을 보고 조정) |
| `t_max` | 0.5 N·m | \|Tx\|, \|Ty\| → 보호정지 |
| `dfdt_max` | 200 N/s | 힘 상승률 → 보호정지 |
| `stale_s` | 0.1 s | 로드셀 데이터 끊김 → 보호정지 |

안전 감시는 GUI와 별도 프로세스에서 돌아서 GUI가 멈춰도 동작합니다. 대기 중(프리드라이브·펜던트 조그)에도 힘 한계를 감시합니다(`watch_idle`).

---

## 4. 실제 장비 첫 시험

로봇은 **Remote Control 모드**, 하드웨어 비상정지 버튼은 손 닿는 곳에 둡니다. 각 단계를 통과해야 다음으로 갑니다.

| 단계 | 할 일 | 통과 기준 |
|---|---|---|
| 0 | `config.yaml`: `ur.ip`, `ur.tcp`(펜던트 TCP와 같게, 압자 끝), `ur.payload_kg`·`cog`, `rft.port_linux`, `rft.press_sign` | — |
| 1 | `.venv/bin/python -m tools.check_hw` (로봇을 움직이지 않음) | RFT 수신률 ≈ 200 Hz, 묶음 간격 < 8 ms, bad frames 0, 과부하 0, 손으로 눌렀을 때 press_sign 일치. UR ping·RTDE 수신·모드 RUNNING |
| 2 | `.venv/bin/python -m tools.check_hw --no-rft --control` | 제어 스크립트가 올라가고 TCP가 읽힘 (펜던트에 Remote Control 요구가 뜨면 허용) |
| 3 | `./run_gui.sh --hardware` → 머리 막대 Robot·RFT 칩이 초록. **Jog** 1 mm씩 ±Z (공중에서) | 로봇이 1 mm 움직이고 TCP 자세가 따라 바뀜. 이벤트 창에 TRIP 없음 |
| 4 | **Align → Vertical to robot base** (공중에서) | Tilt from vertical 0.0x° |
| 5 | 3점 티칭: 압자를 자리 1·3·4 칸 가운데 위에 맞춰 Jog로 센서 위 2–3 mm까지, 0.1 mm step으로 내려 Fz가 0.3–1 N 뜰 때 **Record P1/P2/P3** | 평면 카드의 long/short가 센서 치수와 ±1 mm, angle 90±3°, ✓ |
| 6 | 첫 실행: 자리 1만, 목표 힘 0.5 / 0.5 / 2 N, `f_max` 3 N, `depth_max` 0.5 mm, `f_shear` 0.3 N, `tan_max` 1 mm, `hold` 1 s, 방향 +u만 | Fz 그래프가 목표 힘마다 계단으로 오르고, 이벤트의 깊이가 단계마다 늘어남. 전단이 `SHEARED`로 멈추고 거리가 남음 (못 닿으면 `SHEAR_LIMIT`의 횡력을 보고 `f_shear` 조정) |
| 7 | `v_tan`을 0.05 · 0.1 · 0.2 · 0.5 mm/s로 바꿔 전단 이동을 눈과 그래프로 비교 | 떨림 없는 가장 느린 값 선택 |
| 8 | `safety.f_lat`을 6단계 횡력의 약 2배로 하고, 목표 힘·네 방향·6자리로 본 시험 | — |

### 알아 둘 동작

- **Start·Resume 전 정리**: 압자가 이동 높이(`z_safe`)보다 낮으면 먼저 그 자리에서 법선으로 올리고(`LIFT_FIRST`),
  그 높이에서 기울기만 평면에 맞춘 뒤(`LEVEL`) 옮깁니다.
- **Align → Parallel to sensor plane**: 평면을 만든 뒤 측정 자세(압자 면 ∥ 평면)를 미리 볼 수 있습니다.
- **Recover**: 펜던트에서 보호정지를 이미 풀었으면 후퇴만 합니다.
- 펜던트를 Local로 바꿔 만졌으면 Remote로 되돌린 뒤 Resume(또는 조그)을 누릅니다.
  통신을 다시 붙이고 새 좌표를 받은 다음에 움직입니다 (머리 막대 칩 `Robot · disconnected`).

---

## 5. 기록 파일

**Start logging**을 누를 때마다 `<저장 폴더>/<날짜_시각>_<이름>/`이 새로 생깁니다 (기본 저장 폴더 `runs/`).

| 파일 | 내용 |
|---|---|
| `ft.csv` | t, fx…tz, overload, site, phase — RFT 샘플마다 |
| `robot.csv` | t, t_ctrl, t_sync, x…rz, vx vy vz, q0…q5, su sv sh — 제어기 샘플마다 (UR5e 500 Hz). su·sv·sh = 평면 좌표 [mm] |
| `events.csv` | t, event, site, cycle, f_target, depth_mm, dir, fz_peak, note |
| `meta.json` | 평면 3점·변환 행렬·자리 중심, 파라미터, 안전 한계, 장비 설정 |
| `recipe.yaml` | 이 실행을 다시 돌리는 레시피 (평면 제외). GUI Recipe → Load로 불러옴 |
| `ati.csv` | 2차 (ATI nano17). 지금은 머리만 |

- 시각 `t`는 모두 같은 PC 시계(`time.perf_counter`)입니다. 힘과 자세를 맞출 때는 `ft.csv`의 `t`와 `robot.csv`의 `t_sync`를 씁니다.
- `events.csv`의 주요 행:
  - `PRESSED`: 목표 힘 `f_target`에 닿아 멈춘 깊이 `depth_mm`와 그때 Fz(`fz_peak` 칸)
  - `HOLD_END`: 유지 중 최대 Fz(`fz_peak`)와 유지 끝 Fz(`note`의 `fz_end`). 둘의 차이로 이완을 볼 수 있음. `dir`이 비어 있으면 누름 직후, 있으면 그 방향 전단 뒤
  - `SHEARED`: 횡력이 `f_shear`에 닿아 멈춘 전단. `note`의 `shear_mm`(실제 거리)·`f_lat`(멈춘 뒤 횡력), `fz_peak` 칸은 그때 Fz
  - `SHEAR_LIMIT`: `tan_max`까지 밀어도 `f_shear`에 못 닿음. `note`의 `f_lat`은 끝에서의 횡력
  - `F_MAX_REACHED`, `DEPTH_LIMIT`, `SITE_DONE`, `RUN_START`, `RUN_DONE`, `TRIP`, `ESTOP`
  - 나머지(`MOVE`, `PRESS`, `TAN`, `LIFT` …)는 단계 시작 표시. `ft.csv`의 `phase` 칸과 같습니다.

---

## 6. 코드 구조

```
main.py               시작점 (--hardware, --config, --screenshot)
config.yaml           UR IP·TCP, RFT 포트, 안전 한계, 이동 속도, 파라미터 기본값
core/experiment.py    시험 시퀀스 · 조그 · 정렬 · 복구 (로봇에 명령을 보내는 유일한 곳)
core/rig_process.py   장치 프로세스(RFT 수신 · 안전 · 실행 스레드 · 로거)와 GUI 쪽 RigProxy
core/safety.py        힘·횡력·토크·상승률·끊김 감시 → 보호정지
core/frames.py        3점 → 평면 · 자리 중심 · 측정 자세
core/recipe.py        레시피 YAML 저장 · 불러오기 · 검사 (힘 기준 설정만, 평면 제외)
core/logger.py        ft.csv · robot.csv · events.csv · meta.json · recipe.yaml
core/rig.py           실제 장비(HardwareRig) / 가짜 장치(MockRig) 배선
core/clock.py         제어기 시각 ↔ PC 시각
drivers/              ur_rtde 래퍼, RFT 수신
gui/                  창 하나 (Jog · Align · 3점 평면 · 자리 · 파라미터 · 그래프 · Run · 이벤트)
sim/                  가짜 UR · 가짜 RFT · 가짜 표면 (붙었다 미끄러지는 탄성 마찰)
tools/check_hw.py     장비 사전 점검
tests/                아래 참고
```

드라이버·안전 감시·가짜 장치·테마는 CapChar 프로그램에서 가져왔고, 시퀀스와 GUI는 새로 썼습니다.

### 테스트 (하드웨어 없이)

```bash
.venv/bin/python -m tests.run_mock          # GUI 없이 티칭 → 시험 전체 (자리 1·6)
.venv/bin/python -m tests.test_gui_flow     # GUI로 티칭 → 실행 → STOP → Recover → Resume → DONE
.venv/bin/python -m tests.test_hw_path      # 실제 장비 코드 경로를 가짜 백엔드로
.venv/bin/python -m tests.test_recipe       # 레시피 저장 → 불러오기, 틀린 레시피 거부 (몇 초)
```

각각 1–2분 걸리고, 결과는 `runs_test/`에 남습니다. Windows 콘솔에서 글자가 깨지면 `PYTHONIOENCODING=utf-8`을 붙입니다.
