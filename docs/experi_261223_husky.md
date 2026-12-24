# 실물 세션 진행표: Husky 컨트롤러 수정 확인 + 회전·속도 SysID (experi_261223_husky)

오늘은 Husky만 한다. 팔은 HuskyMove가 지금 자세로 잡고, 박스·물체는 없다. 12-23 세션(전진·후진만)의 다음 세션이다. 바퀴 명령 배율을 고친 컨트롤러를 빌드하고, 먼저 직진이 명령만큼 가는지 확인한 뒤(관문), 제자리 회전·긴 직진·P 제어 정지·곡선을 잰다.

**12-24 세션 결과 (00:19–00:30, 로봇 PC a8a4b55)**
- 한 절: 0-1 빌드, 1-3 `dry1`, 2절 관문, 3절 14회, 6절 4회.
- 안 한 절: 4절 회전(앞·뒤 지시점·가로 줄자 준비 없이 직진 확인만 하기로 함), 5절 긴 직진(앞으로 1.2 m 가면 PC 케이블이 당겨짐), 7절 곡선(회전 확인 뒤).
- 관문 통과. 실제 이동 / 명령 0.96–1.01(12-23 0.48–0.52)로 **컨트롤러 수정이 확인됐다.** odom도 맞다(줄자/odom 0.97–1.04).
- P 제어 4회 모두 completed. 정지 오차 odom −2.2 ~ −2.5 mm(12-23 −5.3 ~ −5.5).
- 지금 운반 sim의 베이스 범위가 실물을 모두 포함한다. 결과는 11·12절.
- **이 문서는 12-24 결과 기록으로 닫는다.** 안 한 4·5·7절(회전, 1.2 m 직진, 곡선)과 지그재그는 [experi_261224_husky](experi_261224_husky.md)에서 한다(지시점 만들기·읽기 상세 포함).

## 한눈에 보기

**왜 하나.**
- 12-23 세션에서 Husky는 모든 속도에서 Twist 명령의 약 0.5배(0.48–0.52)로 움직였다. odom은 맞았다(줄자/odom 0.97–1.01).
- 원인: 컨트롤러 yaml의 `wheel_encoder_multiplier: 0.5271`이 바퀴 엔코더 읽기(odom)에만 곱해지고 바퀴 명령에는 안 들어간다. 이 값은 odom 보정 커밋(676804d)에서 들어왔다. 보정 전 반지름 배율 0.5271은 읽기와 명령 양쪽에 같이 들어갔었다.
- **고친 것**: 컨트롤러가 바퀴 명령을 `wheel_encoder_multiplier`(0.5271)로 나눠 보낸다(`fr3_husky_controller/src/model/fr3_husky_model_updater.cpp`의 writeCommand). 그래서 Twist 0.15 m/s를 보내면 실제로 0.15 m/s로 가야 한다. 0-1에서 로봇 PC `~/jw_ws`에 빌드한다.
  - 바뀌는 것은 `~/jw_ws` 컨트롤러뿐이다. `~/jh_ws`만 source하는 다른 사람의 컨트롤러는 그대로다.
- 회전도 잰다. 운반(전진·후진) 말고 다른 task에서는 회전과 긴 이동이 필요하다. 12-23에는 좌우 바퀴 값이 늘 같아서 odom의 yaw가 모든 회차에서 0.000이었다. 그래서 다음은 아직 모른다:
  - odom yaw가 맞는지
  - 스키드 조향 배율 `wheel_separation_multiplier` 1.90339가 맞는지
  - yaw 응답의 지연·τ·배율
  - 긴 직진에서 옆으로 휘는지
- 실제 yaw는 바닥 줄자 2개(앞·뒤 지시점)와 IMU 자이로(`/imu/data`)로 잰다. 12-23 bag에서 자이로는 정지 잡음 0.0005 rad/s, 10 s 표류 0.2° 미만이었다.

| 절 | 무엇 | 시간 | 움직임 |
|---|---|---|---|
| 0 | 코드 받기 + **컨트롤러 빌드**, 설정값 확인, 하드웨어·바닥 준비 | 35분 | 없음 |
| 1 | 컨트롤러 launch, 확인, 시험 실행(`--dry`, 직진·회전) | 15분 | 없음 |
| 2 | HuskyMove 시작, **A. 직진 확인(관문)**: 0.05 m/s 앞뒤 1번씩, 실제 = 명령인지 | 10분 | 20 cm |
| 3 | 직진 계단 14회: 0.15 / 0.05 / 0.30 / 0.02 m/s | 25분 | 최대 60 cm |
| 4 | **제자리 회전 26회**: 방향 확인 + 0.05 / 0.10 / 0.20 / 0.30 rad/s, 왼쪽·오른쪽 3회씩 | 35분 | 최대 26° |
| 5 | 긴 직진 4회: 0.20 m/s × 6 s (1.2 m), 옆 벗어남 | 10분 | 1.2 m |
| 6 | P 제어 정지 4회: 30 / 50 cm, 안전장치 기본값 1.3 | 10분 | 50 cm |
| 7 | 곡선 8회: 0.15 m/s + ±0.15 rad/s × 3 s, 갔다 되돌아오기 | 12분 | 45 cm, 26° |
| 8 | 끝내기, 9 5070으로 옮기기 | 15분 | — |

**순서: 0 → 1 → 2 → 3 → 4 → 5 → 6 → 7 → 8 → 9.**
- 꼭 할 것은 0·1·2·3·4다. 시간이 모자라면 6 → 5 → 7 순서로 남긴다. 건너뛴 절은 8로 간다.
- **2절이 관문이다.** 줄자/계획이 0.85–1.10 밖이면 3절부터 하지 않는다. 특히 0.45–0.55(12-23과 같음)면 고친 컨트롤러가 안 쓰이고 있는 것이다. 2-3 판정을 따른다.
- 바닥 줄자: 2·3·5·6절은 앞뒤 줄자(Husky 옆), 4절은 가로 줄자 2개(Husky 앞·뒤 밑)를 쓴다. 7절은 손 측정이 없다. 4절 끝에 가로 줄자를, 7절 전에 앞뒤 줄자를 치운다(바퀴가 밟지 않게).

| 터미널 | 하는 일 |
|---|---|
| T1 | 컨트롤러 launch (FR3 두 대 + Husky + joy_node + EKF) |
| T2 | HuskyMove action (시작·취소) |
| T3 | `husky_sysid_cmd.py`: 확인, 시험 실행, 회차, 요약. **bag도 이 스크립트가 회차마다 자동으로 남긴다** |
| T4 | 비상용: 정지 명령 한 줄을 미리 쳐 둔다(10절 수동 방법을 쓸 때만 필요) |

**안전 (읽고 시작)**
- **고친 컨트롤러에서는 모든 것이 12-23의 약 2배 빠르다.** 같은 명령에 실제 이동이 두 배다. 조이스틱 teleop, 키보드 스크립트(`keyborad_husky_cmd.py`, w = 0.5 m/s 고정)도 마찬가지다. 키보드 스크립트는 쓰지 않는다. 조이스틱 LB(teleop enable)도 누르지 않는다. 같은 필터에 섞인다(조이스틱 없으면 해당 없음).
- **조이스틱은 없어도 된다.** 컨트롤러는 `/joy`를 내는 노드(launch 안의 joy_node)가 있는지만 보고, joy_node는 F710이 없어도 뜬다. 조이스틱이 없으면 RB 정지만 없다. **(조이스틱 없으면 실행 X)** 표시가 붙은 줄은 건너뛰고, (조이스틱 없으면 해당 없음)은 읽기만 한다.

| 멈추는 방법 | 누가·어디서 | 얼마나 빨리 | 주의 |
|---|---|---|---|
| **T3 Ctrl+C** (기본) | 회차를 돌리는 사람 | 스크립트가 0을 1 s 보냄 → 필터·가속 제한을 거쳐 0.3 m/s에서 약 0.5 s, 5–8 cm 더 감(12-23의 2배). 0.05 m/s면 1 cm 안. 회전 0.30 rad/s면 3–5° 더 돎 | 여러 번 눌러도 0은 끝까지 간다 |
| **T2 Ctrl+C** (HuskyMove 취소, 급정지) | 두 번째 사람이 T2 앞에 | 바퀴 명령이 바로 0 → MCU가 감속(`max_accel` 5), 1–2 cm 안 | 움직이는 중에 취소했으면 **T1도 Ctrl+C로 끄고 다시 띄운다**. 컨트롤러의 가속 제한 상태가 취소 순간 속도로 남아, 다음 HuskyMove 시작 첫 0.3 s에 튈 수 있다 |
| Husky 차체 비상정지 버튼 | 로봇 옆 사람 | 모터 전원 차단 | 0-3에서 위치를 확인해 둔다. 누른 뒤에는 T2·T1 다시 시작 |
| 조이스틱 RB **(조이스틱 없으면 실행 X)** | 조이스틱 쥔 사람 | 누르는 동안 바퀴 명령 0 | **스크립트가 `stopped (abort: e-stop button)`을 찍을 때까지 누르고 있는다.** HuskyMove는 마지막 명령을 계속 들고 있어서(timeout 없음), 0이 다 가기 전에 떼면 다시 달린다 |

- 스크립트가 거절하는 것:
  - |v| > 0.30 m/s, |w| > 0.30 rad/s
  - 6 s 넘는 계단, |v| × 시간 > 1.3 m, |w| × 시간 > 0.50 rad(29°)
  - 0.6 m 넘는 P 제어 목표
- 끝·Ctrl+C·에러·RB(조이스틱 있을 때만) 어느 경우든 0을 20번(1 s) 보낸다.
- **계획 안전장치(새로)**: 계단 회차 중 odom 이동이 1.6 × 계획 + 10 cm를 넘거나, odom yaw가 1.6 × 계획 + 10°를 넘으면 스스로 멈춘다(`abort: odom travel ...` / `abort: odom yaw ...`). 컨트롤러 수정이 잘못돼 배율이 커졌을 때를 막는다. odom이 0.3 s 넘게 끊겨도 멈춘다.
- **odom yaw가 틀리면 회전 안전장치가 안 듣는다.** 4절 첫 회전에서 odom yaw가 0에 가깝게 나오면 안전장치가 회전을 못 본다. 그래도 명령은 |w| × 시간 ≤ 29°로 막혀 있다. 바퀴가 전혀 미끄러지지 않는 최악의 경우에도 실제 회전은 약 55°다(좌우 바퀴 폭 0.555 m 대 컨트롤러 값 1.047 m). 4절 동안 한 사람은 T3 앞에서 눈으로 본다. **계획보다 눈에 띄게 많이 돌면(45° 넘게) T3 Ctrl+C.**
- 바닥:
  - Husky 앞 1.6 m, 뒤 0.7 m를 비운다(5절이 1.2 m 간다).
  - Husky 중심에서 반지름 1.0 m 원을 비운다(4절 회전).
  - 로봇에 연결된 케이블(전원, 랜, 비상정지)은 1.2 m 직진과 ±30° 회전에도 당겨지지 않게 여유를 둔다. 회전은 왼쪽·오른쪽을 번갈아 해서 케이블이 감기지 않는다.

## 명령이 바퀴까지 가는 길 (이 문서만 보고 판단할 수 있게)

| 단계 | 하는 일 | 주기 | sim에 있나 |
|---|---|---|---|
| ① Twist | `/cmd_vel`의 `linear.x`(전진), `angular.z`(+ = 왼쪽 회전, 위에서 볼 때 반시계). HuskyMove가 실행 중일 때만 먹힌다 | 스크립트 20 Hz (운반 정책 노드와 같게) | 있음 (전진만) |
| ② HuskyMove 필터 | 메시지마다 새 값 1/3 + 이전 값 2/3, 전진·회전 각각. **timeout 없음** | 메시지마다 | 있음 |
| ③ 가속·속도 제한, 좌우 바퀴 | 1.0 m/s², 1.0 rad/s², 1.0 m/s, 1.0 rad/s → 좌우 바퀴 속도 = v ∓ w × 1.047 / 2 (1.047 m = 0.55 × `wheel_separation_multiplier` 1.90339) → **÷ 0.5271 (오늘 고친 부분)** | 1 kHz | 있음 (전진만) |
| ④ Husky 드라이버 | 바퀴 속도 → 직렬로 MCU에 (`max_speed` 1.0, `max_accel` 5.0, 드라이버 단위) | `io_rate` 100 Hz | **없음 → 잰다** |
| ⑤ MCU·모터·바닥 | 바퀴 속도 제어, 차체 질량, 미끄럼. 스키드 조향이라 회전할 때 바퀴가 옆으로 끌린다 → 실제 yaw는 바퀴 좌우 차로 계산한 것보다 작다. 1.90339가 그 보정이다 | — | **없음 → 잰다** |
| 측정 | `/dual_fr3_husky/joint_states` 바퀴 4개(MCU 속도·엔코더), `/odom`(엔코더 × 0.1561 × 0.5271, yaw = 좌우 차 / 1.047 m, 50 Hz), `/imu/data`(자이로 z = yaw 속도), 바닥 줄자 | | |

- 0.30 m/s 계단이면 ②③ 뒤 기준 속도가 약 0.27 s에 90 %, 0.6 s에 0.30이 된다. 0을 보내면 같은 만큼 걸려 5–8 cm 더 간다. 회전도 같은 모양이다.
- ②③은 코드라서 bag의 명령으로 다시 계산한다. ④⑤(지연·τ·배율), odom 오차, odom yaw 오차가 오늘 구하는 값이다.
- **고친 뒤 정상 값**:
  - 실제 이동 / 명령 ≈ 1.0이어야 한다. 12-23은 0.5였다.
  - 바퀴 엔코더 값(`joint_states`) × 0.1651 m는 명령의 약 2배로 나와야 한다(엔코더 단위가 실제의 약 2배라서, 12-23과 같은 원인). 분석의 `K_w` ≈ 2.0이 정상이다.
  - odom은 엔코더에 0.5271을 곱하므로 그대로 실제와 맞아야 한다(줄자/odom ≈ 1.0).

## 지금 있는 것과 오늘 쓰는 것

| | 위치 | 상태 |
|---|---|---|
| HuskyMove action 서버 (Twist → 바퀴, 팔 고정) | `fr3_husky_controller/src/servers/fr3_husky/husky_move_action_server.cpp` | 있음. 컨트롤러 launch에 들어 있다 |
| **바퀴 명령 배율 수정** | `fr3_husky_controller/src/model/fr3_husky_model_updater.cpp` writeCommand (`command_mobi(0) / enc`) | 오늘 빌드 (0-1) |
| **SysID 명령 + 로깅** | `fr3_husky_controller/scripts/husky_sysid_cmd.py` (회전 `--w`, 손 측정 `--meas`, 계획 안전장치를 넣음, 빌드 필요 없음) | 오늘 씀 |
| 조이스틱 teleop, e-stop | `husky_control`(jh_ws) + 컨트롤러 `estop_button_index` 5 | 선택 (F710이 있으면 RB 정지용) |
| 분석·fit | dual_fr3_lab `scripts/tools/mobile_base/husky_sysid_fit.py`(직진 + yaw), `husky_pgoal_check.py`(P 정지) | 세션 뒤 5070 |

`husky_sysid_cmd.py` 모드

| 모드 | 하는 일 | 움직임 |
|---|---|---|
| `check` | 3 s 동안 토픽 주기, 바퀴 관절 이름, IMU 토픽, **정지 자이로 평균·잡음**, odom 속도·회전 속도, HuskyMove 상태, `/cmd_vel`을 보내는 다른 노드 | 없음 |
| `step --v V --w W --dur T --name N --bag` | 0 1 s → (V m/s, W rad/s)를 T s → 0 2 s → 0 20번. V만 = 직진, W만 = 제자리 회전, 둘 다 = 곡선. 회차 폴더에 `cmd.csv`(보낸 명령 + 그때 odom), `meta.json`, `bag/` | 있음 |
| `pgoal --d D --name N --bag` | 운반 task의 베이스 P 제어(v = clip(1.5 × 남은 거리, ±0.25 m/s), 20 Hz)를 odom으로 8 s | 있음 |
| `--meas tape` (기본) | 시작 전 줄자 출발 눈금, 멈춘 뒤 도착 눈금(cm)을 묻는다 | |
| `--meas floor2 --floor_L L` | 시작 전 앞·뒤 가로 줄자 눈금, 멈춘 뒤 앞·뒤 눈금(cm)을 묻는다. 바닥 yaw = asin((앞 − 뒤) / L)의 변화 | |
| `--meas tape_lat` | `tape` + 옆 눈금(줄자 오른쪽 가장자리에서 지시점까지, cm, 왼쪽이 +) | |
| `--meas none` | 묻지 않는다(Enter = 시작) | |
| `--dry` | 명령을 `/husky_sysid/dry_cmd_vel`로 보냄. 로깅 확인용 | 없음 |
| `summary` | 회차 전부: 예상 이동, odom 이동, 줄자 이동, 줄자/odom, odom 옆, odom yaw, 바닥 yaw | 없음 |

- 손 측정 값은 회차 `meta.json`과 `$O/meas.csv`(모든 회차), `$O/tape.csv`(`tape`·`tape_lat`만)에 쌓인다. 빈칸 Enter면 값 없이 진행한다.
- 오늘 폴더는 `~/jw_ws/bags/husky_sysid_261223`다. **`step`·`pgoal`·`summary` 명령에는 모두 `--out $O`가 붙는다**(빠뜨리면 12-23 폴더에 섞인다). `$O`가 없는 터미널에서는 `expected one argument` 에러로 시작하지 않는다.
- HuskyMove가 실행 중이 아니면 `step`·`pgoal`은 시작하지 않는다(`--dry`만 예외). `/odom`이 없어도 시작하지 않는다. RB가 눌려 있어도 시작하지 않는다(조이스틱 없으면 해당 없음).
- bag 토픽: `/cmd_vel`, `/joy_teleop/cmd_vel`, `/fr3_husky/cmd_vel`, `/husky_sysid/dry_cmd_vel`, `/dual_fr3_husky/joint_states`, `/odom`, `/odometry/filtered`, `/imu/data`, `/imu/data_zupt`, `/joy`, HuskyMove action status, `/husky_sysid/event`(구간 표시), `/rosout`.

---

## 0. 준비 (35분)

### 0-1. 코드 받기 + 컨트롤러 빌드 (로봇 PC)

```bash
cd ~/jw_ws/src/fr3_husky
git status --short
git fetch origin
git pull --ff-only origin sysid-plate-model
grep -c "command_mobi(0) / enc" fr3_husky_controller/src/model/fr3_husky_model_updater.cpp
grep -c "add_argument('--w'" fr3_husky_controller/scripts/husky_sysid_cmd.py
python3 -m py_compile fr3_husky_controller/scripts/husky_sysid_cmd.py && echo compile ok
```
→ pull 끝이 `Fast-forward`, grep 두 개가 `1`, `1`, 마지막 줄 `compile ok`.
- `git status`에 `fr3.rviz`, `TF_base2cam.yaml`, `data/`, `models/` 같은 로컬 변경이 보여도 그대로 둔다(이번 pull 파일과 겹치지 않는다).
- pull이 `error: Your local changes ...` 또는 `Not possible to fast-forward`로 멈추면, 로컬 변경은 그대로 두고 필요한 파일만 받는다:
```bash
cd ~/jw_ws/src/fr3_husky
git checkout origin/sysid-plate-model -- fr3_husky_controller/src/model/fr3_husky_model_updater.cpp fr3_husky_controller/scripts/husky_sysid_cmd.py docs/experi_261223_husky.md docs/experi_261223_husky.html
grep -c "command_mobi(0) / enc" fr3_husky_controller/src/model/fr3_husky_model_updater.cpp
grep -c "add_argument('--w'" fr3_husky_controller/scripts/husky_sysid_cmd.py
```
  → `1`, `1`.

빌드 (C++, 몇 분 걸린다):
```bash
source ~/jh_ws/ros2_ws/install/setup.bash
source ~/jw_ws/install/setup.bash
cd ~/jw_ws && colcon build --symlink-install --packages-select fr3_husky_controller && source install/setup.bash
find -L ~/jw_ws/install/fr3_husky_controller -name "*.so" -newer ~/jw_ws/src/fr3_husky/fr3_husky_controller/src/model/fr3_husky_model_updater.cpp | head -3
ros2 pkg prefix fr3_husky_controller
cd ~/jw_ws/src/fr3_husky
```
→ `Summary: 1 package finished`(warning 줄은 괜찮다). `find`가 `.so` 파일을 **한 줄 이상** 찍는다(방금 빌드됨). `ros2 pkg prefix`가 `/home/husky-rcu/jw_ws/install/fr3_husky_controller`.
- `Failed` 또는 `error:`로 끝나면 화면을 사진으로 남기고 **오늘 세션은 여기서 멈춘다**(고친 컨트롤러 없이 2절 관문을 통과할 수 없다).
- `find`가 아무것도 안 찍으면 빌드가 안 된 것이다. 위 블록을 한 번 더 돌린다. 그래도 같으면 사진으로 남기고 멈춘다.
- `ros2 pkg prefix`가 `jh_ws`를 가리키면 jw_ws를 source하지 않은 터미널이다. 이 터미널을 닫고 0-4대로 연다.
- **되돌리기**(2절에서 이상하면, 12-23 컨트롤러로):
```bash
cd ~/jw_ws/src/fr3_husky
git checkout 69dafa5 -- fr3_husky_controller/src/model/fr3_husky_model_updater.cpp
cd ~/jw_ws && colcon build --symlink-install --packages-select fr3_husky_controller && source install/setup.bash
cd ~/jw_ws/src/fr3_husky && git checkout origin/sysid-plate-model -- fr3_husky_controller/src/model/fr3_husky_model_updater.cpp
```
  → 마지막 줄은 소스 파일만 고친 판으로 돌려 놓는다. 설치된 컨트롤러는 12-23 판으로 남는다. 다시 고친 판으로 쓰려면 위 빌드 블록을 다시 돌린다.

### 0-2. 로봇 PC 설정값 확인 (값만 읽는다, 바꾸지 않는다)

```bash
source ~/jh_ws/ros2_ws/install/setup.bash
source ~/jw_ws/install/setup.bash
echo "== Husky driver (husky_description)"
grep -n "plugin>husky_base\|wheel_diameter\|max_accel\|max_speed\|polling_timeout\|io_rate\|serial_port" \
  $(ros2 pkg prefix husky_description)/share/husky_description/urdf/husky_macro.urdf.xacro
echo "== controller (fr3_husky_controller)"
grep -n "wheel_separation\|wheel_radius\|wheel_encoder\|publish_rate\|use_estop\|estop_button\|max_velocity\|max_acceleration" \
  $(ros2 pkg prefix fr3_husky_controller)/share/fr3_husky_controller/config/fr3_husky_ros_controllers.yaml | head -24
echo "== serial, disk"
ls -l /dev/ttyUSB* /dev/prolific 2>&1 | head -4
df -h ~ | tail -1
```
→ 예상(12-23과 같다. 다르면 **로봇 PC 값**을 11절 기록 표에 적는다):
```
<plugin>husky_base/HuskyHardware</plugin>
<param name="wheel_diameter">0.3302</param>
<param name="max_accel">5.0</param>
<param name="max_speed">1.0</param>
<param name="polling_timeout">10.0</param>
<param name="serial_port">/dev/ttyUSB0</param>
<param name="io_rate">100.0</param>
...
wheel_separation: 0.55 ...
wheel_radius: 0.1651
wheel_separation_multiplier: 1.90339
wheel_radius_multiplier: 0.9455 ...
wheel_encoder_multiplier: 0.5271 ...
publish_rate: 50.0
use_estop: true
estop_button_index: 5
linear.x.max_velocity: 1.0
linear.x.max_acceleration: 1.0
angular.z.max_velocity: 1.0
angular.z.max_acceleration: 1.0
```
- `wheel_encoder_multiplier`는 그대로 0.5271이어야 한다(yaml은 바꾸지 않는다. 고친 컨트롤러가 이 값으로 명령을 나눈다).
- 같은 줄이 두 번 나오면(left/right/dual 컨트롤러) `dual_fr3_husky_action_controller` 쪽 값이 쓰인다. `angular.z` 줄이 24줄 안에 안 나오면 없어도 된다.
- `serial_port`의 장치(`/dev/ttyUSB0` 등)가 `ls`에 있어야 한다. 없으면 Husky 전원·USB부터 본다.
- [ ] 남은 공간 2 GB 이상 (회차 bag 약 10 MB × 60)

### 0-3. 하드웨어·바닥

- [ ] Husky 전원, 배터리 표시 (기록 표에 적는다), 차체 비상정지 버튼 풀림
- [ ] 정지 담당: T2 앞에 한 사람(Ctrl+C = HuskyMove 취소), 로봇 옆에서 차체 비상정지 버튼 위치 확인
- [ ] **(조이스틱 없으면 실행 X)** 조이스틱(F710)을 켜서 수신기를 꽂고 RB를 쥔다
- [ ] FR3 두 대 Desk에서 FCI 켬, 브레이크 풀림. 팔은 몸체 위로 접힌 자세, 그리퍼·EE에 물체 없음. 팔이 Husky 바깥으로 튀어나오지 않는다(회전할 때 반지름 1 m 안)
- [ ] EE 종류: Franka Hand가 두 팔에 다 있으면 `load_gripper:=true`, 판 EE 등 Hand가 없으면 `load_gripper:=false` (1-1에서 고른다)
- [ ] 바닥 종류(타일, 카펫 등) 기록. Husky 앞 1.6 m, 뒤 0.7 m, 중심에서 반지름 1.0 m를 비운다. 케이블 여유

**앞뒤 줄자 (2·3·5·6절)**
- [ ] 줄자를 Husky 옆 바닥에 진행 방향으로 2 m 이상 펴서 테이프로 고정한다. **눈금이 Husky 앞쪽으로 커지게** 놓는다(그래야 앞으로 간 회차가 +). 출발 눈금이 약 40 cm가 되게 놓으면 5절(1.2 m)이 약 160 cm에서 끝난다
- [ ] 옆 지시점: Husky 옆면(앞바퀴 축 근처)에 자나 종이 화살표를 붙여 끝이 줄자 눈금 바로 위에 오게. 읽을 때는 위에서 수직으로 본다
- [ ] 30 cm 자 하나(5절 옆 눈금용)

**앞·뒤 지시점과 가로 줄자 2개 (4절, 4-0에서 깐다)**
- [ ] 앞 지시점: 앞 범퍼 **가운데**(Husky 중심선 위)에 자나 막대를 테이프로 붙여, 끝이 앞으로 조금 나와 바닥 위 1 cm에 오게
- [ ] 뒤 지시점: 뒤 범퍼 **가운데**에 같게
- [ ] 두 지시점 끝 사이 거리 `L`을 줄자로 잰다(Husky 옆에서, 진행 방향으로, mm까지). 예: 1.05 m. 0-4에서 T3에 넣는다. 기록 표에도 적는다
- [ ] 가로용 줄자(또는 1 m 자) 2개, 삼각자 하나. 4-0까지는 깔지 않는다(3절에서 앞바퀴가 밟는다)

### 0-4. 터미널 준비 (T1–T4 각각, 열 때마다)

```bash
source ~/jh_ws/ros2_ws/install/setup.bash
source ~/jw_ws/install/setup.bash
cd ~/jw_ws/src/fr3_husky
HS=~/jw_ws/src/fr3_husky/fr3_husky_controller/scripts/husky_sysid_cmd.py
O=~/jw_ws/bags/husky_sysid_261223
mkdir -p $O
```
T3에는 하나 더(숫자를 0-3에서 잰 `L`(m)로 바꾼다):
```bash
FL=1.05
echo "FL=$FL m"
```
→ `FL=1.05 m`(잰 값). 0.2–1.5 밖이면 4절 명령이 거절된다.

---

## 1. 컨트롤러, 토픽·로깅 확인 (15분, 움직임 없음)

### 1-1. T1: 컨트롤러 launch

Hand가 두 팔에 다 있을 때:
```bash
ros2 launch fr3_husky_controller fr3_husky_action_controller.launch.py robot_side:=dual use_mujoco:=false load_gripper:=true launch_move_group:=false
```
Hand가 없을 때(판 EE 등):
```bash
ros2 launch fr3_husky_controller fr3_husky_action_controller.launch.py robot_side:=dual use_mujoco:=false load_gripper:=false launch_move_group:=false
```
→ 몇 초 안에 `Configured and activated joint_state_broadcaster`, `Configured and activated dual_fr3_husky_action_controller` 두 줄. Husky 드라이버의 `Port: /dev/ttyUSB0` 줄.
- `use_estop=true but joystick is not connected on topic '/joy'`가 나오면 joy_node가 안 뜬 것이다(조이스틱 유무와 무관). T1 로그에서 `joy_node` 에러를 사진으로 남기고 T1을 다시 띄운다. 그래도 같으면 다른 터미널에서 `ros2 run joy joy_node`를 띄운 뒤 T1을 다시 띄운다.
- 컨트롤러가 활성화되지 않거나 FR3 연결 에러면 Desk에서 FCI·에러를 풀고 다시 띄운다.

### 1-2. T3: 확인

```bash
python3 $HS check
```
→ 예상 (숫자는 대략):
```
--- check (3 s, host ...) ---
  /dual_fr3_husky/joint_states     ~1000 Hz
  /odom                              ~50 Hz
  /odometry/filtered                 ~50 Hz
  /joy                               > 0 Hz (조이스틱이 없으면 0.0 Hz <-- none, 괜찮다)
  /imu/data                         ~100 Hz
  /imu/data_zupt                    ~100 Hz
  IMU topics: /imu/data [sensor_msgs/msg/Imu], /imu/data_zupt [...] ...
  gyro at rest /imu/data: mean x +0.000x y +0.000x z +0.000x rad/s, std 0.000x rad/s
  gyro at rest /imu/data_zupt: ...
  wheels: all 4 present  velocity [rad/s]: +0.000 +0.000 +0.000 +0.000
  odom pose x ... y ... yaw ... deg, v +0.0000 m/s, w +0.0000 rad/s
  HuskyMove goal: no goal yet
  e-stop button 5 held: False   (조이스틱 없으면 항상 False)
  /cmd_vel               publishers -  subscribers [컨트롤러 노드]
  /joy_teleop/cmd_vel    publishers ['teleop_twist_joy_node']  subscribers [컨트롤러 노드]
  /fr3_husky/cmd_vel     publishers -  subscribers [컨트롤러 노드]
```
판정 (기록 표 "1-2"에 Hz 다섯 개와 `/imu/data`의 gyro 줄을 적는다):
- `wheels: MISSING` 또는 `/odom` 0 Hz → Husky 드라이버가 안 붙은 것. 2절부터 하지 않고 T1 로그의 HuskyHardware 줄을 사진으로 남긴다.
- `/imu/data` gyro `std`가 0.005 rad/s 아래면 정상(12-23 0.0005). `/imu/data`가 `<-- none`이면 자이로가 없는 것이다. 4절은 바닥 줄자만으로 계속한다.
- `/cmd_vel`의 publishers에 다른 노드가 있으면(키보드 등) 그 노드를 끈다. `teleop_twist_joy_node`는 `/joy_teleop/cmd_vel`에 있어도 된다.
- `HuskyMove goal`이 `EXECUTING`이면 누가 이미 HuskyMove를 켠 것이다. 2-1의 T2 명령은 하지 않고 그대로 쓴다.

### 1-3. T3: 시험 실행 (`--dry`, 아무것도 안 움직임)

직진:
```bash
python3 $HS step --v 0.15 --dur 3 --name dry1 --bag --dry --yes --out $O
ros2 bag info $(ls -d $O/dry1_*/bag | tail -1) | grep -E "Duration|Count"
```
→ 첫 줄 `[DRY: nothing moves] step v +0.15 m/s for 3.0 s -> about +0.450 m, +0.0 deg, guard 1.6 x plan + 0.10 m / 10 deg`, 끝 `stopped (completed). odom: forward +0.0000 m, ...; commanded +0.450 m, +0.0 deg`, `saved ... (cmd.csv, meta.json, bag/)`.
→ bag info: `Duration` 약 9–10 s, `/husky_sysid/dry_cmd_vel` Count `140`, `/dual_fr3_husky/joint_states` Count 수천, `/odom` 약 480, `/imu/data` 0 아님.

회전 (bag 없이 명령만):
```bash
python3 $HS step --w 0.10 --dur 4 --name dry2 --dry --yes --meas floor2 --floor_L $FL --out $O
```
→ 첫 줄 `[DRY: nothing moves] step w +0.10 rad/s for 4.0 s -> about +0.000 m, +22.9 deg (left turn), guard 1.6 x plan + 0.10 m / 10 deg`, 끝 `stopped (completed). ... commanded +0.000 m, +22.9 deg`, `saved ... (cmd.csv, meta.json)`.
- **12-24: `dry1`은 `ctrl-c`로 끝남(bag 있음, 로깅 확인용이라 문제없음). `dry2`는 안 함.**
- Husky가 움직이면 안 된다(`--dry`). 움직이면 T1을 Ctrl+C로 끄고 기록한다.
- `--meas floor2 needs --floor_L` 에러면 T3에서 0-4의 `FL=` 줄을 다시 친다.
- bag 줄에 `bag recorder exited`가 나오면 `cat $O/dry1_*/bag_record.log`를 사진으로 남기고, 회차는 bag 없이 하지 말고 10절 수동 bag으로 한다.

---

## 2. HuskyMove 시작, A. 직진 확인 (관문, 10분)

### 2-1. T2: HuskyMove 시작

```bash
ros2 action send_goal /fr3_husky_husky_move fr3_husky_msgs/action/MobileMove "{}"
```
→ `Goal accepted with ID: ...`가 나오고 그대로 멈춰 있다(취소할 때까지 끝나지 않는다). 팔이 지금 자세로 잡힌다.
- T2는 8절까지 그대로 둔다. **T2에서 Ctrl+C = HuskyMove 취소**(바퀴 명령이 더는 안 먹힌다).

T3:
```bash
python3 $HS check | grep -E "HuskyMove|e-stop"
```
→ `HuskyMove goal: EXECUTING`, `e-stop button 5 held: False`.

### 2-2. 회차 진행 (`--meas tape`, 2·3·6절 공통)

1. T3에 명령을 붙여 넣는다 → 첫 줄에 계획(속도, 시간, 예상 이동, 안전장치)이 나온다.
2. `tape START [cm], then Enter = start ... >`에 옆 지시점의 줄자 눈금을 **숫자만** 치고 Enter(예: `40.5`) → bag 준비 2.5 s 뒤 0 1 s, 그다음 움직인다.
3. 멈추면 `stopped (completed). odom: forward ...`가 나온다 → `tape END [cm] ... >`에 도착 눈금 숫자만 + Enter.
4. `tape ... m, odom ... m -> tape / odom ..., tape / plan ...` 줄이 나오면 그 회차 끝. 기록 표(11절)에 odom·tape/odom·tape/plan을 옮겨 적는다.
- 위험하면 T3에서 Ctrl+C(기본). 더 급하면 T2 Ctrl+C(HuskyMove 취소) → T1도 다시 띄우고 2-1부터. **(조이스틱 없으면 실행 X)** 조이스틱이 있으면 RB를 `stopped (abort: e-stop button)`이 나올 때까지 누르고 있는다.

### 2-3. 관문: 앞 0.05 한 번, 뒤 0.05 한 번

**`f005_0`** 앞 0.05 m/s × 4 s
```bash
python3 $HS step --v 0.05 --dur 4 --name f005_0 --bag --out $O
```
→ `step v +0.05 m/s for 4.0 s -> about +0.200 m, +0.0 deg, guard 1.6 x plan + 0.10 m / 10 deg` → 출발 cm + Enter → `stopped (completed)` → 도착 cm + Enter → `tape ..., tape / plan ...`

**`b005_0`** 뒤 0.05 m/s × 4 s
```bash
python3 $HS step --v -0.05 --dur 4 --name b005_0 --bag --out $O
```
→ `step v -0.05 m/s for 4.0 s -> about -0.200 m, +0.0 deg, guard ...` → 출발 cm + Enter → `stopped (completed)` → 도착 cm + Enter

판정 (두 회차의 `tape / plan`):

| tape / plan | 뜻 | 할 일 |
|---|---|---|
| **0.85–1.10** (예상 약 0.96, 12-23 0.05 m/s의 0.48 × 2) | 고친 컨트롤러가 쓰인다. 실제 ≈ 명령 | **3절로 간다** |
| 0.45–0.55 (약 20 cm 대신 10 cm) | 12-23 그대로. 고친 컨트롤러가 안 쓰이고 있다 | T2 Ctrl+C, T1 Ctrl+C. 0-1의 `find`(새 `.so`)와 T1 터미널의 `ros2 pkg prefix fr3_husky_controller`(jw_ws인지)를 본다. 고친 뒤 1-1부터 다시. 그래도 같으면 12-23 컨트롤러로 4절만 한다(아래) |
| 그 밖 (0.55–0.85, 1.10 넘음, 또는 `abort: odom travel ...`) | 예상 밖 | T2 Ctrl+C, T1 Ctrl+C. 출력 화면을 사진으로 남기고 0-1 되돌리기 블록으로 12-23 컨트롤러로 돌린다. 그다음 4절만 한다(아래) |

- `tape / odom`도 본다. 0.95–1.05가 정상이다(odom은 고친 뒤에도 맞아야 한다). 이 밖이면 기록하고 계속한다.
- 방향이 반대면(앞 명령에 뒤로 감) T2 Ctrl+C로 끄고 기록한다. 12-23에는 맞았다.
- **12-24 결과: 통과.** `f005_0` tape/plan 0.950, `b005_0` 0.975 (12-23 0.05 m/s는 0.48). tape/odom 0.969 / 0.994.
- **관문을 통과 못 했을 때 4절만 하는 방법**: 회전 응답과 odom yaw는 12-23 컨트롤러로도 잴 수 있다(명령의 약 0.5배로 돈다). 4절 명령을 그대로 쓰고, 기록 표 메모에 `12-23 컨트롤러`라고 적는다. 3·5·6·7절은 하지 않는다.

---

## 3. 직진 계단 (25분, 14회)

- 속도마다 앞 → 뒤를 한 쌍으로 2번(Husky는 출발점 근처를 오간다). 속도 순서 0.15 → 0.05 → 0.30 → 0.02.
- 시간: 0.15는 3 s(45 cm), 0.05는 4 s(20 cm), 0.30은 2 s(60 cm), 0.02는 5 s(10 cm). 예상 이동은 ②③을 넣어도 v × 시간과 같다. **고친 컨트롤러라 실제 이동이 12-23의 두 배다**(0.30은 30 → 60 cm).
- 0.02 m/s는 저속 데드밴드를 본다. 12-23에는 Twist 약 0.01 m/s 아래에서 바퀴가 섰다. 고친 뒤에는 약 0.005로 줄어야 한다(예상). 0.02에서 안 움직이거나 덜 가도 그대로 기록한다.
- 한 회차 약 1분 30초(준비 2.5 s + 0 1 s + 이동 + 0 2 s + 정지 1 s + 줄자 두 번).
- 출발점에서 밀려 줄자 범위를 벗어날 것 같으면 스크립트로 되돌린다: `python3 $HS step --v -0.05 --dur 2 --name move1 --bag --out $O`(뒤로 10 cm, 앞으로는 `--v 0.05`). 두 번째부터 `move2`, `move3`…. `move` 회차는 분석에서 빠진다. 줄자 입력은 그냥 Enter.

### 3-1. 0.15 m/s × 3 s (예상 45 cm)

**1/14 `f015_1`** 앞 0.15 m/s × 3 s
```bash
python3 $HS step --v 0.15 --dur 3 --name f015_1 --bag --out $O
```
→ `step v +0.15 m/s for 3.0 s -> about +0.450 m, +0.0 deg, guard 1.6 x plan + 0.10 m / 10 deg` → 출발 cm + Enter → `stopped (completed)` → 도착 cm + Enter

**2/14 `b015_1`** 뒤 0.15 m/s × 3 s
```bash
python3 $HS step --v -0.15 --dur 3 --name b015_1 --bag --out $O
```
→ `step v -0.15 m/s for 3.0 s -> about -0.450 m, +0.0 deg, guard ...` → 출발 cm + Enter → `stopped (completed)` → 도착 cm + Enter

**3/14 `f015_2`** 앞 0.15 m/s × 3 s
```bash
python3 $HS step --v 0.15 --dur 3 --name f015_2 --bag --out $O
```
→ `... about +0.450 m ...` → 출발 cm + Enter → `stopped (completed)` → 도착 cm + Enter

**4/14 `b015_2`** 뒤 0.15 m/s × 3 s
```bash
python3 $HS step --v -0.15 --dur 3 --name b015_2 --bag --out $O
```
→ `... about -0.450 m ...` → 출발 cm + Enter → `stopped (completed)` → 도착 cm + Enter

### 3-2. 0.05 m/s × 4 s (예상 20 cm)

**5/14 `f005_1`** 앞 0.05 m/s × 4 s
```bash
python3 $HS step --v 0.05 --dur 4 --name f005_1 --bag --out $O
```
→ `step v +0.05 m/s for 4.0 s -> about +0.200 m, +0.0 deg, guard ...` → 출발 cm + Enter → `stopped (completed)` → 도착 cm + Enter

**6/14 `b005_1`** 뒤 0.05 m/s × 4 s
```bash
python3 $HS step --v -0.05 --dur 4 --name b005_1 --bag --out $O
```
→ `... about -0.200 m ...` → 출발 cm + Enter → `stopped (completed)` → 도착 cm + Enter

**7/14 `f005_2`** 앞 0.05 m/s × 4 s
```bash
python3 $HS step --v 0.05 --dur 4 --name f005_2 --bag --out $O
```
→ `... about +0.200 m ...` → 출발 cm + Enter → `stopped (completed)` → 도착 cm + Enter

**8/14 `b005_2`** 뒤 0.05 m/s × 4 s
```bash
python3 $HS step --v -0.05 --dur 4 --name b005_2 --bag --out $O
```
→ `... about -0.200 m ...` → 출발 cm + Enter → `stopped (completed)` → 도착 cm + Enter

### 3-3. 0.30 m/s × 2 s (예상 60 cm)

오늘 가장 빠른 직진이다(실제 0.30 m/s, 12-23의 두 배). T2 앞 사람이 준비한다.

**9/14 `f030_1`** 앞 0.30 m/s × 2 s
```bash
python3 $HS step --v 0.30 --dur 2 --name f030_1 --bag --out $O
```
→ `step v +0.30 m/s for 2.0 s -> about +0.600 m, +0.0 deg, guard ...` → 출발 cm + Enter → `stopped (completed)` → 도착 cm + Enter

**10/14 `b030_1`** 뒤 0.30 m/s × 2 s
```bash
python3 $HS step --v -0.30 --dur 2 --name b030_1 --bag --out $O
```
→ `... about -0.600 m ...` → 출발 cm + Enter → `stopped (completed)` → 도착 cm + Enter

**11/14 `f030_2`** 앞 0.30 m/s × 2 s
```bash
python3 $HS step --v 0.30 --dur 2 --name f030_2 --bag --out $O
```
→ `... about +0.600 m ...` → 출발 cm + Enter → `stopped (completed)` → 도착 cm + Enter

**12/14 `b030_2`** 뒤 0.30 m/s × 2 s
```bash
python3 $HS step --v -0.30 --dur 2 --name b030_2 --bag --out $O
```
→ `... about -0.600 m ...` → 출발 cm + Enter → `stopped (completed)` → 도착 cm + Enter

### 3-4. 0.02 m/s × 5 s (예상 10 cm, 데드밴드)

**13/14 `f002_1`** 앞 0.02 m/s × 5 s
```bash
python3 $HS step --v 0.02 --dur 5 --name f002_1 --bag --out $O
```
→ `step v +0.02 m/s for 5.0 s -> about +0.100 m, +0.0 deg, guard ...` → 출발 cm + Enter → `stopped (completed)` → 도착 cm + Enter

**14/14 `b002_1`** 뒤 0.02 m/s × 5 s
```bash
python3 $HS step --v -0.02 --dur 5 --name b002_1 --bag --out $O
```
→ `... about -0.100 m ...` → 출발 cm + Enter → `stopped (completed)` → 도착 cm + Enter

3절 끝나면 (T3):
```bash
python3 $HS summary --out $O | tail -16
```
→ 같은 속도 회차끼리 `tape/od`가 ±5 % 안이면 정상. 한 회차만 크게 다르면 그 회차 이름과 이유(줄자 읽기, 미끄럼)를 메모하고 그 회차만 이름 끝에 `r`을 붙여 한 번 더 한다(예: `--name b030_2r`).

**12-24 결과: 14회 모두 completed.**
- tape/plan: 0.05 m/s 0.950–0.975, 0.15 1.000(4회), 0.30 1.000–1.025, 0.02 1.000.
- tape/odom: 0.05 0.97–1.00, 0.15 1.014–1.016, 0.30 1.01–1.04, 0.02 1.04. 0.02의 1.04는 10 cm 중 4 mm라 줄자 눈금(0.5 cm) 안이다.
- 0.02 m/s도 10 cm 다 갔다(데드밴드 문제 없음).
- 계단 응답 fit(12절)은 지연 30–40 ms, τ 5–20 ms로 12-23과 같다.

---

## 4. 제자리 회전 (35분, 26회)

**12-24: 이 절은 안 했다**(앞·뒤 지시점·가로 줄자 준비 없이 직진 확인만 하기로 함). [experi_261224_husky](experi_261224_husky.md) 4절에서 한다.

### 4-0. 가로 줄자 깔기

1. Husky가 3절 출발점 근처에 서 있는 채로 한다. 움직이지 않는다.
2. 앞 지시점 바로 밑 바닥에 가로 줄자 하나를 놓는다:
   - Husky 진행 방향에 직각. 앞뒤 줄자와 삼각자로 직각을 맞춘다.
   - **눈금이 Husky 왼쪽으로 커지게** 놓는다(Husky 뒤에 서서 앞을 볼 때 왼쪽).
   - 앞 지시점이 **50 cm 근처**를 가리키게 한다.
   - 테이프로 고정한다.
3. 뒤 지시점 밑에도 같게 놓는다. 방향(왼쪽으로 커짐)이 앞과 같고, 50 cm 근처를 가리키게 한다.
4. 앞·뒤 지시점 눈금 차가 1 cm 안인지 본다. 두 줄자가 평행하고, 같은 눈금이 Husky 중심선에 오는지 확인하는 것이다. 벗어나면 줄자를 옮긴다.
5. 왼쪽으로 돌면 앞 눈금이 커지고 뒤 눈금이 작아진다. 26°면 지시점이 약 ±23 cm 움직이므로 20–80 cm 범위가 줄자 위에 있어야 한다.
6. 돈 뒤에는 지시점 끝이 줄자에서 안쪽(Husky 쪽)으로 몇 cm 떨어진다. 삼각자를 줄자에 직각으로 대고 지시점 끝에서 줄자로 내려 읽는다(0.5 cm 단위면 충분). 회전 중에 바퀴가 가로 줄자를 밟지는 않는다.

**회차 진행 (`--meas floor2`, 4절 공통)**
1. T3에 명령을 붙여 넣는다 → 첫 줄 `step w ... -> about +0.000 m, +22.9 deg (left turn), guard ...`.
2. `FRONT tape START [cm] (under the front pointer) >`에 앞 지시점 눈금 숫자만 + Enter.
3. `REAR tape START [cm] (under the rear pointer), then Enter = start ... >`에 뒤 지시점 눈금 숫자만 + Enter → 2.5 s 뒤 0 1 s, 그다음 돈다.
4. 멈추면 `stopped (completed). odom: ... yaw +xx.xx deg; commanded +0.000 m, +xx.x deg` → `FRONT tape END [cm] >`에 앞 눈금, `REAR tape END [cm] >`에 뒤 눈금.
5. `floor yaw ... deg, odom yaw ... deg -> odom / floor ..., floor / plan ...; centre shift ... cm` 줄이 나오면 그 회차 끝. 기록 표에 바닥°·odom°·odom/floor를 적는다.
- 다음 회차의 START는 방금 회차의 END와 같은 눈금이다. 다시 읽어서 친다(움직였을 수 있다).

### 4-1. 방향 확인 (0.10 rad/s × 2 s, 약 11°)

**`l010_0`** 왼쪽 0.10 rad/s × 2 s
```bash
python3 $HS step --w 0.10 --dur 2 --name l010_0 --bag --meas floor2 --floor_L $FL --out $O
```
→ `step w +0.10 rad/s for 2.0 s -> about +0.000 m, +11.5 deg (left turn), guard 1.6 x plan + 0.10 m / 10 deg` → 앞 cm + Enter, 뒤 cm + Enter → `stopped (completed)` → 앞 cm, 뒤 cm → `floor yaw ...`

**`r010_0`** 오른쪽 0.10 rad/s × 2 s
```bash
python3 $HS step --w -0.10 --dur 2 --name r010_0 --bag --meas floor2 --floor_L $FL --out $O
```
→ `step w -0.10 rad/s for 2.0 s -> about +0.000 m, -11.5 deg (right turn), guard ...` → 앞, 뒤 → `stopped (completed)` → 앞, 뒤 → `floor yaw ...`

판정:
- `l010_0`에서 Husky가 **위에서 볼 때 반시계(왼쪽)**로 돌고, 앞 눈금이 커지고 뒤 눈금이 작아져야 한다. `floor yaw`가 +.
  - 바닥 yaw가 −면서 Husky는 왼쪽으로 돌았으면 가로 줄자 방향이 반대다. 두 줄자를 뒤집어 놓는다(4-0). 이 두 회차는 메모만 하고 계속한다.
  - Husky가 오른쪽으로 돌았으면 T2 Ctrl+C로 끄고 기록한다(회전 부호가 반대).
- **`odom yaw`를 본다.** 바닥 yaw와 부호가 같고 0이 아니어야 한다.
  - `odom / floor`가 0.8–1.25면 odom yaw가 대략 맞다.
  - odom yaw가 ±0.5° 안(거의 0)이면 odom이 회전을 못 본다. 안전장치가 회전에 안 듣는다. 계속하되 T3 앞 사람이 눈으로 본다(45° 넘게 돌면 Ctrl+C). 기록 표에 적는다.
  - `abort: odom yaw ...`가 나오면(odom yaw가 계획의 1.6배 + 10°를 넘음) 멈춘 자리에서 바닥 눈금만 읽고 기록한다. 4절은 0.05·0.10만 하고 5절로 간다.
- 거의 안 돌면(바닥 yaw 2° 미만) 기록하고 4-2(0.05)는 건너뛰고 4-3(0.10)부터 한다.

### 4-2. 0.05 rad/s × 4 s (예상 11.5°)

스키드 조향은 느린 회전에서 바퀴가 옆으로 끌리는 힘을 못 이겨 덜 돌 수 있다. 덜 돌아도 그대로 기록한다.

**1/24 `l005_1`** 왼쪽 0.05 rad/s × 4 s
```bash
python3 $HS step --w 0.05 --dur 4 --name l005_1 --bag --meas floor2 --floor_L $FL --out $O
```
→ `step w +0.05 rad/s for 4.0 s -> about +0.000 m, +11.5 deg (left turn), guard ...` → 앞, 뒤 → `stopped (completed)` → 앞, 뒤

**2/24 `r005_1`** 오른쪽 0.05 rad/s × 4 s
```bash
python3 $HS step --w -0.05 --dur 4 --name r005_1 --bag --meas floor2 --floor_L $FL --out $O
```
→ `... -11.5 deg (right turn) ...` → 앞, 뒤 → `stopped (completed)` → 앞, 뒤

**3/24 `l005_2`** 왼쪽 0.05 rad/s × 4 s
```bash
python3 $HS step --w 0.05 --dur 4 --name l005_2 --bag --meas floor2 --floor_L $FL --out $O
```
→ `... +11.5 deg (left turn) ...` → 앞, 뒤 → `stopped (completed)` → 앞, 뒤

**4/24 `r005_2`** 오른쪽 0.05 rad/s × 4 s
```bash
python3 $HS step --w -0.05 --dur 4 --name r005_2 --bag --meas floor2 --floor_L $FL --out $O
```
→ `... -11.5 deg (right turn) ...` → 앞, 뒤 → `stopped (completed)` → 앞, 뒤

**5/24 `l005_3`** 왼쪽 0.05 rad/s × 4 s
```bash
python3 $HS step --w 0.05 --dur 4 --name l005_3 --bag --meas floor2 --floor_L $FL --out $O
```
→ `... +11.5 deg (left turn) ...` → 앞, 뒤 → `stopped (completed)` → 앞, 뒤

**6/24 `r005_3`** 오른쪽 0.05 rad/s × 4 s
```bash
python3 $HS step --w -0.05 --dur 4 --name r005_3 --bag --meas floor2 --floor_L $FL --out $O
```
→ `... -11.5 deg (right turn) ...` → 앞, 뒤 → `stopped (completed)` → 앞, 뒤

### 4-3. 0.10 rad/s × 4 s (예상 22.9°)

**7/24 `l010_1`** 왼쪽 0.10 rad/s × 4 s
```bash
python3 $HS step --w 0.10 --dur 4 --name l010_1 --bag --meas floor2 --floor_L $FL --out $O
```
→ `step w +0.10 rad/s for 4.0 s -> about +0.000 m, +22.9 deg (left turn), guard ...` → 앞, 뒤 → `stopped (completed)` → 앞, 뒤

**8/24 `r010_1`** 오른쪽 0.10 rad/s × 4 s
```bash
python3 $HS step --w -0.10 --dur 4 --name r010_1 --bag --meas floor2 --floor_L $FL --out $O
```
→ `... -22.9 deg (right turn) ...` → 앞, 뒤 → `stopped (completed)` → 앞, 뒤

**9/24 `l010_2`** 왼쪽 0.10 rad/s × 4 s
```bash
python3 $HS step --w 0.10 --dur 4 --name l010_2 --bag --meas floor2 --floor_L $FL --out $O
```
→ `... +22.9 deg (left turn) ...` → 앞, 뒤 → `stopped (completed)` → 앞, 뒤

**10/24 `r010_2`** 오른쪽 0.10 rad/s × 4 s
```bash
python3 $HS step --w -0.10 --dur 4 --name r010_2 --bag --meas floor2 --floor_L $FL --out $O
```
→ `... -22.9 deg (right turn) ...` → 앞, 뒤 → `stopped (completed)` → 앞, 뒤

**11/24 `l010_3`** 왼쪽 0.10 rad/s × 4 s
```bash
python3 $HS step --w 0.10 --dur 4 --name l010_3 --bag --meas floor2 --floor_L $FL --out $O
```
→ `... +22.9 deg (left turn) ...` → 앞, 뒤 → `stopped (completed)` → 앞, 뒤

**12/24 `r010_3`** 오른쪽 0.10 rad/s × 4 s
```bash
python3 $HS step --w -0.10 --dur 4 --name r010_3 --bag --meas floor2 --floor_L $FL --out $O
```
→ `... -22.9 deg (right turn) ...` → 앞, 뒤 → `stopped (completed)` → 앞, 뒤

### 4-4. 0.20 rad/s × 2 s (예상 22.9°)

**13/24 `l020_1`** 왼쪽 0.20 rad/s × 2 s
```bash
python3 $HS step --w 0.20 --dur 2 --name l020_1 --bag --meas floor2 --floor_L $FL --out $O
```
→ `step w +0.20 rad/s for 2.0 s -> about +0.000 m, +22.9 deg (left turn), guard ...` → 앞, 뒤 → `stopped (completed)` → 앞, 뒤

**14/24 `r020_1`** 오른쪽 0.20 rad/s × 2 s
```bash
python3 $HS step --w -0.20 --dur 2 --name r020_1 --bag --meas floor2 --floor_L $FL --out $O
```
→ `... -22.9 deg (right turn) ...` → 앞, 뒤 → `stopped (completed)` → 앞, 뒤

**15/24 `l020_2`** 왼쪽 0.20 rad/s × 2 s
```bash
python3 $HS step --w 0.20 --dur 2 --name l020_2 --bag --meas floor2 --floor_L $FL --out $O
```
→ `... +22.9 deg (left turn) ...` → 앞, 뒤 → `stopped (completed)` → 앞, 뒤

**16/24 `r020_2`** 오른쪽 0.20 rad/s × 2 s
```bash
python3 $HS step --w -0.20 --dur 2 --name r020_2 --bag --meas floor2 --floor_L $FL --out $O
```
→ `... -22.9 deg (right turn) ...` → 앞, 뒤 → `stopped (completed)` → 앞, 뒤

**17/24 `l020_3`** 왼쪽 0.20 rad/s × 2 s
```bash
python3 $HS step --w 0.20 --dur 2 --name l020_3 --bag --meas floor2 --floor_L $FL --out $O
```
→ `... +22.9 deg (left turn) ...` → 앞, 뒤 → `stopped (completed)` → 앞, 뒤

**18/24 `r020_3`** 오른쪽 0.20 rad/s × 2 s
```bash
python3 $HS step --w -0.20 --dur 2 --name r020_3 --bag --meas floor2 --floor_L $FL --out $O
```
→ `... -22.9 deg (right turn) ...` → 앞, 뒤 → `stopped (completed)` → 앞, 뒤

### 4-5. 0.30 rad/s × 1.5 s (예상 25.8°)

오늘 가장 빠른 회전이다. Ctrl+C로 멈추면 약 5° 더 돈다.

**19/24 `l030_1`** 왼쪽 0.30 rad/s × 1.5 s
```bash
python3 $HS step --w 0.30 --dur 1.5 --name l030_1 --bag --meas floor2 --floor_L $FL --out $O
```
→ `step w +0.30 rad/s for 1.5 s -> about +0.000 m, +25.8 deg (left turn), guard ...` → 앞, 뒤 → `stopped (completed)` → 앞, 뒤

**20/24 `r030_1`** 오른쪽 0.30 rad/s × 1.5 s
```bash
python3 $HS step --w -0.30 --dur 1.5 --name r030_1 --bag --meas floor2 --floor_L $FL --out $O
```
→ `... -25.8 deg (right turn) ...` → 앞, 뒤 → `stopped (completed)` → 앞, 뒤

**21/24 `l030_2`** 왼쪽 0.30 rad/s × 1.5 s
```bash
python3 $HS step --w 0.30 --dur 1.5 --name l030_2 --bag --meas floor2 --floor_L $FL --out $O
```
→ `... +25.8 deg (left turn) ...` → 앞, 뒤 → `stopped (completed)` → 앞, 뒤

**22/24 `r030_2`** 오른쪽 0.30 rad/s × 1.5 s
```bash
python3 $HS step --w -0.30 --dur 1.5 --name r030_2 --bag --meas floor2 --floor_L $FL --out $O
```
→ `... -25.8 deg (right turn) ...` → 앞, 뒤 → `stopped (completed)` → 앞, 뒤

**23/24 `l030_3`** 왼쪽 0.30 rad/s × 1.5 s
```bash
python3 $HS step --w 0.30 --dur 1.5 --name l030_3 --bag --meas floor2 --floor_L $FL --out $O
```
→ `... +25.8 deg (left turn) ...` → 앞, 뒤 → `stopped (completed)` → 앞, 뒤

**24/24 `r030_3`** 오른쪽 0.30 rad/s × 1.5 s
```bash
python3 $HS step --w -0.30 --dur 1.5 --name r030_3 --bag --meas floor2 --floor_L $FL --out $O
```
→ `... -25.8 deg (right turn) ...` → 앞, 뒤 → `stopped (completed)` → 앞, 뒤

4절 끝나면 (T3):
```bash
python3 $HS summary --out $O | tail -26
```
→ `yaw`(odom)와 `floor` 열을 본다. 같은 속도·방향끼리 `floor`가 ±10 % 안이면 정상. 한 회차만 크게 다르면 그 회차만 이름 끝에 `r`을 붙여 한 번 더 한다(예: `--name r030_3r`).

### 4-6. 방향 되돌리기, 가로 줄자 치우기

- 앞 눈금 − 뒤 눈금이 4-0의 처음 값과 2 cm 넘게 다르면 Husky가 약 1° 넘게 돌아가 있다. 이대로 5절(1.2 m)을 가면 옆 지시점이 앞뒤 줄자에서 2 cm 넘게 벗어난다. 아래로 되돌린다(`move` 회차는 분석에서 빠진다):
```bash
python3 $HS step --w 0.05 --dur 1 --name move11 --bag --meas floor2 --floor_L $FL --out $O
```
  → 왼쪽으로 약 2.9°. 오른쪽으로는 `--w -0.05`. 앞·뒤 눈금을 읽어 치고, 차가 처음 값 ±1 cm 안이 될 때까지 `move12`, `move13`…으로 한다(작게 맞추려면 `--dur 0.5`).
- **가로 줄자 2개를 치운다**(5·6절에서 앞바퀴가 밟는다). 앞·뒤 지시점은 붙여 둔다.
- 옆 지시점이 앞뒤 줄자 위에 있는지 본다. 벗어났으면 앞뒤 줄자를 옆 지시점 밑으로 옮겨 다시 고정한다(5절은 상대 이동만 잰다).

---

## 5. 긴 직진 (10분, 4회)

**12-24: 안 했다**(앞으로 1.2 m 가면 로봇 PC 케이블이 당겨짐). [experi_261224_husky](experi_261224_husky.md) 3절에서 한다(케이블 확인 포함). 3·6절 직진 회차의 자이로 적분으로 본 휘어짐은 약 0.4°/m, 0.6 m에서 옆 0.3 cm 미만이다(12절).

0.20 m/s × 6 s = 1.2 m. 12-23에는 odom의 옆·yaw가 늘 0.000이라 직진이 휘는지 볼 수 없었다. 오늘은 줄자 이동 + 옆 눈금(손) + 자이로(bag)로 본다.

**옆 눈금 읽는 법 (`--meas tape_lat`)**
1. 30 cm 자를 앞뒤 줄자에 직각으로, 옆 지시점 끝에 댄다.
2. **줄자의 오른쪽 가장자리**(Husky 뒤에 서서 앞을 볼 때 오른쪽 가장자리)에서 지시점 끝까지 거리를 cm로 읽는다.
   - 지시점이 그 가장자리보다 왼쪽이면 +, 오른쪽이면 −.
   - 줄자가 Husky의 어느 쪽에 있어도 Husky가 왼쪽으로 가면 커진다.
3. 회차 순서: `lateral START >` → `tape START >`(Enter = 출발) → 멈춤 → `tape END >` → `lateral END >` → `tape ..., tape / plan ...`, `lateral shift ... cm (+ = left), odom lateral ... cm`.
- 앞 1.6 m가 비어 있는지, 케이블이 1.2 m 여유가 있는지 한 번 더 본다.

**1/4 `f020d_1`** 앞 0.20 m/s × 6 s
```bash
python3 $HS step --v 0.20 --dur 6 --name f020d_1 --bag --meas tape_lat --out $O
```
→ `step v +0.20 m/s for 6.0 s -> about +1.200 m, +0.0 deg, guard 1.6 x plan + 0.10 m / 10 deg` → 옆 cm + Enter, 출발 cm + Enter → `stopped (completed)` → 도착 cm + Enter, 옆 cm + Enter → `tape ...`, `lateral shift ...`

**2/4 `b020d_1`** 뒤 0.20 m/s × 6 s
```bash
python3 $HS step --v -0.20 --dur 6 --name b020d_1 --bag --meas tape_lat --out $O
```
→ `... about -1.200 m ...` → 옆, 출발 → `stopped (completed)` → 도착, 옆

**3/4 `f020d_2`** 앞 0.20 m/s × 6 s
```bash
python3 $HS step --v 0.20 --dur 6 --name f020d_2 --bag --meas tape_lat --out $O
```
→ `... about +1.200 m ...` → 옆, 출발 → `stopped (completed)` → 도착, 옆

**4/4 `b020d_2`** 뒤 0.20 m/s × 6 s
```bash
python3 $HS step --v -0.20 --dur 6 --name b020d_2 --bag --meas tape_lat --out $O
```
→ `... about -1.200 m ...` → 옆, 출발 → `stopped (completed)` → 도착, 옆

- 옆으로 5 cm 넘게 벗어나면 기록한다. 그대로 다음 회차를 한다(뒤로 가면 대략 되돌아온다).
- `odom lateral`은 0.0으로 나올 수 있다(좌우 바퀴 값이 같으면 odom은 휘는 것을 못 본다). 손 값과 자이로가 기준이다.

---

## 6. P 제어 정지 (10분, 4회)

운반 task의 베이스 P 제어(남은 거리 × 1.5, 최고 0.25 m/s, 20 Hz)를 odom으로 돌린다. 고친 컨트롤러로 실물에서 몇 cm 안에 서는지 본다.
- 12-23은 명령의 0.5배로 움직여 안전장치를 2.5배까지 늘려야 했다. 오늘은 기본값 1.3배 + 5 cm 그대로다.
- `--odom_scale 1.0`을 쓴다(12-23 줄자/odom = 1.000).

| | 12-23 (고치기 전, `--cmd_guard 2.5`) | 오늘 예상 (계산값, 측정 전) |
|---|---|---|
| 정지 오차 | odom −5.3 ~ −5.5 mm, 6회 모두 덜 감 | 예상: −3 ~ −4 mm (Twist 기준 데드밴드가 약 0.005로 반) |
| 1 cm 안 도착 | 4.6 s (30 cm), 6.2 s (50 cm) | 예상: 약 2.0 s (30 cm), 2.8 s (50 cm) (sim 중심 모델 값) |

회차 진행은 2-2와 같다(`--meas tape`). 출발 cm + Enter → 약 14 s 뒤(bag 준비 2.5 s + 0 1 s + 제어 8 s + 0 2 s) `stopped (completed)` → 도착 cm + Enter.

**1/4 `p030f_1`** 목표 앞 30 cm
```bash
python3 $HS pgoal --d 0.30 --odom_scale 1.0 --name p030f_1 --bag --out $O
```
→ `pgoal d +0.30 m on /odom x 1.000, 8.0 s, |v| <= 0.25, guard 1.3 d + 0.05 = 0.44 m`

**2/4 `p030b_1`** 목표 뒤 30 cm
```bash
python3 $HS pgoal --d -0.30 --odom_scale 1.0 --name p030b_1 --bag --out $O
```
→ `pgoal d -0.30 m on /odom x 1.000, 8.0 s, |v| <= 0.25, guard 1.3 d + 0.05 = 0.44 m`

**3/4 `p050f_1`** 목표 앞 50 cm
```bash
python3 $HS pgoal --d 0.50 --odom_scale 1.0 --name p050f_1 --bag --out $O
```
→ `pgoal d +0.50 m on /odom x 1.000, 8.0 s, |v| <= 0.25, guard 1.3 d + 0.05 = 0.70 m`

**4/4 `p050b_1`** 목표 뒤 50 cm
```bash
python3 $HS pgoal --d -0.50 --odom_scale 1.0 --name p050b_1 --bag --out $O
```
→ `pgoal d -0.50 m on /odom x 1.000, 8.0 s, |v| <= 0.25, guard 1.3 d + 0.05 = 0.70 m`

- 정지 오차 = 줄자 이동 − 목표(cm, 진행 방향 기준, 음수 = 덜 감). 11절 6절 표에 적는다. 1 cm 안이면 운반 task 성공 기준 안이다.
- `abort: commanded distance ...`가 나오면 고친 컨트롤러에서도 명령보다 덜 가는 것이다. 남은 회차는 하지 않고 기록한다.
- **12-24 결과: 4회 모두 completed, 안전장치 안 걸림.**
  - 정지 오차: odom −2.2 ~ −2.5 mm(12-23 −5.3 ~ −5.5), 줄자 −0.5 ~ −1.0 cm(0.5 cm 눈금). 4회 모두 덜 갔다(넘어간 회차 없음).
  - 1 cm 안 도착 2.05 s(30 cm), 2.85 s(50 cm). 예상 2.0 / 2.8 s와 맞다. 완전 정지 2.85 / 3.7 s.
  - P 명령이 약 0.0035 m/s로 줄었을 때 바퀴가 섰다. 오차 ≈ 0.0035 / 1.5 = 2.3 mm.

---

## 7. 곡선 (12분, 8회)

**12-24: 안 했다**(회전 확인 뒤에 한다). [experi_261224_husky](experi_261224_husky.md) 5절에서 한다.

전진 0.15 m/s + 회전 ±0.15 rad/s × 3 s(반지름 1 m, 45 cm, 25.8°). 앞으로 곡선을 간 뒤 같은 곡선을 거꾸로 되짚어(v, w 둘 다 부호 반대) 제자리로 돌아온다. 손 측정은 없다(`--meas none`, Enter = 시작). odom과 자이로만 쓴다.

- **먼저 바닥 줄자를 모두 치운다**(곡선에서 바퀴가 앞뒤 줄자를 밟는다). 지시점은 그대로 둬도 된다.
- Husky 앞 0.6 m, 왼쪽·오른쪽 0.3 m가 비어 있는지 본다.
- 되짚는 회차(`b`)는 화면에 반대 방향 회전(`right turn` / `left turn`)으로 나온다. 뒤로 가면서 돌아오는 것이라 맞다.

**1/8 `a15fl_1`** 앞 + 왼쪽
```bash
python3 $HS step --v 0.15 --w 0.15 --dur 3 --name a15fl_1 --bag --meas none --out $O
```
→ `step v +0.15 m/s + w +0.15 rad/s for 3.0 s -> about +0.450 m, +25.8 deg (left turn), guard ...` → `Enter = start, Ctrl+C = cancel >`에 Enter → `stopped (completed). odom: forward ..., lateral ..., yaw ...`

**2/8 `a15bl_1`** 뒤로 되짚기 (1/8을 거꾸로)
```bash
python3 $HS step --v -0.15 --w -0.15 --dur 3 --name a15bl_1 --bag --meas none --out $O
```
→ `step v -0.15 m/s + w -0.15 rad/s for 3.0 s -> about -0.450 m, -25.8 deg (right turn), guard ...` → Enter → `stopped (completed)`

**3/8 `a15fr_1`** 앞 + 오른쪽
```bash
python3 $HS step --v 0.15 --w -0.15 --dur 3 --name a15fr_1 --bag --meas none --out $O
```
→ `... +0.450 m, -25.8 deg (right turn) ...` → Enter → `stopped (completed)`

**4/8 `a15br_1`** 뒤로 되짚기 (3/8을 거꾸로)
```bash
python3 $HS step --v -0.15 --w 0.15 --dur 3 --name a15br_1 --bag --meas none --out $O
```
→ `... -0.450 m, +25.8 deg (left turn) ...` → Enter → `stopped (completed)`

**5/8 `a15fl_2`** 앞 + 왼쪽
```bash
python3 $HS step --v 0.15 --w 0.15 --dur 3 --name a15fl_2 --bag --meas none --out $O
```
→ `... +0.450 m, +25.8 deg (left turn) ...` → Enter → `stopped (completed)`

**6/8 `a15bl_2`** 뒤로 되짚기
```bash
python3 $HS step --v -0.15 --w -0.15 --dur 3 --name a15bl_2 --bag --meas none --out $O
```
→ `... -0.450 m, -25.8 deg (right turn) ...` → Enter → `stopped (completed)`

**7/8 `a15fr_2`** 앞 + 오른쪽
```bash
python3 $HS step --v 0.15 --w -0.15 --dur 3 --name a15fr_2 --bag --meas none --out $O
```
→ `... +0.450 m, -25.8 deg (right turn) ...` → Enter → `stopped (completed)`

**8/8 `a15br_2`** 뒤로 되짚기
```bash
python3 $HS step --v -0.15 --w 0.15 --dur 3 --name a15br_2 --bag --meas none --out $O
```
→ `... -0.450 m, +25.8 deg (left turn) ...` → Enter → `stopped (completed)`

- 한 쌍(앞 + 되짚기) 뒤 Husky가 출발점에서 10 cm 넘게 벗어나 있으면 메모한다. 그 차이가 곡선 응답의 비대칭이다.

---

## 8. 끝내기

T3:
```bash
python3 $HS summary --out $O
```
→ 회차 전부(시험 실행 포함 약 60줄). 화면을 사진으로 남긴다.

T2에서 **Ctrl+C**(HuskyMove 취소) → `Goal canceled` 류의 줄. 그다음 T1에서 Ctrl+C.

- 고친 컨트롤러는 `~/jw_ws`에 그대로 남는다(다음 세션도 이것을 쓴다). 12-23 컨트롤러로 돌리려면 0-1 되돌리기 블록.

---

## 9. 5070으로 옮기기 (10분)

로봇 PC (아무 터미널, 5070 비밀번호는 `echo ok`에서 한 번):
```bash
D=dyros@147.46.148.135
SSH="ssh -p 50020 -o ControlMaster=auto -o ControlPath=$HOME/.ssh/cm-%r@%h:%p -o ControlPersist=30m"
E=/home/dyros/etri_ws/src/fr3_husky_etri/data/robot_261223
B=/home/dyros/bags/robot_261223
$SSH $D echo ok
$SSH $D mkdir -p $E/husky_sysid $E/ros_logs $B
rsync -av --partial -e "$SSH" ~/jw_ws/bags/husky_sysid_261223 $D:$B/
rsync -av --exclude 'bag' --exclude '*_record.log' -e "$SSH" ~/jw_ws/bags/husky_sysid_261223/ $D:$E/husky_sysid/
find ~/.ros/log -mindepth 1 -maxdepth 1 -newermt "$(date +%F) 00:00" -print0 | xargs -0 -I{} rsync -av -e "$SSH" {} $D:$E/ros_logs/
$SSH $D "ls $B/husky_sysid_261223 | wc -l; ls $E/husky_sysid | wc -l"
ls ~/jw_ws/bags/husky_sysid_261223 | wc -l
```
→ 마지막 세 숫자가 같다(회차 폴더 수 + `tape.csv` + `meas.csv`). 다 했으면 시험 실행 2 + 2절 2 + 3절 14 + 4절 26 + 5절 4 + 6절 4 + 7절 8 = 60폴더라 `62`. `move`·`r` 회차를 했으면 그만큼 더.
- 12-24는 `dry1` + 2절 2 + 3절 14 + 6절 4 = 21폴더라 `23`이었다.
- bag은 `$B`(저장소 밖), 명령 CSV·meta·tape.csv·meas.csv는 etri `data/robot_261223/husky_sysid/`로 간다.
- 비밀번호를 다시 묻지 않게 `ControlPersist=30m`로 연결을 30분 열어 둔다. 30분이 지나면 `$SSH $D echo ok`에서 다시 한 번 친다.
- 기록 표(11절) 사진, 0-1 빌드 끝 화면, 0-2 출력, 1-2 `check` 출력 사진도 5070으로 보낸다.

---

## 10. 수동 방법 (스크립트가 안 될 때만)

스크립트가 에러로 시작하지 않으면 아래로 같은 회차를 한다. 정지가 수동이라 **T4에 정지 명령을 미리 쳐 두고**, 계단 명령이 끊기면 바로 T4에서 Enter를 친다. 수동에는 계획 안전장치가 없다. 2절 관문을 통과한 뒤에만 쓴다.

T4 (미리 쳐 두고 Enter는 필요할 때만):
```bash
ros2 topic pub -r 20 --times 20 /cmd_vel geometry_msgs/msg/Twist "{}"
```
T3, 회차마다 bag을 켜고(같은 줄에서 백그라운드) 계단 → 0 → bag 끄기:
```bash
N=l010_1; V=0.0; W=0.10; T=4
BD=~/jw_ws/bags/husky_sysid_261223/manual_${N}_$(date +%H%M%S)
ros2 bag record -s sqlite3 --include-hidden-topics -o $BD /cmd_vel /dual_fr3_husky/joint_states /odom /odometry/filtered /imu/data /joy /rosout & BP=$!
sleep 3
ros2 topic pub -r 20 --times 20 /cmd_vel geometry_msgs/msg/Twist "{}"
ros2 topic pub -r 20 --times $(python3 -c "print(int(round($T*20)))") /cmd_vel geometry_msgs/msg/Twist "{linear: {x: $V}, angular: {z: $W}}"
ros2 topic pub -r 20 --times 40 /cmd_vel geometry_msgs/msg/Twist "{}"
kill -INT $BP; wait $BP
```
- 회차마다 첫 줄의 `N`, `V`, `W`, `T`만 그 절의 회차대로 바꾼다(뒤로·오른쪽이면 음수). 손 측정 값은 기록 표에 손으로 적는다.
- `ros2 topic pub`는 첫 메시지 전에 구독자를 찾느라 0.1–1 s 늦을 수 있다. 시간 분석은 bag의 `/cmd_vel` 시각으로 하므로 문제없다.

---

## 11. 기록 표

**세션**: 날짜 2026-12-24, 시작 시각 00:19 (`dry1`, 첫 움직임 `f005_0` 00:20, 끝 `p050b_1` 00:29), 바닥 ______, Husky 배터리 ______, `load_gripper` ______, T2 정지 담당 ______, 조이스틱 있음/없음 ______

**0-1 빌드**: `Summary: 1 package finished` ______, 새 `.so` 줄 수 ______, 컨트롤러 (고친 판 / 12-23 판) 고친 판 (로봇 PC a8a4b55)

**0-2 로봇 PC 값**: `wheel_diameter` ______, `max_accel` ______, `max_speed` ______, `io_rate` ______, `wheel_separation_multiplier` ______, `wheel_radius_multiplier` ______, `wheel_encoder_multiplier` ______, `angular.z.max_velocity` ______

**0-3 지시점 거리** `L` = ______ m (12-24 안 잼, 4절 안 함)

**1-2 check**: joint_states ______ Hz, odom ______ Hz, filtered ______ Hz, joy ______ Hz, `/imu/data` ______ Hz, gyro at rest `/imu/data` mean z ______ std ______

**2절 관문**

| 회차 | 출발 cm | 도착 cm | odom m | tape/odom | tape/plan | 판정 (통과 / 12-23 그대로 / 예상 밖) |
|---|---|---|---|---|---|---|
| `f005_0` | 35 | 54 | +0.196 | 0.969 | 0.950 | 통과 |
| `b005_0` | 54 | 34.5 | −0.196 | 0.994 | 0.975 | 통과 |

**3절 직진 계단**

| # | 회차 | 출발 cm | 도착 cm | odom m | tape/odom | tape/plan | 메모 |
|---|---|---|---|---|---|---|---|
| 1 | `f015_1` | 34.5 | 79.5 | +0.444 | 1.014 | 1.000 | |
| 2 | `b015_1` | 79.5 | 34.5 | −0.443 | 1.016 | 1.000 | |
| 3 | `f015_2` | 34.5 | 79.5 | +0.443 | 1.015 | 1.000 | |
| 4 | `b015_2` | 79.5 | 34.5 | −0.444 | 1.014 | 1.000 | |
| 5 | `f005_1` | 34.5 | 53.5 | +0.196 | 0.971 | 0.950 | |
| 6 | `b005_1` | 53.5 | 34.5 | −0.196 | 0.969 | 0.950 | |
| 7 | `f005_2` | 34.5 | 54 | +0.196 | 0.994 | 0.975 | |
| 8 | `b005_2` | 54 | 34.5 | −0.196 | 0.995 | 0.975 | |
| 9 | `f030_1` | 34.5 | 95.5 | +0.593 | 1.028 | 1.017 | |
| 10 | `b030_1` | 95.5 | 35 | −0.595 | 1.017 | 1.008 | |
| 11 | `f030_2` | 35 | 96.5 | +0.592 | 1.039 | 1.025 | |
| 12 | `b030_2` | 96.5 | 36.5 | −0.594 | 1.010 | 1.000 | |
| 13 | `f002_1` | 36.5 | 46.5 | +0.096 | 1.039 | 1.000 | |
| 14 | `b002_1` | 46.5 | 36.5 | −0.096 | 1.039 | 1.000 | |

**4절 제자리 회전** (바닥° = 화면 `floor yaw`, odom° = 화면 `odom yaw`). 12-24 안 함

| # | 회차 | 계획° | 앞 시작 | 뒤 시작 | 앞 끝 | 뒤 끝 | 바닥° | odom° | odom/floor | 메모 |
|---|---|---|---|---|---|---|---|---|---|---|
| 0 | `l010_0` | +11.5 | | | | | | | | |
| 0 | `r010_0` | −11.5 | | | | | | | | |
| 1 | `l005_1` | +11.5 | | | | | | | | |
| 2 | `r005_1` | −11.5 | | | | | | | | |
| 3 | `l005_2` | +11.5 | | | | | | | | |
| 4 | `r005_2` | −11.5 | | | | | | | | |
| 5 | `l005_3` | +11.5 | | | | | | | | |
| 6 | `r005_3` | −11.5 | | | | | | | | |
| 7 | `l010_1` | +22.9 | | | | | | | | |
| 8 | `r010_1` | −22.9 | | | | | | | | |
| 9 | `l010_2` | +22.9 | | | | | | | | |
| 10 | `r010_2` | −22.9 | | | | | | | | |
| 11 | `l010_3` | +22.9 | | | | | | | | |
| 12 | `r010_3` | −22.9 | | | | | | | | |
| 13 | `l020_1` | +22.9 | | | | | | | | |
| 14 | `r020_1` | −22.9 | | | | | | | | |
| 15 | `l020_2` | +22.9 | | | | | | | | |
| 16 | `r020_2` | −22.9 | | | | | | | | |
| 17 | `l020_3` | +22.9 | | | | | | | | |
| 18 | `r020_3` | −22.9 | | | | | | | | |
| 19 | `l030_1` | +25.8 | | | | | | | | |
| 20 | `r030_1` | −25.8 | | | | | | | | |
| 21 | `l030_2` | +25.8 | | | | | | | | |
| 22 | `r030_2` | −25.8 | | | | | | | | |
| 23 | `l030_3` | +25.8 | | | | | | | | |
| 24 | `r030_3` | −25.8 | | | | | | | | |

**5절 긴 직진** (12-24 안 함)

| 회차 | 출발 cm | 도착 cm | tape/plan | 옆 시작 cm | 옆 끝 cm | 옆 이동 cm | odom yaw° | 메모 |
|---|---|---|---|---|---|---|---|---|
| `f020d_1` | | | | | | | | |
| `b020d_1` | | | | | | | | |
| `f020d_2` | | | | | | | | |
| `b020d_2` | | | | | | | | |

**6절 P 제어 정지** (정지 오차는 진행 방향 기준, 음수 = 덜 감)

| 회차 | 목표 | 출발 cm | 도착 cm | 줄자 이동 | 정지 오차 (줄자 − 목표) | 상태 (completed / abort) |
|---|---|---|---|---|---|---|
| `p030f_1` | +30 cm | 37 | 66.5 | +29.5 cm | −0.5 cm (odom −2.5 mm) | completed |
| `p030b_1` | −30 cm | 66.5 | 37 | −29.5 cm | −0.5 cm (odom −2.3 mm) | completed |
| `p050f_1` | +50 cm | 37 | 86 | +49.0 cm | −1.0 cm (odom −2.2 mm) | completed |
| `p050b_1` | −50 cm | 86 | 37 | −49.0 cm | −1.0 cm (odom −2.3 mm) | completed |

**7절 곡선** (화면 `stopped` 줄의 odom 값). 12-24 안 함

| 회차 | odom forward m | odom lateral m | odom yaw° | 메모 |
|---|---|---|---|---|
| `a15fl_1` | | | | |
| `a15bl_1` | | | | |
| `a15fr_1` | | | | |
| `a15br_1` | | | | |
| `a15fl_2` | | | | |
| `a15bl_2` | | | | |
| `a15fr_2` | | | | |
| `a15br_2` | | | | |

---

## 12. 세션 뒤 (5070, 결과는 분석 후 기입)

9절 rsync가 끝난 뒤 분석한다. 5070에서 ROS 없이 system `python3`로 된다.

직진·회전·곡선 fit:
```bash
python3 ~/dual_fr3_lab/scripts/tools/mobile_base/husky_sysid_fit.py /home/dyros/bags/robot_261223/husky_sysid_261223 \
  --out /home/dyros/etri_ws/src/fr3_husky_etri/data/robot_261223/husky_sysid/fit
```
출력:
- `linear:` 표(직진 회차별), `yaw:` 표(회전·곡선 회차별)
- 속도·방향별 중앙값(`linear group`, `yaw group`), sim 범위 제안
- `fit/`에 `fit_trials.csv`, `fit_summary.json`, `plots/<회차>.png`(직진), `plots/<회차>_yaw.png`(회전: 명령·기준 yaw 속도·바퀴·자이로·odom), `overview.png`
- 시험 실행(`dry*`)과 `move*` 회차는 표에는 나오고 중앙값·제안에서는 빠진다.
- 줄자를 잘못 친 회차는 `--tape_fix 회차=실제이동m`으로 고쳐 넣는다(예: `--tape_fix f030_2=0.600`). `tape.csv` 원본은 고치지 않는다.
- yaw의 실제 값은 바닥 yaw(1° 넘을 때)를 먼저 쓰고, 없으면 자이로 적분을 쓴다. 자이로 축·부호는 명령에 가장 잘 따라가는 축으로 자동으로 고른다.
- 검증(12-23, 값을 아는 가짜 Husky): yaw 배율 0.80, 실효 `wheel_separation_multiplier` 2.30, 자이로 −z, yaw 지연 60 ms·τ 50 ms를 넣었다. 결과는 K_gyro 0.78–0.80, 제안 배율 2.28–2.32(중앙 2.301), 자이로/바닥 0.98–1.02, 축 −z를 찾았다. 지연과 τ의 나눔은 잡음 0.01 rad/s에서 덜 정해진다(d + τ 90–115 ms, 참값 110). 실물 자이로 잡음은 그 1/20이다.

P 제어 정지:
```bash
python3 ~/dual_fr3_lab/scripts/tools/mobile_base/husky_pgoal_check.py /home/dyros/etri_ws/src/fr3_husky_etri/data/robot_261223/husky_sysid \
  --glob 'p0*_1_*' --tape_fix \
  --json /home/dyros/etri_ws/src/fr3_husky_etri/data/robot_261223/husky_sysid/fit/pgoal_check.json
```
출력:
- 회차별 정지 오차, 5 / 2 / 1 cm 안 도착 시각, 멈출 때 남은 명령(데드밴드)
- 체인 모델 fit(배율 K·지연·데드밴드, K는 아무 값이나 최소제곱)
- 같은 P 제어를 fit 모델(`clfit`)과 지금 sim 중심(`cl10`, 배율 1.0, 데드밴드 없음)으로 돌린 궤적과 실물의 RMS

결과

| 무엇 | 어떻게 | 12-23 (고치기 전) | 12-24 (고친 뒤) |
|---|---|---|---|
| 실제 속도 / 명령 | 줄자 이동 / 기준 속도 적분(`K_real`) | 0.48–0.52 | **0.957–1.011** (16회). 0.05 m/s 0.96–0.98, 0.15 1.00, 0.30 1.00–1.01, 0.02 1.01. 고친 컨트롤러 확인 |
| 바퀴 엔코더 / 명령 | `K_w` (엔코더 × 0.1651 m) | 0.99–1.05 | 1.95–1.99 (예상 약 2.0과 같음. 엔코더 단위가 실제의 약 2배라서 정상) |
| odom 오차 | 줄자/odom | 0.97–1.01 | 0.97–1.04. 0.15·0.30 m/s에서 1.01–1.04로 odom이 1–3 % 덜 센다(줄자 0.5 cm 눈금으로 0.15 m/s 45 cm면 ±1.6 %). 0.02의 1.04는 10 cm 중 4 mm. **odom은 ±3 % 안에서 맞다** |
| 직진 지연·τ | 기준 속도 대 바퀴 속도 fit | d 35–50 ms, τ 0–25 ms | d 30–40 ms, τ 5–20 ms, d + τ 45–50 ms. 12-23과 같다(속도·방향 무관) |
| 저속 데드밴드 | `f002`·`b002`, P 정지 끝의 남은 명령 | Twist 약 0.010–0.012 m/s (P 정지 끝 0.008) | 0.02 m/s도 계획만큼(10 cm) 갔다. P 정지 끝 남은 명령 0.0032–0.0037 m/s에서 바퀴가 섰다(12-23 Twist 0.008 = 실제 약 0.004 m/s와 같은 실제 속도 문턱) |
| 회전 배율 (실제 yaw / 명령) | 바닥 yaw(또는 자이로) / 기준 yaw(`K_yaw`) | 잰 적 없음 | 12-24 안 함 → experi_261224_husky 4절 |
| odom yaw 오차 | odom yaw / 실제 yaw(`odom/real`), 제안 `wheel_separation_multiplier` = 1.90339 × odom/real | 잰 적 없음(odom yaw 늘 0.000) | 12-24 안 함(직진 20회의 odom yaw·옆은 또 모두 0.000) → experi_261224_husky 4절 |
| yaw 지연·τ | 기준 yaw 속도 대 자이로·바퀴 fit | 잰 적 없음 | 12-24 안 함 → experi_261224_husky 4·6절 |
| 자이로 대 바닥 | 자이로 적분 / 바닥 yaw | 잰 적 없음 | 12-24 안 함(정지 잡음 0.0004–0.0005 rad/s, 20회) → experi_261224_husky 4절 |
| 긴 직진 휘어짐 | 옆 이동(손), 자이로 yaw | odom으로 못 봄 | 5절 안 함. 대신 3·6절 직진 회차의 자이로 z 적분: 앞으로 +0.16°(0.44 m)·+0.08 ~ +0.20°(0.6 m), 뒤로 −0.17 ~ −0.24°, 약 0.4°/m. 같은 쪽 바퀴가 약 0.7 % 빠른 것과 맞는 모양이다. 옆 이동 추정 0.3 cm 미만(0.6 m). 부호는 회전 시험 전이라 미확인. 1.2 m 손 측정 → experi_261224_husky 3절 |
| P 정지 | 정지 오차, 1 cm 안 도착 시각 | −5.3 ~ −5.5 mm, 4.6 / 6.2 s (30 / 50 cm) | odom −2.2 ~ −2.5 mm, 줄자 −0.5 ~ −1.0 cm. 1 cm 안 2.05 / 2.85 s(예상 2.0 / 2.8). 체인 fit K 0.98–0.99, 열린 고리 RMS 0.6–0.9 mm. **지금 sim 중심 모델(배율 1.0, 데드밴드 없음)이 실물과 RMS 3.0–3.4 mm**(12-23은 40–84 mm) |
| 곡선 | odom·자이로 yaw 대 명령, 갔다 되짚은 뒤 남은 차이 | 잰 적 없음 | 12-24 안 함 → experi_261224_husky 5·6절 |
| sim 반영 | `CARRY_BASE_DELAY_STEPS`·`LAG_TAU`·`LIN_SCALE`를 측정 중심 ± 폭으로 + 데드밴드 항, 회전 task용 yaw 모델 | 배율 0.48–0.52는 sim 범위(0.9–1.1) 밖이었다 | fit 제안 `CARRY_BASE_DELAY_STEPS` (3, 4)(지금 0–10), `LAG_TAU` 0.005–0.02 s(지금 0–0.2), `LIN_SCALE` 0.957–1.011(지금 0.9–1.1). **모두 지금 범위 안이다.** 데드밴드는 정지 오차 2.3 mm라 1 cm 기준에 영향이 작다. 그래서 운반 sim은 그대로 써도 된다. 범위를 좁혀 재학습할지, 회전 task용 yaw 모델은 experi_261224_husky 결과를 보고 정한다. |

빈칸 목록

| 위치 | 내용 | 채우는 시점 |
|---|---|---|
| 11절 기록 표 세션·0-2·1-2 줄 | 세션 중 손으로 적은 값(사진) | 사진 받은 뒤 |

회전·긴 직진·곡선·sim yaw 모델은 이 문서의 빈칸이 아니다. experi_261224_husky에서 잰다.
