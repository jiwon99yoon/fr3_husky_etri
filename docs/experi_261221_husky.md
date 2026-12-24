# 실물 세션 (12-21) 진행표: Husky 전진·후진 응답 SysID

오늘은 Husky만 한다. 팔은 HuskyMove가 지금 자세로 잡고, 박스·물체는 없다. 회전 명령은 보내지 않는다(전진·후진만).

## 한눈에 보기

**왜 하나.** 운반 task(sim)의 베이스 응답은 아직 일반값이다: 명령 뒤 지연 0–100 ms, 1차 지연 τ 0–0.2 s, 속도 배율 0.9–1.1 (`dual_fr3_lab` `carry_box/carry_env_cfg.py`의 `CARRY_BASE_DELAY_STEPS`, `CARRY_BASE_LAG_TAU`, `CARRY_BASE_LIN_SCALE`). 오늘 데이터로 이 세 값과 odom 오차를 정한다.

| 절 | 무엇 | 시간 | 움직임 |
|---|---|---|---|
| 0 | 코드 받기, 로봇 PC 설정값 확인, 하드웨어·바닥 준비 | 25분 | 없음 |
| 1 | 컨트롤러 launch, 토픽·로깅 확인, 시험 실행(`--dry`) | 15분 | 없음 |
| 2 | HuskyMove 시작, 첫 움직임 0.05 m/s 앞뒤 1번씩 (방향·줄자 확인) | 10분 | 20 cm |
| 3 | 계단 응답 0.05 / 0.15 / 0.20 / 0.30 m/s, 앞·뒤, 3회씩 = 24회 | 45분 | 최대 60 cm |
| 4 | (조건부) P 제어 정지 시험 6회: 운반 task의 베이스 P 제어를 odom으로 | 15분 | 최대 50 cm |
| 5 | 끝내기, 6 5070으로 옮기기 | 15분 | — |

**순서: 0 → 1 → 2 → 3 → (4) → 5 → 6.** 꼭 할 것은 1·2·3이다. 4는 3에서 잰 줄자/odom 비가 0.80–1.25일 때만 한다(4절 맨 앞에서 자동 계산).

| 터미널 | 하는 일 |
|---|---|
| T1 | 컨트롤러 launch (FR3 두 대 + Husky + joy_node + EKF) |
| T2 | HuskyMove action (시작·취소) |
| T3 | `husky_sysid_cmd.py`: 확인, 시험 실행, 회차, 요약. **bag도 이 스크립트가 회차마다 자동으로 남긴다** |
| T4 | 비상용: 정지 명령 한 줄을 미리 쳐 둔다(7절 수동 방법을 쓸 때만 필요) |

**안전 (읽고 시작)**
- **조이스틱은 없어도 된다.** 컨트롤러는 `/joy`를 내는 노드(launch 안의 joy_node)가 있는지만 보고, joy_node는 F710이 없어도 뜬다. 조이스틱이 없으면 RB 정지만 없다. 이 문서에서 **(조이스틱 없으면 실행 X)** 표시가 붙은 줄은 조이스틱 없이 진행할 때 건너뛰고, (조이스틱 없으면 해당 없음)는 읽기만 한다. 멈추는 방법:

| 방법 | 누가·어디서 | 얼마나 빨리 | 주의 |
|---|---|---|---|
| **T3 Ctrl+C** (기본) | 회차를 돌리는 사람 | 스크립트가 0을 1 s 보냄 → 필터·가속 제한을 거쳐 0.3 m/s에서 약 0.5 s, 5–8 cm 더 감. 0.05 m/s면 1 cm 안 | 여러 번 눌러도 0은 끝까지 간다 |
| **T2 Ctrl+C** (HuskyMove 취소, 급정지) | 두 번째 사람이 T2 앞에 | 바퀴 명령이 바로 0 → MCU가 감속(`max_accel` 5 m/s²), 1–2 cm 안 | 움직이는 중에 취소했으면 **T1도 Ctrl+C로 끄고 다시 띄운다**. 컨트롤러의 가속 제한 상태가 취소 순간 속도로 남아, 다음 HuskyMove 시작 첫 0.3 s에 최대 약 5 cm 튈 수 있다 |
| Husky 차체 비상정지 버튼 | 로봇 옆 사람 | 모터 전원 차단 | 0-3에서 위치·동작을 확인해 둔다. 누른 뒤에는 T2·T1 다시 시작 |
| 조이스틱 RB **(조이스틱 없으면 실행 X)** | 조이스틱 쥔 사람 | 누르는 동안 바퀴 명령 0 | **스크립트가 `stopped (abort: e-stop button)`을 찍을 때까지 누르고 있는다.** HuskyMove는 마지막 명령을 계속 들고 있어서(timeout 없음), 0이 다 가기 전에 떼면 다시 달린다 |
- 키보드 스크립트(`keyborad_husky_cmd.py`)는 쓰지 않는다. w가 0.5 m/s 고정이라 오늘 상한(0.3 m/s)을 넘는다. 조이스틱 LB(teleop enable)도 누르지 않는다. 같은 필터에 섞인다(조이스틱 없으면 해당 없음).
- 스크립트는 |v| > 0.30 m/s, 6 s 넘는 계단, 0.6 m 넘는 P 제어 목표를 거절한다. 끝·Ctrl+C·에러·RB(조이스틱 있을 때만) 어느 경우든 0을 20번(1 s) 보낸다. Ctrl+C를 여러 번 눌러도 0은 끝까지 간다.
- 바닥: Husky 앞 1.0 m, 뒤 0.7 m를 비운다. 로봇에 연결된 케이블(전원, 랜, 비상정지)이 1 m 움직여도 당겨지지 않게 여유를 둔다.

## 명령이 바퀴까지 가는 길 (이 문서만 보고 판단할 수 있게)

| 단계 | 하는 일 | 주기 | sim에 있나 |
|---|---|---|---|
| ① Twist | `/cmd_vel` (`linear.x`만, `angular.z` = 0). HuskyMove가 실행 중일 때만 먹힌다 | 스크립트 20 Hz (운반 정책 노드와 같게) | 있음 |
| ② HuskyMove 필터 | 메시지마다 새 값 1/3 + 이전 값 2/3, **timeout 없음** | 메시지마다 | 있음 (1 메시지 / 정책 step) |
| ③ 가속·속도 제한 | 1.0 m/s², 1.0 m/s → 좌우 바퀴 속도 (diff IK) | 1 kHz | 있음 |
| ④ Husky 드라이버 | 바퀴 속도 → 직렬로 MCU에 (좌우 속도, 가속 한계 `max_accel`) | `io_rate` (사본 값 100 Hz) | **없음 → 오늘 잼** |
| ⑤ MCU·모터·바닥 | 바퀴 속도 제어, 차체 질량, 미끄럼 | — | **없음 → 오늘 잼** |
| 측정 | `/dual_fr3_husky/joint_states` 바퀴 4개(MCU 속도·엔코더), `/odom`(엔코더 × 배율, 50 Hz), `/imu/data`, `/odometry/filtered`(EKF) | | |

- 0.30 m/s 계단이면 ②③ 뒤 기준 속도가 약 0.27 s에 90 %, 0.6 s에 0.30이 된다. 0을 보내면 같은 만큼 걸려 5–8 cm 더 간다.
- ②③은 코드라서 bag의 명령으로 다시 계산한다. ④⑤(지연·τ·배율)와 odom 오차가 오늘 구하는 값이다.
- 코드 숫자로 곱해 보면(배율 1.90339 / 0.9455 / 0.5271, `wheel_diameter` 0.3302) odom이 MCU 속도의 약 0.50배로 나온다. 실제로 그런지는 줄자 대 odom(`tape / odom`)으로 오늘 바로 보인다.

## 지금 있는 것과 오늘 쓰는 것

| | 위치 | 상태 |
|---|---|---|
| HuskyMove action 서버 (Twist → 바퀴, 팔 고정) | `fr3_husky_controller/src/servers/fr3_husky/husky_move_action_server.cpp` | 있음. 컨트롤러 launch에 들어 있다 |
| 조이스틱 teleop, e-stop | `husky_control`(jh_ws) + 컨트롤러 `estop_button_index` 5 | 있음, 오늘은 선택 (F710이 있으면 RB 정지용, 조이스틱 없으면 실행 X) |
| 키보드 teleop | `fr3_husky_controller/scripts/keyborad_husky_cmd.py` | 있음, 오늘은 안 씀(0.5 m/s) |
| **SysID 명령 + 로깅** | `fr3_husky_controller/scripts/husky_sysid_cmd.py` (12-21 새로, 빌드 필요 없음) | 오늘 씀 |
| 분석·fit | dual_fr3_lab (세션 뒤 5070) | 세션 뒤에 만든다 |
| 운반 정책을 실물에서 돌리는 서버(팔 PD + Twist 한 주기) | — | 없음 (다음 단계) |

`husky_sysid_cmd.py` 모드

| 모드 | 하는 일 | 움직임 |
|---|---|---|
| `check` | 3 s 동안 토픽 주기, 바퀴 관절 이름, IMU 토픽, HuskyMove 상태, `/cmd_vel`을 보내는 다른 노드 | 없음 |
| `step --v V --dur T --name N --bag` | 0 1 s → V를 T s → 0 2 s → 0 20번. 회차 폴더에 `cmd.csv`(보낸 명령 + 그때 odom), `meta.json`, `bag/`(rosbag2 sqlite3) | 있음 |
| `pgoal --d D --name N --bag` | 운반 task의 베이스 P 제어(v = clip(1.5 × 남은 거리, ±0.25 m/s), 20 Hz)를 odom으로 8 s | 있음 |
| `--dry` | 명령을 `/husky_sysid/dry_cmd_vel`로 보냄. 로깅 확인용 | 없음 |
| `summary` | 오늘 회차 전부: 예상 이동, odom 이동, 줄자 이동, 줄자/odom, 옆 벗어남, yaw | 없음 |

- `step`·`pgoal`은 시작 전에 **줄자 출발 눈금(cm)**, 멈춘 뒤 **도착 눈금(cm)**을 묻는다. 값은 회차 `meta.json`과 `~/jw_ws/bags/husky_sysid_261221/tape.csv`에 쌓인다. 빈칸 Enter면 값 없이 진행한다.
- HuskyMove가 실행 중이 아니면 `step`·`pgoal`은 시작하지 않는다(`--dry`만 예외). RB가 눌려 있어도 시작하지 않는다(조이스틱 없으면 해당 없음).
- bag 토픽: `/cmd_vel`, `/joy_teleop/cmd_vel`, `/fr3_husky/cmd_vel`, `/husky_sysid/dry_cmd_vel`, `/dual_fr3_husky/joint_states`, `/odom`, `/odometry/filtered`, `/imu/data`, `/imu/data_zupt`, `/joy`, HuskyMove action status, `/husky_sysid/event`(구간 표시), `/rosout`.

---

## 0. 준비 (25분)

### 0-1. 코드 받기 (로봇 PC)

```bash
cd ~/jw_ws/src/fr3_husky
git status --short
git fetch origin
git pull --ff-only origin sysid-plate-model
grep -c "def expected_travel" fr3_husky_controller/scripts/husky_sysid_cmd.py
python3 -m py_compile fr3_husky_controller/scripts/husky_sysid_cmd.py && echo compile ok
```
→ pull 끝이 `Fast-forward`, grep이 `1`, 마지막 줄 `compile ok`.
- pull이 `error: Your local changes ...` 또는 `Not possible to fast-forward`로 멈추면, 로컬 변경은 그대로 두고 이 파일만 받는다:
```bash
cd ~/jw_ws/src/fr3_husky
git checkout origin/sysid-plate-model -- fr3_husky_controller/scripts/husky_sysid_cmd.py docs/experi_261221_husky.md docs/experi_261221_husky.html
grep -c "def expected_travel" fr3_husky_controller/scripts/husky_sysid_cmd.py
```
  → `1`. 빌드는 필요 없다(python3로 바로 실행).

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
→ 예상(5070의 사본 값. 다르면 **로봇 PC 값**을 7절 기록 표에 적는다):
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
use_estop: true            # 조이스틱 없어도 이 값 그대로 (joy_node만 떠 있으면 통과)
estop_button_index: 5      # RB, 조이스틱 없으면 쓰이지 않음
linear.x.max_velocity: 1.0
linear.x.max_acceleration: 1.0
```
- 같은 줄이 두 번 나오면(left/right/dual 컨트롤러) `dual_fr3_husky_action_controller` 쪽 값이 쓰인다. 첫 24줄만 본다.
- `serial_port`의 장치(`/dev/ttyUSB0` 등)가 `ls`에 있어야 한다. 없으면 Husky 전원·USB부터 본다.
- [ ] 남은 공간 2 GB 이상 (회차 bag 약 10 MB × 32)

### 0-3. 하드웨어·바닥

- [ ] Husky 전원, 배터리 표시 (기록 표에 적는다), 차체 비상정지 버튼 풀림
- [ ] 정지 담당: T2 앞에 한 사람(Ctrl+C = HuskyMove 취소), 로봇 옆에서 차체 비상정지 버튼 위치 확인
- [ ] **(조이스틱 없으면 실행 X)** 조이스틱(F710)을 켜서 수신기를 꽂고 RB를 쥔다
- [ ] FR3 두 대 Desk에서 FCI 켬, 브레이크 풀림. 팔은 몸체 위로 접힌 자세, 그리퍼·EE에 물체 없음
- [ ] EE 종류: Franka Hand가 두 팔에 다 있으면 `load_gripper:=true`, 판 EE 등 Hand가 없으면 `load_gripper:=false` (1-1에서 고른다)
- [ ] 줄자: Husky 옆 바닥에 진행 방향으로 펴서 테이프로 고정. **눈금이 Husky 앞쪽으로 커지게** 놓는다(그래야 앞으로 간 회차가 +)
- [ ] 지시점: Husky 옆면(앞바퀴 축 근처)에 자나 종이 화살표를 붙여 끝이 줄자 눈금 바로 위에 오게. 읽을 때는 위에서 수직으로 본다
- [ ] 바닥 종류(타일, 카펫 등) 기록. Husky 앞 1.0 m, 뒤 0.7 m 비움, 케이블 여유 1 m

### 0-4. 터미널 준비 (T1–T4 각각, 열 때마다)

```bash
source ~/jh_ws/ros2_ws/install/setup.bash
source ~/jw_ws/install/setup.bash
cd ~/jw_ws/src/fr3_husky
HS=~/jw_ws/src/fr3_husky/fr3_husky_controller/scripts/husky_sysid_cmd.py
mkdir -p ~/jw_ws/bags/husky_sysid_261221
```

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
- `use_estop=true but joystick is not connected on topic '/joy'`가 나오면 joy_node가 안 뜬 것이다(조이스틱 유무와 무관, 조이스틱 없어도 확인). T1 로그에서 `joy_node` 에러를 사진으로 남기고 T1을 다시 띄운다. 그래도 같으면 다른 터미널에서 `ros2 run joy joy_node`를 띄운 뒤 T1을 다시 띄운다.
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
  /imu/data                         (수십–수백) Hz
  IMU topics: /imu/data [sensor_msgs/msg/Imu], /imu/data_zupt [...] ...
  wheels: all 4 present  velocity [rad/s]: +0.000 +0.000 +0.000 +0.000
  odom pose x ... y ... yaw ... deg, v +0.0000 m/s
  HuskyMove goal: no goal yet
  e-stop button 5 held: False   (조이스틱 없으면 항상 False)
  /cmd_vel               publishers -  subscribers [컨트롤러 노드]
  /joy_teleop/cmd_vel    publishers ['teleop_twist_joy_node']  subscribers [컨트롤러 노드]
  /fr3_husky/cmd_vel     publishers -  subscribers [컨트롤러 노드]
```
판정 (기록 표 "1-2"에 Hz 다섯 개와 IMU 토픽 이름을 적는다):
- `wheels: MISSING` 또는 `/odom` 0 Hz → Husky 드라이버가 안 붙은 것. 3절을 하지 않고 T1 로그의 HuskyHardware 줄을 사진으로 남긴다.
- `/imu/data`가 `<-- none`이면 IMU만 없는 것이다. 계속한다(지연은 엔코더로 잰다).
- `/cmd_vel`의 publishers에 다른 노드가 있으면(키보드 등) 그 노드를 끈다. `teleop_twist_joy_node`는 `/joy_teleop/cmd_vel`에 있어도 된다(LB를 안 누르면 안 보낸다. 조이스틱 없으면 보낼 일 없음).
- `HuskyMove goal`이 `EXECUTING`이면 누가 이미 HuskyMove를 켠 것이다. 2절 T2부터 하지 않고 그대로 쓴다.

### 1-3. T3: 시험 실행 (`--dry`, 아무것도 안 움직임)

```bash
python3 $HS step --v 0.15 --dur 3 --name dry1 --bag --dry --yes
ros2 bag info $(ls -d ~/jw_ws/bags/husky_sysid_261221/dry1_*/bag | tail -1) | grep -E "Duration|Count"
```
→ 첫 줄 `[DRY: nothing moves] step v +0.15 m/s for 3.0 s -> about +0.450 m (forward)`, 끝 `stopped (completed). odom: forward +0.0000 m ...; commanded +0.450 m`, `saved ... (cmd.csv, meta.json, bag/)`.
→ bag info: `Duration` 약 9–10 s, `/husky_sysid/dry_cmd_vel` Count `140`, `/dual_fr3_husky/joint_states` Count 수천(1 kHz면 약 9000), `/odom` 약 480, `/imu/data` 0 아님.
- Husky가 움직이면 안 된다(`--dry`). 움직이면 T1을 Ctrl+C로 끄고 기록한다.
- bag 줄에 `bag recorder exited`가 나오면 `cat ~/jw_ws/bags/husky_sysid_261221/dry1_*/bag_record.log`를 사진으로 남기고, 3절은 bag 없이(명령 CSV만) 하지 말고 7절 수동 bag으로 한다.

---

## 2. HuskyMove 시작, 첫 움직임 (10분)

### 2-1. T2: HuskyMove 시작

```bash
ros2 action send_goal /fr3_husky_husky_move fr3_husky_msgs/action/MobileMove "{}"
```
→ `Goal accepted with ID: ...`가 나오고 그대로 멈춰 있다(취소할 때까지 끝나지 않는다). 팔이 지금 자세로 잡힌다.
- T2는 5절까지 그대로 둔다. **T2에서 Ctrl+C = HuskyMove 취소**(바퀴 명령이 더는 안 먹힌다).

T3:
```bash
python3 $HS check | grep -E "HuskyMove|e-stop"
```
→ `HuskyMove goal: EXECUTING`, `e-stop button 5 held: False`(조이스틱 없으면 항상 False).

### 2-2. 방향·줄자 확인 (앞 0.05 한 번, 뒤 0.05 한 번)

**회차 진행 (2·3·4절 공통)**
1. T3에 명령을 붙여 넣는다 → 첫 줄에 계획(속도, 시간, 예상 이동)이 나온다.
2. 지시점의 줄자 눈금을 읽어 **cm로 치고 Enter**(예: `123.4`) → bag 준비 2.5 s 뒤 0 1 s, 그다음 움직인다.
3. 멈추면 `stopped (completed). odom: forward ...`가 나온다 → 도착 눈금을 cm로 치고 Enter.
4. `tape ... m, odom ... m -> tape / odom ...` 줄이 나오면 그 회차 끝. 기록 표(7절)에 odom·줄자/odom을 옮겨 적고, 옆으로 벗어난 거리(줄자 선에서 지시점까지, cm)를 눈으로 재서 적는다.
- 위험하면 T3에서 Ctrl+C(기본). 더 급하면 T2 Ctrl+C(HuskyMove 취소) → T1도 다시 띄우고 2-1부터. **(조이스틱 없으면 실행 X)** 조이스틱이 있으면 RB를 `stopped (abort: e-stop button)`이 나올 때까지 누르고 있는다.

```bash
python3 $HS step --v 0.05 --dur 4 --name f005_0 --bag
```
→ `step v +0.05 m/s for 4.0 s -> about +0.200 m (forward)`. **Husky가 차체 앞(범퍼 쪽, 줄자 눈금이 커지는 쪽)으로 약 20 cm** 가야 한다. 이 방향이 팔이 일하는 쪽(박스 task의 +x)과 같은지 기록 표에 적는다(운반 task는 같다고 본다).

```bash
python3 $HS step --v -0.05 --dur 4 --name b005_0 --bag
```
→ `... -> about -0.200 m (backward)`, 뒤로 약 20 cm.

판정:
- 반대로 갔으면 줄자 방향을 확인한다. 줄자가 맞는데 Husky가 반대면 T2를 Ctrl+C로 끄고 기록한다(odom 부호부터 확인해야 한다).
- 두 회차의 `tape / odom`을 본다. 0.5 근처(odom이 실제의 두 배)든 2 근처(절반)든 3절은 그대로 한다(계단은 odom을 쓰지 않는다). 값만 기록한다.
- 10 cm 안 가거나 움직이지 않으면 0.05 m/s가 MCU에서 너무 작은 것일 수 있다. 기록하고 3절은 0.15부터 한다.

---

## 3. 계단 응답 (45분, 24회)

- 속도마다 앞 → 뒤를 한 쌍으로 3번(그래서 Husky는 출발점 근처를 오간다). 속도 순서 0.05 → 0.15 → 0.20 → 0.30.
- 시간: 0.05는 4 s(20 cm), 0.15·0.20은 3 s(45 / 60 cm), 0.30은 2 s(60 cm). 예상 이동은 ②③을 넣어도 v × 시간과 같다.
- 한 회차 약 1분 30초(준비 2.5 s + 0 1 s + 이동 + 0 2 s + 정지 1 s + 줄자 두 번).
- 앞뒤 이동이 조금씩 달라 Husky가 출발점에서 밀려 간다. 줄자 범위 안이면 그대로 둔다. 범위를 벗어날 것 같으면 조이스틱·키보드 대신 스크립트로 되돌린다: `python3 $HS step --v -0.05 --dur 2 --name move1 --bag`(10 cm 뒤로, 앞으로는 `--v 0.05`). `move` 회차는 분석에서 뺀다.

### 3-1. 0.05 m/s × 4 s (예상 20 cm)

**1/24 `f005_1`** 앞 0.05 m/s × 4 s
```bash
python3 $HS step --v 0.05 --dur 4 --name f005_1 --bag
```
→ `step v +0.05 m/s for 4.0 s -> about +0.200 m (forward)` → 출발 cm + Enter → `stopped (completed)` → 도착 cm + Enter

**2/24 `b005_1`** 뒤 0.05 m/s × 4 s
```bash
python3 $HS step --v -0.05 --dur 4 --name b005_1 --bag
```
→ `step v -0.05 m/s for 4.0 s -> about -0.200 m (backward)` → 출발 cm + Enter → `stopped (completed)` → 도착 cm + Enter

**3/24 `f005_2`** 앞 0.05 m/s × 4 s
```bash
python3 $HS step --v 0.05 --dur 4 --name f005_2 --bag
```
→ `step v +0.05 m/s for 4.0 s -> about +0.200 m (forward)` → 출발 cm + Enter → `stopped (completed)` → 도착 cm + Enter

**4/24 `b005_2`** 뒤 0.05 m/s × 4 s
```bash
python3 $HS step --v -0.05 --dur 4 --name b005_2 --bag
```
→ `step v -0.05 m/s for 4.0 s -> about -0.200 m (backward)` → 출발 cm + Enter → `stopped (completed)` → 도착 cm + Enter

**5/24 `f005_3`** 앞 0.05 m/s × 4 s
```bash
python3 $HS step --v 0.05 --dur 4 --name f005_3 --bag
```
→ `step v +0.05 m/s for 4.0 s -> about +0.200 m (forward)` → 출발 cm + Enter → `stopped (completed)` → 도착 cm + Enter

**6/24 `b005_3`** 뒤 0.05 m/s × 4 s
```bash
python3 $HS step --v -0.05 --dur 4 --name b005_3 --bag
```
→ `step v -0.05 m/s for 4.0 s -> about -0.200 m (backward)` → 출발 cm + Enter → `stopped (completed)` → 도착 cm + Enter

0.05 끝나면 (T3):
```bash
python3 $HS summary | tail -7
```
→ 방금 6회의 `tape/od`가 서로 ±5 % 안이면 정상. 한 회차만 크게 다르면 그 회차 이름과 이유(줄자 읽기, 미끄럼)를 메모하고 그 회차만 이름 끝에 `r`을 붙여 한 번 더 한다(예: `--name b005_3r`).

### 3-2. 0.15 m/s × 3 s (예상 45 cm)

**7/24 `f015_1`** 앞 0.15 m/s × 3 s
```bash
python3 $HS step --v 0.15 --dur 3 --name f015_1 --bag
```
→ `step v +0.15 m/s for 3.0 s -> about +0.450 m (forward)` → 출발 cm + Enter → `stopped (completed)` → 도착 cm + Enter

**8/24 `b015_1`** 뒤 0.15 m/s × 3 s
```bash
python3 $HS step --v -0.15 --dur 3 --name b015_1 --bag
```
→ `step v -0.15 m/s for 3.0 s -> about -0.450 m (backward)` → 출발 cm + Enter → `stopped (completed)` → 도착 cm + Enter

**9/24 `f015_2`** 앞 0.15 m/s × 3 s
```bash
python3 $HS step --v 0.15 --dur 3 --name f015_2 --bag
```
→ `step v +0.15 m/s for 3.0 s -> about +0.450 m (forward)` → 출발 cm + Enter → `stopped (completed)` → 도착 cm + Enter

**10/24 `b015_2`** 뒤 0.15 m/s × 3 s
```bash
python3 $HS step --v -0.15 --dur 3 --name b015_2 --bag
```
→ `step v -0.15 m/s for 3.0 s -> about -0.450 m (backward)` → 출발 cm + Enter → `stopped (completed)` → 도착 cm + Enter

**11/24 `f015_3`** 앞 0.15 m/s × 3 s
```bash
python3 $HS step --v 0.15 --dur 3 --name f015_3 --bag
```
→ `step v +0.15 m/s for 3.0 s -> about +0.450 m (forward)` → 출발 cm + Enter → `stopped (completed)` → 도착 cm + Enter

**12/24 `b015_3`** 뒤 0.15 m/s × 3 s
```bash
python3 $HS step --v -0.15 --dur 3 --name b015_3 --bag
```
→ `step v -0.15 m/s for 3.0 s -> about -0.450 m (backward)` → 출발 cm + Enter → `stopped (completed)` → 도착 cm + Enter

0.15 끝나면 (T3):
```bash
python3 $HS summary | tail -7
```
→ 방금 6회의 `tape/od`가 서로 ±5 % 안이면 정상. 한 회차만 크게 다르면 그 회차 이름과 이유(줄자 읽기, 미끄럼)를 메모하고 그 회차만 이름 끝에 `r`을 붙여 한 번 더 한다(예: `--name b015_3r`).

### 3-3. 0.20 m/s × 3 s (예상 60 cm)

**13/24 `f020_1`** 앞 0.20 m/s × 3 s
```bash
python3 $HS step --v 0.20 --dur 3 --name f020_1 --bag
```
→ `step v +0.20 m/s for 3.0 s -> about +0.600 m (forward)` → 출발 cm + Enter → `stopped (completed)` → 도착 cm + Enter

**14/24 `b020_1`** 뒤 0.20 m/s × 3 s
```bash
python3 $HS step --v -0.20 --dur 3 --name b020_1 --bag
```
→ `step v -0.20 m/s for 3.0 s -> about -0.600 m (backward)` → 출발 cm + Enter → `stopped (completed)` → 도착 cm + Enter

**15/24 `f020_2`** 앞 0.20 m/s × 3 s
```bash
python3 $HS step --v 0.20 --dur 3 --name f020_2 --bag
```
→ `step v +0.20 m/s for 3.0 s -> about +0.600 m (forward)` → 출발 cm + Enter → `stopped (completed)` → 도착 cm + Enter

**16/24 `b020_2`** 뒤 0.20 m/s × 3 s
```bash
python3 $HS step --v -0.20 --dur 3 --name b020_2 --bag
```
→ `step v -0.20 m/s for 3.0 s -> about -0.600 m (backward)` → 출발 cm + Enter → `stopped (completed)` → 도착 cm + Enter

**17/24 `f020_3`** 앞 0.20 m/s × 3 s
```bash
python3 $HS step --v 0.20 --dur 3 --name f020_3 --bag
```
→ `step v +0.20 m/s for 3.0 s -> about +0.600 m (forward)` → 출발 cm + Enter → `stopped (completed)` → 도착 cm + Enter

**18/24 `b020_3`** 뒤 0.20 m/s × 3 s
```bash
python3 $HS step --v -0.20 --dur 3 --name b020_3 --bag
```
→ `step v -0.20 m/s for 3.0 s -> about -0.600 m (backward)` → 출발 cm + Enter → `stopped (completed)` → 도착 cm + Enter

0.20 끝나면 (T3):
```bash
python3 $HS summary | tail -7
```
→ 방금 6회의 `tape/od`가 서로 ±5 % 안이면 정상. 한 회차만 크게 다르면 그 회차 이름과 이유(줄자 읽기, 미끄럼)를 메모하고 그 회차만 이름 끝에 `r`을 붙여 한 번 더 한다(예: `--name b020_3r`).

### 3-4. 0.30 m/s × 2 s (예상 60 cm)

**19/24 `f030_1`** 앞 0.30 m/s × 2 s
```bash
python3 $HS step --v 0.30 --dur 2 --name f030_1 --bag
```
→ `step v +0.30 m/s for 2.0 s -> about +0.600 m (forward)` → 출발 cm + Enter → `stopped (completed)` → 도착 cm + Enter

**20/24 `b030_1`** 뒤 0.30 m/s × 2 s
```bash
python3 $HS step --v -0.30 --dur 2 --name b030_1 --bag
```
→ `step v -0.30 m/s for 2.0 s -> about -0.600 m (backward)` → 출발 cm + Enter → `stopped (completed)` → 도착 cm + Enter

**21/24 `f030_2`** 앞 0.30 m/s × 2 s
```bash
python3 $HS step --v 0.30 --dur 2 --name f030_2 --bag
```
→ `step v +0.30 m/s for 2.0 s -> about +0.600 m (forward)` → 출발 cm + Enter → `stopped (completed)` → 도착 cm + Enter

**22/24 `b030_2`** 뒤 0.30 m/s × 2 s
```bash
python3 $HS step --v -0.30 --dur 2 --name b030_2 --bag
```
→ `step v -0.30 m/s for 2.0 s -> about -0.600 m (backward)` → 출발 cm + Enter → `stopped (completed)` → 도착 cm + Enter

**23/24 `f030_3`** 앞 0.30 m/s × 2 s
```bash
python3 $HS step --v 0.30 --dur 2 --name f030_3 --bag
```
→ `step v +0.30 m/s for 2.0 s -> about +0.600 m (forward)` → 출발 cm + Enter → `stopped (completed)` → 도착 cm + Enter

**24/24 `b030_3`** 뒤 0.30 m/s × 2 s
```bash
python3 $HS step --v -0.30 --dur 2 --name b030_3 --bag
```
→ `step v -0.30 m/s for 2.0 s -> about -0.600 m (backward)` → 출발 cm + Enter → `stopped (completed)` → 도착 cm + Enter

0.30 끝나면 (T3):
```bash
python3 $HS summary | tail -7
```
→ 방금 6회의 `tape/od`가 서로 ±5 % 안이면 정상. 한 회차만 크게 다르면 그 회차 이름과 이유(줄자 읽기, 미끄럼)를 메모하고 그 회차만 이름 끝에 `r`을 붙여 한 번 더 한다(예: `--name b030_3r`).

---

## 4. (조건부) P 제어 정지 시험 (15분, 6회)

운반 task의 베이스 P 제어(남은 거리 × 1.5, 최고 0.25 m/s, 20 Hz)를 odom으로 돌려, 실물에서 몇 cm 안에 서는지 본다. 실물 배포는 이 P 제어를 쓴다. sim에서는 베이스 도착 오차가 중앙 0.00 cm, p90 0.00 cm다(지연 DR 포함, 바퀴 미끄럼·odom 오차 없음).

먼저 3절의 0.15·0.20 회차로 줄자/odom 비 `R`을 계산한다 (T3):
```bash
R=$(python3 - <<'EOF'
import csv, os, statistics
rows = csv.DictReader(open(os.path.expanduser('~/jw_ws/bags/husky_sysid_261221/tape.csv')))
r = [float(x['tape_travel_m']) / float(x['odom_forward_m']) for x in rows
     if x['tape_travel_m'] and x['name'][1:4] in ('015', '020') and abs(float(x['odom_forward_m'])) > 0.05]
print('%.3f' % statistics.median(r) if len(r) >= 4 else 'none')
EOF
); echo "R=$R"
```
→ `R=0.9xx` 같은 한 줄. 기록 표에 적는다.
- **`R`이 0.80–1.25 밖이거나 `none`이면 4절은 하지 않는다**(odom을 먼저 고쳐야 한다). 5절로 간다.
- 안이면 아래 6회. 스크립트는 odom × `R`을 실제 이동으로 보고 제어한다. 명령 누적이 1.3 d + 5 cm를 넘으면 스스로 멈춘다(`abort: commanded distance ...`).

**1/6 `p030f_1`** 목표 앞 30 cm
```bash
python3 $HS pgoal --d 0.30 --odom_scale $R --name p030f_1 --bag
```
**2/6 `p030b_1`** 목표 뒤 30 cm
```bash
python3 $HS pgoal --d -0.30 --odom_scale $R --name p030b_1 --bag
```
**3/6 `p050f_1`** 목표 앞 50 cm
```bash
python3 $HS pgoal --d 0.50 --odom_scale $R --name p050f_1 --bag
```
**4/6 `p050b_1`** 목표 뒤 50 cm
```bash
python3 $HS pgoal --d -0.50 --odom_scale $R --name p050b_1 --bag
```
**5/6 `p040f_1`** 목표 앞 40 cm
```bash
python3 $HS pgoal --d 0.40 --odom_scale $R --name p040f_1 --bag
```
**6/6 `p040b_1`** 목표 뒤 40 cm
```bash
python3 $HS pgoal --d -0.40 --odom_scale $R --name p040b_1 --bag
```
→ 각각 `pgoal d +0.30 m on /odom x R, 8.0 s, |v| <= 0.25, guard 1.3 d + 0.05 = 0.44 m` → 출발 cm + Enter → 약 11 s 뒤 `stopped (completed). odom: forward +0.300x m` → 도착 cm + Enter.
- 정지 오차 = 줄자 이동 − 목표. 기록 표에 적는다(1 cm 안이면 운반 task의 성공 기준 안).
- **12-23 결과: 6회 모두 `abort: commanded distance ... > 1.3 d + 0.05`로 목표의 약 75 %에서 섰다.** Husky가 명령의 약 0.5배만 움직여서다(3절). 정지 오차는 재지 못했다. 다시 할 때는 5-A절.

---

## 5. 끝내기

T3:
```bash
python3 $HS summary
```
→ 회차 전부(시험 실행 포함 약 32줄). 화면을 사진으로 남긴다.

T2에서 **Ctrl+C**(HuskyMove 취소) → `Goal canceled` 류의 줄. 그다음 T1에서 Ctrl+C.

---

## 5-A. (12-23 추가) 4절 다시: 안전장치 `--cmd_guard 2.5` (20분, 6회)

**왜**: 12-23 3절에서 Husky는 모든 속도에서 명령의 약 0.5배만 움직였다(0.05 / 0.15 / 0.20 / 0.30 m/s에서 실측/명령 0.48 / 0.50 / 0.52 / 0.51). 줄자/odom은 0.97–1.01이라 odom은 맞다. bag에서 바퀴 엔코더는 명령만큼(20 cm) 돌았다고 나오고, odom이 배율(0.5271 × 0.9455 ≈ 0.50)로 줄여 실제와 맞춘다. 그래서 P 제어가 목표까지 가려면 명령 누적이 목표의 약 2.1배가 필요한데, 4절의 안전장치(1.3배 + 5 cm)가 그 전에 끊었다.

**무엇을 바꿨나**: `husky_sysid_cmd.py`에 `--cmd_guard G`를 넣었다(기본 1.3, 1.3–2.5만 받는다). 안전장치가 명령 누적 `G × |d| + 0.05 m`에서 끊는다. 0.5배는 그대로 두고 G = 2.5로 돌려, **지금 실물에 배포하면 P 제어가 몇 cm 안에 서는지** 본다.
- odom이 틀려 안 서더라도 실제 이동은 50 cm 목표에서 최대 약 68 cm(명령 1.30 m × 0.52)에서 끊긴다. 뒤 여유 0.7 m 안이다.
- 실제 최고 속도가 약 0.125 m/s(명령 0.25의 절반)라 50 cm에 7–8 s 걸린다. 그래서 `--dur 10`(최대 12).
- 그 밖의 안전장치(odom 0.3 s 끊김, |v| ≤ 0.25, 끝·Ctrl+C·에러 때 0을 1 s)는 같다.

**터미널 입력 규칙**: 줄 끝이 `$`이면 명령 한 줄을 붙여 넣고 Enter. 줄 끝이 `>`(`tape START ... >`, `tape END ... >`)이면 지시점이 가리키는 **바닥 줄자 눈금 숫자만**(예: `45`) 치고 Enter. `→`로 시작하는 줄은 화면에 나오는 것이니 치지 않는다. 회차별 복사 버튼은 `experi_261221_husky_input.html`.

### 5-A-1. T1: 컨트롤러 다시 띄우기

5절에서 T1·T2를 껐으면 여기부터. 터미널마다 0-4의 source 줄을 먼저 친다:
```bash
source ~/jh_ws/ros2_ws/install/setup.bash
source ~/jw_ws/install/setup.bash
cd ~/jw_ws/src/fr3_husky
HS=~/jw_ws/src/fr3_husky/fr3_husky_controller/scripts/husky_sysid_cmd.py
```
- FR3 두 대 Desk에서 FCI 켜짐·브레이크 풀림, Husky 차체 비상정지 버튼 풀림을 본다.

T1, Hand가 두 팔에 다 있을 때:
```bash
ros2 launch fr3_husky_controller fr3_husky_action_controller.launch.py robot_side:=dual use_mujoco:=false load_gripper:=true launch_move_group:=false
```
Hand가 없을 때(판 EE 등):
```bash
ros2 launch fr3_husky_controller fr3_husky_action_controller.launch.py robot_side:=dual use_mujoco:=false load_gripper:=false launch_move_group:=false
```
→ 1-1과 같다: `Configured and activated dual_fr3_husky_action_controller`, Husky 드라이버의 `Port: /dev/ttyUSB0`. 시작 직후 `Dropping overflow measurement from encoder` 4줄은 정상(엔코더 첫 값을 버린 것, Husky와 통신이 된다는 뜻).

### 5-A-2. T2: HuskyMove 시작, T3: 확인

T2:
```bash
ros2 action send_goal /fr3_husky_husky_move fr3_husky_msgs/action/MobileMove "{}"
```
→ `Goal accepted with ID: ...`에서 멈춰 있다. 5-A-4까지 그대로 둔다.

T3:
```bash
python3 $HS check | grep -E "HuskyMove|e-stop"
```
→ `HuskyMove goal: EXECUTING`, `e-stop button 5 held: False`. 이 명령은 저절로 끝나고 `$`로 돌아온다(Husky 안 움직임).

### 5-A-3. T3: P 제어 6회

- Husky 지시점을 줄자 45 cm 근처(4절과 같은 출발점)에 둔다. 앞·뒤를 번갈아 해서 출발점 근처로 돌아온다.
- 정지: T3 Ctrl+C(기본) → 안 서면 T2 Ctrl+C → 차체 비상정지 버튼. T2 앞, 버튼 옆에 사람을 둔다.

**1/6 `p030f_2`** 목표 앞 30 cm
```bash
python3 $HS pgoal --d 0.30 --odom_scale 1.0 --cmd_guard 2.5 --dur 10 --name p030f_2 --bag
```
**2/6 `p030b_2`** 목표 뒤 30 cm
```bash
python3 $HS pgoal --d -0.30 --odom_scale 1.0 --cmd_guard 2.5 --dur 10 --name p030b_2 --bag
```
**3/6 `p050f_2`** 목표 앞 50 cm
```bash
python3 $HS pgoal --d 0.50 --odom_scale 1.0 --cmd_guard 2.5 --dur 10 --name p050f_2 --bag
```
**4/6 `p050b_2`** 목표 뒤 50 cm
```bash
python3 $HS pgoal --d -0.50 --odom_scale 1.0 --cmd_guard 2.5 --dur 10 --name p050b_2 --bag
```
**5/6 `p040f_2`** 목표 앞 40 cm
```bash
python3 $HS pgoal --d 0.40 --odom_scale 1.0 --cmd_guard 2.5 --dur 10 --name p040f_2 --bag
```
**6/6 `p040b_2`** 목표 뒤 40 cm
```bash
python3 $HS pgoal --d -0.40 --odom_scale 1.0 --cmd_guard 2.5 --dur 10 --name p040b_2 --bag
```
한 회차 화면(예: `p030f_2`, 주석은 치지 않는다):
```text
$ python3 $HS pgoal --d 0.30 --odom_scale 1.0 --cmd_guard 2.5 --dur 10 --name p030f_2 --bag
pgoal d +0.30 m on /odom x 1.000, 10.0 s, |v| <= 0.25, guard 2.5 d + 0.05 = 0.80 m
tape START [cm], then Enter = start (empty = no value), Ctrl+C = cancel > 45        # ← 45만 친다
                                         # 약 3.5 s 뒤 출발, 약 10 s 뒤 멈춤
stopped (completed). odom: forward +0.29xx m, lateral ..., yaw ...; commanded +0.6xx m
tape END [cm] (empty = none) > 74.5                                                   # ← 74.5만 친다
tape +0.2950 m, odom +0.29xx m -> tape / odom 0.99x
saved /home/husky-rcu/jw_ws/bags/husky_sysid_261221/p030f_2_... (cmd.csv, meta.json, bag/)
```
- 첫 줄 끝에 `guard 2.5 d + 0.05 = ...`가 없으면 옛 스크립트다. `echo $HS`와 `git log -1 -- fr3_husky_controller/scripts/husky_sysid_cmd.py`를 본다. 안전장치 한계: 30 cm 0.80 m, 40 cm 1.05 m, 50 cm 1.30 m.
- 상태가 `completed`여야 한다. `commanded`는 odom 이동의 약 2배가 정상(0.5배 때문).
- **또 `abort`가 나오면 그 줄을 기록하고 남은 회차는 하지 않는다.** 5-A-4로.
- `completed`인데 줄자 이동이 목표보다 2 cm 넘게 모자라면 10 s 안에 다 못 간 것이다. 메모만 한다.
- 정지 오차 = 줄자 이동 − 목표(cm). 8절 5-A 표에 적는다. 1 cm 안이면 운반 task 성공 기준 안.
- **12-23 결과: 6회 모두 `completed`. 정지 오차는 odom으로 −5.3 ~ −5.5 mm(줄자 −0.5 ~ −1.0 cm)이고, 6회 모두 목표보다 덜 갔다(넘어간 회차 없음).**
  - 1 cm 안에 들어온 시각: 4.6 s(30 cm), 5.4 s(40 cm), 6.2 s(50 cm).
  - 남은 5 mm는 저속 데드밴드 때문이다. P 명령이 0.008 m/s로 줄면 바퀴가 서고, 그 뒤에는 명령이 남아 있어도 움직이지 않는다. 오차 ≈ 0.008 / 1.5 = 5.4 mm. 분석은 9절.

### 5-A-4. 끝내기

T3:
```bash
python3 $HS summary | tail -8
```
→ 맨 아래 6줄이 `p0xx_2`, 상태 `completed`. 화면을 사진으로 남긴다.

T2에서 **Ctrl+C**(HuskyMove 취소), 그다음 T1에서 **Ctrl+C**. 그리고 6절로 데이터를 옮긴다(5-A 회차도 같은 폴더 `~/jw_ws/bags/husky_sysid_261221`에 있어 6절 명령 그대로).

---

## 6. 5070으로 옮기기 (10분)

로봇 PC (아무 터미널, 5070 비밀번호는 `echo ok`에서 한 번):
```bash
D=dyros@147.46.148.135
SSH="ssh -p 50020 -o ControlMaster=auto -o ControlPath=$HOME/.ssh/cm-%r@%h:%p -o ControlPersist=30m"
E=/home/dyros/etri_ws/src/fr3_husky_etri/data/robot_261221
B=/home/dyros/bags/robot_261221
$SSH $D echo ok
$SSH $D mkdir -p $E/husky_sysid $E/ros_logs $B
rsync -av --partial -e "$SSH" ~/jw_ws/bags/husky_sysid_261221 $D:$B/
rsync -av --exclude 'bag' --exclude '*_record.log' -e "$SSH" ~/jw_ws/bags/husky_sysid_261221/ $D:$E/husky_sysid/
find ~/.ros/log -mindepth 1 -maxdepth 1 -newermt "$(date +%F) 00:00" -print0 | xargs -0 -I{} rsync -av -e "$SSH" {} $D:$E/ros_logs/
$SSH $D "ls $B/husky_sysid_261221 | wc -l; ls $E/husky_sysid | wc -l"
ls ~/jw_ws/bags/husky_sysid_261221 | wc -l
```
→ 마지막 세 숫자가 같다(회차 폴더 수 + `tape.csv` 1). 12-23은 3절까지 26 + 4절 6 + 5-A 6 = 38폴더라 `39`(시험 실행 `dry1`을 다시 했으면 `40`). bag은 `$B`(저장소 밖), 명령 CSV·meta·tape.csv는 etri `data/robot_261221/husky_sysid/`로 간다.
- 5-A를 나중에 따로 했으면 이 블록을 한 번 더 돌린다. rsync는 이미 보낸 것은 건너뛰고 새 회차만 보낸다.
- 비밀번호를 다시 묻지 않게 `ControlPersist=30m`로 연결을 30분 열어 둔다. 30분이 지나면 `$SSH $D echo ok`에서 다시 한 번 친다.
- 기록 표(7절) 사진, 0-2 출력 사진, 1-2 `check` 출력 사진도 5070으로 보낸다.

---

## 7. 수동 방법 (스크립트가 안 될 때만)

스크립트가 에러로 시작하지 않으면 아래로 같은 회차를 한다. 정지가 수동이라 **T4에 정지 명령을 미리 쳐 두고**, 계단 명령이 끊기면 바로 T4에서 Enter를 친다.

T4 (미리 쳐 두고 Enter는 필요할 때만):
```bash
ros2 topic pub -r 20 --times 20 /cmd_vel geometry_msgs/msg/Twist "{}"
```
T3, 회차마다 bag을 켜고(같은 줄에서 백그라운드) 계단 → 0 → bag 끄기:
```bash
N=f015_1; V=0.15; T=3
BD=~/jw_ws/bags/husky_sysid_261221/manual_${N}_$(date +%H%M%S)
ros2 bag record -s sqlite3 --include-hidden-topics -o $BD /cmd_vel /dual_fr3_husky/joint_states /odom /odometry/filtered /imu/data /joy /rosout & BP=$!
sleep 3
ros2 topic pub -r 20 --times 20 /cmd_vel geometry_msgs/msg/Twist "{}"
ros2 topic pub -r 20 --times $(python3 -c "print(int(round($T*20)))") /cmd_vel geometry_msgs/msg/Twist "{linear: {x: $V}}"
ros2 topic pub -r 20 --times 40 /cmd_vel geometry_msgs/msg/Twist "{}"
kill -INT $BP; wait $BP
```
- 회차마다 첫 줄의 `N`, `V`, `T`만 3절 표대로 바꾼다(`V`는 뒤로면 음수). 줄자 값은 기록 표에 손으로 적는다.
- `ros2 topic pub`는 첫 메시지 전에 구독자를 찾느라 0.1–1 s 늦을 수 있다. 시간 분석은 bag의 `/cmd_vel` 시각으로 하므로 문제없다.

---

## 8. 기록 표

**세션**: 날짜 2026-12-21 (실제 세션 2026-12-23), 시작 시각 22:11 (첫 회차 `f005_0`, 5-A는 22:38), 바닥 ______, Husky 배터리 ______, `load_gripper` ______, T2 정지 담당 ______, 조이스틱 있음/없음 ______

**0-2 로봇 PC 값**: `wheel_diameter` ______, `max_accel` ______, `max_speed` ______, `io_rate` ______, `serial_port` ______, `wheel_separation_multiplier` ______, `wheel_radius_multiplier` ______, `wheel_encoder_multiplier` ______

**1-2 check**: joint_states ______ Hz, odom ______ Hz, filtered ______ Hz, joy ______ Hz(조이스틱 없으면 0), IMU 토픽 ______ ______ Hz

**2-2**: 방향 맞음 ______, 차체 앞 = 팔이 일하는 쪽 ______, `f005_0` tape/odom 0.966, `b005_0` tape/odom 0.966

| # | 회차 | 출발 cm | 도착 cm | odom m | tape/odom | 옆 cm | 메모 |
|---|---|---|---|---|---|---|---|
| 1 | `f005_1` | 44.5 | 54 | +0.098 | 0.966 | |  |
| 2 | `b005_1` | 54 | 44.5 | −0.098 | 0.969 | |  |
| 3 | `f005_2` | 44.5 | 54 | +0.098 | 0.969 | |  |
| 4 | `b005_2` | 54 | 44.5 | −0.098 | 0.969 | |  |
| 5 | `f005_3` | 44.5 | 54 | +0.098 | 0.966 | |  |
| 6 | `b005_3` | 54 | 44.5 | −0.098 | 0.966 | |  |
| 7 | `f015_1` | 44.5 | 67 | +0.224 | 1.005 | |  |
| 8 | `b015_1` | 67 | 44.5 | −0.224 | 1.004 | |  |
| 9 | `f015_2` | 44.5 | 67 | +0.224 | 1.004 | |  |
| 10 | `b015_2` | 67 | 44.5 | −0.224 | 1.004 | |  |
| 11 | `f015_3` | 44.5 | 67 | +0.224 | 1.005 | |  |
| 12 | `b015_3` | 67 | 44.5 | −0.224 | 1.004 | |  |
| 13 | `f020_1` | 44.5 | 75.5 | +0.311 | 0.996 | |  |
| 14 | `b020_1` | 75.5 | 44.5 | −0.311 | 0.996 | |  |
| 15 | `f020_2` | 44.5 | 75.5 | +0.311 | 0.996 | |  |
| 16 | `b020_2` | 75.5 | 44.5 | −0.311 | 0.997 | |  |
| 17 | `f020_3` | 44.5 | 75.5 | +0.311 | 0.996 | |  |
| 18 | `b020_3` | 75.5 | 44.5 | −0.311 | 0.996 | |  |
| 19 | `f030_1` | 44.5 | 75.5 | +0.307 | 1.009 | |  |
| 20 | `b030_1` | 75.5 | 44.8 | −0.308 | 0.997 | |  |
| 21 | `f030_2` | 44.8 | 75.5 | +0.308 | 0.997 | | 줄자 기록 444.8 → 44.8로 읽음(오기, odom 0.308 m) |
| 22 | `b030_2` | 75.5 | 45 | −0.308 | 0.992 | |  |
| 23 | `f030_3` | 45 | 75.5 | +0.308 | 0.991 | |  |
| 24 | `b030_3` | 75.5 | 45 | −0.308 | 0.990 | |  |

**4절**: `R` = 1.000 (0.15·0.20 회차 12개 줄자/odom 중앙값)

| 회차 | 목표 | 출발 cm | 도착 cm | 줄자 이동 | 정지 오차 (줄자 − 목표) | 메모 |
|---|---|---|---|---|---|---|
| `p030f_1` | +30 cm | 45 | 67.5 | +22.5 cm | 해당 없음(목표 75 %에서 중단) | abort (명령 누적 > 1.3 d + 0.05) |
| `p030b_1` | −30 cm | 67.5 | 45 | −22.5 cm | 해당 없음(목표 75 %에서 중단) | abort (명령 누적 > 1.3 d + 0.05) |
| `p050f_1` | +50 cm | 45 | 82 | +37.0 cm | 해당 없음(목표 74 %에서 중단) | abort (명령 누적 > 1.3 d + 0.05) |
| `p050b_1` | −50 cm | 82 | 45 | −37.0 cm | 해당 없음(목표 74 %에서 중단) | abort (명령 누적 > 1.3 d + 0.05) |
| `p040f_1` | +40 cm | 45 | 74.5 | +29.5 cm | 해당 없음(목표 74 %에서 중단) | abort (명령 누적 > 1.3 d + 0.05) |
| `p040b_1` | −40 cm | 74.5 | 45.5 | −29.0 cm | 해당 없음(목표 72 %에서 중단) | abort (명령 누적 > 1.3 d + 0.05) |

**5-A (`--cmd_guard 2.5 --dur 10`)**

정지 오차는 진행 방향 기준이다(음수 = 목표보다 덜 감). 줄자는 0.5 cm 눈금이라 odom 값을 같이 적었다.

| 회차 | 목표 | 출발 cm | 도착 cm | 줄자 이동 | 정지 오차 (줄자 − 목표) | 상태 (completed / abort) |
|---|---|---|---|---|---|---|
| `p030f_2` | +30 cm | 45.5 | 75 | +29.5 cm | −0.5 cm (odom −5.3 mm) | completed |
| `p030b_2` | −30 cm | 75 | 46 | −29.0 cm | −1.0 cm (odom −5.4 mm) | completed |
| `p050f_2` | +50 cm | 46 | 95 | +49.0 cm | −1.0 cm (odom −5.5 mm) | completed |
| `p050b_2` | −50 cm | 95 | 45.5 | −49.5 cm | −0.5 cm (odom −5.4 mm) | completed |
| `p040f_2` | +40 cm | 45.5 | 85 | +39.5 cm | −0.5 cm (odom −5.3 mm) | completed; 줄자 기록 885.0 → 85.0으로 읽음(오기, odom 0.395 m) |
| `p040b_2` | −40 cm | 85 | 46 | −39.0 cm | −1.0 cm (odom −5.4 mm) | completed |

---

## 9. 세션 뒤 (5070, 결과는 분석 후 기입)

분석 (5070, ROS 없이 system `python3`로 됨). 6절 rsync가 끝난 뒤:
```bash
python3 ~/dual_fr3_lab/scripts/tools/mobile_base/husky_sysid_fit.py /home/dyros/bags/robot_261221/husky_sysid_261221 \
  --out /home/dyros/etri_ws/src/fr3_husky_etri/data/robot_261221/husky_sysid/fit
```
→ 회차별 표, 속도·방향별 중앙값, sim 범위 제안(`CARRY_BASE_DELAY_STEPS`·`LAG_TAU`·`LIN_SCALE`)을 출력하고, `fit/`에 `fit_trials.csv`, `fit_summary.json`, `plots/<회차>.png`(명령·v_ref·바퀴·fit·IMU), `overview.png`를 만든다.
- 검증(12-22, 가짜 Husky, 값을 아는 plant): 지연 60 ms·τ 100 ms·배율 0.95·바퀴 단위 ×0.53·odom ×0.5를 넣으면 55–60 ms, 100 ms, 0.950, 줄자/odom 2.000이 나온다.
- bag 하나만 열어 토픽·형식 확인: `python3 ~/dual_fr3_lab/scripts/tools/mobile_base/husky_sysid_fit.py --dump <회차>/bag`

P 제어 정지(4절·5-A) 분석. bag 없이 `cmd.csv`·`meta.json`만 쓴다:
```bash
python3 ~/dual_fr3_lab/scripts/tools/mobile_base/husky_sysid_fit.py /home/dyros/bags/robot_261221/husky_sysid_261221 \
  --out /home/dyros/etri_ws/src/fr3_husky_etri/data/robot_261221/husky_sysid/fit_pgoal2 \
  --only p030f_2 p030b_2 p040f_2 p040b_2 p050f_2 p050b_2
python3 ~/dual_fr3_lab/scripts/tools/mobile_base/husky_pgoal_check.py /home/dyros/etri_ws/src/fr3_husky_etri/data/robot_261221/husky_sysid \
  --json /home/dyros/etri_ws/src/fr3_husky_etri/data/robot_261221/husky_sysid/fit_pgoal2/pgoal_check.json
```
→ 출력 내용:
- 회차별 정지 오차, 5 / 2 / 1 cm 안 도착 시각, 멈출 때 남은 명령
- 체인 모델 fit(배율·지연·데드밴드)
- 같은 P 제어를 모델로 돌린 궤적과 실물의 RMS (회차별로 fit한 배율·지연·데드밴드 모델 `clfit`, 지금 sim 중심 배율 1.0 모델 `cl10` 각각)

**줄자 오기 2개.** 분석에는 고친 값을 썼고, `tape.csv` 원본은 그대로 두었다.
- `f030_2` 출발 444.8 → 44.8 (앞 회차 `b030_1` 도착이 44.8, odom 0.308 m)
- `p040f_2` 도착 885.0 → 85.0 (odom 0.395 m)
- `husky_sysid_fit.py`는 `tape.csv`를 그대로 읽는다. 그래서 이 두 회차의 `s_tape`·`K_real`·`tape/odom`과 sim 제안의 `LIN_SCALE` 최솟값(−6.19)은 틀린 값이다.

12-23 결과 (계단 26회 + 4절 6회 + 5-A 6회. 출력: `data/robot_261221/husky_sysid/fit/`, `fit_pgoal2/`)

| 무엇 | 어떻게 | 결과 |
|---|---|---|
| 명령 → 바퀴 지연 | bag `/cmd_vel`로 ②③을 다시 계산한 기준 속도 대 `joint_states` 바퀴 속도(MCU), 지연·τ·배율 격자 fit | 지연 d 35–50 ms(중앙 40), τ 0–25 ms(중앙 10), d + τ ≈ 50 ms. 속도·방향과 관계없이 같다. 바퀴 값 × 0.1651 m는 기준 속도와 같다(K_w 0.99–1.05). 즉 엔코더 단위로는 명령만큼 돌았다고 나온다 |
| 실제 속도 / 명령 | 줄자 이동 / 기준 속도 적분 | **0.48 (0.05 m/s), 0.50 (0.15), 0.52 (0.20), 0.51 (0.30)**. Husky는 명령의 약 0.5배로 움직인다. 원인은 컨트롤러 yaml `wheel_encoder_multiplier: 0.5271`이다. 읽기(odom, `fr3_husky_model_updater.cpp` 211–212행)에만 곱해지고, 바퀴 명령(같은 파일 457–458행)에는 안 들어간다. 이 값을 넣은 커밋은 676804d |
| 출발 순간 (엔코더와 독립) | `/imu/data` 전진 가속이 뜨는 시각 | IMU 전진축은 −y로 자동 선택됐다(상관 0.78). 기준 가속도 대비 140–210 ms, 바퀴로 같은 계산을 하면 40–60 ms다. IMU는 출발·정지 뒤 약 2 Hz로 1 s쯤 흔들리고, 그 첫 봉우리 시각이 잡힌 것이라 순수 지연으로 보기 어렵다 |
| odom 오차 | 줄자 이동 대 odom 이동(속도별), 배율 0.5271 등의 맞는 값 | 줄자/odom 0.97–1.01(`R` = 1.000). 0.05 m/s의 0.97은 9.5 cm 중 3 mm라 줄자 눈금 안이다. **odom은 맞다**(배율 0.5271 × 0.9455 ≈ 0.50이 실제와 맞음). 다만 좌우 바퀴 값이 같아 odom의 옆·yaw가 모든 회차에서 0.000이다. 직진 여부는 odom으로 확인할 수 없다. 회전은 시험 안 함 |
| 저속 | 0.05 m/s에서도 같은 지연·배율인가 (P 제어 끝부분이 0.01–0.05 m/s) | 0.05 m/s도 지연 35–50 ms로 같고, 배율은 0.48로 조금 낮다. **데드밴드**: 명령 약 0.01 m/s 아래에서 바퀴가 0이 된다. 바퀴 속도는 실제 속도 0.005 m/s 단위로 계단처럼 바뀐다(`fit_pgoal2/plots/p050f_2_*.png`) |
| P 제어 정지 (4절·5-A) | 정지 오차 분포 대 sim 1 cm 기준 | 4절 6회는 안전장치로 목표의 72–75 %에서 중단. 5-A 6회는 정지 오차 odom −5.3 ~ −5.5 mm(줄자 −0.5 ~ −1.0 cm)로 1 cm 기준 안이지만, 6회 모두 덜 갔다. 1 cm 안 도착 4.6 / 5.4 / 6.2 s(30 / 40 / 50 cm), 완전 정지 5.6 / 6.3 / 7.1 s. sim의 베이스 도착 오차는 0.00 cm였다 |
| 모델 확인 | 같은 P 제어를 체인 모델로 돌린 궤적 대 실물 | 배율 0.51, 지연 40 ms, τ 10 ms, 데드밴드 0.010–0.012 m/s(Twist 기준) 모델이 실물과 열린 고리 RMS 1.0–1.4 mm, 같은 P 제어를 모델로 돌린 닫힌 고리 RMS 1.2–1.3 mm로 맞는다. 모델의 정지 오차도 −6.6 ~ −6.7 mm로 비슷하다. 지금 sim 중심(배율 1.0, 데드밴드 없음)은 RMS 40–84 mm이고, 2 cm 안 도착이 1.7–2.5 s로 실물의 약 2배 빠르며 정지 오차가 0이다 |
| sim 반영 | `CARRY_BASE_DELAY_STEPS`, `CARRY_BASE_LAG_TAU`, `CARRY_BASE_LIN_SCALE`를 측정 중심 ± 폭으로, 운반 평가 다시 | 측정값은 지연 3–5 step(지금 범위 0–10 안), τ 0–0.025 s(지금 0–0.2 안), 배율 0.48–0.52(지금 0.9–1.1 **밖**). 데드밴드 항은 sim에 없다. **결정(12-23): 컨트롤러를 고쳤다**(바퀴 명령 ÷ `wheel_encoder_multiplier`, a8a4b55). 12-24 실물에서 실제/명령 0.96–1.01, P 정지 odom −2.2 ~ −2.5 mm로 확인했다. 고친 뒤 측정값은 지연 3–4 step, τ 0.005–0.02 s, 배율 0.957–1.011로 모두 지금 sim 범위 안이다. 그래서 운반 sim은 그대로 쓴다. 지금 sim 중심 모델과 실물 P 정지 궤적의 RMS는 3.0–3.4 mm다. 자세한 내용은 `experi_261223_husky` 12절 |

빈칸 목록

| 위치 | 내용 | 채우는 시점 |
|---|---|---|
| 8절 세션·0-2·1-2 줄, 3절 표의 옆 cm | 세션 중 손으로 적은 값(사진) | 사진 받은 뒤 |
