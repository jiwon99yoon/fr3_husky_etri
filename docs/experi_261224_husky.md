# 실물 세션 진행표: Husky 회전·긴 직진·곡선·지그재그 SysID (experi_261224_husky)

오늘은 Husky만 한다. 팔은 HuskyMove가 지금 자세로 잡고, 박스·물체는 없다. 12-23·12-24 세션에서 직진만 쟀으므로, 이번에는 그때 못 한 것을 한다: 제자리 회전, 1.2 m 긴 직진, 곡선, 지그재그(달리면서 좌우로 방향 바꾸기). 바닥 지시점과 줄자를 어떻게 만들고 읽는지는 0-3절에 그림과 함께 적었다.

## 한눈에 보기

**지금까지 안 것 (12-23·12-24, 직진만)**
- 컨트롤러를 고친 뒤(로봇 PC a8a4b55, 바퀴 명령 ÷ `wheel_encoder_multiplier` 0.5271) 실제 이동 / Twist 명령은 0.96–1.01이다. 12-23에는 0.5였다.
- odom은 줄자와 ±3 % 안에서 맞는다.
- 명령 → 바퀴 지연은 30–40 ms, 1차 지연 τ는 5–20 ms다.
- P 제어 정지 오차는 odom −2.2 ~ −2.5 mm다.
- 위 값은 모두 운반 sim의 베이스 범위 안이다.

**아직 모르는 것 (오늘 잰다)**
- **odom yaw가 맞는지.** 직진 회차에서는 좌우 바퀴 값이 늘 같아 odom yaw가 0.000이었다. 회전을 해 봐야 안다.
- **스키드 조향 배율 `wheel_separation_multiplier` 1.90339가 맞는지.** 컨트롤러는 이 값으로 회전 명령을 좌우 바퀴 속도로 바꾸고, 같은 값으로 odom yaw를 계산한다.
- **yaw 응답**(지연, τ, 배율).
- **긴 직진에서 휘는지.** 12-24 직진 회차의 자이로로는 약 0.4°/m였다. odom은 이것을 못 본다.
- **전진과 회전을 같이 할 때**(곡선, 지그재그). 운반 말고 다른 task는 돌면서 움직인다.

| 절 | 무엇 | 시간 | 움직임 | 줄자 |
|---|---|---|---|---|
| 0 | 코드 받기, 컨트롤러 판 확인, 바닥·케이블, **지시점·줄자 만들기** | 40분 | 없음 | — |
| 1 | 컨트롤러 launch, 확인, 시험 실행(`--dry`: 회전, 지그재그) | 15분 | 없음 | — |
| 2 | HuskyMove 시작, 직진 확인 2회(고친 컨트롤러인지) | 5분 | 45 cm | 앞뒤 줄자 |
| 3 | 긴 직진 4회: 0.20 m/s × 6 s = 1.2 m, 옆 벗어남 (**케이블 여유가 있을 때만**) | 10분 | 1.2 m | 앞뒤 줄자 + 30 cm 자 |
| 4 | **제자리 회전 26회**: 방향 확인 2 + 0.05 / 0.10 / 0.20 / 0.30 rad/s 왼쪽·오른쪽 3회씩 | 35분 | 최대 26° | 가로 줄자 2개 |
| 5 | 곡선 8회: 0.15 m/s + ±0.15 rad/s × 3 s, 갔다 되짚기 | 10분 | 45 cm, 26° | 없음 |
| 6 | **지그재그 12회**: 0.10 m/s + 회전 W cos(2πt/P), 주기 P 2 / 4 / 8 s, 8 s, 갔다 되짚기 | 20분 | 0.8 m, ±5–22° | 없음 |
| 7 | 끝내기, 8 5070으로 옮기기 | 15분 | — | — |

**순서: 0 → 1 → 2 → 3 → 4 → 5 → 6 → 7 → 8.**
- 꼭 할 것은 2·4다. 그다음 6 → 3 → 5 순서로 중요하다. 시간이 모자라면 5를 먼저 뺀다.
- 3절(1.2 m)은 0-2의 케이블 확인을 통과했을 때만 한다. 못 하면 4절로 간다.
- 6절은 0.8 m 간다. 케이블 여유가 0.8 m 안 되면 6절 앞의 짧은 판(4 s, 0.4 m) 4회로 바꾼다.
- 줄자는 절마다 바꾼다(바퀴가 밟지 않게):
  - 2·3절: 앞뒤 줄자(Husky 옆)
  - 4절: 앞뒤 줄자를 치우고 가로 줄자 2개(Husky 앞·뒤 밑)
  - 5·6절: 줄자 없음

| 터미널 | 하는 일 |
|---|---|
| T1 | 컨트롤러 launch (FR3 두 대 + Husky + joy_node + EKF) |
| T2 | HuskyMove action (시작·취소) |
| T3 | `husky_sysid_cmd.py`: 확인, 시험 실행, 회차, 요약. **bag도 이 스크립트가 회차마다 자동으로 남긴다** |
| T4 | 비상용: 정지 명령 한 줄을 미리 쳐 둔다(9절 수동 방법을 쓸 때만 필요) |

**안전 (읽고 시작)**
- **조이스틱은 없어도 된다.** 컨트롤러는 `/joy`를 내는 노드(launch 안의 joy_node)가 있는지만 본다. **(조이스틱 없으면 실행 X)** 표시가 붙은 줄은 건너뛴다.
- 키보드 스크립트(`keyborad_husky_cmd.py`, 0.5 m/s 고정)는 쓰지 않는다. 조이스틱 LB(teleop enable)도 누르지 않는다. 같은 필터에 섞인다.

| 멈추는 방법 | 누가·어디서 | 얼마나 빨리 | 주의 |
|---|---|---|---|
| **T3 Ctrl+C** (기본) | 회차를 돌리는 사람 | 스크립트가 0을 1 s 보냄 → 필터·가속 제한을 거쳐 0.2 m/s에서 3–5 cm 더 감, 회전 0.30 rad/s면 3–5° 더 돎 | 여러 번 눌러도 0은 끝까지 간다 |
| **T2 Ctrl+C** (HuskyMove 취소, 급정지) | 두 번째 사람이 T2 앞에 | 바퀴 명령이 바로 0 → MCU가 감속, 1–2 cm 안 | 움직이는 중에 취소했으면 **T1도 Ctrl+C로 끄고 다시 띄운다**(가속 제한 상태가 남아 다음 시작 첫 0.3 s에 튈 수 있다) |
| Husky 차체 비상정지 버튼 | 로봇 옆 사람 | 모터 전원 차단 | 누른 뒤에는 T2·T1 다시 시작 |
| 조이스틱 RB **(조이스틱 없으면 실행 X)** | 조이스틱 쥔 사람 | 누르는 동안 바퀴 명령 0 | **`stopped (abort: e-stop button)`이 나올 때까지 누르고 있는다**(떼면 마지막 명령으로 다시 달린다) |

- 스크립트가 거절하는 것:
  - |v| > 0.30 m/s, |w| > 0.30 rad/s
  - 6 s 넘는 계단(지그재그는 10 s), |v| × 시간 > 1.3 m, |w| × 시간 > 0.50 rad(29°)
  - 지그재그: 주기 2–8 s 밖, 시간이 주기의 정수배가 아님, 방향 진폭 |W| × P / 2π > 0.50 rad
- 끝·Ctrl+C·에러·RB 어느 경우든 0을 20번(1 s) 보낸다.
- **계획 안전장치**: 회차 중 odom 이동이 1.6 × 계획 + 10 cm를 넘으면 스스로 멈춘다. odom yaw가 1.6 × 계획(지그재그는 방향 진폭) + 10°를 넘어도 멈춘다. odom이 0.3 s 넘게 끊겨도 멈춘다.
- **odom yaw가 틀리면 회전 안전장치가 안 듣는다.** 4-1 첫 회전에서 odom yaw가 0에 가까우면 그렇다. 그래도 명령이 29°로 막혀 있어 실제 회전은 최악의 경우(바퀴가 전혀 안 미끄러짐) 약 55°다. 4–6절 동안 T3 앞 사람이 눈으로 본다. **계획보다 눈에 띄게 많이 돌면(45° 넘게) T3 Ctrl+C.**
- **바닥 공간** (6절 앞의 그림 2, 차체 중심 기준, 팔이 차체 밖으로 안 나온다고 볼 때):

| 절 | 앞 | 뒤 | 왼쪽 | 오른쪽 |
|---|---|---|---|---|
| 3 긴 직진 | 1.72 m (앞 범퍼에서 1.2 m 더) | 0.53 m | 0.34 m | 0.34 m |
| 4 회전 | 반지름 1.0 m 원 | | | |
| 5 곡선 | 1.03 m | 0.53 m | 0.62 m | 0.62 m |
| 6 지그재그 | 1.32 m (앞 범퍼에서 0.8 m 더) | 0.53 m | 0.55 m | 0.46 m |

  위 값에 사람이 설 자리와 여유 0.3 m를 더해 비운다. 되짚기 회차는 같은 길로 돌아오므로 뒤쪽 공간은 출발 자리 그대로다.

## 명령이 바퀴까지 가는 길 (이 문서만 보고 판단할 수 있게)

| 단계 | 하는 일 | 주기 |
|---|---|---|
| ① Twist | `/cmd_vel`의 `linear.x`(전진, + 앞), `angular.z`(회전, + = 왼쪽 = 위에서 볼 때 반시계). HuskyMove가 실행 중일 때만 먹힌다 | 스크립트 20 Hz |
| ② HuskyMove 필터 | 메시지마다 새 값 1/3 + 이전 값 2/3, 전진·회전 각각. **timeout 없음** | 메시지마다 |
| ③ 가속·속도 제한, 좌우 바퀴 | 1.0 m/s², 1.0 rad/s² → 좌우 바퀴 속도 = v ∓ w × 1.047 / 2 (1.047 m = 0.55 × 1.90339) → ÷ 0.5271 | 1 kHz |
| ④ Husky 드라이버 | 바퀴 속도 → 직렬로 MCU에 | 100 Hz |
| ⑤ MCU·모터·바닥 | 바퀴 속도 제어, 미끄럼. 스키드 조향이라 회전할 때 바퀴가 옆으로 끌린다. 1.90339가 그 보정이다 | — |
| 측정 | `/dual_fr3_husky/joint_states` 바퀴 4개, `/odom`(yaw = 좌우 차 / 1.047 m, 50 Hz), `/imu/data`(자이로 z = yaw 속도, 100 Hz), 바닥 줄자 | |

**컨트롤러 수정 (a8a4b55)과 yaml.** 12-23에 고친 것은 C++ 세 줄뿐이다. yaml 값은 하나도 안 바꿨다.
- 고친 곳은 `fr3_husky_controller/src/model/fr3_husky_model_updater.cpp`의 `writeCommand`다. 바퀴 명령을 `command_mobi / wheel_encoder_multiplier_`로 보낸다.
- 실물 yaml `fr3_husky_controller/config/fr3_husky_ros_controllers.yaml`의 값은 그대로다:
  - `wheel_separation` 0.55, `wheel_separation_multiplier` 1.90339
  - `wheel_radius` 0.1651, `wheel_radius_multiplier` 0.9455
  - `wheel_encoder_multiplier` 0.5271

| yaml 값 | 읽기 (엔코더 → odom) | 명령 (Twist → 바퀴), 고치기 전 | 명령, 고친 뒤 |
|---|---|---|---|
| 반지름 0.1651 × 0.9455, 바퀴 폭 0.55 × 1.90339 | 쓴다 | 쓴다 | 쓴다 |
| `wheel_encoder_multiplier` 0.5271 | 쓴다 (엔코더 값 × 0.5271 = 실제 바퀴 속도) | **안 썼다** → 실제 이동 = 명령 × 약 0.5 | 쓴다 (바퀴 명령 ÷ 0.5271) |

- 읽기 쪽은 손대지 않았다. 그래서 odom은 고치기 전과 같다(12-23·12-24 모두 줄자/odom 0.97–1.04).
- 같은 Twist에 고치기 전보다 약 2배 빨리 움직인다(실제/명령 0.48–0.52 → 0.96–1.01). 예전 값에 맞춰 둔 속도(키보드 0.5 m/s 등)는 이제 그 속도 그대로 나간다.
- MuJoCo yaml은 이 값이 1.0이다. ÷ 1.0이라 sim 동작은 그대로다.
- `/dual_fr3_husky/joint_states`의 바퀴 값은 엔코더 단위(실제 바퀴 속도 ÷ 0.5271)다. × 0.1651 m로 바꾸면 실제 속도의 약 2.0배가 나오는데, 이것이 정상이다.
- 회전(바퀴 폭 1.90339)은 읽기와 명령에 같은 값을 쓴다. 그래서 odom으로는 이 값이 맞는지 알 수 없다. 오늘 4절에서 바닥 줄자로 잰다.

- 회전의 실제 값은 두 가지로 잰다. 바닥 줄자 2개(4절, 시작·끝 각도)와 자이로(모든 회차, 시간에 따른 yaw 속도)다. 12-24 자이로 정지 잡음은 0.0004–0.0005 rad/s였다(10 s에 0.3° 미만).
- odom yaw / 실제 yaw가 1이 아니면 `wheel_separation_multiplier`가 틀린 것이다. 맞는 값 = 1.90339 × odom yaw / 실제 yaw(분석 도구가 계산한다).

`husky_sysid_cmd.py` 모드 (오늘 쓰는 것)

| 모드 | 하는 일 |
|---|---|
| `check` | 3 s 동안 토픽 주기, 바퀴 관절, IMU 토픽, 정지 자이로 평균·잡음, odom, HuskyMove 상태, `/cmd_vel`을 보내는 다른 노드 |
| `step --v V --w W --dur T --name N --bag` | 0 1 s → (V m/s, W rad/s)를 T s → 0 2 s → 0 20번. V만 = 직진, W만 = 제자리 회전, 둘 다 = 곡선 |
| `step --v V --w W --period P --dur T ...` | **지그재그(새로)**: 회전 명령이 W × cos(2π t / P). T는 P의 정수배. 방향이 시작 방향 ±W P / 2π 사이를 오가고 끝에 시작 방향으로 돌아온다. `--v -V --w -W`는 같은 길을 거꾸로 되짚는다 |
| `--meas tape` / `tape_lat` / `floor2 --floor_L L` / `none` | 손 측정: 앞뒤 줄자 / 앞뒤 줄자 + 옆 눈금 / 가로 줄자 2개 / 없음(Enter = 시작) |
| `--dry` | 명령을 `/husky_sysid/dry_cmd_vel`로 보냄. 아무것도 안 움직임 |
| `summary --out $O` | 회차 전부: 예상 이동, odom 이동, 줄자 이동, odom 옆, odom yaw, 바닥 yaw |

- 오늘 폴더는 `~/jw_ws/bags/husky_sysid_261224`다. **`step`·`summary` 명령에는 모두 `--out $O`가 붙는다.** `$O`가 없는 터미널에서는 `expected one argument` 에러로 시작하지 않는다.
- 손 측정 값은 회차 `meta.json`과 `$O/meas.csv`(모든 회차), `$O/tape.csv`(`tape`·`tape_lat`만)에 쌓인다.

---

## 0. 준비 (40분)

### 0-1. 코드 받기, 컨트롤러 판 확인 (로봇 PC)

```bash
cd ~/jw_ws/src/fr3_husky
git status --short
git fetch origin
git pull --ff-only origin sysid-plate-model
grep -c "def cmd_at" fr3_husky_controller/scripts/husky_sysid_cmd.py
python3 -m py_compile fr3_husky_controller/scripts/husky_sysid_cmd.py && echo compile ok
ls docs/figures/husky_sysid_1224_pointers.png docs/figures/husky_sysid_1224_paths.png
```
→ pull 끝이 `Fast-forward`, grep이 `1`(지그재그가 들어간 판), `compile ok`, 그림 파일 두 줄.
- `git status`의 `fr3.rviz`, `TF_base2cam.yaml`, `data/`, `models/` 로컬 변경은 그대로 둔다.
- pull이 `Your local changes ...` 또는 `Not possible to fast-forward`로 멈추면 필요한 파일만 받는다:
```bash
cd ~/jw_ws/src/fr3_husky
git checkout origin/sysid-plate-model -- fr3_husky_controller/scripts/husky_sysid_cmd.py docs/experi_261224_husky.md docs/experi_261224_husky.html docs/figures/husky_sysid_1224_pointers.png docs/figures/husky_sysid_1224_paths.png
grep -c "def cmd_at" fr3_husky_controller/scripts/husky_sysid_cmd.py
```
  → `1`. 스크립트는 빌드가 필요 없다.

컨트롤러가 고친 판(12-24에 빌드한 것)인지 확인:
```bash
source ~/jh_ws/ros2_ws/install/setup.bash
source ~/jw_ws/install/setup.bash
grep -c "command_mobi(0) / enc" ~/jw_ws/src/fr3_husky/fr3_husky_controller/src/model/fr3_husky_model_updater.cpp
find -L ~/jw_ws/install/fr3_husky_controller -name "*.so" -newer ~/jw_ws/src/fr3_husky/fr3_husky_controller/src/model/fr3_husky_model_updater.cpp | head -3
ros2 pkg prefix fr3_husky_controller
```
→ grep `1`, `find`가 `.so`를 한 줄 이상 찍는다, prefix가 `/home/husky-rcu/jw_ws/install/fr3_husky_controller`.
- `find`가 아무것도 안 찍으면 설치된 컨트롤러가 소스보다 오래됐다. 다시 빌드한다(몇 분):
```bash
cd ~/jw_ws && colcon build --symlink-install --packages-select fr3_husky_controller && source install/setup.bash
cd ~/jw_ws/src/fr3_husky
```
  → `Summary: 1 package finished`. 그래도 2-3에서 0.5배로 나오면 오늘은 멈춘다.

### 0-2. 하드웨어·바닥·케이블

- [ ] Husky 전원, 배터리 표시(기록 표에), 차체 비상정지 버튼 풀림
- [ ] 정지 담당: T2 앞에 한 사람(Ctrl+C = HuskyMove 취소), 로봇 옆에서 차체 비상정지 버튼 위치 확인
- [ ] **(조이스틱 없으면 실행 X)** 조이스틱(F710) 켜고 수신기 꽂기, RB를 쥔다
- [ ] FR3 두 대 Desk에서 FCI 켬, 브레이크 풀림. 팔은 몸체 위로 접힌 자세이고 차체 밖으로 안 나온다. 그리퍼·EE에 물체 없음
- [ ] EE 종류: Hand가 두 팔에 다 있으면 `load_gripper:=true`, 없으면 `false`(1-1에서 고른다)
- [ ] 바닥 종류 기록. 위 "바닥 공간" 표만큼 비운다. 반지름 1 m 원(4절)도 비운다
- [ ] 출발 표시: Husky 앞 범퍼 가운데 밑과 오른쪽 앞바퀴 바깥 바닥에 마스킹 테이프로 작은 X를 붙인다. 5·6절에서 되짚기 뒤 얼마나 제자리로 돌아왔는지 보는 기준이다

**케이블 (12-24에는 1.2 m 앞으로 가면 로봇 PC 케이블이 당겨졌다)**
- 로봇에 연결된 케이블(전원, 랜, 비상정지, 모니터 등)을 모두 찾는다. 출발 자리에서 각 케이블이 Husky에서 나와 **바닥에 1.5 m 넘게 느슨하게 늘어져 있어야** 3절(1.2 m)을 한다. 6절(0.8 m)은 1.0 m, 5절(0.45 m)은 0.6 m 여유면 된다.
- 여유를 만드는 방법:
  - Husky 앞쪽이 PC 쪽을 보게 놓는다. 그러면 전진할 때 케이블이 오히려 느슨해진다. 단, PC 책상이 "바닥 공간" 표의 앞 거리보다 멀어야 한다.
  - 연장 케이블(랜, USB 연장)을 쓴다.
  - 케이블을 바닥에 큰 고리로 둔다(밟지 않게, 바퀴 옆으로).
- 확인: 한 사람이 케이블을 잡고 Husky 앞 범퍼에서 1.3 m(6절이면 0.9 m) 앞까지 케이블을 손으로 끌어 본다. Husky 쪽 커넥터가 당겨지지 않으면 통과다. 기록 표에 "케이블 여유 ___ m"을 적는다.
- 회전(4절)은 ±26°를 번갈아 해서 케이블이 감기지 않는다. 그래도 케이블이 차체 모서리에 걸리지 않는지 본다.

### 0-3. 지시점과 줄자 (상세)

![지시점과 줄자](figures/husky_sysid_1224_pointers.png)

**지시점이 무엇인가.** 지시점은 Husky에 단단히 붙인 막대다. 그 끝이 바닥 줄자 눈금 바로 위에 온다. 줄자는 바닥에 고정되어 안 움직이고 지시점은 Husky와 같이 움직인다. 그래서 시작과 끝에 지시점 끝이 가리키는 눈금을 읽으면 Husky가 실제로 얼마나 움직였는지 안다. odom(바퀴 엔코더)과 따로 재는 실제 값이다. 오늘은 지시점 3개를 쓴다.

| 지시점 | 위치 | 쓰는 절 | 아래 줄자 | 읽는 값 |
|---|---|---|---|---|
| 옆 지시점 | 차체 옆면, 앞바퀴 축 근처(12-23·12-24와 같은 것) | 2·3 | 앞뒤 줄자(진행 방향) | 앞뒤 이동(cm), 3절은 옆 눈금도 |
| 앞 지시점 | **앞 범퍼 가운데** | 4 | 앞 가로 줄자 | 앞쪽이 옆으로 간 양(cm) |
| 뒤 지시점 | **뒤 범퍼 가운데** | 4 | 뒤 가로 줄자 | 뒤쪽이 옆으로 간 양(cm) |

**재료**
- 30 cm 자 2개 이상(금속 자가 좋다. 안 휜다). 없으면 나무젓가락·볼펜 같은 곧은 막대에 종이 화살표를 붙인다
- 덕트 테이프 또는 절연 테이프(지시점 고정), 마스킹 테이프(바닥 줄자 고정, 출발 표시), 마커
- 줄자 3개:
  - 앞뒤용: 2 m 이상
  - 가로용 2개: 1 m 이상. 1 m 자로 바꿔도 된다
  - mm 눈금이 있는 것이 좋다
- 삼각자 1개(직각 맞추기, 회전 뒤 읽기), 30 cm 자 1개(3절 옆 눈금)

**앞·뒤 지시점 만들기 (그림 (a))**
1. 범퍼 가운데 찾기: 앞 범퍼의 왼쪽 끝에서 오른쪽 끝까지 줄자로 재고 반을 마커로 표시한다. 뒤 범퍼도 같게 한다.
2. 자를 범퍼 위 또는 범퍼 앞면에 **두 군데 이상** 테이프로 감는다.
   - 자의 끝이 범퍼 밖으로 3–5 cm 나오고, 앞뒤 방향(차체 중심선과 나란히)을 향하게 한다.
   - 끝은 바닥에서 0.5–1 cm 위에 온다. 바닥에 닿으면 끌리면서 휜다.
3. 끝을 뾰족하게: 자의 모서리 한 점, 또는 끝에 붙인 종이 화살표의 꼭짓점이 "읽는 점"이다. 마커로 점을 찍어 둔다.
4. **흔들림 확인**: 손가락으로 끝을 옆으로 살짝 밀었다 놓는다. 같은 자리로 돌아와야 한다(±1 mm). 안 돌아오면 테이프를 더 감는다. 주행·회전 중 흔들려 휘면 값이 틀린다.
5. 뒤 지시점도 같게 만든다.
   - **두 지시점이 같은 선 위에 있어야 한다**: 차체 중심선, 즉 앞뒤 방향과 나란한 선이다.
   - 둘 다 범퍼 가운데면 된다. 가운데가 아니어도 두 점이 같은 만큼 옆으로 벗어나 있으면 식이 맞는다. 한쪽만 벗어나면 회전 각도가 틀린다.
6. **L 재기**: 두 지시점 끝 사이 거리를 Husky 옆에서 줄자로 잰다. 앞뒤 방향으로 mm까지 잰다(예 1.052 m).
   - L이 1 % 틀리면 회전 각도도 약 1 % 틀린다.
   - 0-4에서 T3의 `FL=`에 넣고 기록 표에도 적는다.

**옆 지시점 (그림 (c))**: 12-23·12-24에 쓴 것을 그대로 쓴다. 없으면 차체 오른쪽(또는 왼쪽) 옆면, 앞바퀴 축 근처에 같은 방법으로 붙인다. 끝은 옆으로 나와서 앞뒤 줄자 눈금 바로 위에 온다.

**읽는 법 (모든 지시점 공통)**
- 눈을 지시점 끝 **바로 위**에 두고 수직으로 내려다본다. 비스듬히 보면 1 cm 높이 차이로도 몇 mm 틀린다.
- **mm까지 읽는다**(예 `50.3`). 0.5 cm 단위로 읽으면 23° 회전에서 각도 오차가 약 ±2.5 %다. mm로 읽으면 약 ±0.5 %다.
- 회전 뒤에는 지시점 끝이 줄자 위에 있지 않다(그림 (b)). 끝이 Husky 안쪽으로 몇 cm 들어간다(23°에서 4 cm). 이때는 이렇게 읽는다:
  - 삼각자 한 변을 줄자 가장자리에 붙인다.
  - 다른 변을 지시점 끝까지 밀어 댄다.
  - 그 변이 줄자와 만나는 눈금을 읽는다. 눈으로 대충 내리긋지 않는다.
- 읽은 값은 T3 화면의 `>` 뒤에 숫자만 친다(예 `70.4`). 단위 cm.

**가로 줄자 놓기 (4-0에서, 그림 (a))**
- 앞 지시점 끝 바로 밑에 하나, 뒤 지시점 끝 바로 밑에 하나 놓는다. Husky 진행 방향과 **직각**이다. 삼각자 한 변을 Husky 옆면에 대고 다른 변에 줄자를 맞춘다.
- **눈금이 Husky 왼쪽으로 커지게** 놓는다. Husky 뒤에 서서 앞을 볼 때 왼쪽이다. 그래야 왼쪽 회전에서 앞 눈금이 커지고 뒤 눈금이 작아진다.
- 두 지시점이 둘 다 **50 근처**를 가리키게 놓고 테이프로 고정한다. 앞·뒤 눈금 차가 1 cm 안이어야 한다(두 줄자가 평행하고, 같은 눈금이 중심선 위). 26° 돌면 지시점이 약 ±23 cm 움직이므로 20–80 cm가 줄자 위에 있어야 한다.
- 가로 줄자는 지시점 끝 밑, 즉 범퍼보다 3–5 cm 밖에 있다. 제자리 회전에서 바퀴가 지나는 원(중심에서 약 0.45 m)보다 바깥이라 밟히지 않는다. 바퀴와 줄자 사이가 5 cm 넘는지 눈으로 본다.

**앞뒤 줄자와 옆 눈금 (2·3절, 그림 (c)(d))**
- 앞뒤 줄자는 Husky 옆 바닥에 진행 방향으로 놓고 테이프로 고정한다. 2 m 이상, **눈금이 Husky 앞쪽으로 커지게** 놓는다. 옆 지시점이 약 40 cm를 가리키게 놓으면 3절이 약 160 cm에서 끝난다.
- 3절 옆 눈금(`--meas tape_lat`)은 이렇게 잰다:
  - 30 cm 자를 앞뒤 줄자에 직각으로 놓고, 0을 줄자의 **오른쪽 가장자리**에 맞춘다(Husky 뒤에서 앞을 볼 때 오른쪽).
  - 그 0에서 옆 지시점 끝까지 거리를 cm로 읽는다. 끝이 가장자리보다 왼쪽이면 +, 오른쪽이면 −다.
  - 줄자가 Husky 어느 쪽에 있어도 Husky가 왼쪽으로 가면 값이 커진다.
- **4절 전에 앞뒤 줄자를 치운다.** 26° 돌면 앞바퀴가 옆으로 약 0.43 m까지 나와 차체 옆의 줄자를 밟는다.

### 0-4. 터미널 준비 (T1–T4 각각, 열 때마다)

```bash
source ~/jh_ws/ros2_ws/install/setup.bash
source ~/jw_ws/install/setup.bash
cd ~/jw_ws/src/fr3_husky
HS=~/jw_ws/src/fr3_husky/fr3_husky_controller/scripts/husky_sysid_cmd.py
O=~/jw_ws/bags/husky_sysid_261224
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

회전 (bag 포함):
```bash
python3 $HS step --w 0.10 --dur 4 --name dry1 --bag --dry --yes --meas floor2 --floor_L $FL --out $O
ros2 bag info $(ls -d $O/dry1_*/bag | tail -1) | grep -E "Duration|Count"
```
→ 첫 줄 `[DRY: nothing moves] step w +0.10 rad/s for 4.0 s -> about +0.000 m, +22.9 deg (left turn), guard 1.6 x plan + 0.10 m / 10 deg`, 끝 `stopped (completed). ... commanded +0.000 m, +22.9 deg`, `saved ... (cmd.csv, meta.json, bag/)`.
→ bag info: `Duration` 약 10–11 s, `/husky_sysid/dry_cmd_vel` Count `160`, `/imu/data` 약 1000.

지그재그 (명령만):
```bash
python3 $HS step --v 0.10 --w 0.30 --period 4 --dur 8 --name dry2 --dry --yes --meas none --out $O
```
→ 첫 줄 `[DRY: nothing moves] step v +0.10 m/s + w +0.30 rad/s x cos(2 pi t / 4 s) for 8.0 s -> about +0.800 m, -0.1 deg (zigzag, heading swing +-11.1 deg), guard 1.6 x plan + 0.10 m / 1.6 x swing + 10 deg`, 끝 `stopped (completed). ... commanded +0.800 m, -0.0 deg`(±0.0).
- Husky가 움직이면 안 된다(`--dry`). 움직이면 T1을 Ctrl+C로 끄고 기록한다.
- `zigzag needs ...`나 `unrecognized arguments: --period`가 나오면 0-1의 pull이 안 된 것이다. 0-1 grep(`def cmd_at` = 1)부터 다시 한다.
- `--meas floor2 needs --floor_L`이면 T3에서 0-4의 `FL=` 줄을 다시 친다.

---

## 2. HuskyMove 시작, 직진 확인 (5분)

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

### 2-2. 회차 진행 (`--meas tape`, 2절)

1. T3에 명령을 붙여 넣는다 → 첫 줄에 계획(속도, 시간, 예상 이동, 안전장치).
2. `tape START [cm], then Enter = start ... >`에 옆 지시점 눈금을 **숫자만** 치고 Enter → 2.5 s 뒤 0 1 s, 그다음 움직인다.
3. 멈추면 `stopped (completed). odom: forward ...` → `tape END [cm] ... >`에 도착 눈금 숫자만 + Enter.
4. `tape ... m, odom ... m -> tape / odom ..., tape / plan ...` 줄이 나오면 끝. 기록 표에 옮겨 적는다.
- 위험하면 T3 Ctrl+C. 더 급하면 T2 Ctrl+C → T1도 다시 띄우고 2-1부터.

### 2-3. 직진 확인 (고친 컨트롤러인지)

**`f015_0`** 앞 0.15 m/s × 3 s
```bash
python3 $HS step --v 0.15 --dur 3 --name f015_0 --bag --out $O
```
→ `step v +0.15 m/s for 3.0 s -> about +0.450 m, +0.0 deg, guard 1.6 x plan + 0.10 m / 10 deg` → 출발 cm + Enter → `stopped (completed)` → 도착 cm + Enter → `tape ..., tape / plan ...`

**`b015_0`** 뒤 0.15 m/s × 3 s
```bash
python3 $HS step --v -0.15 --dur 3 --name b015_0 --bag --out $O
```
→ `step v -0.15 m/s for 3.0 s -> about -0.450 m, +0.0 deg, guard 1.6 x plan + 0.10 m / 10 deg` → 출발 cm + Enter → `stopped (completed)` → 도착 cm + Enter → `tape ..., tape / plan ...`

판정 (`tape / plan`):
- **0.95–1.05** (12-24는 1.000): 3절로 간다.
- 0.45–0.55: 고치기 전 컨트롤러가 쓰이고 있다. T2·T1 Ctrl+C, 0-1의 컨트롤러 확인 블록부터 다시 한다. 다시 빌드한 뒤에도 같으면 오늘은 멈춘다(회전 값이 다 틀린다).
- 그 밖: T2·T1 Ctrl+C, 화면 사진, 오늘은 멈춘다.

---

## 3. 긴 직진 (10분, 4회, 케이블 여유가 있을 때만)

0.20 m/s × 6 s = 1.2 m. 12-23·12-24 직진은 최대 0.6 m였다. 길게 가면 좌우 바퀴의 작은 차이가 옆 벗어남으로 커진다. odom은 이것을 못 본다(좌우 바퀴 값이 같게 나온다). 손 측정(옆 눈금)과 자이로로 본다.
- **0-2의 케이블 확인(1.5 m)을 통과 못 했으면 이 절은 건너뛰고 4절로 간다.**
- 앞뒤 줄자가 출발 눈금에서 앞으로 1.3 m 이상 있는지 본다(출발 40 cm면 170 cm까지).
- 예상: 줄자/계획 0.98–1.02. 옆 이동은 1 cm 안. 12-24 자이로로 본 약 0.4°/m를 그대로 1.2 m에 쓰면 약 0.5 cm다.
- 회차 진행: `lateral START >`(옆 눈금, 0-3 "앞뒤 줄자와 옆 눈금") → `tape START >`(Enter = 출발) → 멈춤 → `tape END >` → `lateral END >` → `tape ..., tape / plan ...`, `lateral shift ... cm (+ = left), odom lateral ... cm`.
- 앞으로 가는 동안 한 사람은 케이블을 본다. 당겨지기 시작하면 T3 Ctrl+C.

**1/4 `f020d_1`** 앞 0.20 m/s × 6 s
```bash
python3 $HS step --v 0.2 --dur 6 --name f020d_1 --bag --meas tape_lat --out $O
```
→ `step v +0.20 m/s for 6.0 s -> about +1.200 m, +0.0 deg, guard 1.6 x plan + 0.10 m / 10 deg` → 옆 cm, 출발 cm → `stopped (completed)` → 도착 cm, 옆 cm → `tape ...`, `lateral shift ...`

**2/4 `b020d_1`** 뒤 0.20 m/s × 6 s
```bash
python3 $HS step --v -0.2 --dur 6 --name b020d_1 --bag --meas tape_lat --out $O
```
→ `step v -0.20 m/s for 6.0 s -> about -1.200 m, +0.0 deg, guard 1.6 x plan + 0.10 m / 10 deg` → 옆 cm, 출발 cm → `stopped (completed)` → 도착 cm, 옆 cm → `tape ...`, `lateral shift ...`

**3/4 `f020d_2`** 앞 0.20 m/s × 6 s
```bash
python3 $HS step --v 0.2 --dur 6 --name f020d_2 --bag --meas tape_lat --out $O
```
→ `step v +0.20 m/s for 6.0 s -> about +1.200 m, +0.0 deg, guard 1.6 x plan + 0.10 m / 10 deg` → 옆 cm, 출발 cm → `stopped (completed)` → 도착 cm, 옆 cm → `tape ...`, `lateral shift ...`

**4/4 `b020d_2`** 뒤 0.20 m/s × 6 s
```bash
python3 $HS step --v -0.2 --dur 6 --name b020d_2 --bag --meas tape_lat --out $O
```
→ `step v -0.20 m/s for 6.0 s -> about -1.200 m, +0.0 deg, guard 1.6 x plan + 0.10 m / 10 deg` → 옆 cm, 출발 cm → `stopped (completed)` → 도착 cm, 옆 cm → `tape ...`, `lateral shift ...`

- 옆으로 3 cm 넘게 벗어나면 메모한다. 뒤로 가는 회차가 대략 되돌린다.
- `odom lateral`은 0.0으로 나올 것이다. 손 값과 자이로가 기준이다.

---

## 4. 제자리 회전 (35분, 26회)

### 4-0. 줄자 바꾸기

1. **앞뒤 줄자를 치운다**(옆 지시점은 붙여 둔다). 26° 돌면 앞바퀴가 차체 옆의 줄자를 밟는다.
2. Husky를 그 자리에 둔 채 가로 줄자 2개를 깐다(0-3 "가로 줄자 놓기", 그림 (a)).
   - 앞·뒤 지시점 끝 바로 밑에, 진행 방향과 직각으로 놓는다.
   - 눈금은 Husky 왼쪽으로 커지게, 두 지시점이 50 근처를 가리키게 한다.
3. 앞·뒤 눈금을 읽어 차가 1 cm 안인지 본다. 기록 표 "4-0 시작 눈금"에 적는다.
4. 반지름 1 m 원 안에 사람·물건이 없는지 본다.

**회차 진행 (`--meas floor2`, 4절 공통)**
1. T3에 명령을 붙여 넣는다 → `step w ... -> about +0.000 m, +22.9 deg (left turn), guard ...`.
2. `FRONT tape START [cm] (under the front pointer) >`에 앞 지시점 눈금(mm까지) + Enter.
3. `REAR tape START [cm] (under the rear pointer), then Enter = start ... >`에 뒤 지시점 눈금 + Enter → 2.5 s 뒤 0 1 s, 그다음 돈다.
4. 멈추면 `stopped (completed). odom: ... yaw +xx.xx deg; commanded +0.000 m, +xx.x deg` → `FRONT tape END [cm] >`에 앞 눈금, `REAR tape END [cm] >`에 뒤 눈금(삼각자로).
5. `floor yaw ... deg, odom yaw ... deg -> odom / floor ..., floor / plan ...; centre shift ... cm` 줄이 나오면 끝. 기록 표에 바닥°·odom°·odom/floor를 적는다.
- 다음 회차의 START는 방금 회차의 END와 같은 자리다. 그래도 다시 읽어서 친다.

### 4-1. 방향 확인 (0.10 rad/s × 2 s, 약 11°)

**`l010_0`** 왼쪽 0.10 rad/s × 2 s
```bash
python3 $HS step --w 0.1 --dur 2 --name l010_0 --bag --meas floor2 --floor_L $FL --out $O
```
→ `step w +0.10 rad/s for 2.0 s -> about +0.000 m, +11.5 deg (left turn), guard 1.6 x plan + 0.10 m / 10 deg` → 앞 cm, 뒤 cm → `stopped (completed)` → 앞 cm, 뒤 cm → `floor yaw ...`

**`r010_0`** 오른쪽 0.10 rad/s × 2 s
```bash
python3 $HS step --w -0.1 --dur 2 --name r010_0 --bag --meas floor2 --floor_L $FL --out $O
```
→ `step w -0.10 rad/s for 2.0 s -> about +0.000 m, -11.5 deg (right turn), guard 1.6 x plan + 0.10 m / 10 deg` → 앞 cm, 뒤 cm → `stopped (completed)` → 앞 cm, 뒤 cm → `floor yaw ...`

판정:
- `l010_0`에서 Husky가 **위에서 볼 때 반시계(왼쪽)**로 돌아야 한다. 앞 눈금이 커지고 뒤 눈금이 작아지며, `floor yaw`가 +다.
  - 바닥 yaw가 −인데 Husky는 왼쪽으로 돌았으면 가로 줄자 방향이 반대다. 두 줄자를 뒤집어 놓는다(4-0). 이 두 회차는 메모만 하고 계속한다.
  - Husky가 오른쪽으로 돌았으면 T2 Ctrl+C로 끄고 기록한다(회전 부호가 반대).
- **`odom yaw`를 본다**: 바닥 yaw와 부호가 같고 0이 아니어야 한다.
  - `odom / floor`가 0.8–1.25면 odom yaw가 대략 맞다. 이 밖이어도 계속한다. 그 비가 오늘 구하는 값이다.
  - odom yaw가 ±0.5° 안(거의 0)이면 odom이 회전을 못 본다. 안전장치가 회전에 안 듣는다. 계속하되 T3 앞 사람이 눈으로 본다(45° 넘게 돌면 Ctrl+C). 기록 표에 적는다.
  - `abort: odom yaw ...`가 나오면(odom yaw가 계획의 1.6배 + 10° 넘음) 멈춘 자리에서 바닥 눈금만 읽고 기록한다. 4절은 0.05·0.10만 하고 5절로 간다.
- 거의 안 돌면(바닥 yaw 2° 미만) 기록하고 4-2(0.05)는 건너뛰고 4-3(0.10)부터 한다.

### 4-2. 0.05 rad/s × 4 s (예상 11.5°)

스키드 조향은 느린 회전에서 바퀴가 옆으로 끌리는 힘을 못 이겨 덜 돌 수 있다. 덜 돌아도 그대로 기록한다.

**1/24 `l005_1`** 왼쪽 0.05 rad/s × 4 s
```bash
python3 $HS step --w 0.05 --dur 4 --name l005_1 --bag --meas floor2 --floor_L $FL --out $O
```
→ `step w +0.05 rad/s for 4.0 s -> about +0.000 m, +11.5 deg (left turn), guard 1.6 x plan + 0.10 m / 10 deg` → 앞 cm, 뒤 cm → `stopped (completed)` → 앞 cm, 뒤 cm → `floor yaw ...`

**2/24 `r005_1`** 오른쪽 0.05 rad/s × 4 s
```bash
python3 $HS step --w -0.05 --dur 4 --name r005_1 --bag --meas floor2 --floor_L $FL --out $O
```
→ `step w -0.05 rad/s for 4.0 s -> about +0.000 m, -11.5 deg (right turn), guard 1.6 x plan + 0.10 m / 10 deg` → 앞 cm, 뒤 cm → `stopped (completed)` → 앞 cm, 뒤 cm → `floor yaw ...`

**3/24 `l005_2`** 왼쪽 0.05 rad/s × 4 s
```bash
python3 $HS step --w 0.05 --dur 4 --name l005_2 --bag --meas floor2 --floor_L $FL --out $O
```
→ `step w +0.05 rad/s for 4.0 s -> about +0.000 m, +11.5 deg (left turn), guard 1.6 x plan + 0.10 m / 10 deg` → 앞 cm, 뒤 cm → `stopped (completed)` → 앞 cm, 뒤 cm → `floor yaw ...`

**4/24 `r005_2`** 오른쪽 0.05 rad/s × 4 s
```bash
python3 $HS step --w -0.05 --dur 4 --name r005_2 --bag --meas floor2 --floor_L $FL --out $O
```
→ `step w -0.05 rad/s for 4.0 s -> about +0.000 m, -11.5 deg (right turn), guard 1.6 x plan + 0.10 m / 10 deg` → 앞 cm, 뒤 cm → `stopped (completed)` → 앞 cm, 뒤 cm → `floor yaw ...`

**5/24 `l005_3`** 왼쪽 0.05 rad/s × 4 s
```bash
python3 $HS step --w 0.05 --dur 4 --name l005_3 --bag --meas floor2 --floor_L $FL --out $O
```
→ `step w +0.05 rad/s for 4.0 s -> about +0.000 m, +11.5 deg (left turn), guard 1.6 x plan + 0.10 m / 10 deg` → 앞 cm, 뒤 cm → `stopped (completed)` → 앞 cm, 뒤 cm → `floor yaw ...`

**6/24 `r005_3`** 오른쪽 0.05 rad/s × 4 s
```bash
python3 $HS step --w -0.05 --dur 4 --name r005_3 --bag --meas floor2 --floor_L $FL --out $O
```
→ `step w -0.05 rad/s for 4.0 s -> about +0.000 m, -11.5 deg (right turn), guard 1.6 x plan + 0.10 m / 10 deg` → 앞 cm, 뒤 cm → `stopped (completed)` → 앞 cm, 뒤 cm → `floor yaw ...`

### 4-3. 0.10 rad/s × 4 s (예상 22.9°)

**7/24 `l010_1`** 왼쪽 0.10 rad/s × 4 s
```bash
python3 $HS step --w 0.1 --dur 4 --name l010_1 --bag --meas floor2 --floor_L $FL --out $O
```
→ `step w +0.10 rad/s for 4.0 s -> about +0.000 m, +22.9 deg (left turn), guard 1.6 x plan + 0.10 m / 10 deg` → 앞 cm, 뒤 cm → `stopped (completed)` → 앞 cm, 뒤 cm → `floor yaw ...`

**8/24 `r010_1`** 오른쪽 0.10 rad/s × 4 s
```bash
python3 $HS step --w -0.1 --dur 4 --name r010_1 --bag --meas floor2 --floor_L $FL --out $O
```
→ `step w -0.10 rad/s for 4.0 s -> about +0.000 m, -22.9 deg (right turn), guard 1.6 x plan + 0.10 m / 10 deg` → 앞 cm, 뒤 cm → `stopped (completed)` → 앞 cm, 뒤 cm → `floor yaw ...`

**9/24 `l010_2`** 왼쪽 0.10 rad/s × 4 s
```bash
python3 $HS step --w 0.1 --dur 4 --name l010_2 --bag --meas floor2 --floor_L $FL --out $O
```
→ `step w +0.10 rad/s for 4.0 s -> about +0.000 m, +22.9 deg (left turn), guard 1.6 x plan + 0.10 m / 10 deg` → 앞 cm, 뒤 cm → `stopped (completed)` → 앞 cm, 뒤 cm → `floor yaw ...`

**10/24 `r010_2`** 오른쪽 0.10 rad/s × 4 s
```bash
python3 $HS step --w -0.1 --dur 4 --name r010_2 --bag --meas floor2 --floor_L $FL --out $O
```
→ `step w -0.10 rad/s for 4.0 s -> about +0.000 m, -22.9 deg (right turn), guard 1.6 x plan + 0.10 m / 10 deg` → 앞 cm, 뒤 cm → `stopped (completed)` → 앞 cm, 뒤 cm → `floor yaw ...`

**11/24 `l010_3`** 왼쪽 0.10 rad/s × 4 s
```bash
python3 $HS step --w 0.1 --dur 4 --name l010_3 --bag --meas floor2 --floor_L $FL --out $O
```
→ `step w +0.10 rad/s for 4.0 s -> about +0.000 m, +22.9 deg (left turn), guard 1.6 x plan + 0.10 m / 10 deg` → 앞 cm, 뒤 cm → `stopped (completed)` → 앞 cm, 뒤 cm → `floor yaw ...`

**12/24 `r010_3`** 오른쪽 0.10 rad/s × 4 s
```bash
python3 $HS step --w -0.1 --dur 4 --name r010_3 --bag --meas floor2 --floor_L $FL --out $O
```
→ `step w -0.10 rad/s for 4.0 s -> about +0.000 m, -22.9 deg (right turn), guard 1.6 x plan + 0.10 m / 10 deg` → 앞 cm, 뒤 cm → `stopped (completed)` → 앞 cm, 뒤 cm → `floor yaw ...`

### 4-4. 0.20 rad/s × 2 s (예상 22.9°)

**13/24 `l020_1`** 왼쪽 0.20 rad/s × 2 s
```bash
python3 $HS step --w 0.2 --dur 2 --name l020_1 --bag --meas floor2 --floor_L $FL --out $O
```
→ `step w +0.20 rad/s for 2.0 s -> about +0.000 m, +22.9 deg (left turn), guard 1.6 x plan + 0.10 m / 10 deg` → 앞 cm, 뒤 cm → `stopped (completed)` → 앞 cm, 뒤 cm → `floor yaw ...`

**14/24 `r020_1`** 오른쪽 0.20 rad/s × 2 s
```bash
python3 $HS step --w -0.2 --dur 2 --name r020_1 --bag --meas floor2 --floor_L $FL --out $O
```
→ `step w -0.20 rad/s for 2.0 s -> about +0.000 m, -22.9 deg (right turn), guard 1.6 x plan + 0.10 m / 10 deg` → 앞 cm, 뒤 cm → `stopped (completed)` → 앞 cm, 뒤 cm → `floor yaw ...`

**15/24 `l020_2`** 왼쪽 0.20 rad/s × 2 s
```bash
python3 $HS step --w 0.2 --dur 2 --name l020_2 --bag --meas floor2 --floor_L $FL --out $O
```
→ `step w +0.20 rad/s for 2.0 s -> about +0.000 m, +22.9 deg (left turn), guard 1.6 x plan + 0.10 m / 10 deg` → 앞 cm, 뒤 cm → `stopped (completed)` → 앞 cm, 뒤 cm → `floor yaw ...`

**16/24 `r020_2`** 오른쪽 0.20 rad/s × 2 s
```bash
python3 $HS step --w -0.2 --dur 2 --name r020_2 --bag --meas floor2 --floor_L $FL --out $O
```
→ `step w -0.20 rad/s for 2.0 s -> about +0.000 m, -22.9 deg (right turn), guard 1.6 x plan + 0.10 m / 10 deg` → 앞 cm, 뒤 cm → `stopped (completed)` → 앞 cm, 뒤 cm → `floor yaw ...`

**17/24 `l020_3`** 왼쪽 0.20 rad/s × 2 s
```bash
python3 $HS step --w 0.2 --dur 2 --name l020_3 --bag --meas floor2 --floor_L $FL --out $O
```
→ `step w +0.20 rad/s for 2.0 s -> about +0.000 m, +22.9 deg (left turn), guard 1.6 x plan + 0.10 m / 10 deg` → 앞 cm, 뒤 cm → `stopped (completed)` → 앞 cm, 뒤 cm → `floor yaw ...`

**18/24 `r020_3`** 오른쪽 0.20 rad/s × 2 s
```bash
python3 $HS step --w -0.2 --dur 2 --name r020_3 --bag --meas floor2 --floor_L $FL --out $O
```
→ `step w -0.20 rad/s for 2.0 s -> about +0.000 m, -22.9 deg (right turn), guard 1.6 x plan + 0.10 m / 10 deg` → 앞 cm, 뒤 cm → `stopped (completed)` → 앞 cm, 뒤 cm → `floor yaw ...`

### 4-5. 0.30 rad/s × 1.5 s (예상 25.8°)

오늘 가장 빠른 회전이다. Ctrl+C로 멈추면 3–5° 더 돈다.

**19/24 `l030_1`** 왼쪽 0.30 rad/s × 1.5 s
```bash
python3 $HS step --w 0.3 --dur 1.5 --name l030_1 --bag --meas floor2 --floor_L $FL --out $O
```
→ `step w +0.30 rad/s for 1.5 s -> about +0.000 m, +25.8 deg (left turn), guard 1.6 x plan + 0.10 m / 10 deg` → 앞 cm, 뒤 cm → `stopped (completed)` → 앞 cm, 뒤 cm → `floor yaw ...`

**20/24 `r030_1`** 오른쪽 0.30 rad/s × 1.5 s
```bash
python3 $HS step --w -0.3 --dur 1.5 --name r030_1 --bag --meas floor2 --floor_L $FL --out $O
```
→ `step w -0.30 rad/s for 1.5 s -> about +0.000 m, -25.8 deg (right turn), guard 1.6 x plan + 0.10 m / 10 deg` → 앞 cm, 뒤 cm → `stopped (completed)` → 앞 cm, 뒤 cm → `floor yaw ...`

**21/24 `l030_2`** 왼쪽 0.30 rad/s × 1.5 s
```bash
python3 $HS step --w 0.3 --dur 1.5 --name l030_2 --bag --meas floor2 --floor_L $FL --out $O
```
→ `step w +0.30 rad/s for 1.5 s -> about +0.000 m, +25.8 deg (left turn), guard 1.6 x plan + 0.10 m / 10 deg` → 앞 cm, 뒤 cm → `stopped (completed)` → 앞 cm, 뒤 cm → `floor yaw ...`

**22/24 `r030_2`** 오른쪽 0.30 rad/s × 1.5 s
```bash
python3 $HS step --w -0.3 --dur 1.5 --name r030_2 --bag --meas floor2 --floor_L $FL --out $O
```
→ `step w -0.30 rad/s for 1.5 s -> about +0.000 m, -25.8 deg (right turn), guard 1.6 x plan + 0.10 m / 10 deg` → 앞 cm, 뒤 cm → `stopped (completed)` → 앞 cm, 뒤 cm → `floor yaw ...`

**23/24 `l030_3`** 왼쪽 0.30 rad/s × 1.5 s
```bash
python3 $HS step --w 0.3 --dur 1.5 --name l030_3 --bag --meas floor2 --floor_L $FL --out $O
```
→ `step w +0.30 rad/s for 1.5 s -> about +0.000 m, +25.8 deg (left turn), guard 1.6 x plan + 0.10 m / 10 deg` → 앞 cm, 뒤 cm → `stopped (completed)` → 앞 cm, 뒤 cm → `floor yaw ...`

**24/24 `r030_3`** 오른쪽 0.30 rad/s × 1.5 s
```bash
python3 $HS step --w -0.3 --dur 1.5 --name r030_3 --bag --meas floor2 --floor_L $FL --out $O
```
→ `step w -0.30 rad/s for 1.5 s -> about +0.000 m, -25.8 deg (right turn), guard 1.6 x plan + 0.10 m / 10 deg` → 앞 cm, 뒤 cm → `stopped (completed)` → 앞 cm, 뒤 cm → `floor yaw ...`

4절 끝나면 (T3):
```bash
python3 $HS summary --out $O | tail -26
```
→ `yaw`(odom)와 `floor` 열을 본다. 같은 속도·방향끼리 `floor`가 ±10 % 안이면 정상이다. 한 회차만 크게 다르면 그 회차만 이름 끝에 `r`을 붙여 한 번 더 한다(예: `--name r030_3r`).

### 4-6. 방향 되돌리기, 가로 줄자 치우기

- 앞 눈금 − 뒤 눈금이 4-0 처음 값과 2 cm 넘게 다르면 Husky가 약 1° 넘게 돌아가 있다. 아래로 되돌린다(`move` 회차는 분석에서 빠진다):
```bash
python3 $HS step --w 0.05 --dur 1 --name move11 --bag --meas floor2 --floor_L $FL --out $O
```
  → 왼쪽으로 약 2.9°. 오른쪽으로는 `--w -0.05`. 차가 처음 값 ±1 cm 안이 될 때까지 `move12`, `move13`…으로 한다(작게는 `--dur 0.5`).
- **가로 줄자 2개를 치운다**(5·6절에서 앞으로 가며 밟는다). 바닥의 출발 X 표시는 그대로 둔다.

---

## 5. 곡선 (10분, 8회)

전진 0.15 m/s + 회전 ±0.15 rad/s × 3 s다(반지름 1 m, 45 cm, 25.8°). 앞으로 곡선을 간 뒤 같은 곡선을 거꾸로 되짚어(v, w 둘 다 부호 반대) 제자리로 돌아온다. 손 측정은 없다(`--meas none`, Enter = 시작). odom과 자이로만 쓴다.
- 바닥 줄자가 모두 치워졌는지 본다. 공간은 "바닥 공간" 표의 5절 줄이다(옆 0.62 m).
- 되짚는 회차는 화면에 반대 방향 회전(`right turn` / `left turn`)으로 나온다. 뒤로 가면서 돌아오는 것이라 맞다.
- 한 쌍(앞 + 되짚기)이 끝나면 오른쪽 앞바퀴가 출발 X 표시에서 얼마나 떨어졌는지(앞뒤·옆 cm, 눈대중) 기록 표 메모에 적는다. 곡선 응답의 좌우 비대칭이 여기에 나온다.

**1/8 `a15fl_1`** 앞 + 왼쪽
```bash
python3 $HS step --v 0.15 --w 0.15 --dur 3 --name a15fl_1 --bag --meas none --out $O
```
→ `step v +0.15 m/s + w +0.15 rad/s for 3.0 s -> about +0.450 m, +25.8 deg (left turn), guard 1.6 x plan + 0.10 m / 10 deg` → Enter → `stopped (completed). odom: forward ..., lateral ..., yaw ...`

**2/8 `a15bl_1`** 뒤로 되짚기 (바로 앞 회차를 거꾸로)
```bash
python3 $HS step --v -0.15 --w -0.15 --dur 3 --name a15bl_1 --bag --meas none --out $O
```
→ `step v -0.15 m/s + w -0.15 rad/s for 3.0 s -> about -0.450 m, -25.8 deg (right turn), guard 1.6 x plan + 0.10 m / 10 deg` → Enter → `stopped (completed). odom: forward ..., lateral ..., yaw ...`

**3/8 `a15fr_1`** 앞 + 오른쪽
```bash
python3 $HS step --v 0.15 --w -0.15 --dur 3 --name a15fr_1 --bag --meas none --out $O
```
→ `step v +0.15 m/s + w -0.15 rad/s for 3.0 s -> about +0.450 m, -25.8 deg (right turn), guard 1.6 x plan + 0.10 m / 10 deg` → Enter → `stopped (completed). odom: forward ..., lateral ..., yaw ...`

**4/8 `a15br_1`** 뒤로 되짚기
```bash
python3 $HS step --v -0.15 --w 0.15 --dur 3 --name a15br_1 --bag --meas none --out $O
```
→ `step v -0.15 m/s + w +0.15 rad/s for 3.0 s -> about -0.450 m, +25.8 deg (left turn), guard 1.6 x plan + 0.10 m / 10 deg` → Enter → `stopped (completed). odom: forward ..., lateral ..., yaw ...`

**5/8 `a15fl_2`** 앞 + 왼쪽
```bash
python3 $HS step --v 0.15 --w 0.15 --dur 3 --name a15fl_2 --bag --meas none --out $O
```
→ `step v +0.15 m/s + w +0.15 rad/s for 3.0 s -> about +0.450 m, +25.8 deg (left turn), guard 1.6 x plan + 0.10 m / 10 deg` → Enter → `stopped (completed). odom: forward ..., lateral ..., yaw ...`

**6/8 `a15bl_2`** 뒤로 되짚기
```bash
python3 $HS step --v -0.15 --w -0.15 --dur 3 --name a15bl_2 --bag --meas none --out $O
```
→ `step v -0.15 m/s + w -0.15 rad/s for 3.0 s -> about -0.450 m, -25.8 deg (right turn), guard 1.6 x plan + 0.10 m / 10 deg` → Enter → `stopped (completed). odom: forward ..., lateral ..., yaw ...`

**7/8 `a15fr_2`** 앞 + 오른쪽
```bash
python3 $HS step --v 0.15 --w -0.15 --dur 3 --name a15fr_2 --bag --meas none --out $O
```
→ `step v +0.15 m/s + w -0.15 rad/s for 3.0 s -> about +0.450 m, -25.8 deg (right turn), guard 1.6 x plan + 0.10 m / 10 deg` → Enter → `stopped (completed). odom: forward ..., lateral ..., yaw ...`

**8/8 `a15br_2`** 뒤로 되짚기
```bash
python3 $HS step --v -0.15 --w 0.15 --dur 3 --name a15br_2 --bag --meas none --out $O
```
→ `step v -0.15 m/s + w +0.15 rad/s for 3.0 s -> about -0.450 m, +25.8 deg (left turn), guard 1.6 x plan + 0.10 m / 10 deg` → Enter → `stopped (completed). odom: forward ..., lateral ..., yaw ...`

---

## 6. 지그재그 (20분, 12회)

![계획한 경로](figures/husky_sysid_1224_paths.png)

**무엇인가.** 전진 속도는 0.10 m/s로 일정하다. 회전 명령은 W × cos(2π t / P)로 왼쪽·오른쪽을 번갈아 보낸다.
- 그러면 Husky 방향이 시작 방향을 가운데로 ±W P / 2π 사이를 오가며 S자로 간다.
- 시간을 주기의 정수배(8 s)로 하면 끝에 방향이 시작 방향으로 돌아오고, 옆으로도 거의 제자리(1 cm 안)에 온다.
- 처음 반 주기는 왼쪽으로 돈다. 그래서 경로는 왼쪽으로 부풀었다가 돌아온다(그림 2 오른쪽).

| 주기 P | 회차 | 방향 진폭 | 옆 최대 | 회전 주파수 |
|---|---|---|---|---|
| 2 s | `zz2` | ±5.3° | 0.5 cm | 0.5 Hz |
| 4 s | `zz4` | ±11.1° | 2.2 cm | 0.25 Hz |
| 8 s | `zz8` | ±22.3° | 9.2 cm | 0.125 Hz |

**왜 하나.**
1. 회전 응답을 주파수별로 본다. 같은 W(0.30 rad/s)를 다른 빠르기로 흔든다. 지연이 크면 빠른 주기(P 2 s)에서 실제 방향 진폭이 줄고 늦어진다. 4절 계단 응답과 같은 지연·τ가 나와야 1차 지연 + 지연 모델이 맞다는 뜻이다.
2. 전진하면서 돌 때도 회전 배율이 4절(제자리)과 같은지 본다. 스키드 조향은 전진 중에 바퀴가 덜 끌려 더 잘 돌 수 있다.
3. 모델 검증 궤적이다. 4절에서 구한 값으로 이 경로를 예측해 실물과 비교한다.

**회차 진행**: 손 측정이 없다(`--meas none`). Enter = 시작이다. 한 쌍(앞 + 되짚기) 뒤 오른쪽 앞바퀴가 출발 X 표시에서 얼마나 떨어졌는지(cm, 눈대중) 메모한다.
- 앞으로 가는 회차는 0.8 m 간다. 공간은 "바닥 공간" 표의 6절 줄이다.
- 안전장치: 방향 진폭 × 1.6 + 10°(P 8 s면 약 46°)를 odom yaw가 넘으면 멈춘다.
- 예상 화면(`zz4f_1`): `stopped (completed). odom: forward +0.79 m, lateral 0.00 m 근처, yaw 0° 근처`.

**케이블 여유가 0.8 m 안 될 때(0-2에서 0.9 m 확인을 통과 못 함)는 아래 짧은 판 4회만 한다**(4 s, 0.4 m, P 8 s는 없음). 통과했으면 이 4회는 건너뛰고 6-1로 간다.

**1/4 `zz2fs_1`** 앞, 주기 2 s, 4 s (0.4 m)
```bash
python3 $HS step --v 0.1 --w 0.3 --period 2 --dur 4 --name zz2fs_1 --bag --meas none --out $O
```
→ `step v +0.10 m/s + w +0.30 rad/s x cos(2 pi t / 2 s) for 4.0 s -> about +0.400 m, -0.3 deg (zigzag, heading swing +-5.3 deg), guard 1.6 x plan + 0.10 m / 1.6 x swing + 10 deg` → Enter → `stopped (completed). odom: forward ..., lateral ..., yaw ...`

**2/4 `zz2bs_1`** 뒤로 되짚기, 주기 2 s, 4 s (0.4 m)
```bash
python3 $HS step --v -0.1 --w -0.3 --period 2 --dur 4 --name zz2bs_1 --bag --meas none --out $O
```
→ `step v -0.10 m/s + w -0.30 rad/s x cos(2 pi t / 2 s) for 4.0 s -> about -0.400 m, +0.3 deg (zigzag, heading swing +-5.3 deg), guard 1.6 x plan + 0.10 m / 1.6 x swing + 10 deg` → Enter → `stopped (completed). odom: forward ..., lateral ..., yaw ...`

**3/4 `zz4fs_1`** 앞, 주기 4 s, 4 s (0.4 m)
```bash
python3 $HS step --v 0.1 --w 0.3 --period 4 --dur 4 --name zz4fs_1 --bag --meas none --out $O
```
→ `step v +0.10 m/s + w +0.30 rad/s x cos(2 pi t / 4 s) for 4.0 s -> about +0.400 m, -0.1 deg (zigzag, heading swing +-11.1 deg), guard 1.6 x plan + 0.10 m / 1.6 x swing + 10 deg` → Enter → `stopped (completed). odom: forward ..., lateral ..., yaw ...`

**4/4 `zz4bs_1`** 뒤로 되짚기, 주기 4 s, 4 s (0.4 m)
```bash
python3 $HS step --v -0.1 --w -0.3 --period 4 --dur 4 --name zz4bs_1 --bag --meas none --out $O
```
→ `step v -0.10 m/s + w -0.30 rad/s x cos(2 pi t / 4 s) for 4.0 s -> about -0.400 m, +0.1 deg (zigzag, heading swing +-11.1 deg), guard 1.6 x plan + 0.10 m / 1.6 x swing + 10 deg` → Enter → `stopped (completed). odom: forward ..., lateral ..., yaw ...`

### 6-1. 지그재그 12회 (P 2 → 4 → 8 s, 각각 앞 + 되짚기 2쌍)

**1/12 `zz2f_1`** 앞, 주기 2 s
```bash
python3 $HS step --v 0.1 --w 0.3 --period 2 --dur 8 --name zz2f_1 --bag --meas none --out $O
```
→ `step v +0.10 m/s + w +0.30 rad/s x cos(2 pi t / 2 s) for 8.0 s -> about +0.800 m, -0.3 deg (zigzag, heading swing +-5.3 deg), guard 1.6 x plan + 0.10 m / 1.6 x swing + 10 deg` → Enter → `stopped (completed). odom: forward ..., lateral ..., yaw ...`

**2/12 `zz2b_1`** 뒤로 되짚기, 주기 2 s
```bash
python3 $HS step --v -0.1 --w -0.3 --period 2 --dur 8 --name zz2b_1 --bag --meas none --out $O
```
→ `step v -0.10 m/s + w -0.30 rad/s x cos(2 pi t / 2 s) for 8.0 s -> about -0.800 m, +0.3 deg (zigzag, heading swing +-5.3 deg), guard 1.6 x plan + 0.10 m / 1.6 x swing + 10 deg` → Enter → `stopped (completed). odom: forward ..., lateral ..., yaw ...`

**3/12 `zz2f_2`** 앞, 주기 2 s
```bash
python3 $HS step --v 0.1 --w 0.3 --period 2 --dur 8 --name zz2f_2 --bag --meas none --out $O
```
→ `step v +0.10 m/s + w +0.30 rad/s x cos(2 pi t / 2 s) for 8.0 s -> about +0.800 m, -0.3 deg (zigzag, heading swing +-5.3 deg), guard 1.6 x plan + 0.10 m / 1.6 x swing + 10 deg` → Enter → `stopped (completed). odom: forward ..., lateral ..., yaw ...`

**4/12 `zz2b_2`** 뒤로 되짚기, 주기 2 s
```bash
python3 $HS step --v -0.1 --w -0.3 --period 2 --dur 8 --name zz2b_2 --bag --meas none --out $O
```
→ `step v -0.10 m/s + w -0.30 rad/s x cos(2 pi t / 2 s) for 8.0 s -> about -0.800 m, +0.3 deg (zigzag, heading swing +-5.3 deg), guard 1.6 x plan + 0.10 m / 1.6 x swing + 10 deg` → Enter → `stopped (completed). odom: forward ..., lateral ..., yaw ...`

**5/12 `zz4f_1`** 앞, 주기 4 s
```bash
python3 $HS step --v 0.1 --w 0.3 --period 4 --dur 8 --name zz4f_1 --bag --meas none --out $O
```
→ `step v +0.10 m/s + w +0.30 rad/s x cos(2 pi t / 4 s) for 8.0 s -> about +0.800 m, -0.1 deg (zigzag, heading swing +-11.1 deg), guard 1.6 x plan + 0.10 m / 1.6 x swing + 10 deg` → Enter → `stopped (completed). odom: forward ..., lateral ..., yaw ...`

**6/12 `zz4b_1`** 뒤로 되짚기, 주기 4 s
```bash
python3 $HS step --v -0.1 --w -0.3 --period 4 --dur 8 --name zz4b_1 --bag --meas none --out $O
```
→ `step v -0.10 m/s + w -0.30 rad/s x cos(2 pi t / 4 s) for 8.0 s -> about -0.800 m, +0.1 deg (zigzag, heading swing +-11.1 deg), guard 1.6 x plan + 0.10 m / 1.6 x swing + 10 deg` → Enter → `stopped (completed). odom: forward ..., lateral ..., yaw ...`

**7/12 `zz4f_2`** 앞, 주기 4 s
```bash
python3 $HS step --v 0.1 --w 0.3 --period 4 --dur 8 --name zz4f_2 --bag --meas none --out $O
```
→ `step v +0.10 m/s + w +0.30 rad/s x cos(2 pi t / 4 s) for 8.0 s -> about +0.800 m, -0.1 deg (zigzag, heading swing +-11.1 deg), guard 1.6 x plan + 0.10 m / 1.6 x swing + 10 deg` → Enter → `stopped (completed). odom: forward ..., lateral ..., yaw ...`

**8/12 `zz4b_2`** 뒤로 되짚기, 주기 4 s
```bash
python3 $HS step --v -0.1 --w -0.3 --period 4 --dur 8 --name zz4b_2 --bag --meas none --out $O
```
→ `step v -0.10 m/s + w -0.30 rad/s x cos(2 pi t / 4 s) for 8.0 s -> about -0.800 m, +0.1 deg (zigzag, heading swing +-11.1 deg), guard 1.6 x plan + 0.10 m / 1.6 x swing + 10 deg` → Enter → `stopped (completed). odom: forward ..., lateral ..., yaw ...`

**9/12 `zz8f_1`** 앞, 주기 8 s
```bash
python3 $HS step --v 0.1 --w 0.3 --period 8 --dur 8 --name zz8f_1 --bag --meas none --out $O
```
→ `step v +0.10 m/s + w +0.30 rad/s x cos(2 pi t / 8 s) for 8.0 s -> about +0.800 m, -0.0 deg (zigzag, heading swing +-22.3 deg), guard 1.6 x plan + 0.10 m / 1.6 x swing + 10 deg` → Enter → `stopped (completed). odom: forward ..., lateral ..., yaw ...`

**10/12 `zz8b_1`** 뒤로 되짚기, 주기 8 s
```bash
python3 $HS step --v -0.1 --w -0.3 --period 8 --dur 8 --name zz8b_1 --bag --meas none --out $O
```
→ `step v -0.10 m/s + w -0.30 rad/s x cos(2 pi t / 8 s) for 8.0 s -> about -0.800 m, +0.0 deg (zigzag, heading swing +-22.3 deg), guard 1.6 x plan + 0.10 m / 1.6 x swing + 10 deg` → Enter → `stopped (completed). odom: forward ..., lateral ..., yaw ...`

**11/12 `zz8f_2`** 앞, 주기 8 s
```bash
python3 $HS step --v 0.1 --w 0.3 --period 8 --dur 8 --name zz8f_2 --bag --meas none --out $O
```
→ `step v +0.10 m/s + w +0.30 rad/s x cos(2 pi t / 8 s) for 8.0 s -> about +0.800 m, -0.0 deg (zigzag, heading swing +-22.3 deg), guard 1.6 x plan + 0.10 m / 1.6 x swing + 10 deg` → Enter → `stopped (completed). odom: forward ..., lateral ..., yaw ...`

**12/12 `zz8b_2`** 뒤로 되짚기, 주기 8 s
```bash
python3 $HS step --v -0.1 --w -0.3 --period 8 --dur 8 --name zz8b_2 --bag --meas none --out $O
```
→ `step v -0.10 m/s + w -0.30 rad/s x cos(2 pi t / 8 s) for 8.0 s -> about -0.800 m, +0.0 deg (zigzag, heading swing +-22.3 deg), guard 1.6 x plan + 0.10 m / 1.6 x swing + 10 deg` → Enter → `stopped (completed). odom: forward ..., lateral ..., yaw ...`

- 되짚기 뒤 출발 X에서 5 cm 넘게 벗어나 있으면 메모한다. 다음 쌍 전에 크게 벗어났으면(10 cm 넘게) 스크립트로 되돌린다: `python3 $HS step --v -0.05 --dur 2 --name move21 --bag --meas none --out $O`(뒤로 10 cm, 앞으로는 `--v 0.05`).

---

## 7. 끝내기

T3:
```bash
python3 $HS summary --out $O
```
→ 회차 전부(시험 실행 포함 약 54줄). 화면을 사진으로 남긴다.

T2에서 **Ctrl+C**(HuskyMove 취소) → 그다음 T1에서 Ctrl+C.

---

## 8. 5070으로 옮기기 (10분)

로봇 PC (아무 터미널, 5070 비밀번호는 `echo ok`에서 한 번):
```bash
D=dyros@147.46.148.135
SSH="ssh -p 50020 -o ControlMaster=auto -o ControlPath=$HOME/.ssh/cm-%r@%h:%p -o ControlPersist=30m"
E=/home/dyros/etri_ws/src/fr3_husky_etri/data/robot_261224
B=/home/dyros/bags/robot_261224
$SSH $D echo ok
$SSH $D mkdir -p $E/husky_sysid $E/ros_logs $B
rsync -av --partial -e "$SSH" ~/jw_ws/bags/husky_sysid_261224 $D:$B/
rsync -av --exclude 'bag' --exclude '*_record.log' -e "$SSH" ~/jw_ws/bags/husky_sysid_261224/ $D:$E/husky_sysid/
find ~/.ros/log -mindepth 1 -maxdepth 1 -newermt "$(date +%F) 00:00" -print0 | xargs -0 -I{} rsync -av -e "$SSH" {} $D:$E/ros_logs/
$SSH $D "ls $B/husky_sysid_261224 | wc -l; ls $E/husky_sysid | wc -l"
ls ~/jw_ws/bags/husky_sysid_261224 | wc -l
```
→ 마지막 세 숫자가 같다(회차 폴더 수 + `tape.csv` + `meas.csv`).
- 다 했으면 시험 2 + 2절 2 + 3절 4 + 4절 26 + 5절 8 + 6절 12 = 54폴더라 `56`이다.
- 3절을 건너뛰었으면 `52`, 6절을 짧은 판으로 했으면 `48`이다. `move`·`r` 회차를 했으면 그만큼 더.
- 자정을 넘겨 끝났으면 `find`의 `$(date +%F)`를 세션 시작 날짜(예 `2026-12-25`)로 바꿔 한 번 더 돌린다.
- 기록 표(10절) 사진, 0-3 지시점 사진(위에서 찍은 것), 1-2 `check` 출력 사진도 5070으로 보낸다.

---

## 9. 수동 방법 (스크립트가 안 될 때만)

스크립트가 에러로 시작하지 않으면 아래로 같은 회차를 한다. 정지가 수동이라 **T4에 정지 명령을 미리 쳐 두고**, 명령이 끊기면 바로 T4에서 Enter를 친다. 수동에는 계획 안전장치가 없다. 지그재그(6절)는 수동으로 하지 않는다.

T4 (미리 쳐 두고 Enter는 필요할 때만):
```bash
ros2 topic pub -r 20 --times 20 /cmd_vel geometry_msgs/msg/Twist "{}"
```
T3, 회차마다 bag을 켜고(같은 줄에서 백그라운드) 계단 → 0 → bag 끄기:
```bash
N=l010_1; V=0.0; W=0.10; T=4
BD=~/jw_ws/bags/husky_sysid_261224/manual_${N}_$(date +%H%M%S)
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

## 10. 기록 표

**세션**: 날짜 ______, 시작 시각 ______, 바닥 ______, Husky 배터리 ______, `load_gripper` ______, T2 정지 담당 ______, 조이스틱 있음/없음 ______

**0-1**: 컨트롤러 `.so` 줄 수 ______ (다시 빌드 했음/안 함), **0-2 케이블 여유** ______ m

**0-3 지시점**: `L` = ______ m, 앞 지시점 범퍼 가운데에서 벗어남 ______ cm, 뒤 ______ cm, 끝 높이 ______ cm, 흔들림 확인 ______

**1-2 check**: joint_states ______ Hz, odom ______ Hz, `/imu/data` ______ Hz, gyro at rest `/imu/data` mean z ______ std ______

**2절 직진 확인**

| 회차 | 출발 cm | 도착 cm | odom m | tape/odom | tape/plan | 판정 |
|---|---|---|---|---|---|---|
| `f015_0` | | | | | | |
| `b015_0` | | | | | | |

**3절 긴 직진** (안 했으면 "안 함"과 이유)

| 회차 | 출발 cm | 도착 cm | tape/plan | 옆 시작 cm | 옆 끝 cm | 옆 이동 cm | 메모 |
|---|---|---|---|---|---|---|---|
| `f020d_1` | | | | | | | |
| `b020d_1` | | | | | | | |
| `f020d_2` | | | | | | | |
| `b020d_2` | | | | | | | |

**4-0 시작 눈금**: 앞 ______ cm, 뒤 ______ cm (차 ______)

**4절 제자리 회전** (바닥° = 화면 `floor yaw`, odom° = 화면 `odom yaw`)

| # | 회차 | 계획° | 앞 시작 | 뒤 시작 | 앞 끝 | 뒤 끝 | 바닥° | odom° | odom/floor | 메모 |
|---|---|---|---|---|---|---|---|---|---|---|
| 확인 | `l010_0` | +11.5 | | | | | | | | |
| 확인 | `r010_0` | −11.5 | | | | | | | | |
| 1/24 | `l005_1` | +11.5 | | | | | | | | |
| 2/24 | `r005_1` | −11.5 | | | | | | | | |
| 3/24 | `l005_2` | +11.5 | | | | | | | | |
| 4/24 | `r005_2` | −11.5 | | | | | | | | |
| 5/24 | `l005_3` | +11.5 | | | | | | | | |
| 6/24 | `r005_3` | −11.5 | | | | | | | | |
| 7/24 | `l010_1` | +22.9 | | | | | | | | |
| 8/24 | `r010_1` | −22.9 | | | | | | | | |
| 9/24 | `l010_2` | +22.9 | | | | | | | | |
| 10/24 | `r010_2` | −22.9 | | | | | | | | |
| 11/24 | `l010_3` | +22.9 | | | | | | | | |
| 12/24 | `r010_3` | −22.9 | | | | | | | | |
| 13/24 | `l020_1` | +22.9 | | | | | | | | |
| 14/24 | `r020_1` | −22.9 | | | | | | | | |
| 15/24 | `l020_2` | +22.9 | | | | | | | | |
| 16/24 | `r020_2` | −22.9 | | | | | | | | |
| 17/24 | `l020_3` | +22.9 | | | | | | | | |
| 18/24 | `r020_3` | −22.9 | | | | | | | | |
| 19/24 | `l030_1` | +25.8 | | | | | | | | |
| 20/24 | `r030_1` | −25.8 | | | | | | | | |
| 21/24 | `l030_2` | +25.8 | | | | | | | | |
| 22/24 | `r030_2` | −25.8 | | | | | | | | |
| 23/24 | `l030_3` | +25.8 | | | | | | | | |
| 24/24 | `r030_3` | −25.8 | | | | | | | | |

**5절 곡선** (화면 `stopped` 줄의 odom 값, 되짚기 뒤 출발 X에서 벗어난 양)

| 회차 | odom forward m | odom lateral m | odom yaw° | 메모 (되짚기 뒤 X에서 cm) |
|---|---|---|---|---|
| `a15fl_1` | | | | |
| `a15bl_1` | | | | |
| `a15fr_1` | | | | |
| `a15br_1` | | | | |
| `a15fl_2` | | | | |
| `a15bl_2` | | | | |
| `a15fr_2` | | | | |
| `a15br_2` | | | | |

**6절 지그재그** (화면 `stopped` 줄의 odom 값)

| 회차 | 주기 s | odom forward m | odom lateral m | odom yaw° | 메모 (되짚기 뒤 X에서 cm) |
|---|---|---|---|---|---|
| `zz2f_1` | 2 | | | | |
| `zz2b_1` | 2 | | | | |
| `zz2f_2` | 2 | | | | |
| `zz2b_2` | 2 | | | | |
| `zz4f_1` | 4 | | | | |
| `zz4b_1` | 4 | | | | |
| `zz4f_2` | 4 | | | | |
| `zz4b_2` | 4 | | | | |
| `zz8f_1` | 8 | | | | |
| `zz8b_1` | 8 | | | | |
| `zz8f_2` | 8 | | | | |
| `zz8b_2` | 8 | | | | |
| `zz2fs_1` | 2 | | | | 짧은 판(6-1 대신 했을 때만) |
| `zz2bs_1` | 2 | | | | 짧은 판(6-1 대신 했을 때만) |
| `zz4fs_1` | 4 | | | | 짧은 판(6-1 대신 했을 때만) |
| `zz4bs_1` | 4 | | | | 짧은 판(6-1 대신 했을 때만) |

---

## 11. 세션 뒤 (5070, 결과는 분석 후 기입)

8절 rsync가 끝난 뒤 분석한다. 5070에서 ROS 없이 system `python3`로 된다.

```bash
python3 ~/dual_fr3_lab/scripts/tools/mobile_base/husky_sysid_fit.py /home/dyros/bags/robot_261224/husky_sysid_261224 \
  --out /home/dyros/etri_ws/src/fr3_husky_etri/data/robot_261224/husky_sysid/fit
```
출력:
- `linear:` 표: 직진. 2·3절.
- `yaw:` 표: 회전·곡선·지그재그 회차별.
  - 자이로 fit의 지연 `d`·`τ`·배율 `K_gyro`
  - 바닥 yaw, odom yaw, `odom/real`
  - 제안 `sep_mult` = 1.90339 × odom/real
- `zigzag:` 표: 6절. 기준 방향 진폭 대 자이로 진폭(`gyro/ref`)과 odom 진폭(`odom/gyro`), 그 비로 구한 `sep_mult`, 자이로 fit `d`·`τ`.
- `yaw group`: 회전 속도·방향별 중앙값.
- `fit/plots/<회차>_yaw.png`: 명령·기준 yaw 속도·바퀴·자이로·odom.
- 시험 실행(`dry*`)과 `move*` 회차는 중앙값·제안에서 빠진다.
- 줄자를 잘못 친 회차는 `--tape_fix 회차=실제이동m`으로 고친다. 원본 `tape.csv`·`meas.csv`는 고치지 않는다.
- 검증(12-24, 값을 아는 가짜 Husky: yaw 배율 0.80, 실효 `wheel_separation_multiplier` 2.30, yaw 지연 60 ms·τ 50 ms, 자이로 −z, 잡음 0.0005 rad/s)에서 지그재그 6회의 결과:
  - `K_gyro` 0.798–0.801
  - 지연 55–60 ms, τ 45–55 ms
  - `sep_mult` 2.301–2.304
  - 되짚기 뒤 출발점에서 0.5 cm 안

결과

| 무엇 | 어떻게 | 결과 |
|---|---|---|
| 직진 확인 | `f015_0`·`b015_0` 줄자/계획 | 예상: 1.00 (12-24와 같음). XXX (분석 후 기입) |
| 긴 직진 | 1.2 m 줄자/계획, 옆 이동(손·자이로) | 예상: 0.98–1.02, 옆 1 cm 안. XXX (분석 후 기입) |
| 회전 배율 (실제 yaw / 명령) | 바닥 yaw / 기준 yaw, 자이로 fit `K_gyro` | 예상: 약 1.0 (1.90339가 실효 바퀴 폭에 맞으면). XXX (분석 후 기입) |
| odom yaw 오차 | odom yaw / 바닥 yaw, 제안 `wheel_separation_multiplier` | 예상: 약 1.0. XXX (분석 후 기입) |
| yaw 지연·τ | 기준 yaw 속도 대 자이로 fit (4절 계단, 6절 지그재그) | 예상: 직진과 비슷하게 d + τ 약 50 ms. XXX (분석 후 기입) |
| 느린 회전 | 0.05 rad/s에서 배율이 떨어지는지 | XXX (분석 후 기입) |
| 자이로 대 바닥 | 자이로 적분 / 바닥 yaw | 예상: 0.97–1.03. XXX (분석 후 기입) |
| 곡선 | odom·자이로 yaw 대 명령, 되짚기 뒤 남은 차이 | XXX (분석 후 기입) |
| 지그재그 | 주기별 방향 진폭비(자이로/기준), 전진 중 회전 배율 대 제자리 | XXX (분석 후 기입) |
| sim 반영 | 운반 sim 베이스에 yaw 채널(지연·τ·배율 DR), odom yaw 보정 여부 | XXX (분석·결정 후 기입) |

빈칸 목록

| 위치 | 내용 | 채우는 시점 |
|---|---|---|
| 11절 결과 표 | fit 결과 | 8절 rsync, 11절 명령 뒤 |
| 11절 sim 반영 | yaw 모델을 sim에 넣을지, `wheel_separation_multiplier`를 고칠지 | 분석 결과를 보고 결정한 뒤 |
| 10절 기록 표 | 세션 중 손으로 적은 값(사진) | 세션 중 / 사진 받은 뒤 |
