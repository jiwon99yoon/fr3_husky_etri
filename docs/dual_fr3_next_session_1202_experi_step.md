# 다음 실물 세션 (12-02 작성): 위치 모드 출력 필터 첫 시험, 토크 정책 비교 채우기, base 수평, 토크 PD 게인 probe

12-02에 바뀐 것:
- **C++ 추종기 출력 필터** (`joint_command_tracker.hpp`): 파라미터 `policy_position_tracker.output_filter`. 값은 `off`, `post50`, `comb25_13`이고 기본은 `off`다. 기본값이면 지금과 똑같이 움직인다.
- **새 토크 모드 정책 SysID3 s43** (`models/dual_fr3_boxlift_pregrasp_wide_rollalign_curriculum_realdrop_sysid3_s43_model5999.npz`).
- **K 300/100 확인 (2-3, 12-02 논의로 추가):** 4090이 재학습한 위치 정책이 sim에서 판을 세게 눌렀다(post50, 판 88 N, j6가 12 Nm 한계에 붙음). 그래서 K를 낮춘 재학습도 같이 한다(4절). 손목 K 100은 실물에서 처음 쓰는 조합이라, 정책 전에 probe로 먼저 본다.
- **토크 PD 게인 파라미터 (5절, 12-02 두 번째 커밋):** `policy_torque_pd.kp` / `kd`. 기본은 80 / 4로 지금과 똑같다. 게인 probe(5절)에서만 바꾼다. 오늘 못 하면 다음 세션에 한다.

필터를 넣은 이유는 dual_fr3_lab `docs/dual_fr3_joint_dynamics.md` 5.5·5.6절과 이 저장소 `docs/fr3_position_stiffness_K_dual_results.md`에 있다. 짧게 말하면 이렇다.
- 위치 모드 떨림은 추종기의 50 ms 꺾임이 만든다. 이 꺾임이 q_d에 20 Hz 성분으로 들어가고, Franka 관성 feed-forward가 그것을 그대로 관절 토크로 보낸다.
- 출력 필터(post 50 = 50 ms 이동평균, comb = ¼(x[n]+x[n−13]+x[n−25]+x[n−38]))가 그 성분을 지운다. 대신 명령이 24 / 19 ms 늦어진다.

## 한눈에 보기

| 순서 | 무엇 | 모드 | 시간 |
|---|---|---|---|
| 0 | pull, 빌드, 모델 확인 | — | 10분 |
| 1 | base 수평 재기 | 로봇 전원과 무관 | 5분 |
| 2 | 위치 모드 출력 필터 probe: 기본 K에서 양팔 j2·j4 1 Hz 사인, 필터 `off` / `post50` / `comb25_13` | 위치 | 40분 |
| 2-3 | K 300/100: 유지·밀기·계단, 필터 `off` / `post50` 사인 | 위치 | 30분 |
| 3 | 토크 정책 비교 채우기: SysID3 s43 10회 + 모자란 회차 | 토크 | 1.5–2시간 |
| 4 | (4090 재학습 뒤) 위치 모드 정책 ①②③ 중 고른 것 + `post50` | 위치 | 나중 |
| 5 | (다음 세션) 토크 PD 게인 probe: Kp 80 / 150 / 300 × Kd (지금과 같은 감쇠, ζ 0.7), 오른팔 j1–4 | 토크 | 35분 |

2번은 정책 없이 probe만 쓴다. 그래서 재학습을 기다리지 않고 실물 떨림이 예측만큼 줄어드는지 먼저 본다.

**모든 터미널 공통 (처음에 한 번씩)**

```bash
source ~/jh_ws/ros2_ws/install/setup.bash
source ~/jw_ws/install/setup.bash
cd ~/jw_ws/src/fr3_husky
```

## 0. 준비 (로봇 실험 전, 한 번)

**bag을 기록하는 동안에는 빌드하지 않는다.**

```bash
cd ~/jw_ws/src/fr3_husky && git pull
cd ~/jw_ws && colcon build --symlink-install --packages-select fr3_husky_controller fr3_husky_nn_policy
source ~/jw_ws/install/setup.bash
ls ~/jw_ws/src/fr3_husky/fr3_husky_nn_policy/models/dual_fr3_boxlift_pregrasp_wide_rollalign_curriculum_realdrop_sysid3_s43_model5999.npz
```
- `fr3_husky_controller`는 기존 CMake 캐시(pinocchio 옵션)로 빌드한다. 캐시를 지웠다면 probe 문서 0절의 옵션을 다시 준다.
- `franka_hardware`는 12-01 빌드 그대로 둔다(팔별 서비스, 재시작 대기).
- 세션 준비:
  - [ ] `df -h ~` 30 GB 이상
  - [ ] Desk EE 양팔 0.1324 kg
  - [ ] 박스 치우기
  - [ ] 비상정지

## 1. base 수평 (5분)

11-29 하중 토크 fit(`c(q)`)이 base가 기운 것과 같은 모양으로 나왔다(dual_fr3_lab `FR3_ARM_LOAD_TORQUE_1126.dg_link0`). 크기는 다음과 같다.
- 왼팔: link0 x 방향 0.84°, y 0.07°
- 오른팔: x 0.57°, y 0.35°

실제로 기울었는지 수평계로 확인한다. 기울었다면 sim의 `c(q)`는 물리적인 기울기이고, 아니라면 모델(질량·무게중심) 오차다. 어느 쪽이든 학습에 쓴 `c(q)`는 그대로 맞다. 이름만 달라진다.

- 디지털 수평계(또는 0.1° 단위 휴대폰 앱)를 양팔 FR3 base(link0) 윗면, 또는 바로 옆 Husky 상판에 놓는다.
- 각 팔 link0의 x(팔 정면)와 y 방향으로 재고, 어느 쪽이 낮은지 함께 적는다.

| 팔 | x 방향 [°], 낮은 쪽 | y 방향 [°], 낮은 쪽 | fit 크기 x / y [°] |
|---|---|---|---|
| 왼팔 | | | 0.84 / 0.07 |
| 오른팔 | | | 0.57 / 0.35 |

## 2. 위치 모드 출력 필터 probe (약 40분)

### 2-1. 자세와 T1

듀얼 K 문서(`fr3_position_stiffness_K_dual_experi_step.md`) 1-1 ~ 1-3을 그대로 한다.
1. 토크 모드로 양팔 R0
2. T1 Ctrl+C
3. 위치 모드 T1
4. 임계값 양팔

**K는 바꾸지 않는다.** 기본값(3000/3000/3000/2500/2500/2000/2000)이 정책이 쓰는 값이다. 12-01에 K를 바꿨다면 T1을 다시 띄운 뒤 기본값인지 확인한다. 듀얼 K 문서 5-1을 본다.

### 2-2. 필터마다, 팔마다 (필터 3개 × 팔 2개)

필터 순서는 `off` → `post50` → `comb25_13`이다. `off`가 같은 날의 기준(추종기 A)이다.
- 필터는 `post50`으로 정했다(4090 재학습, 12-02). `comb25_13`은 오프라인 예측이 맞는지 보는 두 번째 확인일 뿐이다. 시간이 없으면 빼고 2-3을 먼저 한다.

**① 필터 넣기** (T2): `<F>` 자리에 `'off'`, `post50`, `comb25_13` 중 하나를 넣는다.
```bash
ros2 param set /dual_fr3_position_action_controller policy_position_tracker.output_filter "'off'"
ros2 param get /dual_fr3_position_action_controller policy_position_tracker.output_filter
```
- `off`는 반드시 `"'off'"`처럼 따옴표 두 겹으로 준다. 그냥 `off`는 YAML에서 bool false로 읽혀 거부된다.
- `post50`, `comb25_13`은 따옴표 없이 줘도 된다.
- 파라미터는 goal을 받을 때마다 읽는다. probe를 시작하기 전에만 바꾸면 된다.

**② 오른팔**

T3:
```bash
mkdir -p ~/jw_ws/bags/posF_dual && ros2 bag record -o ~/jw_ws/bags/posF_dual/dKdef_<F>_sine_R_$(date +%m%d_%H%M%S) \
  /dual_fr3/joint_states /left_franka_robot_state_broadcaster/robot_state /right_franka_robot_state_broadcaster/robot_state \
  /policy_joint_command /rosout /dual_fr3_position_action_controller/policy_position_debug
```

T4:
```bash
ros2 launch fr3_husky_nn_policy fr3_command_response_probe.launch.py robot:=dual launch_controller:=false command_interface:=position \
  dry_run:=false label:=dKdef_<F>_sine_R excite_arm:=right tests:="[sine]" joints:="[2, 4]" sine_frequencies_hz:="[1.0]" \
  "notes:=dual on Husky, plate EE 0.1324 kg, K default, pose R0, tracker A + output_filter <F>"
```

T2:
```bash
ros2 param set /fr3_command_response_probe home_position_tolerance_rad 0.025
ros2 service call /fr3_command_response_probe/start_probe std_srvs/srv/Trigger {}
```
- T1의 goal 시작 로그에서 `position tracker ... reference=linear 50 ms output_filter=<F> (mean delay X ms)`를 확인한다.
  - X는 `off` 0.0, `post50` 24.5, `comb25_13` 19.0이다.
  - 다르면 T2에서 정지하고 ①부터 다시 한다.
- j2·j4 옆에서 소리를 듣는다. 가능하면 휴대폰으로 녹음한다. 들은 것을 아래 표에 적는다.
- T4에 `all trials done; q0 is stable`이 나오면 T4 Ctrl+C, T3 Ctrl+C.

**③ 왼팔**: ②와 같다. `_R` → `_L`, `excite_arm:=left`로 바꾼다.

**④ 끝나면 `off`로 되돌린다 (꼭)**
```bash
ros2 param set /dual_fr3_position_action_controller policy_position_tracker.output_filter "'off'"
ros2 param get /dual_fr3_position_action_controller policy_position_tracker.output_filter
```
→ `String value is: off`

### 2-3. K 300/100에서 확인 (약 30분, 위치 정책 ②③ 전에 꼭)

4090은 K를 j1–4 300, j5–7 100으로 낮춘 위치 정책도 학습한다(4절 ②③). 이 K에서는 행동 clip 0.1 rad로 낼 수 있는 토크가 j1–4 약 30 Nm, j5–7 약 10 Nm로 묶인다. j1–4 300은 12-01에 잰 값이지만, 손목 100은 처음이다. 정책 전에 셋을 본다.
- 밀어서 잰 강성이 넣은 K와 맞는지 (특히 손목 100)
- 계단 뒤 남는 오차. Franka 내부 제어기는 마찰을 보상하지 않아 마찰/K만큼 남는다. 12-01 j1–4 중앙값은 K 300 1.6 mrad, K 80 6.8 mrad였다.
- `post50`이 이 K에서도 떨림을 줄이는지. 필터를 끈 상태에서 K가 낮을수록 큰 관절의 40–80 Hz가 커졌다(12-01).

bag은 모두 `~/jw_ws/bags/posF_dual/`에 둔다. T3는 아래 명령에서 `<L>` 자리에 label을 넣는다.
```bash
mkdir -p ~/jw_ws/bags/posF_dual && ros2 bag record -o ~/jw_ws/bags/posF_dual/<L>_$(date +%m%d_%H%M%S) \
  /dual_fr3/joint_states /left_franka_robot_state_broadcaster/robot_state /right_franka_robot_state_broadcaster/robot_state \
  /policy_joint_command /rosout /dual_fr3_position_action_controller/policy_position_debug
```
T2 시작은 2-2와 같다(`home_position_tolerance_rad 0.025` → `start_probe`). T4에 `all trials done; q0 is stable`이 나오면 T4 Ctrl+C, T3 Ctrl+C.

**① 필터 `off`, K 넣기** (T2)
```bash
ros2 param set /dual_fr3_position_action_controller policy_position_tracker.output_filter "'off'"
python3 ~/jw_ws/src/fr3_husky/scripts/tools/set_joint_stiffness.py --arm both --k 300 300 300 300 100 100 100
```
→ 마지막 줄 **`OK: K [...] on left, right`** (300 ×4, 100 ×3). `FAILED`면 멈추고 듀얼 K 문서 [문제 생길 때](fr3_position_stiffness_K_dual_experi_step.md#문제-생길-때)를 본다.
- 팔이 처지는지 본다. 처지면 바로 멈춘다(probe 정지 또는 비상정지).
- 판을 손으로 살짝 밀어, 기본 K보다 확실히 무른지 느껴 둔다. 4절에서 K를 맞게 넣었는지 확인할 때 이 느낌을 쓴다.

**② 유지 10 s, 손으로 밀기 30 s (양팔)**

| label `<L>` | T4의 `tests` | 밀기 |
|---|---|---|
| `dK300w100_hold` | `tests:="[hold]" hold_duration_s:=10.0` | 안 민다 |
| `dK300w100_push` | `tests:="[hold]" hold_duration_s:=30.0` | 민다 |

T4 (label과 hold 시간만 바꾼다):
```bash
ros2 launch fr3_husky_nn_policy fr3_command_response_probe.launch.py robot:=dual launch_controller:=false command_interface:=position \
  dry_run:=false label:=dK300w100_hold excite_arm:=right tests:="[hold]" hold_duration_s:=10.0 \
  "notes:=dual on Husky, plate EE 0.1324 kg, K 300 x4 / 100 x3, pose R0"
```
- 밀기는 듀얼 K 문서 4-2-3과 같다. 세기는 3–5 N이고, 양팔 판이 서로 가까워지는 방향(오른팔 +y, 왼팔 −y)으로는 세게 밀지 않는다.
- 더해서 판 끝을 비틀어 손목(j5–7)도 1–2° 돌게 한다. 손목 K 100이면 2–3 Nm다.

**③ 계단 ±0.02 / 0.05 rad, 7관절 (팔마다 약 2분)**: label `dK300w100_step_R`, `dK300w100_step_L`
```bash
ros2 launch fr3_husky_nn_policy fr3_command_response_probe.launch.py robot:=dual launch_controller:=false command_interface:=position \
  dry_run:=false label:=dK300w100_step_R excite_arm:=right tests:="[step]" step_amplitudes_rad:="[0.02, 0.05]" \
  "notes:=dual on Husky, plate EE 0.1324 kg, K 300 x4 / 100 x3, pose R0"
```
왼팔은 `_R` → `_L`, `excite_arm:=left`로 바꾼다.

**④ 필터 probe `off` → `post50` (팔마다)**: 2-2 ①–③과 같다. 다른 점은 둘이다.
- label `dK300w100_<F>_sine_R` / `_L`
- notes의 `K default` → `K 300 x4 / 100 x3`

`comb25_13`은 하지 않는다.

**⑤ 되돌리기** (T2)
```bash
ros2 param set /dual_fr3_position_action_controller policy_position_tracker.output_filter "'off'"
python3 ~/jw_ws/src/fr3_husky/scripts/tools/set_joint_stiffness.py --arm both --default
```
→ param은 `Set parameter successful`, K는 마지막 줄 **`OK: K [...] on left, right`** (3000/2500/2000).

### 2-4. 기록 표와 판정

| 필터 | 팔 | bag | 소리 (off 대비) | reflex·limitRate cut | 메모 |
|---|---|---|---|---|---|
| off | R | | 기준 | | |
| off | L | | 기준 | | |
| post50 | R | | | | |
| post50 | L | | | | |
| comb25_13 | R | | | | |
| comb25_13 | L | | | | |
| K 300/100 hold | 양팔 | | — | | 처짐 |
| K 300/100 push | 양팔 | | — | | 민 방향, 손목 비틀었는지 |
| K 300/100 step | R | | — | | |
| K 300/100 step | L | | — | | |
| K 300/100 off | R | | 기준 | | |
| K 300/100 off | L | | 기준 | | |
| K 300/100 post50 | R | | | | |
| K 300/100 post50 | L | | | | |

bag 분석(5070, 2-5)에서 볼 것. 비는 모두 같은 날 같은 팔·관절의 `off`에 대한 값이다. 오른쪽 칸의 영어는 스크립트가 찍는 판정 문구다.

| 지표 | off (12-01 A, K 1000) | post50 예측 | comb 예측 | 예측과 다르면 |
|---|---|---|---|---|
| τ_J 12–100 Hz RMS, j2·j4 | 1.31–1.44 Nm | ×0.05–0.25 | ×0.10–0.30 | `tauJ above prediction`: 꺾임 말고 다른 원인이 남은 것 |
| 모터 쪽 가속도 150–495 Hz 대역 RMS | 150–250 Hz 4.6–5.4, 250–495 Hz 4.4–5.1 rad/s² | ×1.15 이하 | 같음 | `motor 150-495 up` |
| 모터 쪽 가속도 150–495 Hz, 주파수 칸(bin)별 비의 최대 | — | 2.5 이하 | 같음 | `new motor-side line … Hz`: 새 음이 생긴 것 |
| 목표 → robot q_d 지연 (사인) | 31–33 ms (하드웨어 2 ms 포함) | off + 24.5 ms | off + 19 ms | `delay != filter` (±5 ms 밖): 필터 설정이 틀린 것 |
| resync, reflex, limitRate cut | 0 | 0 | 0 | `see bag table`. 현장에서는 바로 멈추고 T1 로그를 남긴다 |

- 예측은 실물 응답에 오프라인 추종기를 넣어 계산한 값이다(lab 5.6절, 사인 τ_J 1.78 → post50 0.07, comb 0.16 Nm).
- 관성 feed-forward 경로라 K 영향이 작다고 보고 기본 K에서도 같은 비율을 기대한다. 기본 K의 `off` 값은 12-01 K 1000 값과 다를 수 있다.
- K 300/100(2-3)도 같은 예측을 쓴다. 비의 기준은 같은 K의 `off`다. 스크립트가 label 앞부분(`dKdef`, `dK300w100`)으로 묶어 따로 비교한다.
- K 300/100의 유지·밀기·계단에서 볼 것:
  - 밀어서 잰 K / 넣은 K: j1–4는 0.89–1.0이면 12-01 K 300과 같다. 손목은 처음이고, 12-01 K 80 손목은 약 1.0이었다.
  - 계단 뒤 남는 오차: j1–4는 약 1.6 mrad(12-01 K 300)이다. 손목 100은 처음이다.
  - 손목이 처지거나, 계단 뒤 오차가 12-01 K 80 j1–4 수준(약 7 mrad)보다 크면 ②③을 올리기 전에 5070·4090과 다시 본다.
- 소리는 τ_J(링크 쪽)보다 모터 쪽 가속도(`robot_state`의 `dtheta` 미분)로 판단한다(12-01 B 시험의 교훈).
  - 12-01 B(보간 끔 + 200 Hz 목표)는 150–495 Hz 대역으로는 1.07–1.16배밖에 안 늘었다. 그런데 A에 없던 줄이 생겼다(오른팔 199 Hz, 왼팔 275 Hz). 칸별 비로는 2.8–4.3배다. 같은 조건 두 팔끼리는 1.35–1.86배다.
  - 그래서 새 음은 칸별 비 2.5로 가른다. `off`에도 225 Hz 줄이 원래 있다. 그래서 가장 높은 줄의 높이만 보면 B를 못 가른다.

### 2-5. 5070으로 옮기고 분석

**로봇 PC** (tmux). 듀얼 K 문서 6절과 같은 방법이다. `<YYMMDD>`는 세션 날짜다.
```bash
D=dyros@147.46.148.135
SSH="ssh -p 50020 -o ControlMaster=auto -o ControlPath=$HOME/.ssh/cm-%r@%h:%p -o ControlPersist=30m"
E=/home/dyros/etri_ws/src/fr3_husky_etri/data/robot_<YYMMDD>
$SSH $D mkdir -p /home/dyros/bags/robot_<YYMMDD> $E/posF_dual_probe_runs $E/ros_logs
rsync -av --partial --progress -e "$SSH" ~/jw_ws/bags/posF_dual/ $D:/home/dyros/bags/robot_<YYMMDD>/posF_dual/
rsync -av -e "$SSH" ~/jw_ws/src/fr3_husky/data/command_response/real/<YYMMDD>_*_dual_dK* $D:$E/posF_dual_probe_runs/
find ~/.ros/log -maxdepth 1 -name "ros2_control_node_*.log" -newermt "<세션 시작 시각>" -print0 \
  | xargs -0 -I{} rsync -av -e "$SSH" {} $D:$E/ros_logs/
```
- limitRate cut과 libfranka reflex는 T1 로그 파일에만 남는다. 노드 밖 logger라 /rosout으로 가지 않는다. 그래서 T1 로그도 옮긴다.

**5070** (dual_fr3_lab 루트):
```bash
DAY=<YYMMDD>; E=~/etri_ws/src/fr3_husky_etri/data/robot_$DAY
python3 scripts/tools/fr3_response/extract_dual_k.py data/analysis/fr3_response/posF/npz ~/bags/robot_$DAY/posF_dual/dK*
python3 scripts/tools/fr3_response/filter_probe_dual.py --runs $E --ros_log $E/ros_logs --plot
```
- 표 셋이 나온다.
  - **bag 표**: `filter`·`delay`가 label과 맞아야 한다(시작 로그에서 읽음). `resync`, `mode!=2`, `T1 cut/err`는 0이어야 한다.
  - **팔 × 관절 표**: 위 판정 표의 원값이다.
  - **off 대비 표**: 마지막 칸이 판정이다. `as predicted`면 예측대로다.
- 그림: `data/analysis/fr3_response/figures/filter_probe_psd.png`(조건별 τ_J·모터 쪽 가속도 스펙트럼).
- 2-3의 사인(`dK300w100_off/post50_sine_*`)도 위 명령에 같이 들어간다. `dK300w100` 묶음으로 따로 비교된다.
- 2-3의 유지·밀기·계단(`dK300w100_hold/push/step_*`)은 12-01 분석(`hold_push_dual_k.py`, `fit_dual_k.py`)으로 본다. 다만 이 스크립트들은 12-01 label과 K(모든 관절 같은 값)가 고정이라, 데이터가 오면 5070이 K 300/100 label을 넣어 돌린다.
- 스크립트는 12-01 bag으로 확인했다. A(`dK1000_sine`)를 기준, B(`dK1000_hold200`)를 조건으로 넣었다.
  - τ_J 비는 0.14–0.16으로 `ab_tracker.py`와 같다.
  - 네 경우 모두 `new motor-side line`이 나온다. B가 소리가 더 나빴던 것과 맞다.

## 3. 토크 정책 비교 채우기 (1.5–2시간)

절차는 `dual_fr3_box_torque_eval_experi_step.md`(T1 launch, 2. 충돌 임계값, 3. 비전, 4. 한 회차, 시험 조건)를 그대로 따른다. 위치 모드 T1은 끄고 시작한다.

지금 회차 수다(`experi_result/dual_fr3_boxlift_torque_eval/results.csv`, hover 시작, 11-23·11-30):

| 정책 | 지금 | 더 할 것 | 순서 |
|---|---|---|---|
| **SysID3 s43** (새로) | 0 | 10 | 1 |
| SysID2 s43 | 7 | 3 (8–10회차 조건) | 2 |
| SysID 1 kHz s43 | 9 | 1 (10회차 조건) | 3 |
| SysID 1 kHz 지연 on | 4 | 6 (선택) | 4 |
| SysID 100 Hz | 12 | — | |
| RealDrop | 11 | — | |

**SysID3 s43** (`realdrop_sysid3_s43`, bag 별칭 `sysid3`):

```bash
ros2 launch fr3_husky_nn_policy dual_fr3_boxlift_policy.launch.py \
  model_path:=$PWD/fr3_husky_nn_policy/models/dual_fr3_boxlift_pregrasp_wide_rollalign_curriculum_realdrop_sysid3_s43_model5999.npz \
  box_size_m:="[0.310, 0.410, 0.280]" start_pose:=hover goal_z_m:=0.20 \
  launch_move_group:=true \
  box_pose_topic:=/box_tf box_position_offset_m:="[0.0, 0.0, -0.03]" \
  log_task_name:=dual_fr3_boxlift_torque_eval \
  shadow_mode:=false
```
- 로그 첫 줄 `Loaded ...`의 run 이름이 `curriculum_realdrop_sysid3_5070_s43`이어야 한다. 같은 줄에 `start pregrasp_table (3956 table rows) + hover`가 나와야 한다.
- 그날 처음 띄우는 정책이면 `shadow_mode:=true`로 한 번 해 본다(토크 문서 1절과 같다).
- **SysID3**는 SysID(11-17 값)와 달리 11-26 양팔 sysID로 맞춘 고정 세트로 학습했다. 내용은 다음과 같다.
  - 하중에 따라 바뀌는 마찰과 `c(q)`
  - DR 없음
  - sim 성공률 99.0–99.7 %. 마찰 ×1.5에서 SysID보다 낫다.
- 5070에서 확인한 것:
  - etri `load_boxlift_policy` 통과(박스 0.31×0.41×0.28, hover)
  - npz와 torch의 차이 1.2e-5

**조이는 힘 기록 (현장에서 더 할 것 없음):** 토크 문서의 bag 명령에 `robot_state`(τ_ext)와 `external_wrench_in_base_frame`(EE 외력 추정)이 이미 들어 있다. 세션 뒤 5070이 들고 있을 때의 실물 EE 힘·τ_ext를 뽑는다. 이것은 두 가지에 쓴다.
- 4090의 sim 지표 "실물이면 멈췄을 비율"(판 힘 100 N)을 실물 값에 맞춘다. 토크 정책은 sim 판 힘이 중앙 16–19 N, 순간 최대 94–136 N이다.
- 위치 정책 ①②③을 고를 기준으로 쓴다.

## 4. (나중) 위치 모드 정책 + 필터

4090이 12-02 논의대로 세 개를 재학습한다. 공통 설정은 다음과 같다.
- 필터 `post50`
- 측정 식 sim: K_eff, ζ 1 감쇠, 관성 feed-forward, SysID3 passive·c(q)
- K·D DR ±20 %, seed 42, 6000 iter, 처음부터

| | K (j1–4 / j5–7) | 벌점 | 행동 clip 0.1 rad에서 낼 수 있는 토크 j1–4 / j5–7 |
|---|---|---|---|
| ① | 기본: j1–3 3000, j4 2500 / j5 2500, j6–7 2000 | 새 벌점: 판 30 N 초과분, 관절 토크 j1–4 20 Nm·j5–7 6 Nm 초과분 | 액추에이터 한계 87 / 12 Nm까지 |
| ② | 300 / 100 | 기본 벌점(판 100 N 초과분만) | 약 30 / 10 Nm |
| ③ | 300 / 100 | 새 벌점 | 약 30 / 10 Nm |

**실물에 올리지 않는 정책:** 12-01 post50 재학습(K 기본 + 기본 벌점)과 11-18 위치 정책이다.
- post50 재학습은 sim에서 판을 중앙 88 N(최대 289 N)으로 누르고, j6가 들고 있는 시간의 99.7 % 동안 12 Nm 한계에 붙어 있다.
- EE 100 N 임계값에서도 reflex가 날 가능성이 크다. 11-18 정책도 판 힘이 75 N으로 비슷하다.

**sim 평가 뒤 고른 것만 올린다.** 판 힘을 20–50 ms 평균한 값이 100 N을 넘는 에피소드("실물이면 멈췄을 비율")가 거의 없어야 한다.

정책마다 실물에서 맞춰야 할 것:
- **필터:** `policy_position_tracker.output_filter`를 `post50`으로 한다. 다르면 학습 때 없던 지연이 생긴다. sim에서 post 50을 재학습 없이 켜면 성공률이 93 %에서 81 %로 떨어졌다.
- **제어 모드:** 정책 launch에 `command_interface:=position`을 준다. npz manifest에는 제어 모드 칸이 없다.
- **K를 그 정책의 학습 K로 넣는다.** ①은 `--default`, ②③은 `--k 300 300 300 300 100 100 100`이다.
  - T1을 다시 띄울 때마다 다시 넣고, `OK` 줄과 시각을 기록지에 적는다.
  - ②③을 기본 K에서 돌리면 같은 행동에서 토크가 약 10배다. 정책 시작 전에 판을 손으로 살짝 밀어 2-3 ①의 느낌과 같은지 확인한다.
- **충돌 임계값:** 토크 정책과 같은 값(관절 100·80 Nm, EE 100 N)을 T1마다 보낸다. 이 값에서는 액추에이터 한계(87 / 12 Nm)가 관절 임계값보다 낮다. 그래서 관절 쪽 감지는 사실상 꺼지고 EE 100 N만 남는다.

순서:
1. 2-3 결과를 5070에서 확인한 뒤 ②③을 올린다. 밀어서 잰 강성, 계단 오차, `post50` 떨림을 본다.
2. K가 낮은 정책부터 한다. 잘못 부딪혀도 힘이 작다.
3. 그날 처음 띄우는 정책은 `shadow_mode:=true`로 한 번 해 본다. 그다음 박스로 10회를 한다. 판정은 토크 비교와 같다.

## 5. (다음 세션) 토크 PD 게인 probe (약 35분)

토크 모드의 관절 PD는 Kp 80 / Kd 4다(τ = Kp(q_t − q) − Kd q̇, 87 / 12 Nm 제한, 1 Nm/tick). 이 게인에서 관절 응답은 f_n 약 1.1 Hz인 2차 저역통과다. 그래서 추종이 늦다(0.5 Hz 사인 지연 약 139 ms).

Kp를 올리면 추종이 빨라진다. dual_fr3_lab sim sweep(`docs/dual_fr3_joint_dynamics.md` 4.1절)은 11-17 실물 probe 명령을 Isaac에 다시 넣어 예측을 냈다. 이 예측이 실물에서도 맞는지, 정책을 다시 학습하기 전에 probe로 먼저 본다.
- **정책은 이 절에서 돌리지 않는다.** 모든 토크 정책은 80 / 4로 학습했다.
- 같은 날 80 / 4를 기준으로 먼저 잰다. 11-17과 자세가 달라서(지금은 R0), 판정은 80 / 4 대비 비율로 한다.

**게인 세트** (dual_fr3_lab `scripts/tools/fr3_response/gain_sets.json`):
- "같은 감쇠": Kd ∝ √Kp. 지금(80 / 4)과 ζ가 같다(j2 약 0.17).
- "ζ 0.7": 관절마다 관성에 맞춰 ζ 0.7로 맞춘 Kd다.
- 감쇠가 큰 ζ 0.7을 같은 Kp에서 먼저 한다.

| 순서 | label `<L>` | Kp | Kd (j1 … j7) |
|---|---|---|---|
| 1 | `dTkp80_R` | 80 | `[4.0]` (지금 그대로) |
| 2 | `dTkp150z07_R` | 150 | `[13.2, 21.84, 16.75, 16.91, 5.84, 6.23, 4.27]` |
| 3 | `dTkp150s_R` | 150 | `[5.48]` |
| 4 | `dTkp300z07_R` | 300 | `[19.18, 31.26, 24.22, 24.39, 8.26, 8.81, 6.05]` |
| 5 | `dTkp300s_R` | 300 | `[7.75]` |

### 5-1. T1과 자세

듀얼 K 문서(`fr3_position_stiffness_K_dual_experi_step.md`) 1-1을 그대로 한다. 토크 모드 T1, 양팔 임계값, R0 순서다. **다만 R0에 간 뒤 T1을 끄지 않는다.** 이 절은 토크 모드 T1 그대로 쓴다.

컨트롤러 이름을 확인한다(T2).
```bash
ros2 node list | grep action_controller
```
→ `/dual_fr3_action_controller`. 아래에서 `C`로 쓴다.

### 5-2. 세트마다 (5번, 세트마다 약 4분)

**① 게인 넣기** (T2): Kp와 Kd를 위 표에서 가져온다. 예는 2번 세트다.
```bash
C=/dual_fr3_action_controller
ros2 param set $C policy_torque_pd.kp "[150.0]"
ros2 param set $C policy_torque_pd.kd "[13.2, 21.84, 16.75, 16.91, 5.84, 6.23, 4.27]"
ros2 param get $C policy_torque_pd.kp
ros2 param get $C policy_torque_pd.kd
```
- 값은 1개(일곱 관절 모두) 또는 7개(j1 … j7)다. 양팔에 같은 값이 들어간다.
- **소수점을 꼭 쓴다.** `[150]`처럼 정수로 주면 타입이 달라 `Set parameter failed`가 난다.
- 범위는 Kp (0, 600], Kd [0, 60]이다. 밖이면 goal이 거부된다.
- 파라미터는 goal을 받을 때마다 읽는다. probe를 시작하기 전에만 바꾸면 된다.

**② T3 bag**
```bash
mkdir -p ~/jw_ws/bags/torqueKp_dual && ros2 bag record -o ~/jw_ws/bags/torqueKp_dual/<L>_$(date +%m%d_%H%M%S) \
  /dual_fr3/joint_states /left_franka_robot_state_broadcaster/robot_state /right_franka_robot_state_broadcaster/robot_state \
  /policy_joint_command /rosout
```

**③ T4 probe**: `<L>`과 notes의 게인만 바꾼다.
```bash
ros2 launch fr3_husky_nn_policy fr3_command_response_probe.launch.py robot:=dual launch_controller:=false command_interface:=effort \
  dry_run:=false label:=<L> excite_arm:=right tests:="[step, sine]" joints:="[1, 2, 3, 4]" \
  "notes:=dual on Husky, plate EE 0.1324 kg, pose R0, torque PD kp 150 kd z07"
```
- 계단 ±0.02 / 0.05 / 0.10 rad, 사인 0.5 / 1 / 2 / 3 Hz(진폭 0.05 rad)는 probe 기본값이다. 11-17 probe(sim sweep의 입력)와 같다.
- j1–4만 한다. sim 예측도 j1–4 평균이고, 손목은 Kp 150부터 12 Nm 한계에 붙는다.

**④ T2 시작**
```bash
ros2 service call /fr3_command_response_probe/start_probe std_srvs/srv/Trigger {}
```
- T1의 goal 시작 로그에서 게인을 확인한다.
  - 80 / 4: `torque PD kp=[80, 80, …] kd=[4, 4, …] (default, = policy training)`
  - 그 밖: WARN `torque PD kp=[…] kd=[…] differs from the policy training gains 80 / 4: gain probe only`
  - ①에서 넣은 값과 다르면 T2에서 정지하고 ①부터 다시 한다. 정지 명령은 `ros2 service call /fr3_command_response_probe/stop_probe std_srvs/srv/Trigger {}`이다.
- home에서 오래 멈춰 있으면(`home` timeout) `ros2 param set /fr3_command_response_probe home_position_tolerance_rad 0.025`를 넣고 다시 시작한다.
- 계단 뒤 흔들림과 소리를 본다.
  - "같은 감쇠" 세트는 sim에서도 0.1 rad 계단에 overshoot 24–27 %가 난다. 그 정도는 예상한 것이다.
  - 계단 뒤 두 번 넘게 흔들리거나, 윙 소리(Kd가 큰 ζ 0.7 세트에서 속도 잡음)가 나면 그 세트를 멈춘다. 더 높은 Kp로는 가지 않는다.
- T4에 `all trials done; q0 is stable`이 나오면 T4 Ctrl+C, T3 Ctrl+C.

**(선택)** 시간이 남으면 고른 세트 하나만 더 한다.
- 왼팔: `excite_arm:=left`, label `_R` → `_L`
- 손목: `joints:="[5, 6, 7]"`, label `…_wrist_R`

### 5-3. 되돌리기 (꼭, 정책 전에)

```bash
ros2 param set $C policy_torque_pd.kp "[80.0]"
ros2 param set $C policy_torque_pd.kd "[4.0]"
```
- 또는 T1을 다시 띄운다(yaml 기본값 80 / 4).
- 그 뒤 첫 정책의 goal 시작 로그에 `(default, = policy training)`이 있는지 본다. WARN `gain probe only`가 보이면 정책을 바로 멈춘다.

### 5-4. 기록 표와 판정

| 순서 | label | 시각 | 계단 뒤 흔들림·소리 | reflex | 메모 |
|---|---|---|---|---|---|
| 1 | `dTkp80_R` | | 기준 | | |
| 2 | `dTkp150z07_R` | | | | |
| 3 | `dTkp150s_R` | | | | |
| 4 | `dTkp300z07_R` | | | | |
| 5 | `dTkp300s_R` | | | | |

sim 예측(sweep 1 kHz, 식별 plant, j1–4 평균). 괄호는 80 / 4 대비 비율이다.

| 세트 | 추종 RMS [mrad] | 0.5 Hz 사인 지연 [ms] | 0.1 rad 계단 overshoot [%] | 1 Hz 사인 진폭비 |
|---|---|---|---|---|
| 80 / 4 | 21.7 | 138 | 19 | 1.26 |
| 150 ζ 0.7 | 18.2 (0.84) | 157 (1.14) | 1 | 0.87 |
| 150 같은 감쇠 | 16.6 (0.76) | 81 (0.59) | 24 | 1.32 |
| 300 ζ 0.7 | 14.8 (0.68) | 104 (0.75) | 3 | 0.96 |
| 300 같은 감쇠 | 14.1 (0.65) | 48 (0.34) | 27 | 1.15 |

- 11-17 실물 80 / 4는 22.0 mrad, 139 ms, 20 %, 1.30이었다. sim 80 / 4와 맞는다.
- **sim이 맞으면:** 실물 비율이 위 괄호와 ±0.1 안이다. 그러면 Kp를 올린 정책 재학습의 sim 예측을 믿고 4090에 넘긴다.
- ζ 0.7은 overshoot가 없어지는 대신 0.5 Hz 지연이 80 / 4보다 크거나 비슷하다. 사인 지연이 오히려 늘었으니, 추종 RMS가 준 것은 주로 계단 overshoot가 없어진 몫이다.
- 판단에 쓸 것: 같은 감쇠 세트의 흔들림·소리가 견딜 만한지, ζ 0.7의 큰 Kd가 소리를 내는지.

### 5-5. 5070으로 옮기기

2-5의 로봇 PC 명령에 두 줄을 더한다.
```bash
$SSH $D mkdir -p $E/torqueKp_dual_probe_runs
rsync -av --partial --progress -e "$SSH" ~/jw_ws/bags/torqueKp_dual/ $D:/home/dyros/bags/robot_<YYMMDD>/torqueKp_dual/
rsync -av -e "$SSH" ~/jw_ws/src/fr3_husky/data/command_response/real/<YYMMDD>_*_dual_dTkp* $D:$E/torqueKp_dual_probe_runs/
```
- 분석 스크립트는 아직 없다. 데이터가 오면 5070이 만든다. `analyze_gain_sweep.py`의 계단·사인 지표(t90, overshoot, final, 사인 지연·진폭비, 추종 RMS)를 probe run 폴더에 그대로 적용한다.

## 문제 생길 때

- **`output_filter must be off, post<W> or comb<T1>_<T2>...`로 goal이 거부됨:** 값이 틀렸거나 `off`가 bool로 들어간 것이다. 2-2 ①처럼 `"'off'"`로 다시 넣는다.
- **필터를 켠 뒤 시작이나 끝에서 튐:** 시작 때와 q_d로 다시 맞출 때 버퍼를 지금 궤적으로 채우게 해 두었다(5070 오프라인 확인: 움직이는 중 다시 맞춰도 명령 가속도 ≤ 8 rad/s²). 튀면 T1 로그와 bag을 남기고 `off`로 되돌린다.
- **멈출 때 `position brake timeout`:** 필터가 있으면 멈춤 판정이 필터 지연(≤ 50 ms)만큼 늦다. 5070 오프라인에서는 약 0.26 s에 멈췄다(제한 1 s).
- **`torque PD parameter error` 또는 `policy_torque_pd ...`로 goal이 거부됨 (5절):** 값을 정수로 줬거나, 개수가 1·7이 아니거나, 범위 밖이다. 5-2 ①처럼 소수점을 붙여 다시 넣는다.
- **정책 시작 로그에 WARN `gain probe only`:** 5절 게인이 남아 있는 것이다. 정책을 멈추고 5-3으로 되돌린다.

## 변경 (2026-12-02)

- `fr3_husky_controller`
  - `joint_command_tracker.hpp`: 출력 필터를 넣었다(`output_ma_ticks`, `output_comb_ticks`, `parseTrackerOutputFilter`).
    - `position()`과 `velocity()`는 필터를 거친 명령을 준다. 로봇에 쓰는 값이자 q_d로 돌아오는 값이다. `followerPosition()`은 필터 전 내부 상태다.
    - `reset()`과 `rebase()`는 필터를 등속 이력으로 채운다. 명령 위치·속도가 q_d·dq_d에서 끊기지 않고 이어진다.
    - `isAtRest()`는 필터 출력이 내부 상태를 따라잡은 것까지 본다.
  - `policy_control_action_server`: string 파라미터 `policy_position_tracker.output_filter`를 추가했다. 기본은 `off`이고, 필터 길이는 200 tick 이하만 받는다. 시작 로그에 필터와 평균 지연을 찍는다.
  - `config/fr3_ros_controllers.yaml`: 위치 모드 세 곳에 `output_filter: "off"`를 넣었다.
- 확인(5070, 로봇 없이):
  - 헤더를 따로 컴파일해 dual_fr3_lab torch 추종기(`fr3_position_tracker.py`)와 1 kHz tick마다 비교했다. `off`, `post25`, `post50`, `comb25_13` 모두 1e-15 안에서 같다.
  - 명령 가속도는 최대 8.00 rad/s²(한계 그대로)다. 저크는 post50 320, comb 1349다.
  - 서버 cpp는 문법 검사(`-fsyntax-only`)만 했다. colcon 빌드는 로봇 PC에서 처음 한다.
- `fr3_husky_nn_policy/models`: SysID3 s43 model_5999를 추가했다.
- 2-4 판정 표와 2-5(옮기기·분석)를 넣었다. 분석 스크립트는 dual_fr3_lab `scripts/tools/fr3_response/filter_probe_dual.py`다.
  - `extract_dual_k.py`는 /rosout도 npz에 넣는다.
  - 12-01 K 1000 A/B bag으로 확인했다.
- 12-02 4090 결과 뒤 논의:
  - 필터는 `post50`으로 정했다. `comb25_13` probe는 선택이 됐다.
  - 2-3을 (선택) K 1000 비교에서 K 300/100 확인(유지·밀기·계단·`off`/`post50` 사인)으로 바꿨다. 2-5 rsync는 `dK*` probe 폴더를 모두 옮긴다.
  - 3절에 조이는 힘 기록을 넣었다(bag에 이미 있음).
  - 4절을 위치 정책 ①②③(K 기본/300·100 × 벌점)으로 다시 썼다. K는 정책마다 맞춘다. 올리지 않는 정책도 적었다.
- 토크 PD 게인 probe (5절, 두 번째 커밋):
  - `policy_control_action_server`: double 배열 파라미터 `policy_torque_pd.kp` / `kd`를 추가했다. 1개 또는 7개 값을 받고 양팔에 같게 넣는다. 범위는 Kp (0, 600], Kd [0, 60]이다. effort 경로의 goal을 받을 때 읽는다.
  - 시작 로그에 게인을 찍는다. 80 / 4가 아니면 WARN `gain probe only`를 낸다.
  - `config/fr3_ros_controllers.yaml`: 토크 모드 세 곳(`left/right/dual_fr3_action_controller`)에 기본값 80 / 4를 넣었다.
  - 기본값에서는 전과 똑같이 움직인다. 서버 cpp는 문법 검사(`-fsyntax-only`, jazzy 헤더)만 했다.
