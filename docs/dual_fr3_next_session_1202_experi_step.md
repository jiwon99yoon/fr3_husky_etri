# 실물 세션 12-02: 위치 모드 출력 필터 probe, K 300/100 확인, 토크 정책 비교 채우기, base 수평, 토크 PD 게인 probe

updated : 261202 (모든 단계를 터미널별 복사·붙여넣기 명령으로 다시 씀. 다른 문서를 보지 않고 이 문서만으로 한다)

**이 문서만 보고 한다.** 명령은 모두 그대로 복사해 붙여 넣으면 된다. `<...>` 같은 빈칸은 없다.
- 터미널 이름(T1~T4)은 블록 위에 적혀 있다.
- 블록 하나를 통째로 붙여 넣는다.
- 시작(`start_...`)과 정지(`stop_...`)는 **따로** 붙여 넣는다.

12-02에 바뀐 것:
- **C++ 추종기 출력 필터** (`joint_command_tracker.hpp`): 파라미터 `policy_position_tracker.output_filter`. 값은 `off`, `post50`, `comb25_13`이고 기본은 `off`다. 기본값이면 지금과 똑같이 움직인다.
- **새 토크 모드 정책 SysID3 s43** (`models/dual_fr3_boxlift_pregrasp_wide_rollalign_curriculum_realdrop_sysid3_s43_model5999.npz`).
- **K 300/100 확인 (2-3):** 4090이 재학습한 위치 정책이 sim에서 판을 세게 눌렀다(post50, 판 88 N, j6가 12 Nm 한계에 붙음). 그래서 K를 낮춘 재학습도 같이 한다(4절). 손목 K 100은 실물에서 처음 쓰는 조합이라, 정책 전에 probe로 먼저 본다.
- **토크 PD 게인 파라미터 (5절):** `policy_torque_pd.kp` / `kd`. 기본은 80 / 4로 지금과 똑같다. 게인 probe(5절)에서만 바꾼다. 오늘 못 하면 다음 세션에 한다.

필터를 넣은 이유(자세히는 dual_fr3_lab `docs/dual_fr3_joint_dynamics.md` 5.5·5.6절, 이 저장소 `docs/fr3_position_stiffness_K_dual_results.md`):
- 위치 모드 떨림은 추종기의 50 ms 꺾임이 만든다. 이 꺾임이 q_d에 20 Hz 성분으로 들어가고, Franka 관성 feed-forward가 그것을 그대로 관절 토크로 보낸다.
- 출력 필터(post 50 = 50 ms 이동평균, comb = ¼(x[n]+x[n−13]+x[n−25]+x[n−38]))가 그 성분을 지운다. 대신 명령이 24.5 / 19 ms 늦어진다.

## 한눈에 보기

| 순서 | 무엇 | 모드 | 시간 |
|---|---|---|---|
| 0 | pull, 빌드, 모델 확인 | — | 10분 |
| 1 | base 수평 재기 | 로봇 전원과 무관 | 5분 |
| 2-1 | 토크 모드로 R0 → 위치 모드 T1 | 토크 → 위치 | 5분 |
| 2-2 | 출력 필터 probe: 기본 K, 양팔 j2·j4 1 Hz 사인, 필터 `off` / `post50` / `comb25_13` | 위치 | 40분 |
| 2-3 | K 300/100: 유지·밀기·계단, 필터 `off` / `post50` 사인 | 위치 | 30분 |
| 2-5 | 5070으로 옮기기 | — | |
| 3 | 토크 정책 비교 채우기: SysID3 s43 10회 + 모자란 회차 | 토크 | 1.5–2시간 |
| 4 | (4090 재학습 뒤) 위치 모드 정책 + `post50` | 위치 | 나중 |
| 5 | (다음 세션) 토크 PD 게인 probe: Kp 80 / 150 / 300, 오른팔 j1–4 | 토크 | 35분 |

2절은 정책 없이 probe만 쓴다. 그래서 재학습을 기다리지 않고 실물 떨림이 예측만큼 줄어드는지 먼저 본다.

---

# 빠른 실행

| 터미널 | 하는 일 |
|---|---|
| T1 | 컨트롤러 (토크 모드로 자세 이동 → 위치 모드), 3절에서는 정책 launch |
| T2 | 짧은 명령: 임계값, 자세 이동, 필터·K 넣기, 시작·정지 |
| T3 | bag (시험마다 새로) |
| T4 | probe (시험마다 새로) |

**모든 터미널 공통 (터미널을 열 때마다 한 번)**

```bash
source ~/jh_ws/ros2_ws/install/setup.bash
source ~/jw_ws/install/setup.bash
cd ~/jw_ws/src/fr3_husky
```

**probe 시험 하나의 흐름:** T3 bag → T4 probe → T2 허용치·시작 → T4에 `all trials done; q0 is stable` → T4 Ctrl+C → T3 Ctrl+C → 기록 표.

중간에 멈출 때 (T2):
```bash
ros2 service call /fr3_command_response_probe/stop_probe std_srvs/srv/Trigger {}
```

## 0. 준비 (로봇 실험 전, 한 번)

**bag을 기록하는 동안에는 빌드하지 않는다.**

```bash
cd ~/jw_ws/src/fr3_husky && git pull
cd ~/jw_ws && colcon build --symlink-install --packages-select fr3_husky_controller fr3_husky_nn_policy
source ~/jw_ws/install/setup.bash
ls ~/jw_ws/src/fr3_husky/fr3_husky_nn_policy/models/dual_fr3_boxlift_pregrasp_wide_rollalign_curriculum_realdrop_sysid3_s43_model5999.npz
cd ~/jw_ws/src/fr3_husky
```
- `fr3_husky_controller`는 기존 CMake 캐시(pinocchio 옵션)로 빌드한다. 캐시를 지우지 않는다.
- `franka_hardware`는 12-01 빌드 그대로 둔다(팔별 서비스, 재시작 대기).

세션 준비:
```bash
df -h ~
```
- [ ] 남은 공간 30 GB 이상 (듀얼 위치 모드 bag은 10분에 약 8 GB)
- [ ] Desk EE 양팔 0.1324 kg
- [ ] 박스 치우기, 판 주변 10 cm
- [ ] 비상정지. 밀기에서는 미는 사람과 비상정지 쥔 사람을 나눈다

## 1. base 수평 (5분)

11-29 하중 토크 fit(`c(q)`)이 base가 기운 것과 같은 모양으로 나왔다(dual_fr3_lab `FR3_ARM_LOAD_TORQUE_1126.dg_link0`).
- 왼팔: link0 x 방향 0.84°, y 0.07°
- 오른팔: x 0.57°, y 0.35°

실제로 기울었는지 수평계로 확인한다. 기울었다면 sim의 `c(q)`는 물리적인 기울기이고, 아니라면 모델(질량·무게중심) 오차다. 어느 쪽이든 학습에 쓴 `c(q)`는 그대로 맞다.

- 디지털 수평계(또는 0.1° 단위 휴대폰 앱)를 양팔 FR3 base(link0) 윗면, 또는 바로 옆 Husky 상판에 놓는다.
- 각 팔 link0의 x(팔 정면)와 y 방향으로 재고, 어느 쪽이 낮은지 함께 적는다.

| 팔 | x 방향 [°], 낮은 쪽 | y 방향 [°], 낮은 쪽 | fit 크기 x / y [°] |
|---|---|---|---|
| 왼팔 | | | 0.84 / 0.07 |
| 오른팔 | | | 0.57 / 0.35 |

## 2. 위치 모드 출력 필터 probe (약 1시간 10분)

### 2-1. 자세와 T1

**① 듀얼 토크 모드로 양팔 R0**

T1:
```bash
ros2 launch fr3_husky_controller fr3_action_controller.launch.py robot_side:=dual load_gripper:=false command_interface:=effort
```

T2 (팔별 서비스가 떴는지):
```bash
ros2 service list | grep -E "(left|right)_service_server/set_(joint_stiffness|force_torque)"
```
→ 네 줄(`/left_service_server/set_joint_stiffness`, `/left_service_server/set_force_torque_collision_behavior`, 오른팔 두 줄). 없으면 source 순서가 틀렸다(jh_ws 먼저, jw_ws 나중).

T2 (임계값 양팔):
```bash
ros2 service call /left_service_server/set_force_torque_collision_behavior franka_msgs/srv/SetForceTorqueCollisionBehavior \
  "{lower_torque_thresholds_nominal: [100.0, 100.0, 100.0, 100.0, 100.0, 80.0, 80.0], upper_torque_thresholds_nominal: [100.0, 100.0, 100.0, 100.0, 100.0, 80.0, 80.0], \
    lower_force_thresholds_nominal: [100.0, 100.0, 100.0, 100.0, 100.0, 100.0], upper_force_thresholds_nominal: [100.0, 100.0, 100.0, 100.0, 100.0, 100.0]}"
ros2 service call /right_service_server/set_force_torque_collision_behavior franka_msgs/srv/SetForceTorqueCollisionBehavior \
  "{lower_torque_thresholds_nominal: [100.0, 100.0, 100.0, 100.0, 100.0, 80.0, 80.0], upper_torque_thresholds_nominal: [100.0, 100.0, 100.0, 100.0, 100.0, 80.0, 80.0], \
    lower_force_thresholds_nominal: [100.0, 100.0, 100.0, 100.0, 100.0, 100.0], upper_force_thresholds_nominal: [100.0, 100.0, 100.0, 100.0, 100.0, 100.0]}"
```
→ 두 응답 모두 `success=True`.

T2 (R0으로 이동):
```bash
ros2 run fr3_husky_task_manager move_to_joint \
  --left-target-positions -0.5236 -0.7854 0.0 -2.3562 0.0 1.5708 0.7854 \
  --right-target-positions 0.5236 -0.7854 0.0 -2.3562 0.0 1.5708 0.7854
```
- 양팔이 멈추면 **T1 Ctrl+C**.

**② 듀얼 위치 모드**

T1:
```bash
ros2 launch fr3_husky_controller fr3_action_controller.launch.py robot_side:=dual load_gripper:=false command_interface:=position
```
- 로그 확인:
  - `Configured and activated dual_fr3_position_action_controller`
  - `joint position command limitRate: on` (양팔)
  - `robot[0] parameter services also on /left_service_server`, `robot[1] ... /right_service_server`

**③ 임계값 다시 (T2, 양팔)**: T1을 새로 띄웠으므로 다시 보낸다.
```bash
ros2 service call /left_service_server/set_force_torque_collision_behavior franka_msgs/srv/SetForceTorqueCollisionBehavior \
  "{lower_torque_thresholds_nominal: [100.0, 100.0, 100.0, 100.0, 100.0, 80.0, 80.0], upper_torque_thresholds_nominal: [100.0, 100.0, 100.0, 100.0, 100.0, 80.0, 80.0], \
    lower_force_thresholds_nominal: [100.0, 100.0, 100.0, 100.0, 100.0, 100.0], upper_force_thresholds_nominal: [100.0, 100.0, 100.0, 100.0, 100.0, 100.0]}"
ros2 service call /right_service_server/set_force_torque_collision_behavior franka_msgs/srv/SetForceTorqueCollisionBehavior \
  "{lower_torque_thresholds_nominal: [100.0, 100.0, 100.0, 100.0, 100.0, 80.0, 80.0], upper_torque_thresholds_nominal: [100.0, 100.0, 100.0, 100.0, 100.0, 80.0, 80.0], \
    lower_force_thresholds_nominal: [100.0, 100.0, 100.0, 100.0, 100.0, 100.0], upper_force_thresholds_nominal: [100.0, 100.0, 100.0, 100.0, 100.0, 100.0]}"
```
→ 두 응답 모두 `success=True`.

**④ K 기본값 넣기 (T2)**: 2-2는 기본 K(3000/3000/3000/2500/2500/2000/2000, 정책이 쓰는 값)에서 한다. T1을 새로 띄우면 K가 남아 있는지 확실하지 않으므로 넣는다.
```bash
python3 ~/jw_ws/src/fr3_husky/scripts/tools/set_joint_stiffness.py --arm both --default
```
→ 마지막 줄 **`OK: K [...] on left, right`** (3000/2500/2000). `FAILED`면 [문제 생길 때](#문제-생길-때).
- T1에 `acceleration_discontinuity`가 없어야 한다.
- **T1을 다시 띄우면 ③ 임계값과 ④ K를 다시 한다.**

### 2-2. 필터마다, 팔마다 (기본 K, 필터 3개 × 팔 2개)

순서는 `off` → `post50` → `comb25_13`이다. `off`가 같은 날의 기준(추종기 A)이다.
- 필터는 `post50`으로 정했다(4090 재학습). `comb25_13`은 오프라인 예측이 맞는지 보는 두 번째 확인이다. 시간이 없으면 ⑤⑥(comb)을 빼고 2-3을 먼저 한다.
- 시험마다 확인할 것:
  - T1 goal 시작 로그 `position tracker ... reference=linear 50 ms output_filter=<필터> (mean delay X ms)`. X는 `off` 0.0, `post50` 24.5, `comb25_13` 19.0이다. 다르면 T2에서 정지하고 그 필터의 첫 T2(필터 넣기)부터 다시 한다.
  - j2·j4 옆에서 소리를 듣는다. 가능하면 휴대폰으로 녹음한다. 들은 것을 [기록 표](#2-4-기록-표와-판정)에 적는다.
  - T4에 `all trials done; q0 is stable`이 나오면 T4 Ctrl+C, T3 Ctrl+C.

#### 2-2-①. `off`, 오른팔

T2 (필터 `off`):
```bash
ros2 param set /dual_fr3_position_action_controller policy_position_tracker.output_filter "'off'"
ros2 param get /dual_fr3_position_action_controller policy_position_tracker.output_filter
```
→ `Set parameter successful`, `String value is: off`
- `off`는 반드시 `"'off'"`처럼 따옴표 두 겹이다. 그냥 `off`는 YAML에서 bool false로 읽혀 거부된다.

T3:
```bash
mkdir -p ~/jw_ws/bags/posF_dual && ros2 bag record -o ~/jw_ws/bags/posF_dual/dKdef_off_sine_R_$(date +%m%d_%H%M%S) \
  /dual_fr3/joint_states /left_franka_robot_state_broadcaster/robot_state /right_franka_robot_state_broadcaster/robot_state \
  /policy_joint_command /rosout /dual_fr3_position_action_controller/policy_position_debug
```

T4:
```bash
ros2 launch fr3_husky_nn_policy fr3_command_response_probe.launch.py robot:=dual launch_controller:=false command_interface:=position \
  dry_run:=false label:=dKdef_off_sine_R excite_arm:=right tests:="[sine]" joints:="[2, 4]" sine_frequencies_hz:="[1.0]" \
  "notes:=dual on Husky, plate EE 0.1324 kg, K default, pose R0, tracker A + output_filter off"
```

T2:
```bash
ros2 param set /fr3_command_response_probe home_position_tolerance_rad 0.025
ros2 service call /fr3_command_response_probe/start_probe std_srvs/srv/Trigger {}
```

#### 2-2-②. `off`, 왼팔

T3:
```bash
mkdir -p ~/jw_ws/bags/posF_dual && ros2 bag record -o ~/jw_ws/bags/posF_dual/dKdef_off_sine_L_$(date +%m%d_%H%M%S) \
  /dual_fr3/joint_states /left_franka_robot_state_broadcaster/robot_state /right_franka_robot_state_broadcaster/robot_state \
  /policy_joint_command /rosout /dual_fr3_position_action_controller/policy_position_debug
```

T4:
```bash
ros2 launch fr3_husky_nn_policy fr3_command_response_probe.launch.py robot:=dual launch_controller:=false command_interface:=position \
  dry_run:=false label:=dKdef_off_sine_L excite_arm:=left tests:="[sine]" joints:="[2, 4]" sine_frequencies_hz:="[1.0]" \
  "notes:=dual on Husky, plate EE 0.1324 kg, K default, pose R0, tracker A + output_filter off"
```

T2:
```bash
ros2 param set /fr3_command_response_probe home_position_tolerance_rad 0.025
ros2 service call /fr3_command_response_probe/start_probe std_srvs/srv/Trigger {}
```

#### 2-2-③. `post50`, 오른팔

T2 (필터 `post50`):
```bash
ros2 param set /dual_fr3_position_action_controller policy_position_tracker.output_filter post50
ros2 param get /dual_fr3_position_action_controller policy_position_tracker.output_filter
```
→ `Set parameter successful`, `String value is: post50`

T3:
```bash
mkdir -p ~/jw_ws/bags/posF_dual && ros2 bag record -o ~/jw_ws/bags/posF_dual/dKdef_post50_sine_R_$(date +%m%d_%H%M%S) \
  /dual_fr3/joint_states /left_franka_robot_state_broadcaster/robot_state /right_franka_robot_state_broadcaster/robot_state \
  /policy_joint_command /rosout /dual_fr3_position_action_controller/policy_position_debug
```

T4:
```bash
ros2 launch fr3_husky_nn_policy fr3_command_response_probe.launch.py robot:=dual launch_controller:=false command_interface:=position \
  dry_run:=false label:=dKdef_post50_sine_R excite_arm:=right tests:="[sine]" joints:="[2, 4]" sine_frequencies_hz:="[1.0]" \
  "notes:=dual on Husky, plate EE 0.1324 kg, K default, pose R0, tracker A + output_filter post50"
```

T2:
```bash
ros2 param set /fr3_command_response_probe home_position_tolerance_rad 0.025
ros2 service call /fr3_command_response_probe/start_probe std_srvs/srv/Trigger {}
```
- T1 시작 로그 `output_filter=post50 (mean delay 24.5 ms)`.

#### 2-2-④. `post50`, 왼팔

T3:
```bash
mkdir -p ~/jw_ws/bags/posF_dual && ros2 bag record -o ~/jw_ws/bags/posF_dual/dKdef_post50_sine_L_$(date +%m%d_%H%M%S) \
  /dual_fr3/joint_states /left_franka_robot_state_broadcaster/robot_state /right_franka_robot_state_broadcaster/robot_state \
  /policy_joint_command /rosout /dual_fr3_position_action_controller/policy_position_debug
```

T4:
```bash
ros2 launch fr3_husky_nn_policy fr3_command_response_probe.launch.py robot:=dual launch_controller:=false command_interface:=position \
  dry_run:=false label:=dKdef_post50_sine_L excite_arm:=left tests:="[sine]" joints:="[2, 4]" sine_frequencies_hz:="[1.0]" \
  "notes:=dual on Husky, plate EE 0.1324 kg, K default, pose R0, tracker A + output_filter post50"
```

T2:
```bash
ros2 param set /fr3_command_response_probe home_position_tolerance_rad 0.025
ros2 service call /fr3_command_response_probe/start_probe std_srvs/srv/Trigger {}
```

#### 2-2-⑤. `comb25_13`, 오른팔 (선택)

T2 (필터 `comb25_13`):
```bash
ros2 param set /dual_fr3_position_action_controller policy_position_tracker.output_filter comb25_13
ros2 param get /dual_fr3_position_action_controller policy_position_tracker.output_filter
```
→ `Set parameter successful`, `String value is: comb25_13`

T3:
```bash
mkdir -p ~/jw_ws/bags/posF_dual && ros2 bag record -o ~/jw_ws/bags/posF_dual/dKdef_comb25_13_sine_R_$(date +%m%d_%H%M%S) \
  /dual_fr3/joint_states /left_franka_robot_state_broadcaster/robot_state /right_franka_robot_state_broadcaster/robot_state \
  /policy_joint_command /rosout /dual_fr3_position_action_controller/policy_position_debug
```

T4:
```bash
ros2 launch fr3_husky_nn_policy fr3_command_response_probe.launch.py robot:=dual launch_controller:=false command_interface:=position \
  dry_run:=false label:=dKdef_comb25_13_sine_R excite_arm:=right tests:="[sine]" joints:="[2, 4]" sine_frequencies_hz:="[1.0]" \
  "notes:=dual on Husky, plate EE 0.1324 kg, K default, pose R0, tracker A + output_filter comb25_13"
```

T2:
```bash
ros2 param set /fr3_command_response_probe home_position_tolerance_rad 0.025
ros2 service call /fr3_command_response_probe/start_probe std_srvs/srv/Trigger {}
```
- T1 시작 로그 `output_filter=comb25_13 (mean delay 19.0 ms)`.

#### 2-2-⑥. `comb25_13`, 왼팔 (선택)

T3:
```bash
mkdir -p ~/jw_ws/bags/posF_dual && ros2 bag record -o ~/jw_ws/bags/posF_dual/dKdef_comb25_13_sine_L_$(date +%m%d_%H%M%S) \
  /dual_fr3/joint_states /left_franka_robot_state_broadcaster/robot_state /right_franka_robot_state_broadcaster/robot_state \
  /policy_joint_command /rosout /dual_fr3_position_action_controller/policy_position_debug
```

T4:
```bash
ros2 launch fr3_husky_nn_policy fr3_command_response_probe.launch.py robot:=dual launch_controller:=false command_interface:=position \
  dry_run:=false label:=dKdef_comb25_13_sine_L excite_arm:=left tests:="[sine]" joints:="[2, 4]" sine_frequencies_hz:="[1.0]" \
  "notes:=dual on Husky, plate EE 0.1324 kg, K default, pose R0, tracker A + output_filter comb25_13"
```

T2:
```bash
ros2 param set /fr3_command_response_probe home_position_tolerance_rad 0.025
ros2 service call /fr3_command_response_probe/start_probe std_srvs/srv/Trigger {}
```

#### 2-2-⑦. 필터 `off`로 되돌리기 (꼭)

T2:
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

T1은 2-2에서 쓰던 것을 그대로 쓴다. 다시 띄웠다면 2-1 ③ 임계값부터.

#### 2-3-1. 필터 `off`, K 300/100 넣기

T2:
```bash
ros2 param set /dual_fr3_position_action_controller policy_position_tracker.output_filter "'off'"
python3 ~/jw_ws/src/fr3_husky/scripts/tools/set_joint_stiffness.py --arm both --k 300 300 300 300 100 100 100
```
→ param은 `Set parameter successful`, K는 마지막 줄 **`OK: K [...] on left, right`** (300 ×4, 100 ×3). `FAILED`면 멈추고 [문제 생길 때](#문제-생길-때).
- 팔이 처지는지 본다. 처지면 바로 멈춘다(probe 정지 또는 비상정지).
- 판을 손으로 살짝 밀어, 기본 K보다 확실히 무른지 느껴 둔다. 4절에서 K를 맞게 넣었는지 확인할 때 이 느낌을 쓴다.

#### 2-3-2. 유지 10 s (양팔)

T3:
```bash
mkdir -p ~/jw_ws/bags/posF_dual && ros2 bag record -o ~/jw_ws/bags/posF_dual/dK300w100_hold_$(date +%m%d_%H%M%S) \
  /dual_fr3/joint_states /left_franka_robot_state_broadcaster/robot_state /right_franka_robot_state_broadcaster/robot_state \
  /policy_joint_command /rosout /dual_fr3_position_action_controller/policy_position_debug
```

T4:
```bash
ros2 launch fr3_husky_nn_policy fr3_command_response_probe.launch.py robot:=dual launch_controller:=false command_interface:=position \
  dry_run:=false label:=dK300w100_hold excite_arm:=right tests:="[hold]" hold_duration_s:=10.0 \
  "notes:=dual on Husky, plate EE 0.1324 kg, K 300 x4 / 100 x3, pose R0"
```

T2:
```bash
ros2 param set /fr3_command_response_probe home_position_tolerance_rad 0.025
ros2 service call /fr3_command_response_probe/start_probe std_srvs/srv/Trigger {}
```

#### 2-3-3. 손으로 밀기 30 s (양팔)

T3:
```bash
mkdir -p ~/jw_ws/bags/posF_dual && ros2 bag record -o ~/jw_ws/bags/posF_dual/dK300w100_push_$(date +%m%d_%H%M%S) \
  /dual_fr3/joint_states /left_franka_robot_state_broadcaster/robot_state /right_franka_robot_state_broadcaster/robot_state \
  /policy_joint_command /rosout /dual_fr3_position_action_controller/policy_position_debug
```

T4:
```bash
ros2 launch fr3_husky_nn_policy fr3_command_response_probe.launch.py robot:=dual launch_controller:=false command_interface:=position \
  dry_run:=false label:=dK300w100_push excite_arm:=right tests:="[hold]" hold_duration_s:=30.0 \
  "notes:=dual on Husky, plate EE 0.1324 kg, K 300 x4 / 100 x3, pose R0, hand push both arms"
```

T2:
```bash
ros2 param set /fr3_command_response_probe home_position_tolerance_rad 0.025
ros2 service call /fr3_command_response_probe/start_probe std_srvs/srv/Trigger {}
```

**미는 순서** (팔마다, 한 방향 2~3 s 밀고 손 떼고 1 s 쉼, **세기 3~5 N**)

| 순서 | 방향 |
|---|---|
| 1~2 | 판을 +x(앞), −x(뒤) |
| 3~4 | +y, −y |
| 5~6 | +z(위), −z(아래) |
| 7~8 | 판 끝을 비틀어 손목(j5–7)을 1–2° 돌린다(손목 K 100이면 2–3 Nm) |

- 두 사람이면 양쪽 판을 하나씩 동시에, 한 사람이면 15 s씩 오른팔 → 왼팔.
- 양팔 판이 서로 가까워지는 방향(오른팔 +y, 왼팔 −y)으로는 세게 밀지 않는다.
- 너무 세게 밀면 `max_policy_target_delta_rad`(0.20 rad)로 멈춘다.

#### 2-3-4. 계단 ±0.02 / 0.05 rad, 오른팔 7관절 (약 2분)

T3:
```bash
mkdir -p ~/jw_ws/bags/posF_dual && ros2 bag record -o ~/jw_ws/bags/posF_dual/dK300w100_step_R_$(date +%m%d_%H%M%S) \
  /dual_fr3/joint_states /left_franka_robot_state_broadcaster/robot_state /right_franka_robot_state_broadcaster/robot_state \
  /policy_joint_command /rosout /dual_fr3_position_action_controller/policy_position_debug
```

T4:
```bash
ros2 launch fr3_husky_nn_policy fr3_command_response_probe.launch.py robot:=dual launch_controller:=false command_interface:=position \
  dry_run:=false label:=dK300w100_step_R excite_arm:=right tests:="[step]" step_amplitudes_rad:="[0.02, 0.05]" \
  "notes:=dual on Husky, plate EE 0.1324 kg, K 300 x4 / 100 x3, pose R0"
```

T2:
```bash
ros2 param set /fr3_command_response_probe home_position_tolerance_rad 0.025
ros2 service call /fr3_command_response_probe/start_probe std_srvs/srv/Trigger {}
```

#### 2-3-5. 계단 ±0.02 / 0.05 rad, 왼팔 7관절 (약 2분)

T3:
```bash
mkdir -p ~/jw_ws/bags/posF_dual && ros2 bag record -o ~/jw_ws/bags/posF_dual/dK300w100_step_L_$(date +%m%d_%H%M%S) \
  /dual_fr3/joint_states /left_franka_robot_state_broadcaster/robot_state /right_franka_robot_state_broadcaster/robot_state \
  /policy_joint_command /rosout /dual_fr3_position_action_controller/policy_position_debug
```

T4:
```bash
ros2 launch fr3_husky_nn_policy fr3_command_response_probe.launch.py robot:=dual launch_controller:=false command_interface:=position \
  dry_run:=false label:=dK300w100_step_L excite_arm:=left tests:="[step]" step_amplitudes_rad:="[0.02, 0.05]" \
  "notes:=dual on Husky, plate EE 0.1324 kg, K 300 x4 / 100 x3, pose R0"
```

T2:
```bash
ros2 param set /fr3_command_response_probe home_position_tolerance_rad 0.025
ros2 service call /fr3_command_response_probe/start_probe std_srvs/srv/Trigger {}
```

#### 2-3-6. 사인 `off`, 오른팔

필터는 2-3-1에서 `off`로 넣었다. `comb25_13`은 하지 않는다.

T3:
```bash
mkdir -p ~/jw_ws/bags/posF_dual && ros2 bag record -o ~/jw_ws/bags/posF_dual/dK300w100_off_sine_R_$(date +%m%d_%H%M%S) \
  /dual_fr3/joint_states /left_franka_robot_state_broadcaster/robot_state /right_franka_robot_state_broadcaster/robot_state \
  /policy_joint_command /rosout /dual_fr3_position_action_controller/policy_position_debug
```

T4:
```bash
ros2 launch fr3_husky_nn_policy fr3_command_response_probe.launch.py robot:=dual launch_controller:=false command_interface:=position \
  dry_run:=false label:=dK300w100_off_sine_R excite_arm:=right tests:="[sine]" joints:="[2, 4]" sine_frequencies_hz:="[1.0]" \
  "notes:=dual on Husky, plate EE 0.1324 kg, K 300 x4 / 100 x3, pose R0, tracker A + output_filter off"
```

T2:
```bash
ros2 param set /fr3_command_response_probe home_position_tolerance_rad 0.025
ros2 service call /fr3_command_response_probe/start_probe std_srvs/srv/Trigger {}
```
- T1 시작 로그 `output_filter=off (mean delay 0.0 ms)`.

#### 2-3-7. 사인 `off`, 왼팔

T3:
```bash
mkdir -p ~/jw_ws/bags/posF_dual && ros2 bag record -o ~/jw_ws/bags/posF_dual/dK300w100_off_sine_L_$(date +%m%d_%H%M%S) \
  /dual_fr3/joint_states /left_franka_robot_state_broadcaster/robot_state /right_franka_robot_state_broadcaster/robot_state \
  /policy_joint_command /rosout /dual_fr3_position_action_controller/policy_position_debug
```

T4:
```bash
ros2 launch fr3_husky_nn_policy fr3_command_response_probe.launch.py robot:=dual launch_controller:=false command_interface:=position \
  dry_run:=false label:=dK300w100_off_sine_L excite_arm:=left tests:="[sine]" joints:="[2, 4]" sine_frequencies_hz:="[1.0]" \
  "notes:=dual on Husky, plate EE 0.1324 kg, K 300 x4 / 100 x3, pose R0, tracker A + output_filter off"
```

T2:
```bash
ros2 param set /fr3_command_response_probe home_position_tolerance_rad 0.025
ros2 service call /fr3_command_response_probe/start_probe std_srvs/srv/Trigger {}
```

#### 2-3-8. 사인 `post50`, 오른팔

T2 (필터 `post50`):
```bash
ros2 param set /dual_fr3_position_action_controller policy_position_tracker.output_filter post50
ros2 param get /dual_fr3_position_action_controller policy_position_tracker.output_filter
```
→ `String value is: post50`

T3:
```bash
mkdir -p ~/jw_ws/bags/posF_dual && ros2 bag record -o ~/jw_ws/bags/posF_dual/dK300w100_post50_sine_R_$(date +%m%d_%H%M%S) \
  /dual_fr3/joint_states /left_franka_robot_state_broadcaster/robot_state /right_franka_robot_state_broadcaster/robot_state \
  /policy_joint_command /rosout /dual_fr3_position_action_controller/policy_position_debug
```

T4:
```bash
ros2 launch fr3_husky_nn_policy fr3_command_response_probe.launch.py robot:=dual launch_controller:=false command_interface:=position \
  dry_run:=false label:=dK300w100_post50_sine_R excite_arm:=right tests:="[sine]" joints:="[2, 4]" sine_frequencies_hz:="[1.0]" \
  "notes:=dual on Husky, plate EE 0.1324 kg, K 300 x4 / 100 x3, pose R0, tracker A + output_filter post50"
```

T2:
```bash
ros2 param set /fr3_command_response_probe home_position_tolerance_rad 0.025
ros2 service call /fr3_command_response_probe/start_probe std_srvs/srv/Trigger {}
```
- T1 시작 로그 `output_filter=post50 (mean delay 24.5 ms)`.

#### 2-3-9. 사인 `post50`, 왼팔

T3:
```bash
mkdir -p ~/jw_ws/bags/posF_dual && ros2 bag record -o ~/jw_ws/bags/posF_dual/dK300w100_post50_sine_L_$(date +%m%d_%H%M%S) \
  /dual_fr3/joint_states /left_franka_robot_state_broadcaster/robot_state /right_franka_robot_state_broadcaster/robot_state \
  /policy_joint_command /rosout /dual_fr3_position_action_controller/policy_position_debug
```

T4:
```bash
ros2 launch fr3_husky_nn_policy fr3_command_response_probe.launch.py robot:=dual launch_controller:=false command_interface:=position \
  dry_run:=false label:=dK300w100_post50_sine_L excite_arm:=left tests:="[sine]" joints:="[2, 4]" sine_frequencies_hz:="[1.0]" \
  "notes:=dual on Husky, plate EE 0.1324 kg, K 300 x4 / 100 x3, pose R0, tracker A + output_filter post50"
```

T2:
```bash
ros2 param set /fr3_command_response_probe home_position_tolerance_rad 0.025
ros2 service call /fr3_command_response_probe/start_probe std_srvs/srv/Trigger {}
```

#### 2-3-10. 되돌리기 (꼭)

T2:
```bash
ros2 param set /dual_fr3_position_action_controller policy_position_tracker.output_filter "'off'"
ros2 param get /dual_fr3_position_action_controller policy_position_tracker.output_filter
python3 ~/jw_ws/src/fr3_husky/scripts/tools/set_joint_stiffness.py --arm both --default
```
→ `String value is: off`, K는 마지막 줄 **`OK: K [...] on left, right`** (3000/2500/2000).
- 위치 모드는 여기서 끝이다. 3절로 가면 **T1 Ctrl+C**.

### 2-4. 기록 표와 판정

세션: 날짜 ______, 시작 시각 ______, Desk EE 왼 ______ / 오른 ______ kg

| 절 | label | 시각 | 소리 (off 대비) | reflex·limitRate cut | 메모 |
|---|---|---|---|---|---|
| 2-1 ④ | K default (스크립트 OK?) | | — | | |
| 2-2-① | dKdef_off_sine_R | | 기준 | | |
| 2-2-② | dKdef_off_sine_L | | 기준 | | |
| 2-2-③ | dKdef_post50_sine_R | | | | |
| 2-2-④ | dKdef_post50_sine_L | | | | |
| 2-2-⑤ | dKdef_comb25_13_sine_R | | | | |
| 2-2-⑥ | dKdef_comb25_13_sine_L | | | | |
| 2-3-1 | K 300/100 (스크립트 OK?) | | — | | 처짐 |
| 2-3-2 | dK300w100_hold | | — | | |
| 2-3-3 | dK300w100_push | | — | | 민 방향, 손목 비틀었는지 |
| 2-3-4 | dK300w100_step_R | | — | | |
| 2-3-5 | dK300w100_step_L | | — | | |
| 2-3-6 | dK300w100_off_sine_R | | 기준 | | |
| 2-3-7 | dK300w100_off_sine_L | | 기준 | | |
| 2-3-8 | dK300w100_post50_sine_R | | | | |
| 2-3-9 | dK300w100_post50_sine_L | | | | |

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
  - 손목이 처지거나, 계단 뒤 오차가 12-01 K 80 j1–4 수준(약 7 mrad)보다 크면 위치 정책 ②③을 올리기 전에 5070·4090과 다시 본다.
- 소리는 τ_J(링크 쪽)보다 모터 쪽 가속도(`robot_state`의 `dtheta` 미분)로 판단한다(12-01 B 시험의 교훈).
  - 12-01 B(보간 끔 + 200 Hz 목표)는 150–495 Hz 대역으로는 1.07–1.16배밖에 안 늘었다. 그런데 A에 없던 줄이 생겼다(오른팔 199 Hz, 왼팔 275 Hz). 칸별 비로는 2.8–4.3배다.
  - 그래서 새 음은 칸별 비 2.5로 가른다. `off`에도 225 Hz 줄이 원래 있다.

### 2-5. 5070으로 옮기고 분석

**로봇 PC** (tmux 안에서. 5070 비밀번호는 첫 `echo ok`에서 한 번 친다)
```bash
tmux new -s xfer
```
```bash
D=dyros@147.46.148.135
SSH="ssh -p 50020 -o ControlMaster=auto -o ControlPath=$HOME/.ssh/cm-%r@%h:%p -o ControlPersist=30m"
DAY=261202
E=/home/dyros/etri_ws/src/fr3_husky_etri/data/robot_$DAY
$SSH $D echo ok
$SSH $D mkdir -p /home/dyros/bags/robot_$DAY $E/posF_dual_probe_runs $E/ros_logs
rsync -av --partial --progress -e "$SSH" ~/jw_ws/bags/posF_dual/ $D:/home/dyros/bags/robot_$DAY/posF_dual/
rsync -av -e "$SSH" ~/jw_ws/src/fr3_husky/data/command_response/real/${DAY}_*_dual_dK* $D:$E/posF_dual_probe_runs/
find ~/.ros/log -maxdepth 1 -name "ros2_control_node_*.log" -newermt "2026-12-02 00:00" -print0 \
  | xargs -0 -I{} rsync -av -e "$SSH" {} $D:$E/ros_logs/
```
- 세션 날짜가 12-02가 아니면 `DAY`와 `-newermt` 날짜만 바꾼다.
- limitRate cut과 libfranka reflex는 T1 로그 파일에만 남는다(/rosout으로 가지 않는다). 그래서 T1 로그도 옮긴다.

다 옮겼는지 확인 (보낼 파일이 0개여야 한다):
```bash
rsync -avn -e "$SSH" ~/jw_ws/bags/posF_dual/ $D:/home/dyros/bags/robot_$DAY/posF_dual/ | grep -vE "/$|^sending|^sent|^total|^$"
```

**5070** (dual_fr3_lab 루트):
```bash
DAY=261202; E=~/etri_ws/src/fr3_husky_etri/data/robot_$DAY
python3 scripts/tools/fr3_response/extract_dual_k.py data/analysis/fr3_response/posF/npz ~/bags/robot_$DAY/posF_dual/dK*
python3 scripts/tools/fr3_response/filter_probe_dual.py --runs $E --ros_log $E/ros_logs --plot
```
- 표 셋이 나온다.
  - **bag 표**: `filter`·`delay`가 label과 맞아야 한다(시작 로그에서 읽음). `resync`, `mode!=2`, `T1 cut/err`는 0이어야 한다.
  - **팔 × 관절 표**: 위 판정 표의 원값이다.
  - **off 대비 표**: 마지막 칸이 판정이다. `as predicted`면 예측대로다.
- 그림: `data/analysis/fr3_response/figures/filter_probe_psd.png`(조건별 τ_J·모터 쪽 가속도 스펙트럼).
- 2-3의 사인(`dK300w100_off/post50_sine_*`)도 위 명령에 같이 들어간다. `dK300w100` 묶음으로 따로 비교된다.
- 2-3의 유지·밀기·계단(`dK300w100_hold/push/step_*`)은 12-01 분석(`hold_push_dual_k.py`, `fit_dual_k.py`)으로 본다. 이 스크립트들은 12-01 label과 K(모든 관절 같은 값)가 고정이라, 데이터가 오면 5070이 K 300/100 label을 넣어 돌린다.

## 3. 토크 정책 비교 채우기 (1.5–2시간)

위치 모드 T1은 끄고 시작한다. 정책 launch 하나가 컨트롤러(토크 모드), MoveIt, 정책 노드를 같이 띄운다.

| 터미널 | 하는 일 |
|---|---|
| T1 | 정책 launch (정책을 바꿀 때, reflex로 멈췄을 때 다시) |
| T2 | 충돌 임계값, hover 이동, 시작 검사 |
| T3 | 정책 시작·정지 |
| T4 | bag (회차마다) |
| 비전 PC | `box_tf_publisher` |

지금 회차 수(`experi_result/dual_fr3_boxlift_torque_eval/results.csv`, hover 시작, 11-23·11-30):

| 순서 | 정책 | bag 별칭 | 지금 | 할 회차 |
|---|---|---|---|---|
| 1 | **SysID3 s43** (새로) | `sysid3` | 0 | 1~10 |
| 2 | SysID2 s43 | `sysid2` | 7 | 8, 9, 10 |
| 3 | SysID 1 kHz s43 | `sysid1k` | 9 | 10 |
| 4 | SysID 1 kHz 지연 on (선택) | `sysid1kd` | 4 | 5~10 |
| | SysID 100 Hz, RealDrop | | 12, 11 | — |

**회차 조건** (박스 긴 변 0.41 m가 좌우, yaw 0. 목표 xy는 박스 시작 위치 그대로 수직 들기)

| 회차 | 박스 중심 (x, y) [m, base] | 목표 z |
|---|---|---|
| 1 | P1 (0.45, 0.00) | 0.20 |
| 2 | P2 (0.42, −0.05) | 0.20 |
| 3 | P3 (0.48, +0.05) | 0.20 |
| 4 | P4 (0.42, +0.05) | 0.20 |
| 5 | P5 (0.48, −0.05) | 0.20 |
| 6 | P1 (0.45, 0.00) | 0.30 |
| 7 | P2 (0.42, −0.05) | 0.30 |
| 8 | P3 (0.48, +0.05) | 0.30 |
| 9 | P4 (0.42, +0.05) | 0.30 |
| 10 | P5 (0.48, −0.05) | 0.30 |

### 3-1. T1: 정책 launch

정책마다 아래 명령 중 하나를 T1에 띄운다. 정책 하나의 회차를 다 끝낸 뒤 [정책 바꾸기](#3-6-정책-바꾸기)를 하고 다음 정책을 띄운다.

**① SysID3 s43** (`sysid3`, 회차 1~10, 목표 z 0.20으로 시작)
```bash
ros2 launch fr3_husky_nn_policy dual_fr3_boxlift_policy.launch.py \
  model_path:=$PWD/fr3_husky_nn_policy/models/dual_fr3_boxlift_pregrasp_wide_rollalign_curriculum_realdrop_sysid3_s43_model5999.npz \
  box_size_m:="[0.310, 0.410, 0.280]" start_pose:=hover goal_z_m:=0.20 \
  launch_move_group:=true \
  box_pose_topic:=/box_tf box_position_offset_m:="[0.0, 0.0, -0.03]" \
  log_task_name:=dual_fr3_boxlift_torque_eval \
  shadow_mode:=false
```
- 로그 첫 줄 `Loaded ...`의 run 이름이 `curriculum_realdrop_sysid3_5070_s43`, 같은 줄에 `start pregrasp_table (3956 table rows) + hover`.
- **오늘 처음 띄우는 정책이므로 먼저 마지막 줄을 `shadow_mode:=true`로 바꿔 띄우고** 1회차를 한 번 해 본다. 시작이 받아지고(`hover start`) 관절 목표 변화가 step당 0.1 rad 이하이고 판이 박스 쪽으로 내려가는 목표면, T1 Ctrl+C 후 위 명령(`shadow_mode:=false`)으로 다시 띄운다.
- SysID3는 11-26 양팔 sysID로 맞춘 고정 세트(하중에 따라 바뀌는 마찰과 `c(q)`, DR 없음)로 학습했다. sim 99.0–99.7 %.

**② SysID2 s43** (`sysid2`, 회차 8~10, 모두 목표 z 0.30이라 0.30으로 띄운다)
```bash
ros2 launch fr3_husky_nn_policy dual_fr3_boxlift_policy.launch.py \
  model_path:=$PWD/fr3_husky_nn_policy/models/dual_fr3_boxlift_pregrasp_wide_rollalign_curriculum_realdrop_sysid2_s43_model5999.npz \
  box_size_m:="[0.310, 0.410, 0.280]" start_pose:=hover goal_z_m:=0.30 \
  launch_move_group:=true \
  box_pose_topic:=/box_tf box_position_offset_m:="[0.0, 0.0, -0.03]" \
  log_task_name:=dual_fr3_boxlift_torque_eval \
  shadow_mode:=false
```
- run 이름 `curriculum_realdrop_sysid2_5070_s43`.

**③ SysID 1 kHz s43** (`sysid1k`, 회차 10, 목표 z 0.30)
```bash
ros2 launch fr3_husky_nn_policy dual_fr3_boxlift_policy.launch.py \
  model_path:=$PWD/fr3_husky_nn_policy/models/dual_fr3_boxlift_pregrasp_wide_rollalign_curriculum_realdrop_sysid_1khz_s43_model5999.npz \
  box_size_m:="[0.310, 0.410, 0.280]" start_pose:=hover goal_z_m:=0.30 \
  launch_move_group:=true \
  box_pose_topic:=/box_tf box_position_offset_m:="[0.0, 0.0, -0.03]" \
  log_task_name:=dual_fr3_boxlift_torque_eval \
  shadow_mode:=false
```
- run 이름 `realdrop_sysid_1khz_mean_4090_s43`.

**④ SysID 1 kHz 지연 on** (`sysid1kd`, 회차 5~10, 선택. 5회차가 목표 z 0.20이라 0.20으로 띄운다)
```bash
ros2 launch fr3_husky_nn_policy dual_fr3_boxlift_policy.launch.py \
  model_path:=$PWD/fr3_husky_nn_policy/models/dual_fr3_boxlift_pregrasp_wide_rollalign_curriculum_realdrop_sysid_1khz_delay_model5999.npz \
  box_size_m:="[0.310, 0.410, 0.280]" start_pose:=hover goal_z_m:=0.20 \
  launch_move_group:=true \
  box_pose_topic:=/box_tf box_position_offset_m:="[0.0, 0.0, -0.03]" \
  log_task_name:=dual_fr3_boxlift_torque_eval \
  shadow_mode:=false
```
- run 이름 `realdrop_sysid_1khz_delay_4090`.

### 3-2. T2: 충돌 임계값 (T1을 띄울 때마다)

T1이 다 뜬 뒤 보낸다.
```bash
ros2 service call /left_service_server/set_force_torque_collision_behavior franka_msgs/srv/SetForceTorqueCollisionBehavior \
  "{lower_torque_thresholds_nominal: [100.0, 100.0, 100.0, 100.0, 100.0, 80.0, 80.0], upper_torque_thresholds_nominal: [100.0, 100.0, 100.0, 100.0, 100.0, 80.0, 80.0], \
    lower_force_thresholds_nominal: [100.0, 100.0, 100.0, 100.0, 100.0, 100.0], upper_force_thresholds_nominal: [100.0, 100.0, 100.0, 100.0, 100.0, 100.0]}"
ros2 service call /right_service_server/set_force_torque_collision_behavior franka_msgs/srv/SetForceTorqueCollisionBehavior \
  "{lower_torque_thresholds_nominal: [100.0, 100.0, 100.0, 100.0, 100.0, 80.0, 80.0], upper_torque_thresholds_nominal: [100.0, 100.0, 100.0, 100.0, 100.0, 80.0, 80.0], \
    lower_force_thresholds_nominal: [100.0, 100.0, 100.0, 100.0, 100.0, 100.0], upper_force_thresholds_nominal: [100.0, 100.0, 100.0, 100.0, 100.0, 100.0]}"
```
→ 두 응답 모두 `success=True`. 시각을 기록지에 적는다.
- 관절 토크 감지는 사실상 꺼지고 EE 100 N 힘 기준만 남는다. 비상정지를 손에 둔다. 모든 정책에서 같은 값이다.

### 3-3. 비전

비전 PC에서 평소대로 `box_tf_publisher`를 띄운다. T1이 떠 있어야 카메라 TF(`base → top_azure_rgb_link`)를 받는다.

T2 (로봇 PC에서 들어오는지):
```bash
ros2 topic hz /box_tf
```
→ 약 30 Hz. 확인하면 Ctrl+C.

### 3-4. 한 회차

**① 박스를 치우고 팔을 hover 자세로 (T2)**: 박스를 팔이 움직이는 길 밖으로 먼저 치운다. 정책이 끝나면 팔이 들어 올린 자세에 있으므로 매 회차 보낸다.
```bash
ros2 run fr3_husky_task_manager move_to_joint \
  --left-target-positions 0.1170 0.9006 -0.1363 -1.9593 -1.0052 1.5076 0.4869 \
  --right-target-positions -0.1170 0.9006 0.1363 -1.9593 1.0052 1.5076 1.0839
```

**② 박스 놓고 시작 검사 (T2)**: 박스를 회차 위치(위 표)에 놓는다. 긴 변이 좌우, 판 아래로 앞에서 낮게 밀어 넣는다.
```bash
ros2 run fr3_husky_nn_policy boxlift_start_helper --seconds 8
```
- 셋을 확인한다. 아니면 박스를 옮기고 다시 실행한다.
  - `hover ... inside`
  - `start PASS now (hover)`
  - `policy input x, y`가 회차 위치 ±1 cm

**③ bag 켜기 (T4)**: 아래 [회차별 bag 명령](#3-5-회차별-bag-명령-t4)에서 그 회차 블록을 붙여 넣는다.

**④ 정책 시작 (T3)**
```bash
ros2 service call /ppo_boxlift_policy_node/start_policy std_srvs/srv/Trigger {}
```
- 응답에 `hover start, goal [...]`가 나오면 시작한 것이다.
- T1에 `Session result appended`가 나올 때까지(시작 후 6 s) 손대지 않는다.

**⑤ 정책 정지 (T3, 따로 보낸다)**: 정지하면 조임이 풀려 박스가 떨어진다. **박스 아래를 손으로 받친 뒤** 보낸다.
```bash
ros2 service call /ppo_boxlift_policy_node/stop_policy std_srvs/srv/Trigger {}
```

**⑥ 마무리**: T4 Ctrl+C. 기록지에 미끄럼, 기울기, 박스 회전, reflex를 적는다. 다음 회차는 ①부터.

**목표 z를 0.20 → 0.30으로 바꿀 때 (T3)**: SysID3 5회차가 끝난 뒤, SysID 1 kHz 지연 on 5회차가 끝난 뒤. 정책이 멈춰 있을 때만 받는다.
```bash
ros2 param set /ppo_boxlift_policy_node goal_z_m 0.30
```
→ `Set parameter successful`. T1을 다시 띄우면 launch 값으로 돌아간다.

**시작이 거부될 때** (응답 message에 이유가 나온다)

| message | 할 일 |
|---|---|
| `arms are ... rad from the hover pose` | ① hover 이동을 다시 |
| `box x=... outside the trained hover start range` | 박스를 옮긴다 |
| `not resting on the floor` | 비전 z를 본다(오프셋 −3 cm가 들어갔는지) |
| `no box pose on /box_tf in 8 s` (helper) | 3-3 `ros2 topic hz /box_tf`로 비전이 들어오는지 본다 |

- `fault: joint state is stale`이 나오면 로봇이 멈춘 것이다(reflex). 회차는 실패로 두고 Desk에서 에러를 푼다. T1을 다시 띄우고 3-2 임계값을 다시 보낸 뒤, 같은 회차를 한 번 더 할지 기록지에 적는다(집계에서는 둘 다 남긴다).

### 3-5. 회차별 bag 명령 (T4)

모든 블록이 같은 토픽을 기록하고 이름만 다르다.

**① SysID3 s43**

1회차 P1 z 0.20:
```bash
mkdir -p ~/jw_ws/bags && ros2 bag record -o ~/jw_ws/bags/boxeval_sysid3_01_$(date +%m%d_%H%M%S) \
  /box_tf /dual_fr3/joint_states /policy_joint_command /rosout \
  /left_franka_robot_state_broadcaster/robot_state /right_franka_robot_state_broadcaster/robot_state \
  /left_franka_robot_state_broadcaster/external_wrench_in_base_frame /right_franka_robot_state_broadcaster/external_wrench_in_base_frame
```

2회차 P2 z 0.20:
```bash
mkdir -p ~/jw_ws/bags && ros2 bag record -o ~/jw_ws/bags/boxeval_sysid3_02_$(date +%m%d_%H%M%S) \
  /box_tf /dual_fr3/joint_states /policy_joint_command /rosout \
  /left_franka_robot_state_broadcaster/robot_state /right_franka_robot_state_broadcaster/robot_state \
  /left_franka_robot_state_broadcaster/external_wrench_in_base_frame /right_franka_robot_state_broadcaster/external_wrench_in_base_frame
```

3회차 P3 z 0.20:
```bash
mkdir -p ~/jw_ws/bags && ros2 bag record -o ~/jw_ws/bags/boxeval_sysid3_03_$(date +%m%d_%H%M%S) \
  /box_tf /dual_fr3/joint_states /policy_joint_command /rosout \
  /left_franka_robot_state_broadcaster/robot_state /right_franka_robot_state_broadcaster/robot_state \
  /left_franka_robot_state_broadcaster/external_wrench_in_base_frame /right_franka_robot_state_broadcaster/external_wrench_in_base_frame
```

4회차 P4 z 0.20:
```bash
mkdir -p ~/jw_ws/bags && ros2 bag record -o ~/jw_ws/bags/boxeval_sysid3_04_$(date +%m%d_%H%M%S) \
  /box_tf /dual_fr3/joint_states /policy_joint_command /rosout \
  /left_franka_robot_state_broadcaster/robot_state /right_franka_robot_state_broadcaster/robot_state \
  /left_franka_robot_state_broadcaster/external_wrench_in_base_frame /right_franka_robot_state_broadcaster/external_wrench_in_base_frame
```

5회차 P5 z 0.20 (끝나면 T3에서 `goal_z_m 0.30`):
```bash
mkdir -p ~/jw_ws/bags && ros2 bag record -o ~/jw_ws/bags/boxeval_sysid3_05_$(date +%m%d_%H%M%S) \
  /box_tf /dual_fr3/joint_states /policy_joint_command /rosout \
  /left_franka_robot_state_broadcaster/robot_state /right_franka_robot_state_broadcaster/robot_state \
  /left_franka_robot_state_broadcaster/external_wrench_in_base_frame /right_franka_robot_state_broadcaster/external_wrench_in_base_frame
```

6회차 P1 z 0.30:
```bash
mkdir -p ~/jw_ws/bags && ros2 bag record -o ~/jw_ws/bags/boxeval_sysid3_06_$(date +%m%d_%H%M%S) \
  /box_tf /dual_fr3/joint_states /policy_joint_command /rosout \
  /left_franka_robot_state_broadcaster/robot_state /right_franka_robot_state_broadcaster/robot_state \
  /left_franka_robot_state_broadcaster/external_wrench_in_base_frame /right_franka_robot_state_broadcaster/external_wrench_in_base_frame
```

7회차 P2 z 0.30:
```bash
mkdir -p ~/jw_ws/bags && ros2 bag record -o ~/jw_ws/bags/boxeval_sysid3_07_$(date +%m%d_%H%M%S) \
  /box_tf /dual_fr3/joint_states /policy_joint_command /rosout \
  /left_franka_robot_state_broadcaster/robot_state /right_franka_robot_state_broadcaster/robot_state \
  /left_franka_robot_state_broadcaster/external_wrench_in_base_frame /right_franka_robot_state_broadcaster/external_wrench_in_base_frame
```

8회차 P3 z 0.30:
```bash
mkdir -p ~/jw_ws/bags && ros2 bag record -o ~/jw_ws/bags/boxeval_sysid3_08_$(date +%m%d_%H%M%S) \
  /box_tf /dual_fr3/joint_states /policy_joint_command /rosout \
  /left_franka_robot_state_broadcaster/robot_state /right_franka_robot_state_broadcaster/robot_state \
  /left_franka_robot_state_broadcaster/external_wrench_in_base_frame /right_franka_robot_state_broadcaster/external_wrench_in_base_frame
```

9회차 P4 z 0.30:
```bash
mkdir -p ~/jw_ws/bags && ros2 bag record -o ~/jw_ws/bags/boxeval_sysid3_09_$(date +%m%d_%H%M%S) \
  /box_tf /dual_fr3/joint_states /policy_joint_command /rosout \
  /left_franka_robot_state_broadcaster/robot_state /right_franka_robot_state_broadcaster/robot_state \
  /left_franka_robot_state_broadcaster/external_wrench_in_base_frame /right_franka_robot_state_broadcaster/external_wrench_in_base_frame
```

10회차 P5 z 0.30:
```bash
mkdir -p ~/jw_ws/bags && ros2 bag record -o ~/jw_ws/bags/boxeval_sysid3_10_$(date +%m%d_%H%M%S) \
  /box_tf /dual_fr3/joint_states /policy_joint_command /rosout \
  /left_franka_robot_state_broadcaster/robot_state /right_franka_robot_state_broadcaster/robot_state \
  /left_franka_robot_state_broadcaster/external_wrench_in_base_frame /right_franka_robot_state_broadcaster/external_wrench_in_base_frame
```

**② SysID2 s43** (T1을 z 0.30으로 띄웠다)

8회차 P3 z 0.30:
```bash
mkdir -p ~/jw_ws/bags && ros2 bag record -o ~/jw_ws/bags/boxeval_sysid2_08_$(date +%m%d_%H%M%S) \
  /box_tf /dual_fr3/joint_states /policy_joint_command /rosout \
  /left_franka_robot_state_broadcaster/robot_state /right_franka_robot_state_broadcaster/robot_state \
  /left_franka_robot_state_broadcaster/external_wrench_in_base_frame /right_franka_robot_state_broadcaster/external_wrench_in_base_frame
```

9회차 P4 z 0.30:
```bash
mkdir -p ~/jw_ws/bags && ros2 bag record -o ~/jw_ws/bags/boxeval_sysid2_09_$(date +%m%d_%H%M%S) \
  /box_tf /dual_fr3/joint_states /policy_joint_command /rosout \
  /left_franka_robot_state_broadcaster/robot_state /right_franka_robot_state_broadcaster/robot_state \
  /left_franka_robot_state_broadcaster/external_wrench_in_base_frame /right_franka_robot_state_broadcaster/external_wrench_in_base_frame
```

10회차 P5 z 0.30:
```bash
mkdir -p ~/jw_ws/bags && ros2 bag record -o ~/jw_ws/bags/boxeval_sysid2_10_$(date +%m%d_%H%M%S) \
  /box_tf /dual_fr3/joint_states /policy_joint_command /rosout \
  /left_franka_robot_state_broadcaster/robot_state /right_franka_robot_state_broadcaster/robot_state \
  /left_franka_robot_state_broadcaster/external_wrench_in_base_frame /right_franka_robot_state_broadcaster/external_wrench_in_base_frame
```

**③ SysID 1 kHz s43** (T1을 z 0.30으로 띄웠다)

10회차 P5 z 0.30:
```bash
mkdir -p ~/jw_ws/bags && ros2 bag record -o ~/jw_ws/bags/boxeval_sysid1k_10_$(date +%m%d_%H%M%S) \
  /box_tf /dual_fr3/joint_states /policy_joint_command /rosout \
  /left_franka_robot_state_broadcaster/robot_state /right_franka_robot_state_broadcaster/robot_state \
  /left_franka_robot_state_broadcaster/external_wrench_in_base_frame /right_franka_robot_state_broadcaster/external_wrench_in_base_frame
```

**④ SysID 1 kHz 지연 on (선택)** (T1을 z 0.20으로 띄웠다)

5회차 P5 z 0.20 (끝나면 T3에서 `goal_z_m 0.30`):
```bash
mkdir -p ~/jw_ws/bags && ros2 bag record -o ~/jw_ws/bags/boxeval_sysid1kd_05_$(date +%m%d_%H%M%S) \
  /box_tf /dual_fr3/joint_states /policy_joint_command /rosout \
  /left_franka_robot_state_broadcaster/robot_state /right_franka_robot_state_broadcaster/robot_state \
  /left_franka_robot_state_broadcaster/external_wrench_in_base_frame /right_franka_robot_state_broadcaster/external_wrench_in_base_frame
```

6회차 P1 z 0.30:
```bash
mkdir -p ~/jw_ws/bags && ros2 bag record -o ~/jw_ws/bags/boxeval_sysid1kd_06_$(date +%m%d_%H%M%S) \
  /box_tf /dual_fr3/joint_states /policy_joint_command /rosout \
  /left_franka_robot_state_broadcaster/robot_state /right_franka_robot_state_broadcaster/robot_state \
  /left_franka_robot_state_broadcaster/external_wrench_in_base_frame /right_franka_robot_state_broadcaster/external_wrench_in_base_frame
```

7회차 P2 z 0.30:
```bash
mkdir -p ~/jw_ws/bags && ros2 bag record -o ~/jw_ws/bags/boxeval_sysid1kd_07_$(date +%m%d_%H%M%S) \
  /box_tf /dual_fr3/joint_states /policy_joint_command /rosout \
  /left_franka_robot_state_broadcaster/robot_state /right_franka_robot_state_broadcaster/robot_state \
  /left_franka_robot_state_broadcaster/external_wrench_in_base_frame /right_franka_robot_state_broadcaster/external_wrench_in_base_frame
```

8회차 P3 z 0.30:
```bash
mkdir -p ~/jw_ws/bags && ros2 bag record -o ~/jw_ws/bags/boxeval_sysid1kd_08_$(date +%m%d_%H%M%S) \
  /box_tf /dual_fr3/joint_states /policy_joint_command /rosout \
  /left_franka_robot_state_broadcaster/robot_state /right_franka_robot_state_broadcaster/robot_state \
  /left_franka_robot_state_broadcaster/external_wrench_in_base_frame /right_franka_robot_state_broadcaster/external_wrench_in_base_frame
```

9회차 P4 z 0.30:
```bash
mkdir -p ~/jw_ws/bags && ros2 bag record -o ~/jw_ws/bags/boxeval_sysid1kd_09_$(date +%m%d_%H%M%S) \
  /box_tf /dual_fr3/joint_states /policy_joint_command /rosout \
  /left_franka_robot_state_broadcaster/robot_state /right_franka_robot_state_broadcaster/robot_state \
  /left_franka_robot_state_broadcaster/external_wrench_in_base_frame /right_franka_robot_state_broadcaster/external_wrench_in_base_frame
```

10회차 P5 z 0.30:
```bash
mkdir -p ~/jw_ws/bags && ros2 bag record -o ~/jw_ws/bags/boxeval_sysid1kd_10_$(date +%m%d_%H%M%S) \
  /box_tf /dual_fr3/joint_states /policy_joint_command /rosout \
  /left_franka_robot_state_broadcaster/robot_state /right_franka_robot_state_broadcaster/robot_state \
  /left_franka_robot_state_broadcaster/external_wrench_in_base_frame /right_franka_robot_state_broadcaster/external_wrench_in_base_frame
```

- 조이는 힘(τ_ext, EE 외력 추정)은 bag의 `robot_state`, `external_wrench_in_base_frame`에 이미 들어간다. 현장에서 더 할 것은 없다. 5070이 세션 뒤 뽑아 4090 sim 지표(판 힘 100 N)와 위치 정책 고르기에 쓴다.

### 3-6. 정책 바꾸기

1. 박스를 치운다.
2. T3에서 정책이 멈춰 있는지 확인한다(정지를 한 번 더 보내도 된다).
   ```bash
   ros2 service call /ppo_boxlift_policy_node/stop_policy std_srvs/srv/Trigger {}
   ```
3. T1 Ctrl+C → 3-1에서 다음 정책 명령을 T1에 띄운다.
4. 3-2 임계값을 다시 보낸다.
5. 3-3 `ros2 topic hz /box_tf`로 비전이 다시 들어오는지 본다.

### 3-7. 기록 표와 집계

| 정책 | 회차 | 박스 | 목표 z | 시각 | 결과 (들었나, 미끄럼, 기울기, 박스 회전, reflex) |
|---|---|---|---|---|---|
| sysid3 | 1–10 | P1–P5 ×2 | 0.20 / 0.30 | | |
| sysid2 | 8–10 | P3–P5 | 0.30 | | |
| sysid1k | 10 | P5 | 0.30 | | |
| sysid1kd | 5–10 | P5, P1–P5 | 0.20, 0.30 | | |

집계 (로봇 PC, 저장소 루트):
```bash
cd ~/jw_ws/src/fr3_husky
python3 scripts/tools/summarize_boxlift_real.py experi_result/dual_fr3_boxlift_torque_eval/results*.csv \
  --data_root data/dual_fr3_boxlift_torque_eval --trials --md experi_result/dual_fr3_boxlift_torque_eval/summary.md
```
- 판정: 6 s 시점 박스 중심-목표 3D 거리 < 10 cm이고 기울기 < 15°면 성공. 5 cm 기준도 같이 본다. 6 s 전에 끝난 회차(fault, 작업자 정지)는 실패다.

5070으로 옮기기 (로봇 PC, tmux. 2-5와 같은 `D`, `SSH`, `DAY`, `E`):
```bash
D=dyros@147.46.148.135
SSH="ssh -p 50020 -o ControlMaster=auto -o ControlPath=$HOME/.ssh/cm-%r@%h:%p -o ControlPersist=30m"
DAY=261202
E=/home/dyros/etri_ws/src/fr3_husky_etri/data/robot_$DAY
$SSH $D echo ok
$SSH $D mkdir -p /home/dyros/bags/robot_$DAY/boxeval $E/dual_fr3_boxlift_torque_eval
rsync -av --partial --progress -e "$SSH" ~/jw_ws/bags/boxeval_* $D:/home/dyros/bags/robot_$DAY/boxeval/
rsync -av -e "$SSH" ~/jw_ws/src/fr3_husky/data/dual_fr3_boxlift_torque_eval/20${DAY}_* $D:$E/dual_fr3_boxlift_torque_eval/
rsync -av -e "$SSH" ~/jw_ws/src/fr3_husky/experi_result/dual_fr3_boxlift_torque_eval/ $D:$E/dual_fr3_boxlift_torque_eval/experi_result/
```
- 세션 로그 폴더 이름은 `20261202_HHMMSS_..._KST`다.

## 4. (나중) 위치 모드 정책 + 필터

4090이 12-02 논의대로 세 개를 재학습한다. 공통 설정:
- 필터 `post50`
- 측정 식 sim: K_eff, ζ 1 감쇠, 관성 feed-forward, SysID3 passive·c(q)
- K·D DR ±20 %, seed 42, 6000 iter, 처음부터

| | K (j1–4 / j5–7) | 벌점 | 행동 clip 0.1 rad에서 낼 수 있는 토크 j1–4 / j5–7 |
|---|---|---|---|
| ① | 기본: j1–3 3000, j4 2500 / j5 2500, j6–7 2000 | 새 벌점: 판 30 N 초과분, 관절 토크 j1–4 20 Nm·j5–7 6 Nm 초과분 | 액추에이터 한계 87 / 12 Nm까지 |
| ② | 300 / 100 | 기본 벌점(판 100 N 초과분만) | 약 30 / 10 Nm |
| ③ | 300 / 100 | 새 벌점 | 약 30 / 10 Nm |

**실물에 올리지 않는 정책:** 12-01 post50 재학습(K 기본 + 기본 벌점)과 11-18 위치 정책. sim에서 판을 중앙 88 N(최대 289 N)으로 누르고, j6가 12 Nm 한계에 붙어 있다. 11-18 정책도 판 힘이 75 N으로 비슷하다.

**sim 평가 뒤 고른 것만 올린다.** 판 힘을 20–50 ms 평균한 값이 100 N을 넘는 에피소드가 거의 없어야 한다. 모델 파일 이름이 정해지면 이 절을 그 이름으로 채운다. 순서는 이렇다.
1. 2-3 결과를 5070에서 확인한 뒤 ②③을 올린다.
2. K가 낮은 정책부터 한다.
3. 그날 처음 띄우는 정책은 `shadow_mode:=true`로 한 번 해 본 뒤 박스로 10회(3절 회차 조건과 판정 그대로).

정책마다 맞출 것 (3절과 다른 점):
- **제어 모드:** T1 정책 launch에 `command_interface:=position`을 더한다. npz manifest에는 제어 모드 칸이 없어 노드가 막지 않는다.
- **임계값:** 3-2와 같다(T1마다).
- **필터 (T2, 정책 시작 전):**
  ```bash
  ros2 param set /dual_fr3_position_action_controller policy_position_tracker.output_filter post50
  ros2 param get /dual_fr3_position_action_controller policy_position_tracker.output_filter
  ```
  → `String value is: post50`. 다르면 학습 때 없던 지연이 생긴다(sim에서 post 50을 재학습 없이 켜면 93 → 81 %).
- **K를 학습 K로 (T2, T1을 띄울 때마다):**
  - ①:
    ```bash
    python3 ~/jw_ws/src/fr3_husky/scripts/tools/set_joint_stiffness.py --arm both --default
    ```
  - ②③:
    ```bash
    python3 ~/jw_ws/src/fr3_husky/scripts/tools/set_joint_stiffness.py --arm both --k 300 300 300 300 100 100 100
    ```
  - `OK` 줄과 시각을 기록지에 적는다. ②③을 기본 K에서 돌리면 같은 행동에서 토크가 약 10배다. 정책 시작 전에 판을 손으로 살짝 밀어 2-3-1의 느낌과 같은지 확인한다.

## 5. (다음 세션) 토크 PD 게인 probe (약 35분)

토크 모드의 관절 PD는 Kp 80 / Kd 4다(τ = Kp(q_t − q) − Kd q̇, 87 / 12 Nm 제한, 1 Nm/tick). 이 게인에서 관절 응답은 f_n 약 1.1 Hz인 2차 저역통과라 추종이 늦다(0.5 Hz 사인 지연 약 139 ms).

Kp를 올리면 추종이 빨라진다. dual_fr3_lab sim sweep(`docs/dual_fr3_joint_dynamics.md` 4.1절) 예측이 실물에서도 맞는지, 정책을 다시 학습하기 전에 probe로 먼저 본다.
- **정책은 이 절에서 돌리지 않는다.** 모든 토크 정책은 80 / 4로 학습했다.
- 같은 날 80 / 4를 기준으로 먼저 잰다. 판정은 80 / 4 대비 비율로 한다.
- "같은 감쇠"(`s`): Kd ∝ √Kp, 지금과 ζ가 같다(j2 약 0.17). "ζ 0.7"(`z07`): 관절마다 관성에 맞춰 ζ 0.7. 같은 Kp에서 감쇠가 큰 ζ 0.7을 먼저 한다.

| 순서 | label | Kp | Kd (j1 … j7) |
|---|---|---|---|
| 1 | `dTkp80_R` | 80 | `[4.0]` (지금 그대로) |
| 2 | `dTkp150z07_R` | 150 | `[13.2, 21.84, 16.75, 16.91, 5.84, 6.23, 4.27]` |
| 3 | `dTkp150s_R` | 150 | `[5.48]` |
| 4 | `dTkp300z07_R` | 300 | `[19.18, 31.26, 24.22, 24.39, 8.26, 8.81, 6.05]` |
| 5 | `dTkp300s_R` | 300 | `[7.75]` |

### 5-1. T1과 자세 (토크 모드 T1을 끝까지 그대로 쓴다)

T1:
```bash
ros2 launch fr3_husky_controller fr3_action_controller.launch.py robot_side:=dual load_gripper:=false command_interface:=effort
```

T2 (임계값 양팔):
```bash
ros2 service call /left_service_server/set_force_torque_collision_behavior franka_msgs/srv/SetForceTorqueCollisionBehavior \
  "{lower_torque_thresholds_nominal: [100.0, 100.0, 100.0, 100.0, 100.0, 80.0, 80.0], upper_torque_thresholds_nominal: [100.0, 100.0, 100.0, 100.0, 100.0, 80.0, 80.0], \
    lower_force_thresholds_nominal: [100.0, 100.0, 100.0, 100.0, 100.0, 100.0], upper_force_thresholds_nominal: [100.0, 100.0, 100.0, 100.0, 100.0, 100.0]}"
ros2 service call /right_service_server/set_force_torque_collision_behavior franka_msgs/srv/SetForceTorqueCollisionBehavior \
  "{lower_torque_thresholds_nominal: [100.0, 100.0, 100.0, 100.0, 100.0, 80.0, 80.0], upper_torque_thresholds_nominal: [100.0, 100.0, 100.0, 100.0, 100.0, 80.0, 80.0], \
    lower_force_thresholds_nominal: [100.0, 100.0, 100.0, 100.0, 100.0, 100.0], upper_force_thresholds_nominal: [100.0, 100.0, 100.0, 100.0, 100.0, 100.0]}"
```
→ 두 응답 모두 `success=True`.

T2 (R0으로 이동. **이동 뒤 T1을 끄지 않는다**):
```bash
ros2 run fr3_husky_task_manager move_to_joint \
  --left-target-positions -0.5236 -0.7854 0.0 -2.3562 0.0 1.5708 0.7854 \
  --right-target-positions 0.5236 -0.7854 0.0 -2.3562 0.0 1.5708 0.7854
```

T2 (컨트롤러 이름 확인):
```bash
ros2 node list | grep action_controller
```
→ `/dual_fr3_action_controller`

### 5-2. 세트마다 (5번, 세트마다 약 4분)

공통:
- 게인 값은 **소수점을 꼭 쓴다.** `[150]`처럼 정수로 주면 `Set parameter failed`.
- T1의 goal 시작 로그에서 게인을 확인한다. 80 / 4면 `torque PD kp=[80, …] kd=[4, …] (default, = policy training)`, 그 밖이면 WARN `... differs from the policy training gains 80 / 4: gain probe only`. 넣은 값과 다르면 T2에서 정지하고 그 세트를 처음부터.
- home에서 오래 멈춰 있으면(`home` timeout) T2에서 `ros2 param set /fr3_command_response_probe home_position_tolerance_rad 0.025`를 넣고 다시 시작한다.
- 계단 뒤 두 번 넘게 흔들리거나 윙 소리가 나면 그 세트를 멈춘다. 더 높은 Kp로는 가지 않는다. "같은 감쇠" 세트는 sim에서도 0.1 rad 계단에 overshoot 24–27 %가 난다(예상한 것).
- T4에 `all trials done; q0 is stable`이 나오면 T4 Ctrl+C, T3 Ctrl+C.

#### 5-2-1. Kp 80 / Kd 4 (기준)

T2:
```bash
ros2 param set /dual_fr3_action_controller policy_torque_pd.kp "[80.0]"
ros2 param set /dual_fr3_action_controller policy_torque_pd.kd "[4.0]"
ros2 param get /dual_fr3_action_controller policy_torque_pd.kp
ros2 param get /dual_fr3_action_controller policy_torque_pd.kd
```

T3:
```bash
mkdir -p ~/jw_ws/bags/torqueKp_dual && ros2 bag record -o ~/jw_ws/bags/torqueKp_dual/dTkp80_R_$(date +%m%d_%H%M%S) \
  /dual_fr3/joint_states /left_franka_robot_state_broadcaster/robot_state /right_franka_robot_state_broadcaster/robot_state \
  /policy_joint_command /rosout
```

T4:
```bash
ros2 launch fr3_husky_nn_policy fr3_command_response_probe.launch.py robot:=dual launch_controller:=false command_interface:=effort \
  dry_run:=false label:=dTkp80_R excite_arm:=right tests:="[step, sine]" joints:="[1, 2, 3, 4]" \
  "notes:=dual on Husky, plate EE 0.1324 kg, pose R0, torque PD kp 80 kd 4 (default)"
```

T2:
```bash
ros2 service call /fr3_command_response_probe/start_probe std_srvs/srv/Trigger {}
```

#### 5-2-2. Kp 150, ζ 0.7

T2:
```bash
ros2 param set /dual_fr3_action_controller policy_torque_pd.kp "[150.0]"
ros2 param set /dual_fr3_action_controller policy_torque_pd.kd "[13.2, 21.84, 16.75, 16.91, 5.84, 6.23, 4.27]"
ros2 param get /dual_fr3_action_controller policy_torque_pd.kp
ros2 param get /dual_fr3_action_controller policy_torque_pd.kd
```

T3:
```bash
mkdir -p ~/jw_ws/bags/torqueKp_dual && ros2 bag record -o ~/jw_ws/bags/torqueKp_dual/dTkp150z07_R_$(date +%m%d_%H%M%S) \
  /dual_fr3/joint_states /left_franka_robot_state_broadcaster/robot_state /right_franka_robot_state_broadcaster/robot_state \
  /policy_joint_command /rosout
```

T4:
```bash
ros2 launch fr3_husky_nn_policy fr3_command_response_probe.launch.py robot:=dual launch_controller:=false command_interface:=effort \
  dry_run:=false label:=dTkp150z07_R excite_arm:=right tests:="[step, sine]" joints:="[1, 2, 3, 4]" \
  "notes:=dual on Husky, plate EE 0.1324 kg, pose R0, torque PD kp 150 kd z07"
```

T2:
```bash
ros2 service call /fr3_command_response_probe/start_probe std_srvs/srv/Trigger {}
```

#### 5-2-3. Kp 150, 같은 감쇠

T2:
```bash
ros2 param set /dual_fr3_action_controller policy_torque_pd.kp "[150.0]"
ros2 param set /dual_fr3_action_controller policy_torque_pd.kd "[5.48]"
ros2 param get /dual_fr3_action_controller policy_torque_pd.kp
ros2 param get /dual_fr3_action_controller policy_torque_pd.kd
```

T3:
```bash
mkdir -p ~/jw_ws/bags/torqueKp_dual && ros2 bag record -o ~/jw_ws/bags/torqueKp_dual/dTkp150s_R_$(date +%m%d_%H%M%S) \
  /dual_fr3/joint_states /left_franka_robot_state_broadcaster/robot_state /right_franka_robot_state_broadcaster/robot_state \
  /policy_joint_command /rosout
```

T4:
```bash
ros2 launch fr3_husky_nn_policy fr3_command_response_probe.launch.py robot:=dual launch_controller:=false command_interface:=effort \
  dry_run:=false label:=dTkp150s_R excite_arm:=right tests:="[step, sine]" joints:="[1, 2, 3, 4]" \
  "notes:=dual on Husky, plate EE 0.1324 kg, pose R0, torque PD kp 150 kd same damping 5.48"
```

T2:
```bash
ros2 service call /fr3_command_response_probe/start_probe std_srvs/srv/Trigger {}
```

#### 5-2-4. Kp 300, ζ 0.7

T2:
```bash
ros2 param set /dual_fr3_action_controller policy_torque_pd.kp "[300.0]"
ros2 param set /dual_fr3_action_controller policy_torque_pd.kd "[19.18, 31.26, 24.22, 24.39, 8.26, 8.81, 6.05]"
ros2 param get /dual_fr3_action_controller policy_torque_pd.kp
ros2 param get /dual_fr3_action_controller policy_torque_pd.kd
```

T3:
```bash
mkdir -p ~/jw_ws/bags/torqueKp_dual && ros2 bag record -o ~/jw_ws/bags/torqueKp_dual/dTkp300z07_R_$(date +%m%d_%H%M%S) \
  /dual_fr3/joint_states /left_franka_robot_state_broadcaster/robot_state /right_franka_robot_state_broadcaster/robot_state \
  /policy_joint_command /rosout
```

T4:
```bash
ros2 launch fr3_husky_nn_policy fr3_command_response_probe.launch.py robot:=dual launch_controller:=false command_interface:=effort \
  dry_run:=false label:=dTkp300z07_R excite_arm:=right tests:="[step, sine]" joints:="[1, 2, 3, 4]" \
  "notes:=dual on Husky, plate EE 0.1324 kg, pose R0, torque PD kp 300 kd z07"
```

T2:
```bash
ros2 service call /fr3_command_response_probe/start_probe std_srvs/srv/Trigger {}
```

#### 5-2-5. Kp 300, 같은 감쇠

T2:
```bash
ros2 param set /dual_fr3_action_controller policy_torque_pd.kp "[300.0]"
ros2 param set /dual_fr3_action_controller policy_torque_pd.kd "[7.75]"
ros2 param get /dual_fr3_action_controller policy_torque_pd.kp
ros2 param get /dual_fr3_action_controller policy_torque_pd.kd
```

T3:
```bash
mkdir -p ~/jw_ws/bags/torqueKp_dual && ros2 bag record -o ~/jw_ws/bags/torqueKp_dual/dTkp300s_R_$(date +%m%d_%H%M%S) \
  /dual_fr3/joint_states /left_franka_robot_state_broadcaster/robot_state /right_franka_robot_state_broadcaster/robot_state \
  /policy_joint_command /rosout
```

T4:
```bash
ros2 launch fr3_husky_nn_policy fr3_command_response_probe.launch.py robot:=dual launch_controller:=false command_interface:=effort \
  dry_run:=false label:=dTkp300s_R excite_arm:=right tests:="[step, sine]" joints:="[1, 2, 3, 4]" \
  "notes:=dual on Husky, plate EE 0.1324 kg, pose R0, torque PD kp 300 kd same damping 7.75"
```

T2:
```bash
ros2 service call /fr3_command_response_probe/start_probe std_srvs/srv/Trigger {}
```

- 계단 ±0.02 / 0.05 / 0.10 rad, 사인 0.5 / 1 / 2 / 3 Hz(진폭 0.05 rad)는 probe 기본값이다(11-17 probe와 같다). j1–4만 한다. 손목은 Kp 150부터 12 Nm 한계에 붙는다.

### 5-3. 되돌리기 (꼭, 정책 전에)

T2:
```bash
ros2 param set /dual_fr3_action_controller policy_torque_pd.kp "[80.0]"
ros2 param set /dual_fr3_action_controller policy_torque_pd.kd "[4.0]"
ros2 param get /dual_fr3_action_controller policy_torque_pd.kp
ros2 param get /dual_fr3_action_controller policy_torque_pd.kd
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
- 판단에 쓸 것: 같은 감쇠 세트의 흔들림·소리가 견딜 만한지, ζ 0.7의 큰 Kd가 소리를 내는지.

### 5-5. 5070으로 옮기기

로봇 PC (tmux):
```bash
D=dyros@147.46.148.135
SSH="ssh -p 50020 -o ControlMaster=auto -o ControlPath=$HOME/.ssh/cm-%r@%h:%p -o ControlPersist=30m"
DAY=$(date +%y%m%d)
E=/home/dyros/etri_ws/src/fr3_husky_etri/data/robot_$DAY
$SSH $D echo ok
$SSH $D mkdir -p /home/dyros/bags/robot_$DAY $E/torqueKp_dual_probe_runs
rsync -av --partial --progress -e "$SSH" ~/jw_ws/bags/torqueKp_dual/ $D:/home/dyros/bags/robot_$DAY/torqueKp_dual/
rsync -av -e "$SSH" ~/jw_ws/src/fr3_husky/data/command_response/real/${DAY}_*_dual_dTkp* $D:$E/torqueKp_dual_probe_runs/
```
- 세션 당일에 옮기는 것으로 `DAY`를 오늘 날짜로 잡았다. 다른 날 옮기면 `DAY=YYMMDD` 숫자로 바꾼다.
- 분석 스크립트는 아직 없다. 데이터가 오면 5070이 `analyze_gain_sweep.py`의 계단·사인 지표(t90, overshoot, final, 사인 지연·진폭비, 추종 RMS)를 probe run 폴더에 적용한다.

---

# 상세

## 문제 생길 때

| 증상 | 조치 |
|---|---|
| `bash: F: No such file or directory`처럼 명령이 바로 끝남 | `<F>` 같은 빈칸이 남은 옛 명령이다. 이 문서의 블록을 그대로 쓴다 |
| `/left_service_server`, `/right_service_server`가 없음 | source 순서가 틀렸거나 jh_ws `franka_hardware`가 떴다. 새 터미널에서 jh_ws → jw_ws 순으로 source하고 `ros2 pkg prefix franka_hardware`가 jw_ws인지 본다 |
| 스크립트 `ERROR: ... not available ...; controller left active, K unchanged` | 위와 같다. 컨트롤러는 건드리지 않았다 |
| 스크립트 `FAILED`, 한 팔 `success=False` | 그 팔에서 libfranka가 거부했다. 컨트롤러는 다시 켜졌다. 같은 명령을 한 번 더, 또 실패하면 멈추고 T1 로그에서 `Command exception thrown during parameter setting`을 찾는다 |
| `output_filter must be off, post<W> or comb<T1>_<T2>...`로 goal이 거부됨 | 값이 틀렸거나 `off`가 bool로 들어간 것이다. `"'off'"`(따옴표 두 겹)로 다시 넣는다 |
| T1 시작 로그의 `output_filter`·`mean delay`가 넣은 값과 다름 | T2에서 정지(`stop_probe`), 필터를 다시 넣고 `param get`으로 확인한 뒤 그 시험을 처음부터 |
| 필터를 켠 뒤 시작이나 끝에서 튐 | T1 로그와 bag을 남기고 `off`로 되돌린다 |
| 멈출 때 `position brake timeout` | 필터가 있으면 멈춤 판정이 필터 지연(≤ 50 ms)만큼 늦다. 5070 오프라인에서는 약 0.26 s에 멈췄다(제한 1 s). 계속 나면 T1 로그를 남긴다 |
| `joint position control restarted after recovery (#N) ...` → `[halt] <팔>: robot stands still at q_d ...` → `restart hold done after 200 cycles ... (command - q_d: 0.000000 ...)` | 정상 복구다(12-01 수정). 시각과 팔을 기록 표에 적는다. 시험 중이었다면 그 시험만 다시 |
| `restart hold timed out after 2000 cycles; command - q_d still ...` | 컨트롤러가 q_d로 다시 잡지 못했다. 그 뒤 reflex가 반복되면 바로 T1 Ctrl+C |
| `acceleration_discontinuity`가 10~40 ms 간격으로 끝없이 | 바로 T1 Ctrl+C. 수정 빌드가 안 들은 경우다. T1 로그(`~/.ros/log/ros2_control_node_*.log`)를 남기고 위치 모드는 그만 |
| 양팔 로봇 시간이 0.9~2 s씩 함께 멈추고 통신 위반, 오른팔 172.16.6.6 먼저 | 로봇 PC ↔ 오른팔 통신이 끊기는 것(오른팔 NIC `enp1s0f3`에 CRC 오류가 쌓여 있었다). 소프트웨어로 못 막는다. 오른팔 랜선·Desk 상태를 보고, 자주 나면 그 팔 컨트롤러를 재부팅한 뒤 2-1부터 |
| 한 팔만 reflex로 멈춤 | 듀얼은 한 팔이 멈추면 goal 전체가 끝난다. 시각과 팔을 적고 T1을 다시 띄워 2-1 ②~④(또는 2-3-1) → 해당 시험부터 |
| 밀기 중 `max_policy_target_delta_rad`로 멈춤 | 너무 세게 밀었다(0.20 rad). K가 낮을수록 살살 |
| `torque PD parameter error` 또는 `policy_torque_pd ...`로 goal이 거부됨 (5절) | 값을 정수로 줬거나, 개수가 1·7이 아니거나, 범위(Kp (0, 600], Kd [0, 60]) 밖이다. 소수점을 붙여 다시 넣는다 |
| 정책 시작 로그에 WARN `gain probe only` | 5절 게인이 남아 있는 것이다. 정책을 멈추고 5-3으로 되돌린다 |

reflex 종류 보기:
```bash
find ~/.ros/log -maxdepth 1 -name "ros2_control_node_*.log" -newermt "2026-12-02 00:00" -exec grep -Hn "reflex" {} +
```

## 변경 (2026-12-02)

- `fr3_husky_controller`
  - `joint_command_tracker.hpp`: 출력 필터를 넣었다(`output_ma_ticks`, `output_comb_ticks`, `parseTrackerOutputFilter`).
    - `position()`과 `velocity()`는 필터를 거친 명령을 준다. 로봇에 쓰는 값이자 q_d로 돌아오는 값이다. `followerPosition()`은 필터 전 내부 상태다.
    - `reset()`과 `rebase()`는 필터를 등속 이력으로 채운다. 명령 위치·속도가 q_d·dq_d에서 끊기지 않고 이어진다.
    - `isAtRest()`는 필터 출력이 내부 상태를 따라잡은 것까지 본다.
  - `policy_control_action_server`: string 파라미터 `policy_position_tracker.output_filter`를 추가했다. 기본은 `off`이고, 필터 길이는 200 tick 이하만 받는다. 시작 로그에 필터와 평균 지연을 찍는다.
  - `config/fr3_ros_controllers.yaml`: 위치 모드 세 곳에 `output_filter: "off"`를 넣었다.
- 확인(5070, 로봇 없이): 헤더를 따로 컴파일해 dual_fr3_lab torch 추종기와 1 kHz tick마다 비교했다. `off`, `post25`, `post50`, `comb25_13` 모두 1e-15 안에서 같다. 명령 가속도는 최대 8.00 rad/s²다.
- `fr3_husky_nn_policy/models`: SysID3 s43 model_5999를 추가했다.
- 토크 PD 게인 파라미터(5절): `policy_torque_pd.kp` / `kd`(1개 또는 7개, 양팔 같게, Kp (0, 600], Kd [0, 60]). 시작 로그에 게인을 찍고 80 / 4가 아니면 WARN `gain probe only`. yaml 토크 모드 세 곳에 기본값 80 / 4.
- 문서(12-02 로봇 PC): 모든 단계를 터미널별 복사·붙여넣기 명령으로 다시 썼다. `<F>`·`<L>` 빈칸을 없앴고, 다른 문서(듀얼 K, 토크 비교)를 보던 단계(R0 이동, 위치 모드 T1, 임계값, K 넣기, 정책 launch, 한 회차, bag, 옮기기)를 이 문서에 넣었다. 임계값은 팔별 서비스(`/left_service_server`, `/right_service_server`)로 보낸다.
