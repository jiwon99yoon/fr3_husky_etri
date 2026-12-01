# FR3 위치 모드 K 실험, 양팔 (Husky 장착): 듀얼 위치 모드 확인 → K 넣기 → 밀기 → K 낮추기 → 추종기 B

updated : 261201 (추종기 B 시험 추가; 12-01 통신 위반 → reflex 반복 수정 빌드, 문제 생길 때 표)

**결과(12-01):** [fr3_position_stiffness_K_dual_results.md](fr3_position_stiffness_K_dual_results.md)

## 한눈에 보기

[fr3_position_stiffness_K_experi_step.md](fr3_position_stiffness_K_experi_step.md)(오른팔 한 팔, 11-30 완료)를 양팔로 한다.

| 단계 | 하는 것 | 보는 것 |
|---|---|---|
| D | 듀얼 위치 모드 첫 실물 확인: dry run → 유지 → 작은 계단(양팔 각각) | `q_d lag check`가 c_{k-2}, `q_d sync: 0 re-syncs`, reflex 없음 |
| K-0 | 기본 K(3000/2500/2000)를 양팔에 넣고 유지, 밀기 | 팔별 응답 `success`, 양팔 기울기 = K |
| K-3 | K 1000 → 300 → 80, 각 K에서 유지, 밀기, 계단·사인(팔마다) | 오른팔 한 팔 결과와 같은지, 왼팔은 오른팔과 같은지 |
| B (추종기) | K 1000·80에서 사인 바로 뒤: 추종기 보간을 끄고 목표를 200 Hz로 보내는 1 Hz 사인(j2·j4, 팔마다) | 같은 K의 사인(A, 지금 추종기)보다 j2·j4 토크 떨림과 모터 소리가 줄어드는지 |
| 끝 | 보간 켜짐 확인, K 기본값으로 되돌리기 | |

**전 단계 결과 (오른팔 한 팔, 11-30):** 밀기 기울기가 넣은 K와 맞았다(1000·300은 ±5 %, 3000 단계는 7~9 % 작음, 80은 흩어짐 큼). K 80 계단 정상상태 오차 3~10 mrad. 고친 빌드에서 컨트롤러를 끄고 켜도 reflex 0회.

**이번에 새로 쓰는 것**

| 항목 | 내용 |
|---|---|
| 팔별 K 서비스 | jw_ws `franka_hardware` 복사본(11-30 수정): 듀얼에서 `/left_service_server/...`, `/right_service_server/...`를 따로 띄운다. 예전 `/service_server`는 두 팔이 같은 이름이라 응답 하나로 양팔을 확인할 수 없었다(예전 이름도 그대로 남아 있다) |
| K 설정 스크립트 | `scripts/tools/set_joint_stiffness.py`: 컨트롤러 끄기 → 팔별 K 넣기(응답 확인) → 켜기 → `active` 확인을 한 번에. 실패하면 `FAILED`와 종료 코드 1 |
| 듀얼 위치 모드 | 실물은 처음이다. 듀얼 하드웨어는 q_d에 2 tick 전 명령이 보이므로 yaml 듀얼 블록 `command_lag_ticks: 2`와 limitRate가 필요하다(11-17 밤 구현, MuJoCo만 확인) |

**환경**

| 항목 | 값 |
|---|---|
| 팔 | 양팔, `robot_side:=dual command_interface:=position` |
| EE | 판(Desk EE 0.1324 kg, 양팔) |
| 자세 | 11-26 R0 (왼팔 `-0.5236 -0.7854 0 -2.3562 0 1.5708 0.7854`, 오른팔 `0.5236 ...`) |
| 시간 | D 약 15분, K-0 약 15분, K-3 K 하나에 약 25분(K 1000·80은 추종기 B 약 7분 더) → 약 2시간 15분 |

**추종기 B 시험 (12-01 추가)**

- **왜:** 위치 모드에서 j2·j4가 "확 확" 움직이고 모터 소리가 난다(K를 낮춰도). lab 분석(dual_fr3_lab `docs/dual_fr3_joint_dynamics.md` 5.5절) 결과:
  - 중력 보상은 된다.
  - 추종기가 50 ms 목표 사이를 직선으로 이어서 속도가 50 ms마다 꺾인다.
  - Franka 내부 관성 feed-forward가 그 가속도 펄스(20 Hz와 그 배수)를 K와 무관하게 토크로 옮긴다는 것이 가설이다.
- **A와 B:**
  - A = 4-1-6·4-1-7, 4-3-6·4-3-7의 사인이다. 지금 추종기로, T1 로그 `reference=linear 50 ms`, 목표 20 Hz.
  - B = 추종기 보간을 끄고(`interpolate false`, T1 로그 `reference=hold`) 목표를 200 Hz로 보낸다. 사인을 5 ms마다 받아 그대로 따라가므로 50 ms 꺾임이 없다.
- **예상** (11-30 오른팔 데이터로 모사, 1 Hz 사인, K 80, j1–j4 평균, 12–100 Hz 토크 떨림): A 1.78 Nm → B 0.2 Nm 정도.
  - B는 지연이 76–101 ms로 커서 정책용 설정이 아니다. 원인 확인용이다.
- **보간을 켠 채 200 Hz(보간 5 ms)로 보내지 않는 이유:** 목표 도착 시각이 ±1 ms 흔들린다(11-30 실측 간격 49–51 ms). 5 ms 구간에서는 그 1 ms가 기준 속도를 ±20 % 출렁이게 해서 꺾임이 다시 생기고, A와 구분이 안 된다(모사 1.65 Nm).
- **판정:**
  - B의 j2·j4 토크 떨림이 A의 1/3 아래이고 소리가 줄면, 꺾임이 원인이다. 그다음은 추종기 출력 필터(C++)를 검토한다.
  - 비슷하면 꺾임은 원인이 아니다.
- **주의:** 보간 끔은 지금 코드로 실물에서 처음이다. 첫 회는 비상정지를 손에 둔다. **끝나면 반드시 `interpolate true`로 되돌린다.** 안 되돌리면 다음 K 단계 시험이 전부 보간 끔으로 돈다.

---

# 빠른 실행

| 터미널 | 하는 일 |
|---|---|
| T1 | 컨트롤러 (토크 모드로 자세 이동 → 위치 모드) |
| T2 | 짧은 명령: 임계값, 자세 이동, K 넣기, 시작·정지 |
| T3 | bag (시험마다) |
| T4 | probe (시험마다) |

**모든 터미널 공통 (처음에 한 번씩)**

```bash
source ~/jh_ws/ros2_ws/install/setup.bash
source ~/jw_ws/install/setup.bash
cd ~/jw_ws/src/fr3_husky
```

**시험 하나의 흐름:** T3 bag → T4 probe(설정 로그 확인) → T2 허용치 → 시작 → T4에 `all trials done; q0 is stable` → T4 Ctrl+C → T3 Ctrl+C → 기록 표.

중간에 멈출 때 (T2):
```bash
ros2 service call /fr3_command_response_probe/stop_probe std_srvs/srv/Trigger {}
```

## 0. 준비 (한 번, 로봇 실험이 없을 때)

### 0-1. 빌드

`franka_hardware`(팔별 서비스, 12-01 재시작 대기)와 `fr3_husky_controller`(11-30 hold 수정, 12-01 재시작 뒤 q_d 유지)가 새 빌드여야 한다. **bag을 기록하는 동안에는 빌드하지 않는다.**

```bash
cd ~/jw_ws && colcon build --symlink-install --packages-select franka_hardware --allow-overriding franka_hardware
cd ~/jw_ws && colcon build --symlink-install --packages-select fr3_husky_controller
source ~/jw_ws/install/setup.bash
```
- `fr3_husky_controller`는 기존 CMake 캐시(pinocchio 옵션)로 빌드한다. 캐시를 지웠다면 probe 문서 0절의 옵션을 다시 준다.

### 0-2. 세션 준비

- [ ] `df -h ~` 30 GB 이상(듀얼 위치 모드 bag은 10분에 약 8 GB로 잡는다)
- [ ] Desk EE 양팔 0.1324 kg
- [ ] 박스 치우기, 판 주변 10 cm
- [ ] 비상정지. 밀기에서는 미는 사람과 비상정지 쥔 사람을 나눈다

## 1. 자세와 T1

### 1-1. 듀얼 토크 모드로 양팔 R0

T1:
```bash
ros2 launch fr3_husky_controller fr3_action_controller.launch.py robot_side:=dual load_gripper:=false command_interface:=effort
```

T2 (팔별 서비스가 떴는지, 임계값 양팔):
```bash
ros2 service list | grep -E "(left|right)_service_server/set_(joint_stiffness|force_torque)"
```
→ 네 줄(`/left_service_server/set_joint_stiffness`, `.../set_force_torque_collision_behavior`, 오른팔 두 줄). 없으면 0-1 빌드가 안 된 것이다.

```bash
ros2 service call /left_service_server/set_force_torque_collision_behavior franka_msgs/srv/SetForceTorqueCollisionBehavior \
  "{lower_torque_thresholds_nominal: [100.0, 100.0, 100.0, 100.0, 100.0, 80.0, 80.0], upper_torque_thresholds_nominal: [100.0, 100.0, 100.0, 100.0, 100.0, 80.0, 80.0], \
    lower_force_thresholds_nominal: [100.0, 100.0, 100.0, 100.0, 100.0, 100.0], upper_force_thresholds_nominal: [100.0, 100.0, 100.0, 100.0, 100.0, 100.0]}"
ros2 service call /right_service_server/set_force_torque_collision_behavior franka_msgs/srv/SetForceTorqueCollisionBehavior \
  "{lower_torque_thresholds_nominal: [100.0, 100.0, 100.0, 100.0, 100.0, 80.0, 80.0], upper_torque_thresholds_nominal: [100.0, 100.0, 100.0, 100.0, 100.0, 80.0, 80.0], \
    lower_force_thresholds_nominal: [100.0, 100.0, 100.0, 100.0, 100.0, 100.0], upper_force_thresholds_nominal: [100.0, 100.0, 100.0, 100.0, 100.0, 100.0]}"
```
→ 두 응답 모두 `success=True`.

```bash
ros2 run fr3_husky_task_manager move_to_joint \
  --left-target-positions -0.5236 -0.7854 0.0 -2.3562 0.0 1.5708 0.7854 \
  --right-target-positions 0.5236 -0.7854 0.0 -2.3562 0.0 1.5708 0.7854
```
- 양팔이 멈추면 **T1 Ctrl+C**.

### 1-2. 듀얼 위치 모드

T1:
```bash
ros2 launch fr3_husky_controller fr3_action_controller.launch.py robot_side:=dual load_gripper:=false command_interface:=position
```
- 로그 확인:
  - `Configured and activated dual_fr3_position_action_controller`
  - `joint position command limitRate: on` (양팔)
  - `robot[0] parameter services also on /left_service_server`, `robot[1] ... /right_service_server`

### 1-3. 임계값 (T2, 양팔)

```bash
ros2 service call /left_service_server/set_force_torque_collision_behavior franka_msgs/srv/SetForceTorqueCollisionBehavior \
  "{lower_torque_thresholds_nominal: [100.0, 100.0, 100.0, 100.0, 100.0, 80.0, 80.0], upper_torque_thresholds_nominal: [100.0, 100.0, 100.0, 100.0, 100.0, 80.0, 80.0], \
    lower_force_thresholds_nominal: [100.0, 100.0, 100.0, 100.0, 100.0, 100.0], upper_force_thresholds_nominal: [100.0, 100.0, 100.0, 100.0, 100.0, 100.0]}"
ros2 service call /right_service_server/set_force_torque_collision_behavior franka_msgs/srv/SetForceTorqueCollisionBehavior \
  "{lower_torque_thresholds_nominal: [100.0, 100.0, 100.0, 100.0, 100.0, 80.0, 80.0], upper_torque_thresholds_nominal: [100.0, 100.0, 100.0, 100.0, 100.0, 80.0, 80.0], \
    lower_force_thresholds_nominal: [100.0, 100.0, 100.0, 100.0, 100.0, 100.0], upper_force_thresholds_nominal: [100.0, 100.0, 100.0, 100.0, 100.0, 100.0]}"
```

## 2. D: 듀얼 위치 모드 첫 확인 (K 기본값 그대로)

**여기서 하나라도 이상하면 K 단계로 넘어가지 않는다.**

### 2-1. dry run (bag 없이, 로봇 안 움직임)

T4:
```bash
ros2 launch fr3_husky_nn_policy fr3_command_response_probe.launch.py robot:=dual launch_controller:=false command_interface:=position \
  dry_run:=true excite_arm:=right label:=dpos_dry "notes:=dry run"
```
T2:
```bash
ros2 service call /fr3_command_response_probe/start_probe std_srvs/srv/Trigger {}
```
- `q0 latched`가 R0 양팔 값과 몇 mrad 안이고 `[1/21]`이 나오면 T2 정지, T4 Ctrl+C.

### 2-2. 유지 10 s (양팔)

T3:
```bash
mkdir -p ~/jw_ws/bags/posK_dual && ros2 bag record -o ~/jw_ws/bags/posK_dual/dpos_hold_$(date +%m%d_%H%M%S) \
  /dual_fr3/joint_states /left_franka_robot_state_broadcaster/robot_state /right_franka_robot_state_broadcaster/robot_state \
  /policy_joint_command /rosout /dual_fr3_position_action_controller/policy_position_debug
```

T4:
```bash
ros2 launch fr3_husky_nn_policy fr3_command_response_probe.launch.py robot:=dual launch_controller:=false command_interface:=position \
  dry_run:=false label:=dpos_hold excite_arm:=right tests:="[hold]" hold_duration_s:=10.0 \
  "notes:=dual on Husky, plate EE 0.1324 kg, default K, pose R0, first dual position run"
```

T2:
```bash
ros2 param set /fr3_command_response_probe home_position_tolerance_rad 0.025
ros2 service call /fr3_command_response_probe/start_probe std_srvs/srv/Trigger {}
```

- 시작과 끝에 튐이나 reflex가 없는지.
- T1 goal 끝 로그: `q_d sync: 0 re-syncs`. 팔이 안 움직이므로 `q_d lag check` 숫자는 0이어도 정상이다.

### 2-3. 작은 계단 j4 0.005 rad, 오른팔

T3:
```bash
mkdir -p ~/jw_ws/bags/posK_dual && ros2 bag record -o ~/jw_ws/bags/posK_dual/dpos_step_small_R_$(date +%m%d_%H%M%S) \
  /dual_fr3/joint_states /left_franka_robot_state_broadcaster/robot_state /right_franka_robot_state_broadcaster/robot_state \
  /policy_joint_command /rosout /dual_fr3_position_action_controller/policy_position_debug
```

T4:
```bash
ros2 launch fr3_husky_nn_policy fr3_command_response_probe.launch.py robot:=dual launch_controller:=false command_interface:=position \
  dry_run:=false label:=dpos_step_small_R excite_arm:=right tests:="[step]" step_amplitudes_rad:="[0.005]" joints:="[4]" \
  "notes:=dual on Husky, plate EE 0.1324 kg, default K, pose R0"
```

T2:
```bash
ros2 param set /fr3_command_response_probe home_position_tolerance_rad 0.025
ros2 service call /fr3_command_response_probe/start_probe std_srvs/srv/Trigger {}
```

- **T1 `q_d lag check (command_lag_ticks=2)`에서 c_{k-2}(B)가 거의 전부여야 한다.** 한 팔(c_{k-1})과 다르다. A가 크거나 `q_d sync` re-sync가 시험 시간(ms)만큼 크면 멈춘다(probe 문서 "문제 생길 때"의 `command_lag_ticks` 줄).

### 2-4. 작은 계단 j4 0.005 rad, 왼팔

T3:
```bash
mkdir -p ~/jw_ws/bags/posK_dual && ros2 bag record -o ~/jw_ws/bags/posK_dual/dpos_step_small_L_$(date +%m%d_%H%M%S) \
  /dual_fr3/joint_states /left_franka_robot_state_broadcaster/robot_state /right_franka_robot_state_broadcaster/robot_state \
  /policy_joint_command /rosout /dual_fr3_position_action_controller/policy_position_debug
```

T4:
```bash
ros2 launch fr3_husky_nn_policy fr3_command_response_probe.launch.py robot:=dual launch_controller:=false command_interface:=position \
  dry_run:=false label:=dpos_step_small_L excite_arm:=left tests:="[step]" step_amplitudes_rad:="[0.005]" joints:="[4]" \
  "notes:=dual on Husky, plate EE 0.1324 kg, default K, pose R0"
```

T2:
```bash
ros2 param set /fr3_command_response_probe home_position_tolerance_rad 0.025
ros2 service call /fr3_command_response_probe/start_probe std_srvs/srv/Trigger {}
```

- 2-3과 같은 확인. 여기까지 되면 듀얼 위치 모드를 실물에서 쓸 수 있다.

## 3. K-0: 기본 K를 양팔에 직접 넣기

### 3-1. K 넣기

T2:
```bash
python3 ~/jw_ws/src/fr3_husky/scripts/tools/set_joint_stiffness.py --arm both --default
```
→ 마지막 줄 **`OK: K [...] on left, right`** (3000/2500/2000). `FAILED`면 멈추고 [문제 생길 때](#문제-생길-때).

- 스크립트가 하는 일: 컨트롤러 끄기 → `/left_service_server`, `/right_service_server`에 K → 켜기 → `active` 확인. 꺼져 있던 시간도 출력한다.
- T1에 `acceleration_discontinuity`가 없어야 한다.
- **T1을 다시 띄웠으면 3-1부터 다시 한다**(K가 남아 있는지 확실하지 않다). 1-3 임계값도 다시.

### 3-2. 유지 10 s

T3:
```bash
mkdir -p ~/jw_ws/bags/posK_dual && ros2 bag record -o ~/jw_ws/bags/posK_dual/dK3000_hold_$(date +%m%d_%H%M%S) \
  /dual_fr3/joint_states /left_franka_robot_state_broadcaster/robot_state /right_franka_robot_state_broadcaster/robot_state \
  /policy_joint_command /rosout /dual_fr3_position_action_controller/policy_position_debug
```

T4:
```bash
ros2 launch fr3_husky_nn_policy fr3_command_response_probe.launch.py robot:=dual launch_controller:=false command_interface:=position \
  dry_run:=false label:=dK3000_hold excite_arm:=right tests:="[hold]" hold_duration_s:=10.0 \
  "notes:=dual on Husky, plate EE 0.1324 kg, K 3000/2500/2000, pose R0"
```

T2:
```bash
ros2 param set /fr3_command_response_probe home_position_tolerance_rad 0.025
ros2 service call /fr3_command_response_probe/start_probe std_srvs/srv/Trigger {}
```


### 3-3. 손으로 밀기 30 s (양팔)

T3:
```bash
mkdir -p ~/jw_ws/bags/posK_dual && ros2 bag record -o ~/jw_ws/bags/posK_dual/dK3000_push_$(date +%m%d_%H%M%S) \
  /dual_fr3/joint_states /left_franka_robot_state_broadcaster/robot_state /right_franka_robot_state_broadcaster/robot_state \
  /policy_joint_command /rosout /dual_fr3_position_action_controller/policy_position_debug
```

T4:
```bash
ros2 launch fr3_husky_nn_policy fr3_command_response_probe.launch.py robot:=dual launch_controller:=false command_interface:=position \
  dry_run:=false label:=dK3000_push excite_arm:=right tests:="[hold]" hold_duration_s:=30.0 \
  "notes:=dual on Husky, plate EE 0.1324 kg, K 3000/2500/2000, pose R0, hand push both arms"
```

T2:
```bash
ros2 param set /fr3_command_response_probe home_position_tolerance_rad 0.025
ros2 service call /fr3_command_response_probe/start_probe std_srvs/srv/Trigger {}
```

**미는 순서** (팔마다, 한 방향 2~3 s 밀고 손 떼고 1 s 쉼. 오른팔 한 팔 문서 3절과 같다)

| 순서 | 방향 | 크기 |
|---|---|---|
| 1~2 | 판을 +x(앞), −x(뒤) | 5~15 N |
| 3~4 | +y, −y | 5~15 N |
| 5~6 | +z(위), −z(아래) | 5~15 N |
| 7~8 | 손목 축으로 비틀기 | 살살 |

- 한 사람이면 30 s를 반으로 나눠 오른팔 → 왼팔. 두 사람이면 동시에 한다. 기록 표에 누가 어느 팔을 어떤 순서로 밀었는지 적는다.

## 4. K-3: K 낮추기 (1000 → 300 → 80)

K마다 n-1~n-7을 한다. K 1000과 K 80은 n-8(추종기 B)을 더 한다. T1은 다시 띄우지 않는다.

### 4-1. K 1000

#### 4-1-1. K 넣기

T2:
```bash
python3 ~/jw_ws/src/fr3_husky/scripts/tools/set_joint_stiffness.py --arm both --k 1000
```
→ 마지막 줄 **`OK: K [...] on left, right`** (1000 all joints). `FAILED`면 멈추고 [문제 생길 때](#문제-생길-때).

- 팔이 처지는지 본다. 처지면 바로 멈춘다(probe 정지 또는 비상정지).

#### 4-1-2. 유지 10 s (양팔)

T3:
```bash
mkdir -p ~/jw_ws/bags/posK_dual && ros2 bag record -o ~/jw_ws/bags/posK_dual/dK1000_hold_$(date +%m%d_%H%M%S) \
  /dual_fr3/joint_states /left_franka_robot_state_broadcaster/robot_state /right_franka_robot_state_broadcaster/robot_state \
  /policy_joint_command /rosout /dual_fr3_position_action_controller/policy_position_debug
```

T4:
```bash
ros2 launch fr3_husky_nn_policy fr3_command_response_probe.launch.py robot:=dual launch_controller:=false command_interface:=position \
  dry_run:=false label:=dK1000_hold excite_arm:=right tests:="[hold]" hold_duration_s:=10.0 \
  "notes:=dual on Husky, plate EE 0.1324 kg, K 1000 all joints, pose R0"
```

T2:
```bash
ros2 param set /fr3_command_response_probe home_position_tolerance_rad 0.025
ros2 service call /fr3_command_response_probe/start_probe std_srvs/srv/Trigger {}
```

#### 4-1-3. 손으로 밀기 30 s (양팔)

T3:
```bash
mkdir -p ~/jw_ws/bags/posK_dual && ros2 bag record -o ~/jw_ws/bags/posK_dual/dK1000_push_$(date +%m%d_%H%M%S) \
  /dual_fr3/joint_states /left_franka_robot_state_broadcaster/robot_state /right_franka_robot_state_broadcaster/robot_state \
  /policy_joint_command /rosout /dual_fr3_position_action_controller/policy_position_debug
```

T4:
```bash
ros2 launch fr3_husky_nn_policy fr3_command_response_probe.launch.py robot:=dual launch_controller:=false command_interface:=position \
  dry_run:=false label:=dK1000_push excite_arm:=right tests:="[hold]" hold_duration_s:=30.0 \
  "notes:=dual on Husky, plate EE 0.1324 kg, K 1000 all joints, pose R0, hand push both arms"
```

T2:
```bash
ros2 param set /fr3_command_response_probe home_position_tolerance_rad 0.025
ros2 service call /fr3_command_response_probe/start_probe std_srvs/srv/Trigger {}
```
- 두 사람이 양쪽 판을 하나씩, 또는 한 사람이 15 s씩 오른팔 → 왼팔. 미는 순서는 3절 표. **세기 5~15 N.**
- 양팔 판이 서로 가까워지는 방향(오른팔 +y, 왼팔 −y)으로는 세게 밀지 않는다.

#### 4-1-4. 계단 ±0.02 / 0.05 rad, 오른팔 7관절 (약 2분)

T3:
```bash
mkdir -p ~/jw_ws/bags/posK_dual && ros2 bag record -o ~/jw_ws/bags/posK_dual/dK1000_step_R_$(date +%m%d_%H%M%S) \
  /dual_fr3/joint_states /left_franka_robot_state_broadcaster/robot_state /right_franka_robot_state_broadcaster/robot_state \
  /policy_joint_command /rosout /dual_fr3_position_action_controller/policy_position_debug
```

T4:
```bash
ros2 launch fr3_husky_nn_policy fr3_command_response_probe.launch.py robot:=dual launch_controller:=false command_interface:=position \
  dry_run:=false label:=dK1000_step_R excite_arm:=right tests:="[step]" step_amplitudes_rad:="[0.02, 0.05]" \
  "notes:=dual on Husky, plate EE 0.1324 kg, K 1000 all joints, pose R0"
```

T2:
```bash
ros2 param set /fr3_command_response_probe home_position_tolerance_rad 0.025
ros2 service call /fr3_command_response_probe/start_probe std_srvs/srv/Trigger {}
```

#### 4-1-5. 계단 ±0.02 / 0.05 rad, 왼팔 7관절 (약 2분)

T3:
```bash
mkdir -p ~/jw_ws/bags/posK_dual && ros2 bag record -o ~/jw_ws/bags/posK_dual/dK1000_step_L_$(date +%m%d_%H%M%S) \
  /dual_fr3/joint_states /left_franka_robot_state_broadcaster/robot_state /right_franka_robot_state_broadcaster/robot_state \
  /policy_joint_command /rosout /dual_fr3_position_action_controller/policy_position_debug
```

T4:
```bash
ros2 launch fr3_husky_nn_policy fr3_command_response_probe.launch.py robot:=dual launch_controller:=false command_interface:=position \
  dry_run:=false label:=dK1000_step_L excite_arm:=left tests:="[step]" step_amplitudes_rad:="[0.02, 0.05]" \
  "notes:=dual on Husky, plate EE 0.1324 kg, K 1000 all joints, pose R0"
```

T2:
```bash
ros2 param set /fr3_command_response_probe home_position_tolerance_rad 0.025
ros2 service call /fr3_command_response_probe/start_probe std_srvs/srv/Trigger {}
```

#### 4-1-6. 사인 0.5 / 1 / 2 Hz, 오른팔 7관절 (약 3분)

T3:
```bash
mkdir -p ~/jw_ws/bags/posK_dual && ros2 bag record -o ~/jw_ws/bags/posK_dual/dK1000_sine_R_$(date +%m%d_%H%M%S) \
  /dual_fr3/joint_states /left_franka_robot_state_broadcaster/robot_state /right_franka_robot_state_broadcaster/robot_state \
  /policy_joint_command /rosout /dual_fr3_position_action_controller/policy_position_debug
```

T4:
```bash
ros2 launch fr3_husky_nn_policy fr3_command_response_probe.launch.py robot:=dual launch_controller:=false command_interface:=position \
  dry_run:=false label:=dK1000_sine_R excite_arm:=right tests:="[sine]" sine_frequencies_hz:="[0.5, 1.0, 2.0]" \
  "notes:=dual on Husky, plate EE 0.1324 kg, K 1000 all joints, pose R0"
```

T2:
```bash
ros2 param set /fr3_command_response_probe home_position_tolerance_rad 0.025
ros2 service call /fr3_command_response_probe/start_probe std_srvs/srv/Trigger {}
```

#### 4-1-7. 사인 0.5 / 1 / 2 Hz, 왼팔 7관절 (약 3분)

T3:
```bash
mkdir -p ~/jw_ws/bags/posK_dual && ros2 bag record -o ~/jw_ws/bags/posK_dual/dK1000_sine_L_$(date +%m%d_%H%M%S) \
  /dual_fr3/joint_states /left_franka_robot_state_broadcaster/robot_state /right_franka_robot_state_broadcaster/robot_state \
  /policy_joint_command /rosout /dual_fr3_position_action_controller/policy_position_debug
```

T4:
```bash
ros2 launch fr3_husky_nn_policy fr3_command_response_probe.launch.py robot:=dual launch_controller:=false command_interface:=position \
  dry_run:=false label:=dK1000_sine_L excite_arm:=left tests:="[sine]" sine_frequencies_hz:="[0.5, 1.0, 2.0]" \
  "notes:=dual on Husky, plate EE 0.1324 kg, K 1000 all joints, pose R0"
```

T2:
```bash
ros2 param set /fr3_command_response_probe home_position_tolerance_rad 0.025
ros2 service call /fr3_command_response_probe/start_probe std_srvs/srv/Trigger {}
```

#### 4-1-8. 추종기 B: 보간 끔 + 200 Hz 사인, j2·j4 (팔마다, 약 7분)

1 Hz 사인 ±0.05 rad, j2·j4만 한다. A는 4-1-6·4-1-7(같은 K, 지금 추종기)이다. 이유와 판정은 [한눈에 보기](#한눈에-보기)의 "추종기 B 시험"에 있다.

T2 (보간 끄기):
```bash
ros2 param set /dual_fr3_position_action_controller policy_position_tracker.interpolate false
```
→ `Set parameter successful`

**오른팔**

T3:
```bash
mkdir -p ~/jw_ws/bags/posK_dual && ros2 bag record -o ~/jw_ws/bags/posK_dual/dK1000_hold200_R_$(date +%m%d_%H%M%S) \
  /dual_fr3/joint_states /left_franka_robot_state_broadcaster/robot_state /right_franka_robot_state_broadcaster/robot_state \
  /policy_joint_command /rosout /dual_fr3_position_action_controller/policy_position_debug
```

T4:
```bash
ros2 launch fr3_husky_nn_policy fr3_command_response_probe.launch.py robot:=dual launch_controller:=false command_interface:=position \
  dry_run:=false label:=dK1000_hold200_R excite_arm:=right tests:="[sine]" joints:="[2, 4]" sine_frequencies_hz:="[1.0]" \
  target_rate_hz:=200.0 "notes:=dual on Husky, plate EE 0.1324 kg, K 1000 all joints, pose R0, tracker hold, 200 Hz targets"
```

T2:
```bash
ros2 param set /fr3_command_response_probe home_position_tolerance_rad 0.025
ros2 service call /fr3_command_response_probe/start_probe std_srvs/srv/Trigger {}
```
- T1 goal 시작 로그가 `position tracker ... reference=hold`여야 한다. `reference=linear 50 ms`면 보간이 안 꺼진 것이다. T2 정지 후 [문제 생길 때](#문제-생길-때)를 본다.
- j2·j4 옆에서 소리를 듣고(가능하면 휴대폰 녹음) 4-1-6과 비교해 기록 표에 적는다.

**왼팔**

T3:
```bash
mkdir -p ~/jw_ws/bags/posK_dual && ros2 bag record -o ~/jw_ws/bags/posK_dual/dK1000_hold200_L_$(date +%m%d_%H%M%S) \
  /dual_fr3/joint_states /left_franka_robot_state_broadcaster/robot_state /right_franka_robot_state_broadcaster/robot_state \
  /policy_joint_command /rosout /dual_fr3_position_action_controller/policy_position_debug
```

T4:
```bash
ros2 launch fr3_husky_nn_policy fr3_command_response_probe.launch.py robot:=dual launch_controller:=false command_interface:=position \
  dry_run:=false label:=dK1000_hold200_L excite_arm:=left tests:="[sine]" joints:="[2, 4]" sine_frequencies_hz:="[1.0]" \
  target_rate_hz:=200.0 "notes:=dual on Husky, plate EE 0.1324 kg, K 1000 all joints, pose R0, tracker hold, 200 Hz targets"
```

T2:
```bash
ros2 param set /fr3_command_response_probe home_position_tolerance_rad 0.025
ros2 service call /fr3_command_response_probe/start_probe std_srvs/srv/Trigger {}
```

T2 (**보간 되돌리기, 꼭**):
```bash
ros2 param set /dual_fr3_position_action_controller policy_position_tracker.interpolate true
ros2 param get /dual_fr3_position_action_controller policy_position_tracker.interpolate
```
→ `Boolean value is: True`

### 4-2. K 300

#### 4-2-1. K 넣기

T2:
```bash
python3 ~/jw_ws/src/fr3_husky/scripts/tools/set_joint_stiffness.py --arm both --k 300
```
→ 마지막 줄 **`OK: K [...] on left, right`** (300 all joints). `FAILED`면 멈추고 [문제 생길 때](#문제-생길-때).

- 팔이 처지는지 본다. 처지면 바로 멈춘다(probe 정지 또는 비상정지).

#### 4-2-2. 유지 10 s (양팔)

T3:
```bash
mkdir -p ~/jw_ws/bags/posK_dual && ros2 bag record -o ~/jw_ws/bags/posK_dual/dK300_hold_$(date +%m%d_%H%M%S) \
  /dual_fr3/joint_states /left_franka_robot_state_broadcaster/robot_state /right_franka_robot_state_broadcaster/robot_state \
  /policy_joint_command /rosout /dual_fr3_position_action_controller/policy_position_debug
```

T4:
```bash
ros2 launch fr3_husky_nn_policy fr3_command_response_probe.launch.py robot:=dual launch_controller:=false command_interface:=position \
  dry_run:=false label:=dK300_hold excite_arm:=right tests:="[hold]" hold_duration_s:=10.0 \
  "notes:=dual on Husky, plate EE 0.1324 kg, K 300 all joints, pose R0"
```

T2:
```bash
ros2 param set /fr3_command_response_probe home_position_tolerance_rad 0.025
ros2 service call /fr3_command_response_probe/start_probe std_srvs/srv/Trigger {}
```

#### 4-2-3. 손으로 밀기 30 s (양팔)

T3:
```bash
mkdir -p ~/jw_ws/bags/posK_dual && ros2 bag record -o ~/jw_ws/bags/posK_dual/dK300_push_$(date +%m%d_%H%M%S) \
  /dual_fr3/joint_states /left_franka_robot_state_broadcaster/robot_state /right_franka_robot_state_broadcaster/robot_state \
  /policy_joint_command /rosout /dual_fr3_position_action_controller/policy_position_debug
```

T4:
```bash
ros2 launch fr3_husky_nn_policy fr3_command_response_probe.launch.py robot:=dual launch_controller:=false command_interface:=position \
  dry_run:=false label:=dK300_push excite_arm:=right tests:="[hold]" hold_duration_s:=30.0 \
  "notes:=dual on Husky, plate EE 0.1324 kg, K 300 all joints, pose R0, hand push both arms"
```

T2:
```bash
ros2 param set /fr3_command_response_probe home_position_tolerance_rad 0.025
ros2 service call /fr3_command_response_probe/start_probe std_srvs/srv/Trigger {}
```
- 두 사람이 양쪽 판을 하나씩, 또는 한 사람이 15 s씩 오른팔 → 왼팔. 미는 순서는 3절 표. **세기 3~5 N.**
- 양팔 판이 서로 가까워지는 방향(오른팔 +y, 왼팔 −y)으로는 세게 밀지 않는다.

#### 4-2-4. 계단 ±0.02 / 0.05 rad, 오른팔 7관절 (약 2분)

T3:
```bash
mkdir -p ~/jw_ws/bags/posK_dual && ros2 bag record -o ~/jw_ws/bags/posK_dual/dK300_step_R_$(date +%m%d_%H%M%S) \
  /dual_fr3/joint_states /left_franka_robot_state_broadcaster/robot_state /right_franka_robot_state_broadcaster/robot_state \
  /policy_joint_command /rosout /dual_fr3_position_action_controller/policy_position_debug
```

T4:
```bash
ros2 launch fr3_husky_nn_policy fr3_command_response_probe.launch.py robot:=dual launch_controller:=false command_interface:=position \
  dry_run:=false label:=dK300_step_R excite_arm:=right tests:="[step]" step_amplitudes_rad:="[0.02, 0.05]" \
  "notes:=dual on Husky, plate EE 0.1324 kg, K 300 all joints, pose R0"
```

T2:
```bash
ros2 param set /fr3_command_response_probe home_position_tolerance_rad 0.025
ros2 service call /fr3_command_response_probe/start_probe std_srvs/srv/Trigger {}
```

#### 4-2-5. 계단 ±0.02 / 0.05 rad, 왼팔 7관절 (약 2분)

T3:
```bash
mkdir -p ~/jw_ws/bags/posK_dual && ros2 bag record -o ~/jw_ws/bags/posK_dual/dK300_step_L_$(date +%m%d_%H%M%S) \
  /dual_fr3/joint_states /left_franka_robot_state_broadcaster/robot_state /right_franka_robot_state_broadcaster/robot_state \
  /policy_joint_command /rosout /dual_fr3_position_action_controller/policy_position_debug
```

T4:
```bash
ros2 launch fr3_husky_nn_policy fr3_command_response_probe.launch.py robot:=dual launch_controller:=false command_interface:=position \
  dry_run:=false label:=dK300_step_L excite_arm:=left tests:="[step]" step_amplitudes_rad:="[0.02, 0.05]" \
  "notes:=dual on Husky, plate EE 0.1324 kg, K 300 all joints, pose R0"
```

T2:
```bash
ros2 param set /fr3_command_response_probe home_position_tolerance_rad 0.025
ros2 service call /fr3_command_response_probe/start_probe std_srvs/srv/Trigger {}
```

#### 4-2-6. 사인 0.5 / 1 / 2 Hz, 오른팔 7관절 (약 3분)

T3:
```bash
mkdir -p ~/jw_ws/bags/posK_dual && ros2 bag record -o ~/jw_ws/bags/posK_dual/dK300_sine_R_$(date +%m%d_%H%M%S) \
  /dual_fr3/joint_states /left_franka_robot_state_broadcaster/robot_state /right_franka_robot_state_broadcaster/robot_state \
  /policy_joint_command /rosout /dual_fr3_position_action_controller/policy_position_debug
```

T4:
```bash
ros2 launch fr3_husky_nn_policy fr3_command_response_probe.launch.py robot:=dual launch_controller:=false command_interface:=position \
  dry_run:=false label:=dK300_sine_R excite_arm:=right tests:="[sine]" sine_frequencies_hz:="[0.5, 1.0, 2.0]" \
  "notes:=dual on Husky, plate EE 0.1324 kg, K 300 all joints, pose R0"
```

T2:
```bash
ros2 param set /fr3_command_response_probe home_position_tolerance_rad 0.025
ros2 service call /fr3_command_response_probe/start_probe std_srvs/srv/Trigger {}
```

#### 4-2-7. 사인 0.5 / 1 / 2 Hz, 왼팔 7관절 (약 3분)

T3:
```bash
mkdir -p ~/jw_ws/bags/posK_dual && ros2 bag record -o ~/jw_ws/bags/posK_dual/dK300_sine_L_$(date +%m%d_%H%M%S) \
  /dual_fr3/joint_states /left_franka_robot_state_broadcaster/robot_state /right_franka_robot_state_broadcaster/robot_state \
  /policy_joint_command /rosout /dual_fr3_position_action_controller/policy_position_debug
```

T4:
```bash
ros2 launch fr3_husky_nn_policy fr3_command_response_probe.launch.py robot:=dual launch_controller:=false command_interface:=position \
  dry_run:=false label:=dK300_sine_L excite_arm:=left tests:="[sine]" sine_frequencies_hz:="[0.5, 1.0, 2.0]" \
  "notes:=dual on Husky, plate EE 0.1324 kg, K 300 all joints, pose R0"
```

T2:
```bash
ros2 param set /fr3_command_response_probe home_position_tolerance_rad 0.025
ros2 service call /fr3_command_response_probe/start_probe std_srvs/srv/Trigger {}
```

### 4-3. K 80

#### 4-3-1. K 넣기

T2:
```bash
python3 ~/jw_ws/src/fr3_husky/scripts/tools/set_joint_stiffness.py --arm both --k 80
```
→ 마지막 줄 **`OK: K [...] on left, right`** (80 all joints). `FAILED`면 멈추고 [문제 생길 때](#문제-생길-때).

- 팔이 처지는지 본다. 처지면 바로 멈춘다(probe 정지 또는 비상정지).

#### 4-3-2. 유지 10 s (양팔)

T3:
```bash
mkdir -p ~/jw_ws/bags/posK_dual && ros2 bag record -o ~/jw_ws/bags/posK_dual/dK80_hold_$(date +%m%d_%H%M%S) \
  /dual_fr3/joint_states /left_franka_robot_state_broadcaster/robot_state /right_franka_robot_state_broadcaster/robot_state \
  /policy_joint_command /rosout /dual_fr3_position_action_controller/policy_position_debug
```

T4:
```bash
ros2 launch fr3_husky_nn_policy fr3_command_response_probe.launch.py robot:=dual launch_controller:=false command_interface:=position \
  dry_run:=false label:=dK80_hold excite_arm:=right tests:="[hold]" hold_duration_s:=10.0 \
  "notes:=dual on Husky, plate EE 0.1324 kg, K 80 all joints, pose R0"
```

T2:
```bash
ros2 param set /fr3_command_response_probe home_position_tolerance_rad 0.025
ros2 service call /fr3_command_response_probe/start_probe std_srvs/srv/Trigger {}
```

#### 4-3-3. 손으로 밀기 30 s (양팔)

T3:
```bash
mkdir -p ~/jw_ws/bags/posK_dual && ros2 bag record -o ~/jw_ws/bags/posK_dual/dK80_push_$(date +%m%d_%H%M%S) \
  /dual_fr3/joint_states /left_franka_robot_state_broadcaster/robot_state /right_franka_robot_state_broadcaster/robot_state \
  /policy_joint_command /rosout /dual_fr3_position_action_controller/policy_position_debug
```

T4:
```bash
ros2 launch fr3_husky_nn_policy fr3_command_response_probe.launch.py robot:=dual launch_controller:=false command_interface:=position \
  dry_run:=false label:=dK80_push excite_arm:=right tests:="[hold]" hold_duration_s:=30.0 \
  "notes:=dual on Husky, plate EE 0.1324 kg, K 80 all joints, pose R0, hand push both arms"
```

T2:
```bash
ros2 param set /fr3_command_response_probe home_position_tolerance_rad 0.025
ros2 service call /fr3_command_response_probe/start_probe std_srvs/srv/Trigger {}
```
- 두 사람이 양쪽 판을 하나씩, 또는 한 사람이 15 s씩 오른팔 → 왼팔. 미는 순서는 3절 표. **세기 1~2 N, 판 끝이 수 cm 움직인다.**
- 양팔 판이 서로 가까워지는 방향(오른팔 +y, 왼팔 −y)으로는 세게 밀지 않는다.

#### 4-3-4. 계단 ±0.02 / 0.05 rad, 오른팔 7관절 (약 2분)

T3:
```bash
mkdir -p ~/jw_ws/bags/posK_dual && ros2 bag record -o ~/jw_ws/bags/posK_dual/dK80_step_R_$(date +%m%d_%H%M%S) \
  /dual_fr3/joint_states /left_franka_robot_state_broadcaster/robot_state /right_franka_robot_state_broadcaster/robot_state \
  /policy_joint_command /rosout /dual_fr3_position_action_controller/policy_position_debug
```

T4:
```bash
ros2 launch fr3_husky_nn_policy fr3_command_response_probe.launch.py robot:=dual launch_controller:=false command_interface:=position \
  dry_run:=false label:=dK80_step_R excite_arm:=right tests:="[step]" step_amplitudes_rad:="[0.02, 0.05]" \
  "notes:=dual on Husky, plate EE 0.1324 kg, K 80 all joints, pose R0"
```

T2:
```bash
ros2 param set /fr3_command_response_probe home_position_tolerance_rad 0.025
ros2 service call /fr3_command_response_probe/start_probe std_srvs/srv/Trigger {}
```

#### 4-3-5. 계단 ±0.02 / 0.05 rad, 왼팔 7관절 (약 2분)

T3:
```bash
mkdir -p ~/jw_ws/bags/posK_dual && ros2 bag record -o ~/jw_ws/bags/posK_dual/dK80_step_L_$(date +%m%d_%H%M%S) \
  /dual_fr3/joint_states /left_franka_robot_state_broadcaster/robot_state /right_franka_robot_state_broadcaster/robot_state \
  /policy_joint_command /rosout /dual_fr3_position_action_controller/policy_position_debug
```

T4:
```bash
ros2 launch fr3_husky_nn_policy fr3_command_response_probe.launch.py robot:=dual launch_controller:=false command_interface:=position \
  dry_run:=false label:=dK80_step_L excite_arm:=left tests:="[step]" step_amplitudes_rad:="[0.02, 0.05]" \
  "notes:=dual on Husky, plate EE 0.1324 kg, K 80 all joints, pose R0"
```

T2:
```bash
ros2 param set /fr3_command_response_probe home_position_tolerance_rad 0.025
ros2 service call /fr3_command_response_probe/start_probe std_srvs/srv/Trigger {}
```

#### 4-3-6. 사인 0.5 / 1 / 2 Hz, 오른팔 7관절 (약 3분)

T3:
```bash
mkdir -p ~/jw_ws/bags/posK_dual && ros2 bag record -o ~/jw_ws/bags/posK_dual/dK80_sine_R_$(date +%m%d_%H%M%S) \
  /dual_fr3/joint_states /left_franka_robot_state_broadcaster/robot_state /right_franka_robot_state_broadcaster/robot_state \
  /policy_joint_command /rosout /dual_fr3_position_action_controller/policy_position_debug
```

T4:
```bash
ros2 launch fr3_husky_nn_policy fr3_command_response_probe.launch.py robot:=dual launch_controller:=false command_interface:=position \
  dry_run:=false label:=dK80_sine_R excite_arm:=right tests:="[sine]" sine_frequencies_hz:="[0.5, 1.0, 2.0]" \
  "notes:=dual on Husky, plate EE 0.1324 kg, K 80 all joints, pose R0"
```

T2:
```bash
ros2 param set /fr3_command_response_probe home_position_tolerance_rad 0.025
ros2 service call /fr3_command_response_probe/start_probe std_srvs/srv/Trigger {}
```

#### 4-3-7. 사인 0.5 / 1 / 2 Hz, 왼팔 7관절 (약 3분)

T3:
```bash
mkdir -p ~/jw_ws/bags/posK_dual && ros2 bag record -o ~/jw_ws/bags/posK_dual/dK80_sine_L_$(date +%m%d_%H%M%S) \
  /dual_fr3/joint_states /left_franka_robot_state_broadcaster/robot_state /right_franka_robot_state_broadcaster/robot_state \
  /policy_joint_command /rosout /dual_fr3_position_action_controller/policy_position_debug
```

T4:
```bash
ros2 launch fr3_husky_nn_policy fr3_command_response_probe.launch.py robot:=dual launch_controller:=false command_interface:=position \
  dry_run:=false label:=dK80_sine_L excite_arm:=left tests:="[sine]" sine_frequencies_hz:="[0.5, 1.0, 2.0]" \
  "notes:=dual on Husky, plate EE 0.1324 kg, K 80 all joints, pose R0"
```

T2:
```bash
ros2 param set /fr3_command_response_probe home_position_tolerance_rad 0.025
ros2 service call /fr3_command_response_probe/start_probe std_srvs/srv/Trigger {}
```

#### 4-3-8. 추종기 B: 보간 끔 + 200 Hz 사인, j2·j4 (팔마다, 약 7분)

4-1-8과 같고 K만 80이다. A는 4-3-6·4-3-7이다. j2·j4 소리가 났던 낮은 K 조건이라 이 단계가 더 중요하다.

T2 (보간 끄기):
```bash
ros2 param set /dual_fr3_position_action_controller policy_position_tracker.interpolate false
```
→ `Set parameter successful`

**오른팔**

T3:
```bash
mkdir -p ~/jw_ws/bags/posK_dual && ros2 bag record -o ~/jw_ws/bags/posK_dual/dK80_hold200_R_$(date +%m%d_%H%M%S) \
  /dual_fr3/joint_states /left_franka_robot_state_broadcaster/robot_state /right_franka_robot_state_broadcaster/robot_state \
  /policy_joint_command /rosout /dual_fr3_position_action_controller/policy_position_debug
```

T4:
```bash
ros2 launch fr3_husky_nn_policy fr3_command_response_probe.launch.py robot:=dual launch_controller:=false command_interface:=position \
  dry_run:=false label:=dK80_hold200_R excite_arm:=right tests:="[sine]" joints:="[2, 4]" sine_frequencies_hz:="[1.0]" \
  target_rate_hz:=200.0 "notes:=dual on Husky, plate EE 0.1324 kg, K 80 all joints, pose R0, tracker hold, 200 Hz targets"
```

T2:
```bash
ros2 param set /fr3_command_response_probe home_position_tolerance_rad 0.025
ros2 service call /fr3_command_response_probe/start_probe std_srvs/srv/Trigger {}
```
- T1 goal 시작 로그가 `position tracker ... reference=hold`인지 본다.
- j2·j4 소리를 4-3-6과 비교해 적는다.

**왼팔**

T3:
```bash
mkdir -p ~/jw_ws/bags/posK_dual && ros2 bag record -o ~/jw_ws/bags/posK_dual/dK80_hold200_L_$(date +%m%d_%H%M%S) \
  /dual_fr3/joint_states /left_franka_robot_state_broadcaster/robot_state /right_franka_robot_state_broadcaster/robot_state \
  /policy_joint_command /rosout /dual_fr3_position_action_controller/policy_position_debug
```

T4:
```bash
ros2 launch fr3_husky_nn_policy fr3_command_response_probe.launch.py robot:=dual launch_controller:=false command_interface:=position \
  dry_run:=false label:=dK80_hold200_L excite_arm:=left tests:="[sine]" joints:="[2, 4]" sine_frequencies_hz:="[1.0]" \
  target_rate_hz:=200.0 "notes:=dual on Husky, plate EE 0.1324 kg, K 80 all joints, pose R0, tracker hold, 200 Hz targets"
```

T2:
```bash
ros2 param set /fr3_command_response_probe home_position_tolerance_rad 0.025
ros2 service call /fr3_command_response_probe/start_probe std_srvs/srv/Trigger {}
```

T2 (**보간 되돌리기, 꼭**):
```bash
ros2 param set /dual_fr3_position_action_controller policy_position_tracker.interpolate true
ros2 param get /dual_fr3_position_action_controller policy_position_tracker.interpolate
```
→ `Boolean value is: True`


## 5. 끝

### 5-1. K 되돌리기

T2 (먼저 보간이 켜져 있는지 확인):
```bash
ros2 param get /dual_fr3_position_action_controller policy_position_tracker.interpolate
```
→ `Boolean value is: True`. `False`면 `ros2 param set /dual_fr3_position_action_controller policy_position_tracker.interpolate true`.

T2:
```bash
python3 ~/jw_ws/src/fr3_husky/scripts/tools/set_joint_stiffness.py --arm both --default
```
→ 마지막 줄 **`OK: K [...] on left, right`** (3000/2500/2000). `FAILED`면 멈추고 [문제 생길 때](#문제-생길-때).


### 5-2. 작은 계단 한 번 더 (오른팔)

T3:
```bash
mkdir -p ~/jw_ws/bags/posK_dual && ros2 bag record -o ~/jw_ws/bags/posK_dual/dKback_step_small_R_$(date +%m%d_%H%M%S) \
  /dual_fr3/joint_states /left_franka_robot_state_broadcaster/robot_state /right_franka_robot_state_broadcaster/robot_state \
  /policy_joint_command /rosout /dual_fr3_position_action_controller/policy_position_debug
```

T4:
```bash
ros2 launch fr3_husky_nn_policy fr3_command_response_probe.launch.py robot:=dual launch_controller:=false command_interface:=position \
  dry_run:=false label:=dKback_step_small_R excite_arm:=right tests:="[step]" step_amplitudes_rad:="[0.005]" joints:="[4]" \
  "notes:=dual on Husky, plate EE 0.1324 kg, K back to default, pose R0"
```

T2:
```bash
ros2 param set /fr3_command_response_probe home_position_tolerance_rad 0.025
ros2 service call /fr3_command_response_probe/start_probe std_srvs/srv/Trigger {}
```

- 2-3과 같은 응답이면 끝이다. T1 Ctrl+C.

---

# 상세

## 6. 결과 옮기기 (로봇 PC → 5070)

```bash
tmux new -s xfer
```
```bash
D=dyros@147.46.148.135
SSH="ssh -p 50020 -o ControlMaster=auto -o ControlPath=$HOME/.ssh/cm-%r@%h:%p -o ControlPersist=30m"
$SSH $D echo ok
rsync -av --partial --progress -e "$SSH" ~/jw_ws/bags/posK_dual/ $D:/home/dyros/bags/posK_dual_<YYMMDD>/
rsync -av -e "$SSH" ~/jw_ws/src/fr3_husky/data/command_response/real/<YYMMDD>_*_dual_d* $D:<5070 받을 경로>/probe_runs/
rsync -av --partial -e "$SSH" ~/jw_ws/bags/posK_dual/ $D:/home/dyros/bags/posK_dual_<YYMMDD>/
```
→ 마지막 줄에서 옮기는 파일이 0개면 끝.

T1 로그도 옮긴다. `q_d lag check`, `re-syncs`, limitRate 자름 횟수(추종기 B 판정에 필요)가 여기에만 있다:
```bash
find ~/.ros/log -maxdepth 1 -name "ros2_control_node_*.log" -newermt "<세션 시작 시각>" -print0 \
  | xargs -0 -I{} rsync -av -e "$SSH" {} $D:<5070 받을 경로>/ros_logs/
```

## 7. 기록 표

세션: 날짜 ______, 시작 ______, Desk EE 왼 ______ / 오른 ______ kg, 미는 사람 ______

| # | label | K | 시작 | 끝 | 결과 | 메모 (스크립트 OK/FAILED, 꺼진 시간, lag check A/B, reflex, 처짐, 민 순서) |
|---|---|---|---|---|---|---|
| 2-1 | dpos_dry | 기본 | | | | |
| 2-2 | dpos_hold | 기본 | | | | |
| 2-3 | dpos_step_small_R | 기본 | | | | |
| 2-4 | dpos_step_small_L | 기본 | | | | |
| 3 | dK3000_hold / push | 3000/2500/2000 | | | | |
| 4-1 | dK1000_hold / push / step_R / step_L / sine_R / sine_L | 1000 | | | | |
| 4-1-8 | dK1000_hold200_R / hold200_L | 1000 | | | | `reference=hold` 확인, 소리(사인 A 대비), limitRate 경고, 끝나고 `interpolate True` 확인 |
| 4-2 | dK300_... | 300 | | | | |
| 4-3 | dK80_... | 80 | | | | |
| 4-3-8 | dK80_hold200_R / hold200_L | 80 | | | | `reference=hold` 확인, 소리(사인 A 대비), limitRate 경고, 끝나고 `interpolate True` 확인 |
| 5 | dKback_step_small_R | 기본 | | | | |

## 문제 생길 때

| 증상 | 조치 |
|---|---|
| `/left_service_server`, `/right_service_server`가 없음 | 0-1 `franka_hardware` 빌드가 안 됐거나 jh_ws 것이 떴다. source 순서와 `ros2 pkg prefix franka_hardware`(jw_ws여야 함) |
| 스크립트 `ERROR: ... not available ...; controller left active, K unchanged` | 위와 같다. 컨트롤러는 건드리지 않았다 |
| 스크립트 `FAILED`, 한 팔 `success=False` | 그 팔에서 libfranka가 거부했다. 컨트롤러는 다시 켜졌다(`activated`). T1 로그에서 `Command exception thrown during parameter setting`을 찾는다. 같은 명령을 한 번 더, 또 실패하면 멈춘다 |
| 켠 직후 reflex (`joint_motion_generator_acceleration_discontinuity`) | 11-30 hold 수정 전 빌드다. `fr3_husky_controller`를 0-1대로 빌드했는지 본다. 고친 빌드에서도 나면 멈추고 T1 로그를 남긴다 |
| 명령 없이도 `communication_constraints_violation` 뒤 T1에 `acceleration_discontinuity`가 10~40 ms 간격으로 끝없이 (12-01 16:43, 16:49) | 양팔 1 kHz 주기가 가끔 늦어 통신 위반이 나고(토크 모드에서도 세션마다 1~16번), 자동 복구 뒤 position 재시작이 두 팔에서 서로 엇갈려 반복된 것. **12-01 수정 빌드 전이면** 바로 Ctrl-C, 0-1 빌드 후 1절부터. 수정 빌드에서는 아래처럼 한 번에 끝나야 한다 |
| (수정 빌드, 12-01 17시 이후) `joint position control restarted after recovery (#N): holding the robot's q_d until the command matches it (200..2000 cycles)` → `[halt] <팔>: robot stands still at q_d ... away from the held pose ...; holding the robot's q_d` → `restart hold done after 200 cycles ... (command - q_d: 0.000000 rad ...)` | 정상 복구다. 그 시각과 팔을 기록 표에 적는다. 시험 중이었다면 그 goal은 끝났으니(`robot reflex or control restart`) 해당 시험만 다시 |
| `restart hold timed out after 2000 cycles; command - q_d still ...` | 컨트롤러가 q_d로 다시 잡지 못했다(정책·궤적이 도는 중이었거나 수정 전 컨트롤러 빌드). 그 뒤 reflex가 반복되면 바로 Ctrl-C |
| 통신 위반 직전에 양팔 로봇 시간이 0.9~2 s씩 함께 멈춤(`[halt]` 또는 lag 로그의 큰 시간 간격), 오른팔 172.16.6.6 먼저 (12-01 16:57) | 로봇 PC ↔ 오른팔 통신이 끊기는 것. 소프트웨어로 못 막는다. 오른팔 랜선·스위치·Desk 상태를 보고, 몇 초에 한 번씩 나면 그 팔 컨트롤러를 재부팅한 뒤 1절부터 |
| 수정 빌드에서도 `acceleration_discontinuity`가 계속 반복 | 바로 Ctrl-C. 수정이 안 듣는 경우다. 멈추고 T1 로그(`~/.ros/log/ros2_control_node_*.log`)를 남긴다. 양팔 position은 거기서 그만 |
| `q_d lag check`에서 A(c_{k-1})가 대부분, 또는 `q_d followed c_{k-N} but command_lag_ticks=2` 경고 | 듀얼 하드웨어 지연이 예상과 다르다. 멈추고 probe 문서의 `command_lag_ticks` 줄대로 한다. K 단계로 넘어가지 않는다 |
| `q_d sync: N re-syncs`가 큼 | 위와 같다 |
| 한 팔만 reflex로 멈춤 | 듀얼은 한 팔이 멈추면 goal 전체가 끝난다. 시각과 팔을 적고 T1을 다시 띄워 1-3 → 그 K 넣기 → 해당 시험부터 |
| 밀기 중 `max_policy_target_delta_rad`로 멈춤 | 너무 세게 밀었다(0.20 rad). K가 낮을수록 살살 |
| 추종기 B 시작 로그가 `reference=linear 50 ms` | `interpolate`가 안 꺼졌다. `ros2 param list /dual_fr3_position_action_controller \| grep interpolate`로 이름을 보고 다시 넣는다. 파라미터는 goal을 받을 때 읽으므로 probe만 다시 띄우면 된다 |
| 추종기 B 중 reflex, 또는 T1 `limitRate (cutting commands)` 경고가 계속 | 멈추고 `interpolate true`로 되돌린 뒤 시각을 적는다. B는 거기서 그만한다 |
| B 뒤 다른 시험 로그가 `reference=hold` | 되돌리기를 빠뜨렸다. `interpolate true`로 되돌리고, 그 사이 시험은 기록 표에 "보간 끔"으로 적는다 |

reflex 종류 보기:
```bash
find ~/.ros/log -maxdepth 1 -name "ros2_control_node_*.log" -newermt "<시작 시각>" -exec grep -Hn "reflex" {} +
```
