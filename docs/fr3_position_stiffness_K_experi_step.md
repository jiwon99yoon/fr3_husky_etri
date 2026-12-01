# FR3 위치 모드 K 실험 (오른팔 한 팔, Husky 장착): K 넣기 → 손으로 밀기 → 누르기 → K 낮추기

updated : 261130

## 한눈에 보기

**무엇을 하나:** 위치 모드(20 Hz 정책 목표 → 1 kHz 추종기 → Franka 관절 임피던스)에서 Franka 내부 관절 강성 K를 직접 넣고, 실물 K가 넣은 값과 같은지 잰다. 그다음 K를 1000 → 300 → 80으로 낮추며 응답을 잰다.

**왜 하나:** [position_control_research_analy.md](position_control_research_analy.md) 8-2절. sim 위치 모드의 K·D를 실물과 맞추고, 낮은 K로 재학습할지 정한다. 이 문서는 그 계획을 명령 단위로 옮긴 것이다.

| 단계 | 하는 것 | 보는 것 |
|---|---|---|
| K-0 | `set_joint_stiffness`로 기본값(3000/2500/2000)을 직접 넣고 B1 유지, B2 작은 계단 | 11-17 밤 B1·B2와 같은지 |
| K-1 | hold 30 s 동안 판을 손으로 천천히 밀기 | 관절별 Δτ_J 대 e 기울기 = K인지, 문턱, 적분 항 |
| K-2 | 고정 물체를 0.002 rad로 누르기 | 접촉까지 합친 강성 |
| K-3 | K 1000 → 300 → 80에서 B1·B2, 밀기, 계단, 사인 | 정상상태 오차, K 80 대 토크 모드, D(K) |
| 끝 | K를 기본값으로 되돌리고 B2 | |

**환경**

| 항목 | 값 |
|---|---|
| 팔 | 오른팔(172.16.6.6) 한 팔 launch(`robot_side:=right`). 왼팔은 FCI 없이 R0에 둔다 |
| 장착 | Husky 양팔 장착 그대로. 한 팔 launch를 이 장착에서 쓰는 것은 처음이다(1-4 dry run에서 확인) |
| EE | 판(Desk EE 0.1324 kg). 그리퍼 노드 없음(`load_gripper:=false`) |
| 자세 | 11-26 R0 오른팔 `0.5236 -0.7854 0 -2.3562 0 1.5708 0.7854`. 11-26 데이터와 바로 비교된다 |
| 시간 | K-0·K-1 약 30분, K-2 약 15분, K-3 K 하나에 약 30분 → 전체 약 2.5시간 |

### K 넣는 방법이 왜 "컨트롤러 끄기 → 넣기 → 켜기"인가

- `/service_server/set_joint_stiffness`는 libfranka `setJointImpedance`를 부른다(jw_ws `franka_hardware` `robot.cpp`).
- libfranka는 제어 루프가 도는 동안 이 명령을 거부한다. 서버는 이때 `success: false`, `error: "command exception error"`를 돌려준다.
- 위치 모드 T1은 launch하자마자 `right_fr3_position_action_controller`가 활성화되어 제어 루프(`startJointPositionControl(kJointImpedance)`)가 돈다.
- 컨트롤러를 비활성화하면 하드웨어가 `stopRobot()`으로 제어 루프를 끝낸다. 이때 K를 넣고 다시 활성화하면, 새 제어 루프가 넣은 K로 시작한다(`perform_command_mode_switch`).
- **11-30 첫 시도에서 다시 켤 때 reflex(`joint_motion_generator_acceleration_discontinuity`)가 났다.** 컨트롤러의 idle hold 위치가 끄기 전 명령 그대로 남아 있었고, 꺼진 19 s 동안 j2가 59 µrad 내려가 있었다. 다시 켜는 순간 그 차이가 1 ms 안의 계단이 되었다. 자동 복구도 같은 이유로 47 ms마다 실패했다.
  - 고침(11-30, `fr3_husky_controller`): `on_activate`에서 `resetHalt()`로 hold 위치를 지우고, 다시 켠 뒤 첫 hold는 마지막 명령이 아니라 측정 위치로 잡는다(`model_updater_base.hpp`, `fr3_model_updater.cpp`, `fr3_action_controller.cpp`, `fr3_husky_action_controller.cpp`). MuJoCo 위치 모드에서 끄기 → 켜기는 확인했다. 실물은 고친 빌드로 2-1에서 다시 확인한다.
  - 실패하면 [문제 생길 때](#문제-생길-때)를 본다.
- libfranka는 강성만 받고 감쇠는 내부에서 정한다. D는 K-3 데이터로 fit한다.
- T1을 다시 띄우면(libfranka 재연결) K가 기본값으로 돌아갈 수 있다. **T1을 띄울 때마다 K를 다시 넣는다.**

---

# 빠른 실행

터미널마다 하는 일:

| 터미널 | 하는 일 | 언제 다시 띄우나 |
|---|---|---|
| T1 | 컨트롤러 | 토크 ↔ 위치 모드를 바꿀 때, reflex로 멈췄을 때 |
| T2 | 짧은 명령: 충돌 임계값, 자세 이동, K 넣기, 시험 시작·정지 | — |
| T3 | bag 기록 | 시험마다 |
| T4 | probe | 시험마다 |

**모든 터미널 공통 (처음에 한 번씩)**

```bash
source ~/jh_ws/ros2_ws/install/setup.bash
source ~/jw_ws/install/setup.bash
cd ~/jw_ws/src/fr3_husky
```

- jh_ws를 먼저, jw_ws를 나중에 source한다. 순서가 바뀌면 limitRate가 없는 jh_ws franka_hardware가 뜬다.
- 한 번 확인: `ros2 pkg prefix franka_hardware`가 `/home/husky-rcu/jw_ws/install/franka_hardware`여야 한다.

**시험 하나의 흐름 (2절부터 모두 같다)**

1. T3: bag 시작
2. T4: probe 실행. 설정 로그가 나올 때까지 기다린다
3. T2: 복귀 허용치 → 시작 (두 줄을 차례로)
4. T4에 `all trials done; q0 is stable`이 나오면 T4 Ctrl+C → T3 Ctrl+C
5. 기록 표(8절)에 시각과 특이사항을 적는다

- 중간에 멈출 때 (T2):
  ```bash
  ros2 service call /fr3_command_response_probe/stop_probe std_srvs/srv/Trigger {}
  ```
  급하면 비상정지를 누른다.
- 복귀 허용치(`home_position_tolerance_rad 0.025`)는 모든 시험에서 시작 전에 보낸다. K가 낮으면 q0로 돌아올 때 정지마찰로 남는 오차가 커서(K 80이면 7~14 mrad) 기본 0.01 rad에 걸린다(11-26 `r0_P_L`과 같은 이유).

## 0. 세션 준비

- [ ] `df -h ~`가 20 GB 이상인지 본다. 위치 모드 bag은 debug 토픽 때문에 10분에 약 6 GB다.
- [ ] Desk EE가 판(0.1324 kg)인지 본다. 틀리면 hold의 정적 오차 e가 생겨 K-1 기울기의 기준점이 흔들린다.
- [ ] 박스를 치우고 판 주변 10 cm를 비운다. K-2용 고정 물체는 4절에서 놓는다.
- [ ] 비상정지를 손에 둔다. K-1에서 판을 미는 사람과 비상정지를 쥔 사람을 나눈다.
- [ ] 기록 표(8절)에 시작 시각을 적는다.

## 1. 자세와 T1

### 1-1. 듀얼 토크 모드로 양팔 R0

한 팔 launch의 MoveIt은 왼팔을 모르므로, 자세 이동은 듀얼로 한다.

T1:
```bash
ros2 launch fr3_husky_controller fr3_action_controller.launch.py robot_side:=dual load_gripper:=false command_interface:=effort
```

T2 (충돌 임계값):
```bash
ros2 service call /service_server/set_force_torque_collision_behavior franka_msgs/srv/SetForceTorqueCollisionBehavior \
  "{lower_torque_thresholds_nominal: [100.0, 100.0, 100.0, 100.0, 100.0, 80.0, 80.0], upper_torque_thresholds_nominal: [100.0, 100.0, 100.0, 100.0, 100.0, 80.0, 80.0], \
    lower_force_thresholds_nominal: [100.0, 100.0, 100.0, 100.0, 100.0, 100.0], upper_force_thresholds_nominal: [100.0, 100.0, 100.0, 100.0, 100.0, 100.0]}"
```

T2 (R0로 이동):
```bash
ros2 run fr3_husky_task_manager move_to_joint \
  --left-target-positions -0.5236 -0.7854 0.0 -2.3562 0.0 1.5708 0.7854 \
  --right-target-positions 0.5236 -0.7854 0.0 -2.3562 0.0 1.5708 0.7854
```

- 양팔이 멈추면 **T1 Ctrl+C**.

### 1-2. 오른팔 위치 모드

T1:
```bash
ros2 launch fr3_husky_controller fr3_action_controller.launch.py robot_side:=right load_gripper:=false command_interface:=position
```

- 로그 확인:
  - `Configured and activated right_fr3_position_action_controller`
  - `joint position command limitRate: on (FRANKA_JOINT_POSITION_RATE_LIMIT=1), low-pass filter: off` (없으면 jh_ws franka_hardware가 뜬 것. source 순서를 다시 본다)
- 왼팔은 FCI 연결 없이 R0에 그대로 있다.

### 1-3. 충돌 임계값 (T2)

T1을 새로 띄웠으므로 다시 보낸다.
```bash
ros2 service call /service_server/set_force_torque_collision_behavior franka_msgs/srv/SetForceTorqueCollisionBehavior \
  "{lower_torque_thresholds_nominal: [100.0, 100.0, 100.0, 100.0, 100.0, 80.0, 80.0], upper_torque_thresholds_nominal: [100.0, 100.0, 100.0, 100.0, 100.0, 80.0, 80.0], \
    lower_force_thresholds_nominal: [100.0, 100.0, 100.0, 100.0, 100.0, 100.0], upper_force_thresholds_nominal: [100.0, 100.0, 100.0, 100.0, 100.0, 100.0]}"
```

### 1-4. dry run (bag 없이, 로봇 안 움직임)

T4:
```bash
ros2 launch fr3_husky_nn_policy fr3_command_response_probe.launch.py robot:=right launch_controller:=false command_interface:=position \
  dry_run:=true label:=posK_dry "notes:=dry run"
```

T2 (T4에 설정 로그가 나온 뒤):
```bash
ros2 service call /fr3_command_response_probe/start_probe std_srvs/srv/Trigger {}
```

- T4에 `q0 latched: [...]`가 R0 오른팔 값과 몇 mrad 안에서 같고 `[1/21]`이 나오면 T2에서 멈추고 T4 Ctrl+C.
  ```bash
  ros2 service call /fr3_command_response_probe/stop_probe std_srvs/srv/Trigger {}
  ```
- 여기까지 되면 한 팔 launch를 Husky 장착에서 써도 된다.

## 2. K-0: 기본 K를 직접 넣기

### 2-1. K 넣기 (T2, 한 줄씩 보내고 응답을 본다)

```bash
ros2 control switch_controllers --deactivate right_fr3_position_action_controller
```
→ `Successfully switched controllers`

```bash
ros2 service call /service_server/set_joint_stiffness franka_msgs/srv/SetJointStiffness \
  "{joint_stiffness: [3000.0, 3000.0, 3000.0, 2500.0, 2500.0, 2000.0, 2000.0]}"
```
→ **`success=True`** (시각을 적는다)

```bash
ros2 control switch_controllers --activate right_fr3_position_action_controller
```
→ `Successfully switched controllers`

```bash
ros2 control list_controllers | grep position_action_controller
```
→ `active`

- T1에 reflex나 에러가 없어야 한다.

### 2-2. B1 유지 10 s

T3:
```bash
mkdir -p ~/jw_ws/bags/posK && ros2 bag record -o ~/jw_ws/bags/posK/K3000_hold_$(date +%m%d_%H%M%S) \
  /right_fr3/joint_states /right_franka_robot_state_broadcaster/robot_state /policy_joint_command /rosout \
  /right_fr3_position_action_controller/policy_position_debug
```

T4:
```bash
ros2 launch fr3_husky_nn_policy fr3_command_response_probe.launch.py robot:=right launch_controller:=false command_interface:=position \
  dry_run:=false label:=K3000_hold tests:="[hold]" hold_duration_s:=10.0 \
  "notes:=right arm on Husky, plate EE 0.1324 kg, K 3000/2500/2000, pose R0"
```

T2:
```bash
ros2 param set /fr3_command_response_probe home_position_tolerance_rad 0.025
ros2 service call /fr3_command_response_probe/start_probe std_srvs/srv/Trigger {}
```

- 끝나면 T4 Ctrl+C → T3 Ctrl+C.
- T1의 goal 끝 로그: `q_d sync: 0 re-syncs`.

### 2-3. B2 작은 계단 (j4 0.005 rad)

T3:
```bash
mkdir -p ~/jw_ws/bags/posK && ros2 bag record -o ~/jw_ws/bags/posK/K3000_step_small_$(date +%m%d_%H%M%S) \
  /right_fr3/joint_states /right_franka_robot_state_broadcaster/robot_state /policy_joint_command /rosout \
  /right_fr3_position_action_controller/policy_position_debug
```

T4:
```bash
ros2 launch fr3_husky_nn_policy fr3_command_response_probe.launch.py robot:=right launch_controller:=false command_interface:=position \
  dry_run:=false label:=K3000_step_small tests:="[step]" step_amplitudes_rad:="[0.005]" joints:="[4]" \
  "notes:=right arm on Husky, plate EE 0.1324 kg, K 3000/2500/2000, pose R0"
```

T2:
```bash
ros2 param set /fr3_command_response_probe home_position_tolerance_rad 0.025
ros2 service call /fr3_command_response_probe/start_probe std_srvs/srv/Trigger {}
```

- 0.005 rad 계단을 매끄럽게 따라가는지. T1 `q_d lag check`에서 c_{k-1}(A)이 거의 전부여야 한다(한 팔).
- 분석은 lab에서 11-17 밤 `position_hold_H1`·`position_step_small`과 겹쳐 본다. 자유 공간 응답은 K에 둔감해서, 같아도 같은 K라는 증거는 약하다. K 확인은 K-1에서 한다.

## 3. K-1: 손으로 밀어 K 추정 (K 3000)

**원리:** hold에서는 q_d = q0로 고정이다. 판을 천천히 밀면 관절마다 측정 토크 변화 Δτ_J와 오차 e = q0 − q가 같이 생긴다. 내부가 τ = K·e + (중력 등)이면 Δτ_J 대 e 기울기가 K다.

T3:
```bash
mkdir -p ~/jw_ws/bags/posK && ros2 bag record -o ~/jw_ws/bags/posK/K3000_push_$(date +%m%d_%H%M%S) \
  /right_fr3/joint_states /right_franka_robot_state_broadcaster/robot_state /policy_joint_command /rosout \
  /right_fr3_position_action_controller/policy_position_debug
```

T4:
```bash
ros2 launch fr3_husky_nn_policy fr3_command_response_probe.launch.py robot:=right launch_controller:=false command_interface:=position \
  dry_run:=false label:=K3000_push tests:="[hold]" hold_duration_s:=30.0 \
  "notes:=right arm on Husky, plate EE 0.1324 kg, K 3000/2500/2000, pose R0, hand push"
```

T2:
```bash
ros2 param set /fr3_command_response_probe home_position_tolerance_rad 0.025
ros2 service call /fr3_command_response_probe/start_probe std_srvs/srv/Trigger {}
```

**미는 순서 (30 s 안에, 한 방향 2~3 s 밀고 손 떼고 1 s 쉼)**

| 순서 | 방향 | 크기 |
|---|---|---|
| 1~2 | 판을 +x(앞), −x(뒤) | 5~15 N |
| 3~4 | +y(Husky 가운데 쪽), −y | 5~15 N |
| 5~6 | +z(위), −z(아래) | 5~15 N |
| 7~8 | 판을 손목 축으로 비틀기(시계, 반시계) | 손목 j5~j7용, 살살 |

- **정적으로 천천히** 민다. 빠르게 밀면 감쇠 D 항이 섞인다.
- K 3000에서 5 Nm면 e ≈ 1.7 mrad다. 눈으로는 거의 안 움직인다. 세게 밀 필요 없다.
- hold 시간이 끝나면 probe가 q0 복귀를 기다린다. 손을 완전히 뗀다.
- 기록 표에 민 순서와 대략의 세기를 적는다.

**볼 것 (lab에서, probe CSV의 `q`, `tau`(τ_J), `q_cmd`)**
- 기울기가 넣은 K와 맞는가 → 넣은 K가 그대로 쓰인다
- 직선인가, 문턱이 있는가 → 내부 마찰 보상 여부
- 손을 뗀 뒤 e가 0으로 돌아오는가 → 적분 항 여부
- 위치 모드에서 `robot_state`의 `tau_J_d`는 0이다(11-17 밤). 토크는 joint_states effort(τ_J)나 `tau_ext_hat_filtered`로 본다.

## 4. K-2: 누르기 (접촉 강성, K 3000)

**준비:** 판 바로 아래(또는 앞)에 단단히 고정된 물체를 놓고, 판이 **닿기 직전**(1~2 mm)이 되게 한다. 위치 모드에서는 팔을 옮길 수 없으니 물체 쪽 높이를 맞춘다(받침, 블록 쌓기).

### 4-1. j4로 누르기

T3:
```bash
mkdir -p ~/jw_ws/bags/posK && ros2 bag record -o ~/jw_ws/bags/posK/K3000_press_j4_$(date +%m%d_%H%M%S) \
  /right_fr3/joint_states /right_franka_robot_state_broadcaster/robot_state /policy_joint_command /rosout \
  /right_fr3_position_action_controller/policy_position_debug
```

T4:
```bash
ros2 launch fr3_husky_nn_policy fr3_command_response_probe.launch.py robot:=right launch_controller:=false command_interface:=position \
  dry_run:=false label:=K3000_press_j4 tests:="[press]" joints:="[4]" press_direction:=1.0 \
  "notes:=right arm on Husky, plate EE 0.1324 kg, K 3000/2500/2000, pose R0, press on fixed object"
```

T2:
```bash
ros2 param set /fr3_command_response_probe home_position_tolerance_rad 0.025
ros2 service call /fr3_command_response_probe/start_probe std_srvs/srv/Trigger {}
```

- 수준은 0.002 → 0.005 → 0.01 rad이고, 시작 대비 10 Nm를 넘으면 q0로 물러난다(`press guard` 로그). K 3000이면 0.002 rad에서 6 Nm라 **0.005부터는 가드에 걸리는 게 정상이다.** 가드는 올리지 않는다.
- 판이 물체에서 멀어지는 쪽으로 움직였으면(τ 변화가 거의 없음) T4 명령의 `press_direction:=1.0`을 `-1.0`으로 바꿔 다시 한다.

### 4-2. j2로 누르기 (시간이 되면)

4-1과 같고 T3·T4의 이름만 다르다.

T3:
```bash
mkdir -p ~/jw_ws/bags/posK && ros2 bag record -o ~/jw_ws/bags/posK/K3000_press_j2_$(date +%m%d_%H%M%S) \
  /right_fr3/joint_states /right_franka_robot_state_broadcaster/robot_state /policy_joint_command /rosout \
  /right_fr3_position_action_controller/policy_position_debug
```

T4:
```bash
ros2 launch fr3_husky_nn_policy fr3_command_response_probe.launch.py robot:=right launch_controller:=false command_interface:=position \
  dry_run:=false label:=K3000_press_j2 tests:="[press]" joints:="[2]" press_direction:=1.0 \
  "notes:=right arm on Husky, plate EE 0.1324 kg, K 3000/2500/2000, pose R0, press on fixed object"
```

T2:
```bash
ros2 param set /fr3_command_response_probe home_position_tolerance_rad 0.025
ros2 service call /fr3_command_response_probe/start_probe std_srvs/srv/Trigger {}
```

- 끝나면 물체를 치운다.

**볼 것:** K-1 기울기보다 작게 나오면 그 차이가 판·패드·물체의 접촉 강성이다. 박스를 조일 때 실제로 걸리는 강성이 이것이다.

## 5. K-3: K 낮추기 sweep (1000 → 300 → 80)

K마다 5-1~5-6을 한다. T1은 다시 띄우지 않는다. 5-1~5-6은 **K 1000**, 5-7은 **K 300**, 5-8은 **K 80**이다. 명령은 모두 그대로 붙여 넣으면 된다.

### 5-1. K 1000 넣기 (T2, 한 줄씩)

```bash
ros2 control switch_controllers --deactivate right_fr3_position_action_controller
```
```bash
ros2 service call /service_server/set_joint_stiffness franka_msgs/srv/SetJointStiffness \
  "{joint_stiffness: [1000.0, 1000.0, 1000.0, 1000.0, 1000.0, 1000.0, 1000.0]}"
```
→ **`success=True`**, 시각
```bash
ros2 control switch_controllers --activate right_fr3_position_action_controller
```
```bash
ros2 control list_controllers | grep position_action_controller
```
→ `active`

- **K가 낮을수록 팔이 처지는지 본다.** Franka가 중력을 보상하므로 처지면 안 된다. 처지면 바로 멈추고(probe 정지 또는 비상정지) 기록한다.

### 5-2. B1 유지 10 s

T3:
```bash
mkdir -p ~/jw_ws/bags/posK && ros2 bag record -o ~/jw_ws/bags/posK/K1000_hold_$(date +%m%d_%H%M%S) \
  /right_fr3/joint_states /right_franka_robot_state_broadcaster/robot_state /policy_joint_command /rosout \
  /right_fr3_position_action_controller/policy_position_debug
```

T4:
```bash
ros2 launch fr3_husky_nn_policy fr3_command_response_probe.launch.py robot:=right launch_controller:=false command_interface:=position \
  dry_run:=false label:=K1000_hold tests:="[hold]" hold_duration_s:=10.0 \
  "notes:=right arm on Husky, plate EE 0.1324 kg, K 1000 all joints, pose R0"
```

T2:
```bash
ros2 param set /fr3_command_response_probe home_position_tolerance_rad 0.025
ros2 service call /fr3_command_response_probe/start_probe std_srvs/srv/Trigger {}
```

### 5-3. B2 작은 계단 (j4 0.005 rad)

T3:
```bash
mkdir -p ~/jw_ws/bags/posK && ros2 bag record -o ~/jw_ws/bags/posK/K1000_step_small_$(date +%m%d_%H%M%S) \
  /right_fr3/joint_states /right_franka_robot_state_broadcaster/robot_state /policy_joint_command /rosout \
  /right_fr3_position_action_controller/policy_position_debug
```

T4:
```bash
ros2 launch fr3_husky_nn_policy fr3_command_response_probe.launch.py robot:=right launch_controller:=false command_interface:=position \
  dry_run:=false label:=K1000_step_small tests:="[step]" step_amplitudes_rad:="[0.005]" joints:="[4]" \
  "notes:=right arm on Husky, plate EE 0.1324 kg, K 1000 all joints, pose R0"
```

T2:
```bash
ros2 param set /fr3_command_response_probe home_position_tolerance_rad 0.025
ros2 service call /fr3_command_response_probe/start_probe std_srvs/srv/Trigger {}
```

### 5-4. 손으로 밀기 30 s

T3:
```bash
mkdir -p ~/jw_ws/bags/posK && ros2 bag record -o ~/jw_ws/bags/posK/K1000_push_$(date +%m%d_%H%M%S) \
  /right_fr3/joint_states /right_franka_robot_state_broadcaster/robot_state /policy_joint_command /rosout \
  /right_fr3_position_action_controller/policy_position_debug
```

T4:
```bash
ros2 launch fr3_husky_nn_policy fr3_command_response_probe.launch.py robot:=right launch_controller:=false command_interface:=position \
  dry_run:=false label:=K1000_push tests:="[hold]" hold_duration_s:=30.0 \
  "notes:=right arm on Husky, plate EE 0.1324 kg, K 1000 all joints, pose R0, hand push"
```

T2:
```bash
ros2 param set /fr3_command_response_probe home_position_tolerance_rad 0.025
ros2 service call /fr3_command_response_probe/start_probe std_srvs/srv/Trigger {}
```

- 미는 순서는 3절 표와 같다.
- **K가 낮으면 같은 힘에 훨씬 많이 움직인다.** 5 Nm에서 K 1000은 5 mrad, K 300은 17 mrad, **K 80은 62 mrad(판 끝 수 cm)** 다. K 80에서는 1~2 N으로 살살 민다. 목표(q0)와 q 차이가 0.20 rad를 넘으면 probe가 멈춘다(`max_policy_target_delta_rad`).

### 5-5. 계단 ±0.02 / 0.05 rad, 관절 7개 (약 2분)

T3:
```bash
mkdir -p ~/jw_ws/bags/posK && ros2 bag record -o ~/jw_ws/bags/posK/K1000_step_$(date +%m%d_%H%M%S) \
  /right_fr3/joint_states /right_franka_robot_state_broadcaster/robot_state /policy_joint_command /rosout \
  /right_fr3_position_action_controller/policy_position_debug
```

T4:
```bash
ros2 launch fr3_husky_nn_policy fr3_command_response_probe.launch.py robot:=right launch_controller:=false command_interface:=position \
  dry_run:=false label:=K1000_step tests:="[step]" step_amplitudes_rad:="[0.02, 0.05]" \
  "notes:=right arm on Husky, plate EE 0.1324 kg, K 1000 all joints, pose R0"
```

T2:
```bash
ros2 param set /fr3_command_response_probe home_position_tolerance_rad 0.025
ros2 service call /fr3_command_response_probe/start_probe std_srvs/srv/Trigger {}
```

- K 80에서는 정상상태 오차가 F_s/K(7~14 mrad)만큼 남을 수 있다. 그게 보려는 것이다.

### 5-6. 사인 0.5 / 1 / 2 Hz, 관절 7개 (약 3분)

T3:
```bash
mkdir -p ~/jw_ws/bags/posK && ros2 bag record -o ~/jw_ws/bags/posK/K1000_sine_$(date +%m%d_%H%M%S) \
  /right_fr3/joint_states /right_franka_robot_state_broadcaster/robot_state /policy_joint_command /rosout \
  /right_fr3_position_action_controller/policy_position_debug
```

T4:
```bash
ros2 launch fr3_husky_nn_policy fr3_command_response_probe.launch.py robot:=right launch_controller:=false command_interface:=position \
  dry_run:=false label:=K1000_sine tests:="[sine]" sine_frequencies_hz:="[0.5, 1.0, 2.0]" \
  "notes:=right arm on Husky, plate EE 0.1324 kg, K 1000 all joints, pose R0"
```

T2:
```bash
ros2 param set /fr3_command_response_probe home_position_tolerance_rad 0.025
ros2 service call /fr3_command_response_probe/start_probe std_srvs/srv/Trigger {}
```

### 5-7. K 300

5-1~5-6과 같은 순서다. 숫자만 300으로 바뀌었다.

#### 5-7-1. K 300 넣기 (T2, 한 줄씩)

```bash
ros2 control switch_controllers --deactivate right_fr3_position_action_controller
```
```bash
ros2 service call /service_server/set_joint_stiffness franka_msgs/srv/SetJointStiffness \
  "{joint_stiffness: [300.0, 300.0, 300.0, 300.0, 300.0, 300.0, 300.0]}"
```
→ **`success=True`**, 시각
```bash
ros2 control switch_controllers --activate right_fr3_position_action_controller
```
```bash
ros2 control list_controllers | grep position_action_controller
```
→ `active`

- **K가 낮을수록 팔이 처지는지 본다.** Franka가 중력을 보상하므로 처지면 안 된다. 처지면 바로 멈추고(probe 정지 또는 비상정지) 기록한다.

#### 5-7-2. B1 유지 10 s

T3:
```bash
mkdir -p ~/jw_ws/bags/posK && ros2 bag record -o ~/jw_ws/bags/posK/K300_hold_$(date +%m%d_%H%M%S) \
  /right_fr3/joint_states /right_franka_robot_state_broadcaster/robot_state /policy_joint_command /rosout \
  /right_fr3_position_action_controller/policy_position_debug
```

T4:
```bash
ros2 launch fr3_husky_nn_policy fr3_command_response_probe.launch.py robot:=right launch_controller:=false command_interface:=position \
  dry_run:=false label:=K300_hold tests:="[hold]" hold_duration_s:=10.0 \
  "notes:=right arm on Husky, plate EE 0.1324 kg, K 300 all joints, pose R0"
```

T2:
```bash
ros2 param set /fr3_command_response_probe home_position_tolerance_rad 0.025
ros2 service call /fr3_command_response_probe/start_probe std_srvs/srv/Trigger {}
```

#### 5-7-3. B2 작은 계단 (j4 0.005 rad)

T3:
```bash
mkdir -p ~/jw_ws/bags/posK && ros2 bag record -o ~/jw_ws/bags/posK/K300_step_small_$(date +%m%d_%H%M%S) \
  /right_fr3/joint_states /right_franka_robot_state_broadcaster/robot_state /policy_joint_command /rosout \
  /right_fr3_position_action_controller/policy_position_debug
```

T4:
```bash
ros2 launch fr3_husky_nn_policy fr3_command_response_probe.launch.py robot:=right launch_controller:=false command_interface:=position \
  dry_run:=false label:=K300_step_small tests:="[step]" step_amplitudes_rad:="[0.005]" joints:="[4]" \
  "notes:=right arm on Husky, plate EE 0.1324 kg, K 300 all joints, pose R0"
```

T2:
```bash
ros2 param set /fr3_command_response_probe home_position_tolerance_rad 0.025
ros2 service call /fr3_command_response_probe/start_probe std_srvs/srv/Trigger {}
```

#### 5-7-4. 손으로 밀기 30 s

T3:
```bash
mkdir -p ~/jw_ws/bags/posK && ros2 bag record -o ~/jw_ws/bags/posK/K300_push_$(date +%m%d_%H%M%S) \
  /right_fr3/joint_states /right_franka_robot_state_broadcaster/robot_state /policy_joint_command /rosout \
  /right_fr3_position_action_controller/policy_position_debug
```

T4:
```bash
ros2 launch fr3_husky_nn_policy fr3_command_response_probe.launch.py robot:=right launch_controller:=false command_interface:=position \
  dry_run:=false label:=K300_push tests:="[hold]" hold_duration_s:=30.0 \
  "notes:=right arm on Husky, plate EE 0.1324 kg, K 300 all joints, pose R0, hand push"
```

T2:
```bash
ros2 param set /fr3_command_response_probe home_position_tolerance_rad 0.025
ros2 service call /fr3_command_response_probe/start_probe std_srvs/srv/Trigger {}
```

- 미는 순서는 3절 표와 같다. **세기는 3~5 N.**
- **K가 낮으면 같은 힘에 훨씬 많이 움직인다.** 5 Nm에서 K 1000은 5 mrad, K 300은 17 mrad, **K 80은 62 mrad(판 끝 수 cm)** 다. K 80에서는 1~2 N으로 살살 민다. 목표(q0)와 q 차이가 0.20 rad를 넘으면 probe가 멈춘다(`max_policy_target_delta_rad`).

#### 5-7-5. 계단 ±0.02 / 0.05 rad, 관절 7개 (약 2분)

T3:
```bash
mkdir -p ~/jw_ws/bags/posK && ros2 bag record -o ~/jw_ws/bags/posK/K300_step_$(date +%m%d_%H%M%S) \
  /right_fr3/joint_states /right_franka_robot_state_broadcaster/robot_state /policy_joint_command /rosout \
  /right_fr3_position_action_controller/policy_position_debug
```

T4:
```bash
ros2 launch fr3_husky_nn_policy fr3_command_response_probe.launch.py robot:=right launch_controller:=false command_interface:=position \
  dry_run:=false label:=K300_step tests:="[step]" step_amplitudes_rad:="[0.02, 0.05]" \
  "notes:=right arm on Husky, plate EE 0.1324 kg, K 300 all joints, pose R0"
```

T2:
```bash
ros2 param set /fr3_command_response_probe home_position_tolerance_rad 0.025
ros2 service call /fr3_command_response_probe/start_probe std_srvs/srv/Trigger {}
```

- K 80에서는 정상상태 오차가 F_s/K(7~14 mrad)만큼 남을 수 있다. 그게 보려는 것이다.

#### 5-7-6. 사인 0.5 / 1 / 2 Hz, 관절 7개 (약 3분)

T3:
```bash
mkdir -p ~/jw_ws/bags/posK && ros2 bag record -o ~/jw_ws/bags/posK/K300_sine_$(date +%m%d_%H%M%S) \
  /right_fr3/joint_states /right_franka_robot_state_broadcaster/robot_state /policy_joint_command /rosout \
  /right_fr3_position_action_controller/policy_position_debug
```

T4:
```bash
ros2 launch fr3_husky_nn_policy fr3_command_response_probe.launch.py robot:=right launch_controller:=false command_interface:=position \
  dry_run:=false label:=K300_sine tests:="[sine]" sine_frequencies_hz:="[0.5, 1.0, 2.0]" \
  "notes:=right arm on Husky, plate EE 0.1324 kg, K 300 all joints, pose R0"
```

T2:
```bash
ros2 param set /fr3_command_response_probe home_position_tolerance_rad 0.025
ros2 service call /fr3_command_response_probe/start_probe std_srvs/srv/Trigger {}
```

### 5-8. K 80

5-1~5-6과 같은 순서다. 숫자만 80으로 바뀌었다. 가장 무른 단계라 밀기와 계단에서 팔이 크게 움직인다. 비상정지를 손에 둔다.

#### 5-8-1. K 80 넣기 (T2, 한 줄씩)

```bash
ros2 control switch_controllers --deactivate right_fr3_position_action_controller
```
```bash
ros2 service call /service_server/set_joint_stiffness franka_msgs/srv/SetJointStiffness \
  "{joint_stiffness: [80.0, 80.0, 80.0, 80.0, 80.0, 80.0, 80.0]}"
```
→ **`success=True`**, 시각
```bash
ros2 control switch_controllers --activate right_fr3_position_action_controller
```
```bash
ros2 control list_controllers | grep position_action_controller
```
→ `active`

- **K 80은 토크 모드 Kp와 같은 값이다. 팔이 처지는지 특히 잘 본다.** Franka가 중력을 보상하므로 처지면 안 된다. 처지면 바로 멈추고(probe 정지 또는 비상정지) 기록한다.

#### 5-8-2. B1 유지 10 s

T3:
```bash
mkdir -p ~/jw_ws/bags/posK && ros2 bag record -o ~/jw_ws/bags/posK/K80_hold_$(date +%m%d_%H%M%S) \
  /right_fr3/joint_states /right_franka_robot_state_broadcaster/robot_state /policy_joint_command /rosout \
  /right_fr3_position_action_controller/policy_position_debug
```

T4:
```bash
ros2 launch fr3_husky_nn_policy fr3_command_response_probe.launch.py robot:=right launch_controller:=false command_interface:=position \
  dry_run:=false label:=K80_hold tests:="[hold]" hold_duration_s:=10.0 \
  "notes:=right arm on Husky, plate EE 0.1324 kg, K 80 all joints, pose R0"
```

T2:
```bash
ros2 param set /fr3_command_response_probe home_position_tolerance_rad 0.025
ros2 service call /fr3_command_response_probe/start_probe std_srvs/srv/Trigger {}
```

#### 5-8-3. B2 작은 계단 (j4 0.005 rad)

T3:
```bash
mkdir -p ~/jw_ws/bags/posK && ros2 bag record -o ~/jw_ws/bags/posK/K80_step_small_$(date +%m%d_%H%M%S) \
  /right_fr3/joint_states /right_franka_robot_state_broadcaster/robot_state /policy_joint_command /rosout \
  /right_fr3_position_action_controller/policy_position_debug
```

T4:
```bash
ros2 launch fr3_husky_nn_policy fr3_command_response_probe.launch.py robot:=right launch_controller:=false command_interface:=position \
  dry_run:=false label:=K80_step_small tests:="[step]" step_amplitudes_rad:="[0.005]" joints:="[4]" \
  "notes:=right arm on Husky, plate EE 0.1324 kg, K 80 all joints, pose R0"
```

T2:
```bash
ros2 param set /fr3_command_response_probe home_position_tolerance_rad 0.025
ros2 service call /fr3_command_response_probe/start_probe std_srvs/srv/Trigger {}
```

#### 5-8-4. 손으로 밀기 30 s

T3:
```bash
mkdir -p ~/jw_ws/bags/posK && ros2 bag record -o ~/jw_ws/bags/posK/K80_push_$(date +%m%d_%H%M%S) \
  /right_fr3/joint_states /right_franka_robot_state_broadcaster/robot_state /policy_joint_command /rosout \
  /right_fr3_position_action_controller/policy_position_debug
```

T4:
```bash
ros2 launch fr3_husky_nn_policy fr3_command_response_probe.launch.py robot:=right launch_controller:=false command_interface:=position \
  dry_run:=false label:=K80_push tests:="[hold]" hold_duration_s:=30.0 \
  "notes:=right arm on Husky, plate EE 0.1324 kg, K 80 all joints, pose R0, hand push"
```

T2:
```bash
ros2 param set /fr3_command_response_probe home_position_tolerance_rad 0.025
ros2 service call /fr3_command_response_probe/start_probe std_srvs/srv/Trigger {}
```

- 미는 순서는 3절 표와 같다. **세기는 1~2 N, 판 끝이 수 cm 움직인다.**
- **K가 낮으면 같은 힘에 훨씬 많이 움직인다.** 5 Nm에서 K 1000은 5 mrad, K 300은 17 mrad, **K 80은 62 mrad(판 끝 수 cm)** 다. K 80에서는 1~2 N으로 살살 민다. 목표(q0)와 q 차이가 0.20 rad를 넘으면 probe가 멈춘다(`max_policy_target_delta_rad`).

#### 5-8-5. 계단 ±0.02 / 0.05 rad, 관절 7개 (약 2분)

T3:
```bash
mkdir -p ~/jw_ws/bags/posK && ros2 bag record -o ~/jw_ws/bags/posK/K80_step_$(date +%m%d_%H%M%S) \
  /right_fr3/joint_states /right_franka_robot_state_broadcaster/robot_state /policy_joint_command /rosout \
  /right_fr3_position_action_controller/policy_position_debug
```

T4:
```bash
ros2 launch fr3_husky_nn_policy fr3_command_response_probe.launch.py robot:=right launch_controller:=false command_interface:=position \
  dry_run:=false label:=K80_step tests:="[step]" step_amplitudes_rad:="[0.02, 0.05]" \
  "notes:=right arm on Husky, plate EE 0.1324 kg, K 80 all joints, pose R0"
```

T2:
```bash
ros2 param set /fr3_command_response_probe home_position_tolerance_rad 0.025
ros2 service call /fr3_command_response_probe/start_probe std_srvs/srv/Trigger {}
```

- K 80에서는 정상상태 오차가 F_s/K(7~14 mrad)만큼 남을 수 있다. 그게 보려는 것이다.

#### 5-8-6. 사인 0.5 / 1 / 2 Hz, 관절 7개 (약 3분)

T3:
```bash
mkdir -p ~/jw_ws/bags/posK && ros2 bag record -o ~/jw_ws/bags/posK/K80_sine_$(date +%m%d_%H%M%S) \
  /right_fr3/joint_states /right_franka_robot_state_broadcaster/robot_state /policy_joint_command /rosout \
  /right_fr3_position_action_controller/policy_position_debug
```

T4:
```bash
ros2 launch fr3_husky_nn_policy fr3_command_response_probe.launch.py robot:=right launch_controller:=false command_interface:=position \
  dry_run:=false label:=K80_sine tests:="[sine]" sine_frequencies_hz:="[0.5, 1.0, 2.0]" \
  "notes:=right arm on Husky, plate EE 0.1324 kg, K 80 all joints, pose R0"
```

T2:
```bash
ros2 param set /fr3_command_response_probe home_position_tolerance_rad 0.025
ros2 service call /fr3_command_response_probe/start_probe std_srvs/srv/Trigger {}
```

### 5-9. 볼 것 (lab)

- 계단 정상상태 오차가 F_s/K만큼 남으면 내부 제어기가 마찰을 보상하지 않는다.
- K 80 결과를 토크 모드(Kp 80, Kd 4)의 같은 profile(11-26 `r0_P_R` 계단·사인)과 겹친다. 거의 같으면 내부가 PD 모양이다.
- Isaac 재생(`replay_position_probe_isaac.py`)으로 K는 넣은 값으로 고정하고 D만 맞춘다. 여러 K의 D로 D(K)를 본다.
- 20 Hz 대역 가속도(`analyze_position_jitter_bands.py`와 같은 방법): K를 낮추면 추종기 잔여 떨림이 걸러지는지.

## 6. 끝

### 6-1. K 되돌리기 (T2, 한 줄씩)

```bash
ros2 control switch_controllers --deactivate right_fr3_position_action_controller
```
```bash
ros2 service call /service_server/set_joint_stiffness franka_msgs/srv/SetJointStiffness \
  "{joint_stiffness: [3000.0, 3000.0, 3000.0, 2500.0, 2500.0, 2000.0, 2000.0]}"
```
```bash
ros2 control switch_controllers --activate right_fr3_position_action_controller
```

### 6-2. B2 한 번 더

T3:
```bash
mkdir -p ~/jw_ws/bags/posK && ros2 bag record -o ~/jw_ws/bags/posK/Kback_step_small_$(date +%m%d_%H%M%S) \
  /right_fr3/joint_states /right_franka_robot_state_broadcaster/robot_state /policy_joint_command /rosout \
  /right_fr3_position_action_controller/policy_position_debug
```

T4:
```bash
ros2 launch fr3_husky_nn_policy fr3_command_response_probe.launch.py robot:=right launch_controller:=false command_interface:=position \
  dry_run:=false label:=Kback_step_small tests:="[step]" step_amplitudes_rad:="[0.005]" joints:="[4]" \
  "notes:=right arm on Husky, plate EE 0.1324 kg, K back to 3000/2500/2000, pose R0"
```

T2:
```bash
ros2 param set /fr3_command_response_probe home_position_tolerance_rad 0.025
ros2 service call /fr3_command_response_probe/start_probe std_srvs/srv/Trigger {}
```

- 2-3과 같은 응답이면 끝이다.

### 6-3. 정리

T1 Ctrl+C. 다음에 토크 모드로 쓸 때는 T1을 effort로 새로 띄운다.

---

# 상세

## 7. 결과 옮기기 (로봇 PC → 5070)

11-26과 같은 방법이다. 로봇 PC에 tar를 만들지 않고 rsync로 바로 보낸다. 날짜(`261201` 등)와 5070 받을 경로는 그날 맞춘다.

```bash
tmux new -s xfer
```
```bash
D=dyros@147.46.148.135
SSH="ssh -p 50020 -o ControlMaster=auto -o ControlPath=$HOME/.ssh/cm-%r@%h:%p -o ControlPersist=30m"
$SSH $D echo ok
```
→ 비밀번호 한 번, `ok`
```bash
rsync -av --partial --progress -e "$SSH" ~/jw_ws/bags/posK/ $D:/home/dyros/bags/posK_261201/
rsync -av -e "$SSH" ~/jw_ws/src/fr3_husky/data/command_response/real/261201_*_right_K* $D:<5070 받을 경로>/probe_runs/
```
```bash
rsync -av --partial -e "$SSH" ~/jw_ws/bags/posK/ $D:/home/dyros/bags/posK_261201/
```
→ 옮기는 파일이 0개면 다 간 것이다. 그 뒤에만 로봇 PC bag을 지운다.

## 8. 기록 표

세션: 날짜 ______, 시작 ______, Desk EE ______ kg, 미는 사람 ______

| # | label | K | 시작 | 끝 | 결과 | 메모 (K 넣기 응답, 처짐, reflex, 민 순서·세기, press guard) |
|---|---|---|---|---|---|---|
| 1-4 | posK_dry | – | | | | |
| 2-2 | K3000_hold | 3000/2500/2000 | | | | |
| 2-3 | K3000_step_small | 3000/2500/2000 | | | | |
| 3 | K3000_push | 3000/2500/2000 | | | | |
| 4-1 | K3000_press_j4 | 3000/2500/2000 | | | | |
| 4-2 | K3000_press_j2 | 3000/2500/2000 | | | | |
| 5 | K1000_hold / step_small / push / step / sine | 1000 | | | | |
| 5 | K300_hold / step_small / push / step / sine | 300 | | | | |
| 5 | K80_hold / step_small / push / step / sine | 80 | | | | |
| 6-2 | Kback_step_small | 3000/2500/2000 | | | | |

## 문제 생길 때

| 증상 | 조치 |
|---|---|
| K 넣기에서 `success=False`, `command exception error` | 컨트롤러가 아직 제어 중이다. `ros2 control list_controllers`로 `right_fr3_position_action_controller`가 `inactive`인지 보고, inactive일 때 서비스만 다시 보낸 뒤 `--activate`. 그래도 안 되면 T1 로그의 libfranka 메시지를 적고 멈춘다(K를 넣을 수 없으면 이 세션은 의미가 없다) |
| `switch_controllers` 실패 | 이름을 `ros2 control list_controllers`로 확인한다. Humble은 `--activate`/`--deactivate`를 쓴다 |
| 활성화 직후 reflex (`joint_motion_generator_acceleration_discontinuity`가 47 ms마다 반복) | 11-30 고침 전 빌드다(위 "K 넣는 방법"). `fr3_husky_controller`를 다시 빌드했는지 본다. 고친 빌드에서도 나면 시각을 적고(아래 명령) T1을 다시 띄운 뒤 1-3 임계값. 그 K는 넣지 말고 멈춘다 |
| K 80에서 팔이 처짐 | 바로 멈춘다. Desk EE 설정을 확인한다. 처짐 크기와 관절을 적는다 |
| probe `timed out waiting for the q0 return to settle` | 복귀 허용치(`home_position_tolerance_rad 0.025`)를 빠뜨렸다. probe를 다시 띄워 허용치 → 시작 |
| probe가 밀기 중 `max_policy_target_delta_rad` 로그로 멈춤 | 너무 세게 밀었다(0.20 rad 넘음). K가 낮을수록 살살 민다 |
| T4 `robot reflex or control restart (...)` | reflex 또는 자동 복구. 팔은 그 자리에 멈춘다. 다시 하려면 T1을 다시 띄우고 1-3 임계값 → 그 K 넣기 → 해당 시험부터 |
| `Reject: not available on the position command interface` | 위치 모드에서 move_to_joint를 불렀다. 자세 이동은 1-1처럼 듀얼 토크 모드에서 한다 |
| `set_joint_stiffness` 서비스가 없음 | `ros2 service list \| grep -i stiffness`로 이름을 찾는다. jh_ws franka_hardware가 떴는지도 본다(source 순서) |

reflex 종류 보기:
```bash
find ~/.ros/log -maxdepth 1 -name "ros2_control_node_*.log" -newermt "<시작 시각>" -exec grep -Hn "reflex" {} +
```

나머지 위치 모드 증상(`q_d sync`, `q_d lag check`, limitRate 경고)은 [fr3_command_response_probe_experi_step.md](fr3_command_response_probe_experi_step.md) "문제 생길 때"와 같다.
