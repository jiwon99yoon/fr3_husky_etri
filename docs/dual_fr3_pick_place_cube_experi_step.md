# dual FR3 큐브 pick-and-place 실로봇 실험 순서 (2026-11-09)

오른손(Franka hand + UMI 팁)으로 책상 위에 세워 둔 큐브를 위에서 집는다. 목표 위치에 세워 놓고, 손을 뗀 뒤 위로 올린다.
왼팔은 ready 자세로 서 있다(정책이 움직이지 않음).

노드 계약과 export는 [../fr3_husky_nn_policy/README.md](../fr3_husky_nn_policy/README.md)의 "PickPlaceCube" 절에 있다.
학습 기록은 dual_fr3_lab `docs/dual_fr3_pick_place_cube.md`에 있다.

![시험 쌍 배치](figures/pick_place_cube_layout.png)

![학습 영역 (책상 앞 모서리·가운데 선 기준 mm)](figures/pick_place_cube_area.png)

그림 다시 그리기 (dual_fr3_lab):

```bash
python scripts/tools/draw_pick_place_layout.py --out ~/etri_ws/src/fr3_husky_etri/docs/figures/pick_place_cube_layout.png
python scripts/tools/draw_pick_place_area.py --out ~/etri_ws/src/fr3_husky_etri/docs/figures/pick_place_cube_area.png
```

## 정책 (`fr3_husky_nn_policy/models/`)

| 파일 | 학습 | sim 결과 (결정적, DR 켬, 256 env) |
|---|---|---|
| `dual_fr3_pick_place_cube_gripper_busy_model4000.npz` (**기본**) | 5070 `release_goalfix_5070` model_4000 | 234~235/256 (약 92 %), 첫 성공 중앙 2.9 s. 손가락-책상 접촉 > 1 N은 139/256 env, 최대 62 N |
| `dual_fr3_pick_place_cube_critic_plus_model4749.npz` | 4090 `release_goalfix_critic_plus_4090` model_4749 | 188/256 (73 %), 첫 성공 중앙 2.7 s. 손가락-책상 접촉 53/256 env, 최대 67 N. 쥘 때 손가락 끝 중앙이 책상 위 3.9 cm (목표 5 cm) |
| `dual_fr3_pick_place_cube_inflight_tight15_ft42_model7998.npz` (12-08, **38D**) | 5070 `settledr_tight15_ft42_5070` model_7998 | 실물 배치 범위만, 실측 그리퍼·비전 지연에서 125/128 (98 %). 느린 시작 지연 0.9~1.5 s 126/128. 실행은 6절 |
| `dual_fr3_pick_place_cube_inflight_fastonset_model9997.npz` (12-08, **38D**, 예비) | 5070 `fastonset_ft42_5070` model_9997 (7998에서 시작 지연 DR 0.1~0.9 s로 2000 iter) | 실측 128/128, 시작 지연 0~0.2 s 119/128 (7998은 47). 대신 쥘 때 큐브 기울기 10~16° (7998 3°), 손가락-책상 접촉 최대 97 N. 실물 시작 지연이 0.3 s 밑일 때만 |

- 두 모델은 actor가 같다(관측 37 → 행동 8, tanh). CriticPlus는 critic 입력만 더 받는다. 그래서 같은 노드에서 `model_path`만 바꿔 돌린다.
- 각 npz 옆의 같은 이름 `.yaml`에 출처 체크포인트의 sha256, 관측·행동 계약, 학습 범위, DR, sim 결과가 있다.
- **model_4000부터 시험한다.** 성공률이 훨씬 높다. 4749는 책상에 닿는 횟수는 적지만, 닿을 때 최대 힘은 비슷하다.
- sim과 대조했다(model_4000, 32 env × 279 step). 노드 코드로 만든 관측과 sim 관측의 차이는 최대 2e-6이다(FK TCP 포함). npz와 torch 정책의 행동 차이는 최대 5e-5다.

### 관측과 행동

| 번호 | 관측 | 실로봇 출처 |
|---|---|---|
| 0~6 | 오른팔 q − ready | `/dual_fr3/joint_states` |
| 7 | `right_fr3_finger_joint1` (절대값, sim은 0.25~0.38 s마다 갱신) | `/right_franka_gripper/joint_states` |
| 8~14 | 오른팔 qdot | `/dual_fr3/joint_states` |
| 15~17 | 큐브 중심 (base) | 비전 `/cube_tf` (+ `object_position_offset_m`) |
| 18~21 | 큐브 quat xyzw. z축 90° 대칭을 접어 yaw ±45°, w ≥ 0 | 비전 |
| 22~24 | 큐브 − TCP (base) | 비전 − FK TCP (link7 + 0.2844 m) |
| 25~27 | 목표 큐브 중심 (z 0.395 고정) | `goal_xy_m` |
| 28~35 | 이전 행동 8 | 노드 |
| 36 | 그리퍼 진행 중 (goal을 보낸 뒤 result까지 1) | 노드 |

- 팔: q_target = q + clip(0.1·a, ±0.1 rad)을 학습 관절 한계로 자른다. 20 Hz, Isaac PD(`isaac_relative_control`).
- 그리퍼: a[7] < 0이면 닫기(grasp, 30 N, 0.1 m/s), 0 이상이면 열기(Move 0.08 m)다. 히스테리시스는 없다.
  - 한 번에 하나만 보낸다. 진행 중에 바뀐 요청은 result 뒤에 마지막 것만 보낸다.
  - sim 그리퍼도 같게 학습했다: 명령 지연 0.45~0.9 s, 0.1 m/s, 끝 확인 0.3~0.4 s(11-08 실측 반영).
- 큐브 마커가 손에 가려 끊겨도 세션은 계속하고 마지막 pose를 쓴다(sim도 0~3 step 지연과 끊김 유지로 학습). 작업 영역 밖 pose는 버린다.

### 큐브 lift(Sim2Real-100Hz)와 같은 것, 다른 것

| | 큐브 lift | pick-and-place |
|---|---|---|
| 손끝 | 기본 Franka 팁 | **UMI 팁** (TCP가 link7에서 0.2844 m) |
| 큐브·비전 | 50×50×100 mm, `/cube_tf` | 같음 |
| 큐브 방향 | 관측 안 함, yaw 0만 | **quat 관측**, yaw ±45° 학습 (90° 대칭이라 아무 방향이나 됨) |
| 목표 | 공중 xyz | 책상 위 xy (z는 선 큐브 높이 0.395) |
| 그리퍼 | 히스테리시스 0.1 | 0, 진행 중 비트 관측 |
| 끝 | 8 s | 성공이 0.5 s 유지되면 정지, 아니면 14 s |
| 비전 끊김 | 0.2 s 넘으면 세션 정지 | 마지막 pose 유지 |

## 배치

캐비닛 75 cm 책상을 쓰고, 수납장은 치운다.

| | 값 (base = 두 link0 가운데의 팔 장착면, m) |
|---|---|
| 책상 윗면 | **base z 0.345** (실물 바닥에서 약 0.725 m, [dual_fr3_cabinet_book_layout_75cm.md](dual_fr3_cabinet_book_layout_75cm.md)) |
| 책상 (600 × 1000 mm) | **앞 모서리 x 0.40**, x 0.40~1.00, y −0.50~+0.50 (가운데 y 0) |
| 오른팔 link0 | (0, −0.215, 0), yaw −30° |
| 큐브 시작·목표 영역 | x 0.45~0.65, y −0.45~+0.05, 오른팔 link0 축에서 0.62 m 안 |
| 시작 ↔ 목표 거리 | 0.10 m 이상 |
| 큐브 | 50 × 50 × 100 mm, 세워서. 실물 90 g (학습 0.07~0.10 kg, 정지 마찰 0.4~1.2) |

- y > 0.05는 왼팔 ready 자세의 손(y +0.175~+0.255, z 0.53)이 막는다. 학습하지 않았다.
- 책상 높이 DR은 ±1 cm였다. 노드 시작 검사는 큐브 중심 z 0.395 ± 0.03까지 받지만, **±1 cm 안으로 맞춘다.**

## 실물에서 먼저 확인할 것 (첫 command 전에 한 번)

| 항목 | sim 값 | 확인 방법 | 다르면 |
|---|---|---|---|
| UMI 팁으로 큐브를 30 N으로 쥐었을 때 `right_fr3_finger_joint1` | 0.0234 | 큐브를 손으로 손가락 사이에 두고 grasp → `ros2 topic echo /right_franka_gripper/joint_states` | 관측 7이 달라진다. 노드에서 보정하거나 재학습 |
| 다 열었을 때 `right_fr3_finger_joint1` | 0.04 | Move 0.08 뒤 같은 토픽 | 위와 같음 |
| link7 → 손가락 끝 중앙 TCP | z 0.2844 m | 자로 잼 (캐비닛 FK 노드도 같은 값) | `tcp_offset_position_m` |
| 책상 윗면 높이 | base z 0.345 | 큐브를 세워 두고 `/cube_tf` z가 **0.395 ± 0.01**인지 | 책상 높이. 비전이 일정하게 높으면 `object_position_offset_m` |
| 오른팔 장착 | (0, −0.215, 0), yaw −30° | 첫 shadow 세션 `metadata.json`의 `right_link0_mount_base` | TF/URDF 확인. 노드는 FK와 TF의 link7만 비교하고, 장착 위치 자체는 sim과 비교하지 않는다 |
| ready 자세 | 학습 ±0.05 rad | `move_to_joint` 뒤 그대로 | 노드는 0.2 rad까지 받지만 ±0.05 안으로 맞춘다 |

### 그리퍼 실측 (2026-11-09, 오른손 UMI 팁, 실제 큐브를 손으로 받침, 30 N · 0.1 m/s, 10회)

`data/gripper_latency/20261109_125538_KST` (`gripper_latency_probe --force 30 --epsilon 0.08 --grasp-width 0.0 --open-width 0.08`).

| | 실측 | sim |
|---|---|---|
| 큐브를 쥔 `finger_joint1` | **0.0235** (폭 46.9~47.7 mm) | 0.0234 — 맞음 |
| 다 연 `finger_joint1` | **0.0375~0.0378** (폭 75.0~75.5 mm) | 0.04 — 관측 7이 2.3 mm 작음 |
| grasp: send → 손가락 움직임 | 0.5~0.7 s | 0.45~0.9 s |
| grasp: send → 큐브에 닿음 | 0.75~0.95 s | |
| **grasp: send → result (obs 36 = 1)** | **2.05 s (1.93~2.30)**. 닿은 뒤 1.1~1.2 s 더 기다림 | 약 1.0~1.6 s (끝 확인 0.3~0.4 s) |
| open(큐브에서): send → 움직임 / result | 0.6 s / 1.22 s (1.20~1.31) | 지연 + 이동 + 0.3~0.4 s |
| 폭 값 갱신 | 0.20 s (토픽 11.4 Hz) | 0.25~0.38 s |

- grasp가 물체를 쥐면 result까지 닿은 뒤 약 1.1 s를 더 쓴다(빈 손 grasp의 settle은 0.3~0.4 s였다). 실물에서 obs 36이 sim보다 0.5~1 s 길게 1로 남는다.
- 표의 `speed`·`onset` 열은 이동 거리가 28 mm로 짧아(폭 갱신 1~2번) 믿기 어렵다. 위 시각은 `widths.csv`의 폭 변화 시점에서 읽었다.

## 시험 쌍

model_4000의 sim 결과(쌍마다 32 env, 결정적, DR 켬)다. 처음에는 **A**부터 한다.

| 쌍 | 큐브 시작 (x, y, yaw) | 목표 `goal_xy_m` | 거리 | sim 성공 |
|---|---|---|---|---|
| A | (0.50, −0.30, 0°) | [0.55, −0.10] | 21 cm | 30/32 |
| B | (0.55, −0.10, 0°) | [0.50, −0.30] | 21 cm | 31/32 |
| C | (0.50, −0.15, 0°) | [0.58, −0.35] | 22 cm | 27/32 |
| D | (0.58, −0.35, 0°) | [0.50, −0.15] | 22 cm | 30/32 |
| E | (0.50, −0.40, 0°) | [0.50, −0.25] | 15 cm | 31/32 |
| F | (0.55, −0.25, +30°) | [0.50, 0.00] | 25 cm | 32/32 |
| G | (0.55, −0.25, −30°) | [0.58, −0.40] | 15 cm | 29/32 |

- yaw는 큐브 면이 base x축과 이루는 각이다. +는 위에서 보아 반시계다.
- 왼쪽(y 큰 쪽)에서 오른쪽으로 길게(약 33 cm) 옮기는 쌍은 sim 84 %로 떨어진다. 위 쌍이 된 뒤에 시험한다.

## 0. 준비 (한 번)

1. 이 PC의 변경을 로봇 PC 작업공간(`~/jw_ws/src/fr3_husky`)에 받는다(git pull).
2. 빌드한다.
   ```bash
   cd ~/jw_ws && colcon build --symlink-install --packages-select fr3_husky_nn_policy && source install/setup.bash
   ```
3. 손끝이 **UMI 팁**인지 확인한다(큐브 lift 때 기본 팁으로 바꿨다면 다시 바꾼다).
4. 수납장을 치우고 책상만 둔다. 앞 모서리 x 0.40, 윗면 base z 0.345.

**모든 터미널 공통**

```bash
source ~/jw_ws/install/setup.bash
cd ~/jw_ws/src/fr3_husky
```

## 1. 터미널 1: 제어기 + 정책 노드 (shadow)

```bash
ros2 launch fr3_husky_nn_policy dual_fr3_pick_place_cube_policy.launch.py shadow_mode:=true launch_move_group:=true \
  goal_xy_m:="[0.55, -0.10]"
```

- 기본 모델은 model_4000이다. 4749는 `model_path`만 바꾼다.
  ```bash
  ros2 launch fr3_husky_nn_policy dual_fr3_pick_place_cube_policy.launch.py shadow_mode:=true launch_move_group:=true \
    goal_xy_m:="[0.55, -0.10]" \
    model_path:=$PWD/fr3_husky_nn_policy/models/dual_fr3_pick_place_cube_critic_plus_model4749.npz
  ```
- 그리퍼 action server(`load_gripper`)는 launch가 항상 켠다. 비전 토픽 기본은 `object_pose_topic:=/cube_tf`다.
- 로그 확인: `Loaded ...model4000.npz (37->8 ...)`, `mode=SHADOW`.
- RViz (`~/goal_marker` 목표, `~/cube_marker` 정책이 보는 큐브, `~/range_markers` 학습 영역): 목표가 범위 밖이면 빨강이다.

## 2. 터미널 2: 비전

큐브 lift와 같은 비전 노드(`/cube_tf`)를 띄운다.

```bash
ros2 topic hz /cube_tf
ros2 topic echo /cube_tf --once      # 세운 큐브면 base z ≈ 0.395
```

- RViz의 정책 큐브가 실제 큐브와 겹쳐야 한다.
- z가 0.445 근처면 큐브 중심이 아니라 마커 윗면 pose를 내는 것이다. 비전을 고치거나 `object_position_offset_m:="[0.0, 0.0, -0.05]"`를 준다.

## 3. 터미널 3: ready 자세, 그리퍼 열기, 큐브 놓기

```bash
ros2 run fr3_husky_task_manager move_to_joint        # 기본값이 학습 ready 자세 (오른팔 0.5236 -0.7854 0 -2.3562 0 1.5708 0.7854)
ros2 action send_goal /right_franka_gripper/move franka_msgs/action/Move "{width: 0.08, speed: 0.1}"
```

큐브를 시험 쌍의 시작 위치에 세운다.

## 4. 터미널 4: 목표 → shadow 시작

```bash
ros2 param set /ppo_pickplace_cube_policy_node goal_xy_m "[0.55, -0.10]"     # IDLE일 때만, 범위 밖이면 거부
ros2 service call /ppo_pickplace_cube_policy_node/start_policy std_srvs/srv/Trigger {}
ros2 service call /ppo_pickplace_cube_policy_node/stop_policy std_srvs/srv/Trigger {}   # 멈출 때 (따로 보낸다)
```

- shadow에서는 명령을 보내지 않는다. 14 s 동안 추론과 로그만 남기고, 그리퍼는 `would_send` 이벤트로만 남는다.
- 로봇이 움직이지 않으니 정책은 매 step 같은 관측을 본다. 확인할 것:
  - 첫 몇 step의 관측(큐브 위치·quat, 큐브 − TCP, 목표)이 실제 배치와 맞는지
  - 행동이 한쪽으로 꽉 차(±1) 있지 않은지
  - `metadata.json`의 `right_link0_mount_base`
- 터미널 1에 `FK vs TF right link7: x.xx mm`가 나온다(3 mm 넘으면 거부).

시작이 거부되면 메시지대로 고친다.

| 메시지 | 고칠 것 |
|---|---|
| `cube (...) outside the trained x (0.45, 0.65), y (-0.45, 0.05)` / `... m from the right link0 axis` | 큐브 위치 (±1 cm까지 받음) |
| `cube centre z ... is not a standing cube` | 책상 높이, 또는 비전이 마커 pose를 냄(0.445 근처) |
| `cube tilt ... deg (> 20): stand it upright` | 큐브를 세운다 |
| `goal is ... m from the cube (trained >= 0.1 m)` | 목표나 큐브를 옮긴다 |
| `right arm is not at the training ready pose` | `move_to_joint` |
| `open the right gripper first` | 3번의 Move |
| `waiting for the cube pose` / `cube pose is stale (marker not visible?)` | 비전 노드, 마커 가림 |
| `FK link7 is ... mm from TF link7` | URDF·TF 확인 |
| `franka gripper grasp/move action servers are not ready` | 그리퍼 노드가 떴는지 |

## 5. 명령 모드

터미널 1을 끄고 `shadow_mode:=false`로 다시 띄운다. **비상정지를 손에 둔다.**

```bash
ros2 launch fr3_husky_nn_policy dual_fr3_pick_place_cube_policy.launch.py shadow_mode:=false launch_move_group:=true \
  goal_xy_m:="[0.55, -0.10]"
```

시도마다 3번(ready, 그리퍼 열기, 큐브 세우기) → 4번(목표, start)을 반복한다.

- **끝나는 때**
  - 성공이 0.5 s 이어지면 노드가 컨트롤러 goal을 멈추고 팔은 그 자세로 선다(`stop_on_success_s`, 0이면 끔).
  - 그 밖에는 14 s, `stop_policy`, joint state 끊김, 추론 실패, 그리퍼 goal 거부일 때 멈춘다.
  - 성공 판정은 sim 성공 단계와 같다: 큐브-목표 xy 2.5 cm 안, 손가락 끝이 큐브 윗면보다 3 cm 위, 큐브 pose가 0.2 s 안에 들어온 값.
- **성공 뒤 그리퍼 재닫기**: 두 모델 모두 큐브를 놓은 뒤 공중에서 그리퍼를 다시 닫는다.
  - model_4000은 성공 약 0.1 s 뒤, 4749는 성공한 순간에 이미 닫기 요청 중이다.
  - sim에서는 손이 큐브 위에 떠 있어 성공이 14 s까지 유지됐다. 그래서 그리퍼 열림(`released`)은 성공 조건에서 뺐고, 값만 남긴다.
  - 노드가 멈춰도 그리퍼는 그 상태로 둔다. 다음 시도 전에 3번의 Move로 연다.
- **속도**: 관절이 sim처럼 최대 약 2 rad/s로 움직인다(행동이 한 step에 0.1 rad까지). Isaac PD 모드에서는 `joint_velocity_scale`·`max_actuator_step_rad`가 속도를 바꾸지 않는다.
- **낮게 쥐기**: 두 모델 모두 책상 가까이 내려가 쥔다(4749 손가락 끝 중앙이 책상 위 3.9 cm, 학습 목표 5 cm, 하한 3 cm). sim에서도 손가락이 책상에 닿는 env가 있었다(최대 60 N대). 처음 몇 번은 손가락과 책상 사이를 지켜본다.
- 목표 바꾸기: 세션이 끝난 IDLE에서 `ros2 param set ... goal_xy_m`. 다음 start부터 적용된다.

### 5-1. 터미널 5: 시도마다 rosbag (명령 모드)

20 Hz `trace.csv`로는 팔 명령 → 움직임 지연(1 kHz)과 손가락이 책상을 누른 힘을 볼 수 없다. 그래서 명령 모드의 **시도마다** bag을 따로 남긴다(11-09 세션은 bag이 없다).

처음 한 번: 토픽이 다 있는지 본다.

```bash
source ~/jw_ws/install/setup.bash
ros2 topic list --include-hidden-topics | grep -E '^/(dual_fr3/joint_states|right_franka_robot_state_broadcaster/robot_state|right_franka_gripper/(joint_states|grasp/_action/status|move/_action/status)|policy_joint_command|cube_tf|rosout)$'
ros2 topic hz /right_franka_robot_state_broadcaster/robot_state    # 약 1000 Hz면 Ctrl+C
```

7줄이 나와야 한다. 빠진 것이 있으면 그 노드(제어기, 그리퍼, 비전)를 확인한다.

시도마다: 3번(ready, 그리퍼 열기, 큐브 세우기)이 끝나면 **start_policy 전에** 아래를 켠다.

```bash
mkdir -p ~/jw_ws/bags/pickplace_cube && ros2 bag record --include-hidden-topics -o ~/jw_ws/bags/pickplace_cube/cube_pp_$(date +%m%d_%H%M%S) \
  /dual_fr3/joint_states /right_franka_robot_state_broadcaster/robot_state \
  /right_franka_gripper/joint_states /right_franka_gripper/grasp/_action/status /right_franka_gripper/move/_action/status \
  /policy_joint_command /cube_tf /rosout
```

- 터미널 1에 `Session result appended to ...`가 나오면(세션 끝) 터미널 5에서 **Ctrl+C**로 끈다. 다음 시도는 다시 위 명령으로 새 bag을 연다.
- bag 이름의 시각과 `data/dual_fr3_pick_place_cube/<세션>/`의 시각으로 시도를 짝짓는다. trace의 `ros_time_ns`와 bag 시각은 같은 시계다.
- 담기는 것
  - 팔 명령 → 움직임: `/policy_joint_command`(노드가 보낸 목표) ↔ `/dual_fr3/joint_states`(1 kHz)
  - 손가락-책상 힘: `robot_state`의 `o_f_ext_hat_k`(base 기준 외력), `tau_ext_hat_filtered`
  - 그리퍼: 손가락 폭(`/right_franka_gripper/joint_states`), goal 상태 변화(`grasp|move/_action/status`), 그리퍼 서버 로그(`/rosout`의 `Received Grasping request`·`Gripper Grasping succeeded`, ns 시각)
  - 비전: `/cube_tf`(header stamp = 카메라 시각)
- 크기: 시도 하나(약 20 s)에 수십 MB. 세션이 끝나면 5070으로 옮기고 지운다(아래 "데이터 옮기기").

## 6. 38D in-flight 모델 (ft42 model_7998, 2026-12-08)

**실물 세션 순서(팔로 R1–R5 자리 표시·비전 확인 → 7998 shadow → 명령 모드 → FastOnset → 옮기기, 12-08 probe·shadow 결과 포함)는 `docs/dual_fr3_cube_inflight_session_experi_step.md` 한 문서에 터미널별 복사·붙여넣기 명령으로 있다.** 이 절은 38D 모델 설명과 요약이다.

노드는 actor 입력 크기를 보고 관측을 고른다. 37D 모델은 위 1~5절 그대로다. 38D 모델은 아래만 다르다.

| 번호 | 37D | 38D |
|---|---|---|
| 28~34 | 이전 행동 팔 7 | 지난 tick에 보낸 팔 목표 − 지금 q (시작 때 0) |
| 35 | 이전 행동 그리퍼 | 마지막으로 보낸 그리퍼 goal (grasp −1, open +1, 첫 전송 전 +1) |
| 36 | 그리퍼 진행 중 | 같음 |
| 37 | 없음 | 진행 중 goal을 보낸 뒤 지난 s (없으면 0, 3 s에서 자름) |

- **학습 범위가 실물 배치뿐이다.** 큐브 x 0.44~0.56, y −0.14~0.06 (±1 cm 받음) → 목표 x 0.44~0.56, y −0.47~−0.21.
  노드가 38D 모델이면 이 범위로 검사한다(`trained_region: auto`). 기본 목표 `[0.50, -0.20]`은 범위 밖이라 노드가 뜨지 않으니 아래처럼 목표를 준다.
- sim 대조(12-08, 16 env × 279 step, -SettleDR-Play): 노드 코드(`pickplace_cube_core`)로 만든 38D 관측과 sim 관측의 차이는
  모든 칸에서 최대 2.4e-7이다(28~37 포함, 그리퍼 진행 중 1440 env-step·grasp 보냄 848 env-step). npz와 torch 정책의 행동 차이는 최대 1.9e-5다.

### 6-1. 터미널 1: shadow

```bash
ros2 launch fr3_husky_nn_policy dual_fr3_pick_place_cube_policy.launch.py shadow_mode:=true launch_move_group:=true \
  goal_xy_m:="[0.50, -0.34]" \
  model_path:=$PWD/fr3_husky_nn_policy/models/dual_fr3_pick_place_cube_inflight_tight15_ft42_model7998.npz
```

기대 출력: `Loaded .../dual_fr3_pick_place_cube_inflight_tight15_ft42_model7998.npz (38->8 tanh, in-flight obs, real region, source 21cbff07b2e7...)`, `mode=SHADOW`

3절(ready, 그리퍼 열기)을 한 뒤 큐브를 x 0.50, y −0.05에 세우고 터미널 4에서 시작한다.

```bash
ros2 param set /ppo_pickplace_cube_policy_node goal_xy_m "[0.50, -0.34]"
ros2 service call /ppo_pickplace_cube_policy_node/start_policy std_srvs/srv/Trigger {}
```

shadow 로그의 `trace.csv`에서 확인한다: 첫 행 `obs_28`~`obs_34`가 0 근처, `obs_35` = 1, `obs_37` = 0.
shadow는 그리퍼 goal을 보내지 않으므로(`would_send`) `obs_37`은 계속 0이다.
shadow에서는 팔이 움직이지 않으므로 2번째 tick부터 `obs_28`~`obs_34`(보낸 목표 − q)가 0.1·행동 크기로 남는다. sim과 다른 것이 정상이고, 처음 1~3 tick의 행동 방향만 본다.

### 6-2. 명령 모드

```bash
ros2 launch fr3_husky_nn_policy dual_fr3_pick_place_cube_policy.launch.py shadow_mode:=false launch_move_group:=true \
  goal_xy_m:="[0.50, -0.34]" \
  model_path:=$PWD/fr3_husky_nn_policy/models/dual_fr3_pick_place_cube_inflight_tight15_ft42_model7998.npz
```

시험 쌍 (큐브 → 목표, 모두 학습 범위 안, 목표와 10 cm 이상):

| 쌍 | 큐브 x, y | `goal_xy_m` |
|---|---|---|
| R1 | 0.50, −0.05 | `"[0.50, -0.34]"` |
| R2 | 0.47, 0.00 | `"[0.50, -0.30]"` |
| R3 | 0.50, −0.10 | `"[0.47, -0.42]"` |
| R4 | 0.53, 0.04 | `"[0.53, -0.25]"` |
| R5 | 0.46, −0.06 | `"[0.46, -0.45]"` |

- **시작하자마자 닫기를 보낸다.** sim에서 시작 0.05~0.2 s에 grasp를 보내고, 그리퍼 시작 지연(실측 0.42~0.9 s) 뒤 손이 큐브에 닿을 때 닫힌다. 11-09 실물 model_4000도 0.06 s에 보냈다. 정상 동작이다.
- **그리퍼 설정을 바꾸지 않는다.** 시작 지연이 학습보다 짧아지면 손이 닿기 전에 닫힌다(sim: 0.2~0.42 s 122/128, 0~0.2 s 47/128). `grasp_speed_mps`, `grasp_width_m`, `grasp_epsilon_m`, 그리퍼 서버를 바꿨다면 시작 지연을 다시 잰다.
- 운반 중 열기 요청: grasp result를 받기 전에 열기를 요청해 두고 result 직후 연다(큐 동작). 놓기 전에 손이 잠깐 멈추는 것이 정상이다.
- 끝·성공 판정, 성공 뒤 재닫기, 로그는 5절과 같다.

## 로그

세션마다 `data/dual_fr3_pick_place_cube/<시각>/`(저장소 루트 기준)에 남는다(`log_root`로 바꿀 수 있다).

| 파일 | 내용 |
|---|---|
| `metadata.json` | 모델, 파라미터, 큐브 시작 pose, 목표, `right_link0_mount_base`, 끝난 이유, `final_cube_vs_goal` |
| `trace.csv` | 20 Hz 한 줄씩: tick 주기, 관절·큐브 pose 나이, 관측 37, 행동 8, 오른팔 목표 7, 그리퍼 명령과 손가락 폭, 팔·손가락 관절 상태 나이(맨 뒤 4열) |
| `gripper_events.csv` | 그리퍼 goal마다 `send`, `accepted`, `result` (shadow는 `would_send`) |

관절 상태 나이 열 (12-07 추가, 11-09 세션에는 없다)
- `joint_state_age_ms`는 팔 14개와 손가락 2개 중 **가장 오래된** 값이다. 그래서 거의 늘 손가락 토픽(약 11 Hz)의 나이다. 팔만의 나이는 아래 열을 본다.
- `arm_state_age_ms` / `finger_state_age_ms`: 이 tick에서, 노드가 팔 관절(`/dual_fr3/joint_states`) / 손가락 관절(`/right_franka_gripper/joint_states`)을 마지막으로 받은 뒤 지난 시간(관절 중 가장 오래된 것).
- `arm_state_stamp_age_ms` / `finger_state_stamp_age_ms`: 같은 샘플의 header stamp부터 지난 시간. 받은 시각과의 차이가 전달 지연이다(제어기 / 그리퍼 노드 → 정책 노드).
- 큐브 lift 노드는 같은 로거를 쓰지만 이 4열을 NaN으로 쓴다.

결과는 `experi_result/dual_fr3_pick_place_cube/results.csv`에 세션당 한 줄 남는다(`result_root`로 바꿀 수 있다).
- 열: `session`, `model`, `mode`, `end_reason`, `duration_s`, 시작·목표·최종 xyz, `error_x/y/z`, `error_xy_norm`, `tilt_deg`, `cube_yaw_deg`, `hand_clear_m`, `released`, `success`, `success_with_tilt`, `first_success_s`, `finger_width_m`, `cube_pose_age_ms`, `cube_pose_rejected`, `clamped_steps`, `log_dir`
- `success`는 기울기를 보지 않는다. 비전이 선 큐브도 3~4° 기울었다고 읽기 때문이다. 학습 기준(5°)까지 넣은 값은 `success_with_tilt`다.
- 터미널 1에도 `Success at x.xx s`, `Final cube vs goal: ...`, `Session result appended to ...`가 나온다.

`ros2 run fr3_husky_nn_policy liftcube_log_summary <run_dir>`도 돌아간다. 다만 믿을 수 있는 줄은 일부뿐이다.
- 맞는 줄: `tick`, `cube age`, `width`, 그리퍼 표(send → accepted → motion → result)
- 틀린 줄: `cube z`, `cube noise`, `lift start`. 큐브 lift의 관측 번호(큐브 z = obs_20)를 읽는데, pick-place에서 obs_20은 큐브 quat z다. 큐브 위치는 `results.csv`나 `trace.csv`의 `obs_15~17`을 본다.

## 데이터 옮기기 (세션 끝, 로봇 PC → 5070)

ssh 연결을 하나 열어 둔다(비밀번호 한 번, 30분 유지).

```bash
ssh -p 50020 -o ControlMaster=auto -o ControlPath=$HOME/.ssh/cm-%r@%h:%p -o ControlPersist=30m dyros@147.46.148.135 echo ok
```

오늘 날짜의 세션 로그, launch 로그, bag을 보낸다.

```bash
DAY=$(date +%Y%m%d); RD=$(date +%Y-%m-%d); D=dyros@147.46.148.135
S="ssh -p 50020 -o ControlPath=$HOME/.ssh/cm-%r@%h:%p"
E=/home/dyros/etri_ws/src/fr3_husky_etri/data
cd ~/jw_ws/src/fr3_husky
$S $D "mkdir -p $E/dual_fr3_pick_place_cube $E/ros_logs/pickplace_cube_${DAY} /home/dyros/bags/pickplace_cube_${DAY}"
rsync -av -e "$S" data/dual_fr3_pick_place_cube/${DAY}_* $D:$E/dual_fr3_pick_place_cube/
rsync -av -e "$S" experi_result/dual_fr3_pick_place_cube/results.csv $D:$E/dual_fr3_pick_place_cube/results_${DAY}.csv
rsync -av -e "$S" ~/.ros/log/${RD}-* $D:$E/ros_logs/pickplace_cube_${DAY}/
rsync -av -e "$S" ~/jw_ws/bags/pickplace_cube/ $D:/home/dyros/bags/pickplace_cube_${DAY}/
```

확인: 양쪽의 파일 목록·크기 해시가 같으면 다 간 것이다.

```bash
(cd ~/jw_ws/bags/pickplace_cube && find . -type f -printf "%P %s\n" | sort | md5sum)
$S $D "cd /home/dyros/bags/pickplace_cube_${DAY} && find . -type f -printf '%P %s\n' | sort | md5sum"
```

같으면 로봇 PC의 bag을 지운다(세션 로그 `data/`는 저장소에 둔다): `rm -rf ~/jw_ws/bags/pickplace_cube`

## 결과 기록

### 2026-11-09 model_4000: 10회 중 8회 성공 (80 %)

- 큐브는 책상 왼쪽(x 0.45~0.50, y −0.12~+0.04)에 세우고, 목표 10곳으로 옮겼다. 목표는 `experi_result/pick_place_cube_goal_pos.txt`의 순서다.
  단, 1~5번은 노드의 `goal_xy_m`이 (0.46, −0.23)인 채로 돌아서 txt에 적힌 값(중심 0.50, −0.20)보다 x −0.04, y −0.03 옮겨졌다. 아래 표는 로그에 남은 실제 목표다.
- 성공 판정은 노드 판정(학습 성공 단계와 같음)이다: 큐브 xy 오차 < 2.5 cm, 손가락 끝이 큐브 윗면보다 3 cm 위, 큐브 pose가 0.2 s 안의 값.
  기울기는 넣지 않았다(비전이 선 큐브도 3~4°로 읽음). 학습 기준 5°까지 넣으면 9번(11°)이 빠져 7/10이다.
- 3번 목표는 세 번 돌렸고 모두 성공했다(오차 2.2 / 2.4 / 2.3 cm). 10회 집계에는 첫 회만 넣었다.
- 데이터: `experi_result/dual_fr3_pick_place_cube/results.csv`, 세션 로그 `data/dual_fr3_pick_place_cube/<세션>/`, 영상 `experi_result/video/etri_cube_pickandplace_90%.webm`
  (영상 이름의 90 %는 10번을 성공으로 센 값이다. 2.5 cm 기준으로는 80 %).

| # | 세션 | 큐브 시작 (x, y) | 목표 (x, y) | 결과 | xy 오차 (cm) | 첫 성공 (s) | 메모 |
|---|---|---|---|---|---|---|---|
| 1 | 133021 | (0.479, −0.011) | (0.46, −0.33) | 성공 | 2.3 | 3.47 | |
| 2 | 133059 | (0.471, −0.037) | (0.51, −0.33) | 성공 | 2.4 | 7.54 | 놓는 중 비전 1.4 s 끊김 → 빈손으로 한 번 다시 쥐었다 놓음 |
| 3 | 131313 | (0.463, −0.032) | (0.46, −0.23) | 성공 | 2.2 | 3.51 | 재시도 132837·133325도 성공 |
| 4 | 133400 | (0.472, −0.042) | (0.51, −0.23) | 성공 | 1.8 | 3.51 | |
| 5 | 133443 | (0.454, +0.018) | (0.46, −0.43) | **실패** | – | – | 집기 실패(빈손 grasp 2회), 큐브를 23 cm 밀어냄 |
| 6 | 133956 | (0.486, −0.073) | (0.55, −0.40) | 성공 | 1.6 | 3.41 | |
| 7 | 134105 | (0.471, −0.014) | (0.45, −0.40) | 성공 | 1.0 | 3.43 | 비전 0.4 s 끊김 |
| 8 | 134153 | (0.504, −0.097) | (0.50, −0.45) | 성공 | 1.5 | 3.68 | 비전 1.2 s 끊김 |
| 9 | 134257 | (0.461, −0.120) | (0.45, −0.45) | 성공 | 0.4 | 3.55 | 비전 1.6 s 끊김, 끝 기울기 11° |
| 10 | 134357 | (0.500, +0.037) | (0.55, −0.45) | **실패** | 3.1 | – | 2.5 cm 초과(y −2.9 cm), 놓는 중 비전 1.0 s 끊김, 작업자 정지 |

요약
- 성공 8회: xy 오차 평균 1.6 cm(0.4~2.4), 첫 성공 median 3.5 s(sim 2.9 s), 끝 기울기 2.4~4.7°(9번 11°).
- sim(같은 모델, 결정적, 256 env)은 91 %다. 10회의 95 % 신뢰구간이 넓어(약 49~94 %) sim과 차이가 있다고 하기는 어렵다.

실패 원인 (`trace.csv`)
- **5번 집기 실패**: 시작이 학습 범위 모서리(x 0.454, y +0.018)이고 옮기는 거리 45 cm로 가장 길었다.
  손가락이 닫히기 시작할 때(0.62 s) 손은 큐브 중앙에 있었지만(0.2 cm), 닫히는 0.3 s 동안 팔이 목표 반대쪽(+x, +y)으로 움직였다.
  큐브가 10 cm 끌려가며 약 25° 돌고 손가락에서 빠져 grasp가 빈손(폭 1 mm)으로 끝났다. 다시 열고 닫았지만 큐브를 23 cm 밀고 또 빈손이었다.
  성공한 회차는 닫는 동안 팔이 목표 쪽(−y)으로 움직였다. 왜 반대로 갔는지는 아직 모른다(같은 시작·목표로 sim 재현 필요).
- **10번 놓기 오차**: 열기를 보낼 때 손(TCP)은 목표에서 0.9 cm 안이었지만, 큐브가 손가락 사이에서 약 2.3 cm 치우쳐 잡혀 있었다.
  그때 비전이 1.0 s 끊겼고(2.42~3.37 s), 마지막 값도 틀렸다(z 0.36 m, 선 큐브 높이보다 3.5 cm 낮음). 정책이 위치를 고치지 못하고 3.1 cm에 놓았다.

관찰
- **그리퍼를 미리 닫는다.** 모든 회차에서 시작 0.1 s 안에 닫기를 보낸다. 손가락은 0.60~0.90 s 뒤 움직이기 시작하고(sim 지연 0.45~0.9 s 범위 안), 그때 손이 큐브에 닿는다(손-큐브 0.2~4.6 cm).
- **실물이 0.6 s 느린 이유**: 정책은 잡은 지 0.2~0.4 s 뒤, 옮기는 중에 열기를 요청한다. 실물 그리퍼는 손가락이 멈춘 뒤 약 1.2 s 지나야 grasp result를 준다(위 그리퍼 실측 settle, sim 0.3~0.4 s).
  노드는 result 전에는 다음 goal을 보내지 않으므로 열기가 약 0.9 s 늦고, 손은 목표 위에서 기다린다. 다음 모델은 sim settle을 실측(0.8~1.2 s)에 맞추는 것이 좋다.
- **놓는 중 비전 끊김**: 12회 중 6회(pose 나이 최대 0.3~1.8 s). 1 s를 넘은 4회 중 3회가 목표 y −0.45다. 손이 카메라에서 큐브를 가리는 것으로 본다(추정). 6회 중 5회는 그래도 성공했다.
  sim은 0.1~1.0 s 끊김과 에피소드 10 %의 끝까지 끊김을 학습하지만, 위치와 엮인 끊김은 아니다.
- **정확도 편향**: 1~4번 목표(y −0.23/−0.33)의 6회는 모두 큐브가 x로 약 2 cm 로봇 쪽에 놓였다(−1.8~−2.1 cm). 2.5 cm 기준 바로 안이다. 6~9번은 0.4~1.6 cm.
- **성공 뒤 다시 닫기**: 성공한 모든 회차가 연 직후 다시 닫기를 요청했다(sim과 같음). `stop_on_success_s` 0.5 s로 막혔다.
  2번(비전 끊김)과 10번은 성공 판정 전이라 실제로 빈손으로 닫혔다.

## 다음: 책상을 당긴 배치 (Near)

dual_fr3_lab `Isaac-PickPlace-Cube-DualFR3-UMI-GripperBusy-Near-v0`. 책상 앞 모서리를 x 0.30으로 10 cm 당기고, 큐브 시작·목표를 x 0.35~0.65로 넓혔다(목표 넓이 약 1.65배).
- model_4000에서 이어 학습했다(11-09 12:44~13:45, 5070, model_5999). sim 결정적 평가(256 env):

  | | Near 전체 | 늘어난 띠 x 0.35~0.45 | 지금 배치 (책상 0.40) |
  |---|---|---|---|
  | model_4000 | 71.5 % | 48 % | 92 % |
  | Near model_5999 | 92.6 % | 93 % | 91 % |

  성공 뒤 다시 닫기는 233회 중 15회로 줄었다(model_4000 228/228). 손가락-책상 접촉은 늘었다(1 N 넘음 95/128, 최대 113 N). 아직 export하지 않았다.
- 이 모델을 Near 배치로 배포할 때는 노드의 학습 범위 상수(`pickplace_cube_core.py`의 `CUBE_X`)를 0.35~0.65로 바꿔야 한다. 지금 노드는 x 0.45 앞의 큐브와 목표를 거부한다.
