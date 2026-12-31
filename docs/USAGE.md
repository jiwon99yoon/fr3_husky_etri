# FR3 양팔 · 그리퍼 · Husky 사용법

로봇 PC(`~/jw_ws/src/fr3_husky`)에서 양팔 FR3를 켜고 정책을 추론하거나 Husky를 움직일 때 보는 기준 문서다. 조합별로 무엇을 켜고 어떤 순서로 실행하는지만 적었다. 실험 배경, 회차 순서, 결과는 각 절에 링크한 문서를 본다.

- 2026-12-31 작성. launch 파일, 노드 코드, 기존 실험 문서를 대조해 정리했다. **이 문서의 순서 전체를 실물에서 새로 돌려 보지는 않았다.**
- 터미널 이름: **T1** 컨트롤러와 정책 노드, **T2** 자세 이동과 설정, **T3** 시작과 정지, **T4** 기록(bag).

**목차**

1. [무엇을 켤지 고르기](#1-무엇을-켤지-고르기)
2. [공통 준비](#2-공통-준비)
3. [컨트롤러 켜고 기본 자세로 이동](#3-컨트롤러-켜고-기본-자세로-이동)
4. [정책 추론 공통 순서](#4-정책-추론-공통-순서)
5. [Box lift (torque)](#5-box-lift-torque)
6. [Box lift (position)](#6-box-lift-position)
7. [Cube pick and place](#7-cube-pick-and-place)
8. [Cabinet open and book insert](#8-cabinet-open-and-book-insert)
9. [LiftCube, Reach](#9-liftcube-reach)
10. [Husky 움직이기](#10-husky-움직이기)
11. [MuJoCo로 먼저 보기](#11-mujoco로-먼저-보기)
12. [문제 생길 때](#12-문제-생길-때)
13. [현재 제한](#13-현재-제한)

## 1. 무엇을 켤지 고르기

### 하려는 일로 고르기

| 하려는 일 | EE | 모드 | T1 launch | 절 |
|---|---|---|---|---|
| Box lift | 양팔 판 | torque | `dual_fr3_boxlift_policy` | [5](#5-box-lift-torque) |
| Box lift | 양팔 판 | position | `dual_fr3_boxlift_policy` + `command_interface:=position` | [6](#6-box-lift-position) |
| Cube pick and place | 오른손 Franka Hand + UMI 팁 | torque | `dual_fr3_pick_place_cube_policy` | [7](#7-cube-pick-and-place) |
| Cabinet open + book insert | 양손 Franka Hand + UMI 팁 | torque | `dual_fr3_cabinet_book_insert_policy` | [8](#8-cabinet-open-and-book-insert) |
| 큐브 들기(LiftCube) | 오른손 Franka Hand | torque | `dual_fr3_lift_sim2real_policy` | [9](#9-liftcube-reach) |
| Reach | 양팔 판 | torque | `dual_fr3_reach_policy` | [9](#9-liftcube-reach) |
| 정책 없이 양팔만 | 아무거나 | torque / position | `fr3_action_controller` | [3](#3-컨트롤러-켜고-기본-자세로-이동) |
| Husky 주행(팔은 자세 유지) | 아무거나 | torque | `fr3_husky_action_controller` | [10](#10-husky-움직이기) |

정책 launch는 컨트롤러까지 함께 켠다. **정책 launch를 쓸 때 컨트롤러 launch를 또 켜지 않는다.**

### 컨트롤러 launch 두 개의 차이

| | `fr3_action_controller.launch.py` | `fr3_husky_action_controller.launch.py` |
|---|---|---|
| 팔 | O | O |
| Husky 바퀴 | 구동 안 함 | 구동함 |
| `command_interface` | `effort`(기본) / `position` | 인자 없음, effort만 |
| 정책 action `/fr3_policy_control` | 있음 | **없음** |
| 관절 상태 토픽(양팔) | `/dual_fr3/joint_states` | `/dual_fr3_husky/joint_states` |

두 launch는 같은 팔에 연결하므로 동시에 켜지 않는다.

### 헷갈리기 쉬운 인자

| 인자 | 뜻 | 주의 |
|---|---|---|
| `robot_side` | `left` / `right` / `dual` | 컨트롤러 launch 기본값은 `left`. 정책 launch는 `dual` 고정 |
| `load_gripper` | `true`: Franka Hand 모델과 그리퍼 노드. `false`: 그리퍼 노드 없음 | `dual_fr3` 모델에서 `false`는 판 EE를 붙인다 |
| `load_mobile` | Husky가 있는 모델을 쓸지 | **바퀴를 움직이는 인자가 아니다.** 팔 장착 위치와 각도가 바뀌므로 Husky 위 양팔은 `true`(기본값) |
| `command_interface` | `effort` = torque, `position` = Franka 내부 관절 임피던스 | 정책 launch 중에는 Box만 받는다. position은 1000 Hz에서만 된다 |
| `launch_move_group` | MoveIt을 켤지 | `move_to_joint`에 필요하다. 정책 launch 기본값은 `false` |
| `shadow_mode` | `true`: 추론과 기록만 하고 명령은 안 보냄 | 정책 launch 기본값 `true`. 실제로 움직이려면 `false` |
| `launch_controller` | 정책 launch가 컨트롤러도 켤지 | [4절](#컨트롤러를-따로-켜는-방법) |

## 2. 공통 준비

### 터미널을 열 때마다

```bash
source ~/jh_ws/ros2_ws/install/setup.bash
source ~/jw_ws/install/setup.bash
cd ~/jw_ws/src/fr3_husky
```

- **순서를 바꾸지 않는다.** `jh_ws`에도 예전 `fr3_husky_*` 패키지가 있어서 나중에 source하면 그쪽이 실행된다.
- 확인: `ros2 pkg prefix fr3_husky_controller` → `/home/husky-rcu/jw_ws/install/fr3_husky_controller`
- `~/jw_ws/env.sh`는 이 PC에 없는 `~/js_ws`를 가리키므로 쓰지 않는다.

### 빌드

정책 노드, launch, 설정, 모델만 바뀌었을 때:

```bash
cd ~/jw_ws && colcon build --symlink-install --packages-select fr3_husky_nn_policy && source install/setup.bash
```

- C++ 패키지는 pinocchio와 linker 옵션이 필요하다. 전체 명령은 `~/jw_ws/build 명령어` 파일에 있다. 이미 설정된 패키지를 다시 빌드할 때는 CMake cache에 옵션이 남아 있다.
- **그 옵션 없이 `--cmake-clean-cache`를 쓰지 않는다.** 다른 pinocchio에 링크되어 컨트롤러가 시작할 때 죽는다.

### 로봇 켜기 전

- [ ] Desk에서 두 팔의 brake를 풀고 FCI를 켠다. IP는 왼팔 `172.16.5.5`, 오른팔 `172.16.6.6`.
- [ ] **Desk의 EE를 실제로 단 것과 맞춘다.** `load_gripper`는 Desk의 EE 질량을 바꾸지 않는다.
- [ ] 비상정지를 손에 둔다. 정책은 관절을 최대 약 2 rad/s로 움직인다.

T1을 띄운 뒤 EE 질량을 확인한다. 판은 `0.1324`, Franka Hand 기본값은 `0.73`이다. 다르면 Desk에서 고치고 T1을 다시 띄운다.

```bash
ros2 topic echo --once /left_franka_robot_state_broadcaster/robot_state --field inertia_ee.inertia.m
ros2 topic echo --once /right_franka_robot_state_broadcaster/robot_state --field inertia_ee.inertia.m
```

### 충돌 임계값 (Box, Cabinet)

Box와 Cabinet은 접촉 힘 때문에 기본값에서 reflex로 멈출 수 있다. **T1을 띄울 때마다** T2에서 두 팔에 보낸다. Cube는 기본값을 쓰므로 보내지 않는다.

```bash
for S in left right; do
ros2 service call /${S}_service_server/set_force_torque_collision_behavior franka_msgs/srv/SetForceTorqueCollisionBehavior \
  "{lower_torque_thresholds_nominal: [100.0, 100.0, 100.0, 100.0, 100.0, 80.0, 80.0], upper_torque_thresholds_nominal: [100.0, 100.0, 100.0, 100.0, 100.0, 80.0, 80.0], \
    lower_force_thresholds_nominal: [100.0, 100.0, 100.0, 100.0, 100.0, 100.0], upper_force_thresholds_nominal: [100.0, 100.0, 100.0, 100.0, 100.0, 100.0]}"
done
```

- 두 응답 모두 `success=True`여야 한다.
- **이 값에서는 관절 토크 충돌 감지가 사실상 꺼지고** 100 N 힘 기준만 남는다. 비상정지를 손에 둔다.
- 예전 문서의 `/service_server/...`는 양팔에서 어느 팔에 적용되는지 정해지지 않는다. 위처럼 팔별 서비스를 쓴다.

### 그리퍼 명령

`load_gripper:=true`일 때 쓴다. 왼손은 `right`를 `left`로 바꾼다.

```bash
# 열기
ros2 action send_goal /right_franka_gripper/move franka_msgs/action/Move "{width: 0.08, speed: 0.1}"
# 잡기
ros2 action send_goal /right_franka_gripper/grasp franka_msgs/action/Grasp \
  "{width: 0.0, speed: 0.05, force: 30.0, epsilon: {inner: 0.08, outer: 0.08}}"
```

`ros2 run fr3_husky_task_manager gripper_move`는 이 저장소에 없는 `GripperCommand` action을 불러서 **지금은 동작하지 않는다.**

## 3. 컨트롤러 켜고 기본 자세로 이동

정책 없이 컨트롤러만 켜고 두 팔을 기본 자세(ready)로 보내는 순서다. **T1에서 컨트롤러를 켜 둔 채 T2에서 이동 명령을 보낸다.** 두 터미널 모두 [2절](#2-공통-준비)의 source를 먼저 한다.

| 기본 자세 [rad] | j1 | j2 | j3 | j4 | j5 | j6 | j7 |
|---|---|---|---|---|---|---|---|
| 왼팔 | −0.5236 | −0.7854 | 0 | −2.3562 | 0 | 1.5708 | 0.7854 |
| 오른팔 | 0.5236 | −0.7854 | 0 | −2.3562 | 0 | 1.5708 | 0.7854 |

**이동 전에** 팔 주변의 박스, 큐브, 수납장, 책을 치우고 비상정지를 손에 둔다. MoveIt은 이 물체들을 모른다.

### torque 모드 (기본)

**T1: 컨트롤러.** EE에 맞는 것 하나만 띄운다.

```bash
# 그리퍼가 있을 때
ros2 launch fr3_husky_controller fr3_action_controller.launch.py robot_side:=dual load_gripper:=true command_interface:=effort launch_move_group:=true
```

```bash
# 판(그리퍼 없음)일 때
ros2 launch fr3_husky_controller fr3_action_controller.launch.py robot_side:=dual load_gripper:=false command_interface:=effort launch_move_group:=true
```

`Configured and activated dual_fr3_action_controller`가 나올 때까지 기다린다.

**T2: 기본 자세로 이동**

```bash
ros2 run fr3_husky_task_manager move_to_joint
```

- 인자가 없으면 두 팔이 위 표의 자세로 간다.
- **한 팔만 옮길 때는 `--arm left`나 `--arm right`를 꼭 준다.** 빼면 다른 팔도 기본 자세로 간다.
- 다른 자세로 보낼 때는 값을 직접 준다.

```bash
ros2 run fr3_husky_task_manager move_to_joint \
  --left-target-positions -0.5236 -0.7854 0.0 -2.3562 0.0 1.5708 0.7854 \
  --right-target-positions 0.5236 -0.7854 0.0 -2.3562 0.0 1.5708 0.7854
```

### position 모드

**T1: 컨트롤러.** 그리퍼가 있으면 `load_gripper:=true`로 바꾼다.

```bash
ros2 launch fr3_husky_controller fr3_action_controller.launch.py robot_side:=dual load_gripper:=false command_interface:=position launch_move_group:=false
```

`Configured and activated dual_fr3_position_action_controller`가 나올 때까지 기다린다.

**T2: 기본 자세로 이동.** `move_to_joint`는 position 모드에서 거부되므로 `policy_move_to_joint`를 쓴다.

```bash
ros2 run fr3_husky_nn_policy policy_move_to_joint \
  --left-target-positions -0.5236 -0.7854 0.0 -2.3562 0.0 1.5708 0.7854 \
  --right-target-positions 0.5236 -0.7854 0.0 -2.3562 0.0 1.5708 0.7854
```

- 끝에 `DONE`이 나오면 도착한 것이다. 양팔 목표를 항상 둘 다 준다.
- **충돌 검사가 없다.** 지금 자세에서 목표까지 관절이 바로 움직이므로 경로에 책상이나 다른 팔이 없는지 먼저 본다.
- 어느 관절이든 목표까지 2 rad보다 멀면 거부한다.

### Husky 컨트롤러를 켰을 때

**T1**

```bash
ros2 launch fr3_husky_controller fr3_husky_action_controller.launch.py robot_side:=dual load_gripper:=true launch_move_group:=true
```

**T2** action 이름을 꼭 바꿔 준다. [10절](#10-husky-움직이기)의 HuskyMove를 시작하기 전에 옮긴다.

```bash
ros2 run fr3_husky_task_manager move_to_joint --action-name /fr3_husky_move_to_joint
```

### 참고

- 한 팔만 연결할 때는 T1에 `robot_side:=left`(또는 `right`), T2에 `--arm left`(또는 `right`)를 준다. `policy_move_to_joint`는 양팔에서만 쓴다.
- torque와 position을 바꾸려면 T1을 Ctrl+C로 끄고 다시 띄운다.
- 정책 launch를 켰을 때는 T1이 이미 컨트롤러를 포함한다. T2 명령만 쓰면 된다. torque 모드면 정책 launch에 `launch_move_group:=true`를 준다.

## 4. 정책 추론 공통 순서

1. **T1** 정책 launch를 `shadow_mode:=true`로 띄운다.
2. **T2** 충돌 임계값(Box, Cabinet)과 position 설정(position 모드)을 넣는다.
3. **T2** 물체를 치우고 팔을 시작 자세로 옮긴다.
4. 물체를 놓고 비전이나 FK 입력을 확인한다.
5. **T3** `start_policy`. 팔은 움직이지 않는다. 시작이 받아지는지, 관측과 목표가 맞는지 본다.
6. **T3** `stop_policy` 뒤 T1을 Ctrl+C로 끈다.
7. **T1**을 `shadow_mode:=false`로 다시 띄우고 2–4를 반복한다.
8. 비상정지를 손에 두고 `start_policy`, 끝나면 `stop_policy`.

| task | 노드 이름 `<node>` | 저절로 끝나는 때 |
|---|---|---|
| Box lift | `ppo_boxlift_policy_node` | 없음. 직접 정지한다 |
| Cube | `ppo_pickplace_cube_policy_node` | 성공 0.5 s 유지 또는 14 s |
| Cabinet | `ppo_cabinet_book_insert_policy_node` | 12 s |
| LiftCube | `ppo_liftcube_sim2real_policy_node` | 8 s |
| Reach | `ppo_reach_policy_node` | 없음. 직접 정지한다 |

```bash
ros2 service call /<node>/start_policy std_srvs/srv/Trigger {}
ros2 service call /<node>/stop_policy std_srvs/srv/Trigger {}
```

### 컨트롤러를 따로 켜는 방법

Box, Cube, Cabinet, LiftCube Sim2Real은 `launch_controller:=false`를 받는다. 컨트롤러를 켜 둔 채 정책 노드만 바꿀 때 쓴다. Reach는 이 인자가 없다.

```bash
# T1: 컨트롤러만
ros2 launch fr3_husky_controller fr3_action_controller.launch.py robot_side:=dual load_gripper:=false command_interface:=effort

# 다른 터미널: 정책 노드만
ros2 launch fr3_husky_nn_policy dual_fr3_boxlift_policy.launch.py launch_controller:=false command_interface:=effort \
  model_path:=<모델.npz> shadow_mode:=true
```

- 이때 `load_gripper`, `load_mobile`, `launch_move_group`은 **컨트롤러 launch에 준 값만** 쓰인다. Box는 `load_gripper:=false`, Cube, Cabinet, LiftCube는 `true`로 켠다.
- Box는 `command_interface`를 **두 launch에 같게** 준다.
- 임계값, K, 필터는 컨트롤러 쪽 설정이라 정책 노드만 다시 띄우면 그대로 남는다. 컨트롤러를 다시 띄우면 다시 넣는다.
- 코드로 지원되는 방식이지만 task 실험은 모두 함께 켜는 방식으로 했다. 처음에는 shadow로 확인한다.

## 5. Box lift (torque)

판 EE, 그리퍼 없음. 박스는 0.310 × 0.410 × 0.280 m(긴 변이 좌우), 시작은 hover 자세다.

**T1**

```bash
ros2 launch fr3_husky_nn_policy dual_fr3_boxlift_policy.launch.py command_interface:=effort \
  model_path:=$PWD/fr3_husky_nn_policy/models/dual_fr3_boxlift_pregrasp_wide_rollalign_curriculum_realdrop_sysid3_s43_model5999.npz \
  box_size_m:="[0.310, 0.410, 0.280]" start_pose:=hover goal_z_m:=0.20 launch_move_group:=true \
  box_pose_topic:=/box_tf box_position_offset_m:="[0.0, 0.0, -0.03]" \
  shadow_mode:=true
```

`Loaded ...` 줄에서 run 이름, `interface effort`, `mode SHADOW`를 확인한다.

**T2** [충돌 임계값](#충돌-임계값-box-cabinet)을 보낸다.

**비전 PC** `box_tf_publisher`를 띄운다. T1이 떠 있어야 카메라 TF를 받는다.

**T2** 박스를 치우고 hover로 옮긴다.

```bash
ros2 run fr3_husky_task_manager move_to_joint \
  --left-target-positions 0.1170 0.9006 -0.1363 -1.9593 -1.0052 1.5076 0.4869 \
  --right-target-positions -0.1170 0.9006 0.1363 -1.9593 1.0052 1.5076 1.0839
```

**T2** 박스를 x 0.40–0.50, y −0.10–0.10에 놓고 시작 조건을 검사한다. `start PASS now (hover)`가 나와야 한다.

```bash
ros2 topic hz /box_tf        # 약 30 Hz, Ctrl+C
ros2 run fr3_husky_nn_policy boxlift_start_helper --seconds 8
```

**T3** 시작한다.

```bash
ros2 service call /ppo_boxlift_policy_node/start_policy std_srvs/srv/Trigger {}
```

**T3** 정지한다. **torque 모드는 정지하면 박스가 떨어진다. 박스 아래를 먼저 받친다.**

```bash
ros2 service call /ppo_boxlift_policy_node/stop_policy std_srvs/srv/Trigger {}
```

- 약 6 s에 결과가 기록되지만 정책은 정지할 때까지 계속 돈다.
- 목표 높이는 정지 중에 바꾼다: `ros2 param set /ppo_boxlift_policy_node goal_z_m 0.30`
- 자세한 절차: [dual_fr3_box_torque_eval_experi_step.md](dual_fr3_box_torque_eval_experi_step.md)

## 6. Box lift (position)

### torque 모드와 다른 점

| | torque | position |
|---|---|---|
| launch | `command_interface:=effort` | `command_interface:=position` |
| 모델 | torque로 학습한 모델 | 이름에 `position`이 있는 모델 |
| T1을 띄울 때마다 | 충돌 임계값 | 충돌 임계값 + 필터 `post50` + 관절 강성 K |
| hover 이동 | `move_to_joint` | `policy_move_to_joint` |
| 정지하면 | 박스가 떨어진다 | 판이 박스를 계속 쥔다. 판을 따로 벌린다 |

**T1**

```bash
ros2 launch fr3_husky_nn_policy dual_fr3_boxlift_policy.launch.py command_interface:=position \
  model_path:=$PWD/fr3_husky_nn_policy/models/dual_fr3_boxlift_pregrasp_wide_rollalign_curriculum_position_meas_post50_k300_inflightrep_s45_model5999.npz \
  box_size_m:="[0.310, 0.410, 0.280]" start_pose:=hover goal_z_m:=0.20 launch_move_group:=false \
  box_pose_topic:=/box_tf box_position_offset_m:="[0.0, 0.0, -0.03]" \
  shadow_mode:=true
```

로그에서 `dual_fr3_position_action_controller`, `joint position command limitRate: on`, `interface position`을 확인한다. `Position-mode checkpoint: ...` 줄에는 이 모델이 학습한 K와 필터가 나온다.

**T2** [충돌 임계값](#충돌-임계값-box-cabinet)을 보낸 뒤 필터와 K를 넣는다. **노드는 값을 알려 주기만 하고 넣지 않는다.**

```bash
ros2 param set /dual_fr3_position_action_controller policy_position_tracker.output_filter post50
python3 scripts/tools/set_joint_stiffness.py --arm both --k 300 300 300 300 100 100 100
ros2 param get /dual_fr3_position_action_controller policy_position_tracker.output_filter
```

- `OK: K [...] on left, right`와 `post50`이 나와야 한다. **하나라도 다르면 정책을 시작하지 않는다.** K를 빼먹으면 sim 기준 판 힘이 약 4배가 된다.
- K 스크립트는 컨트롤러를 잠깐 껐다 켠다. 팔이 처지면 바로 비상정지를 누른다.
- 위 값은 `post50_k300` 모델용이다. 다른 모델은 로그에 나온 값을 쓴다.

**T2** 박스를 치우고 hover로 옮긴다.

```bash
ros2 run fr3_husky_nn_policy policy_move_to_joint \
  --left-target-positions 0.1170 0.9006 -0.1363 -1.9593 -1.0052 1.5076 0.4869 \
  --right-target-positions -0.1170 0.9006 0.1363 -1.9593 1.0052 1.5076 1.0839
```

그다음 비전, `boxlift_start_helper`, 시작, 정지 명령은 [5절](#5-box-lift-torque)과 같다.

**박스 내리기** 정지한 뒤 박스를 받치고 `plates_open`으로 판을 벌린다. `plates_open`은 설치된 명령이 아니라 셸 함수다. [experi_261210.md](experi_261210.md) 0-3절의 정의를 T2에 먼저 붙여 넣는다.

자세한 절차: [experi_261210.md](experi_261210.md) 2절. K 배경: [fr3_position_stiffness_K_dual_results.md](fr3_position_stiffness_K_dual_results.md)

## 7. Cube pick and place

오른손 Franka Hand + UMI 팁으로 50 × 50 × 100 mm 큐브를 옮긴다. 책상은 앞 모서리 base x 0.40, 윗면 base z 0.345다. 그리퍼는 정책 노드가 직접 움직인다.

**T1**

```bash
ros2 launch fr3_husky_nn_policy dual_fr3_pick_place_cube_policy.launch.py \
  model_path:=$PWD/fr3_husky_nn_policy/models/dual_fr3_pick_place_cube_prevact_sysid3dr_gripwide_s43_model5999.npz \
  goal_xy_m:="[0.50, -0.34]" launch_move_group:=true \
  shadow_mode:=true
```

`mode=SHADOW`와 `[right_franka_gripper]: Connected to gripper`를 확인한다.

**비전 PC** 박스 노드를 끄고 큐브 노드를 띄운다.

```bash
cd ~/etri_ws/src/aruco_realsense
python3 7_publish_cube_tf.py
```

**T2** ready 자세로 옮기고 그리퍼를 연다.

```bash
ros2 run fr3_husky_task_manager move_to_joint
ros2 action send_goal /right_franka_gripper/move franka_msgs/action/Move "{width: 0.08, speed: 0.1}"
```

**T2** 큐브를 (0.50, −0.05)에 세우고 비전 오차를 잰다.

```bash
ros2 topic hz /cube_tf
ros2 run fr3_husky_nn_policy cube_pose_check --seconds 10 --expect 0.50 -0.05 0.395 --expect-yaw 0 --label R1
```

- 실제 실행 전에는 여러 자리를 재서 보정값을 정한다([experi_261223_gripper.md](experi_261223_gripper.md) 1-4, 1-5). 보정값은 launch의 `object_position_offset_m:="[x, y, z]"`로 넣는다.

**T3** 시작한다. 중간에 멈출 때는 두 번째 줄을 쓴다.

```bash
ros2 service call /ppo_pickplace_cube_policy_node/start_policy std_srvs/srv/Trigger {}
ros2 service call /ppo_pickplace_cube_policy_node/stop_policy std_srvs/srv/Trigger {}
```

- 목표는 정지 중에 바꾼다: `ros2 param set /ppo_pickplace_cube_policy_node goal_xy_m "[0.50, -0.34]"`. 큐브에서 0.10 m 이상 떨어져야 한다.
- 끝나도 그리퍼는 그 상태로 남는다. 다음 시도 전에 T2에서 다시 연다.
- 위 모델은 2026-12-31 기준 git에 없고 이 PC에만 있다.
- 자세한 절차: [experi_261223_gripper.md](experi_261223_gripper.md), 배경: [dual_fr3_pick_place_cube_experi_step.md](dual_fr3_pick_place_cube_experi_step.md)

## 8. Cabinet open and book insert

왼손으로 문을 열고 오른손으로 책을 넣는다. 카메라 대신 **FK 노드**가 책 자세와 문 각도를 계산한다. 정책은 그리퍼를 움직이지 않으므로 **시작 전에 양손으로 손잡이와 책을 잡아 둔다.**

아래는 75 cm 책상용 값이다. 수납장 밑면 중심은 base (0.850, 0.100), 책상 윗면은 base z 0.345다. 45 cm 책상은 모델, FK 값, 시작 자세가 모두 다르니 섞지 않는다.

**T1**

```bash
ros2 launch fr3_husky_nn_policy dual_fr3_cabinet_book_insert_policy.launch.py \
  model_path:=$PWD/fr3_husky_nn_policy/models/cabinet_book_insert_75cm_door_first_curriculum_model_2000.npz \
  load_gripper:=true launch_move_group:=true \
  shadow_mode:=true
```

로그에서 `121 start rows`와 `door_first_curriculum_75cm`을 확인한다.

**T4** FK 노드를 띄우고 계속 켜 둔다.

```bash
ros2 run fr3_husky_nn_policy cabinet_book_insert_fk_node --ros-args \
  --params-file $PWD/fr3_husky_nn_policy/config/dual_fr3_cabinet_book_insert_fk.yaml \
  -p hinge_position_base:="[0.665, 0.2555, 0.54]" \
  -p left_tcp_closed_position_base:="[0.6241, -0.035, 0.5259]"
```

**T2** [충돌 임계값](#충돌-임계값-box-cabinet)을 보낸다. 수납장과 책을 치우고, 양손을 연 뒤 시작 자세로 옮긴다.

```bash
ros2 action send_goal /left_franka_gripper/move franka_msgs/action/Move "{width: 0.08, speed: 0.05}"
ros2 action send_goal /right_franka_gripper/move franka_msgs/action/Move "{width: 0.08, speed: 0.05}"
ros2 run fr3_husky_task_manager move_to_joint
ros2 run fr3_husky_task_manager move_to_joint \
  --left-target-positions -0.4463 -0.1901 -0.4999 -1.8995 0.3425 2.4281 0.1574 \
  --right-target-positions 0.7872 -0.4824 -0.5670 -2.3592 -0.0158 2.6981 0.4468
```

문을 닫은 수납장은 손잡이가 왼손 손가락 사이에 오게, 책은 오른손 손가락 사이에 세워 놓고 잡는다.

```bash
ros2 action send_goal /left_franka_gripper/grasp franka_msgs/action/Grasp "{width: 0.0, epsilon: {inner: 0.08, outer: 0.08}, speed: 0.05, force: 30.0}"
ros2 action send_goal /right_franka_gripper/grasp franka_msgs/action/Grasp "{width: 0.0, epsilon: {inner: 0.08, outer: 0.08}, speed: 0.05, force: 30.0}"
```

**T3** 입력을 확인하고 시작한다. 정지는 따로 보낸다.

```bash
ros2 topic echo --once /cabinet_book_insert/door_angle   # 약 0
ros2 topic echo --once /cabinet_book_insert/book_pose    # 약 (0.630, -0.390, 0.456)
ros2 service call /ppo_cabinet_book_insert_policy_node/start_policy std_srvs/srv/Trigger {}
```

```bash
ros2 service call /ppo_cabinet_book_insert_policy_node/stop_policy std_srvs/srv/Trigger {}
```

- 문이 약 1.3 s 만에 크게 열리고 실물에서 118–125°까지 간다. 로봇 왼쪽 앞을 비워 둔다.
- 왼손이 미끄러지거나 수납장이 밀리면 바로 정지한다.
- 자세한 절차: [dual_fr3_cabinet_book_experi_step.md](dual_fr3_cabinet_book_experi_step.md), 배치: [dual_fr3_cabinet_book_layout_75cm.md](dual_fr3_cabinet_book_layout_75cm.md)

## 9. LiftCube, Reach

**LiftCube** (오른손 그리퍼, `/cube_tf`)

```bash
ros2 launch fr3_husky_nn_policy dual_fr3_lift_sim2real_policy.launch.py launch_move_group:=true \
  object_pose_topic:=/cube_tf goal_xy_reference:=range_center goal_z_m:=0.50 shadow_mode:=true
```

ready 이동과 그리퍼 열기는 [7절](#7-cube-pick-and-place)과 같다. 끝나도 큐브를 쥐고 있으니 받친 뒤 연다. 자세한 절차: [dual_fr3_liftcube_sim2real_experi_step.md](dual_fr3_liftcube_sim2real_experi_step.md)

**Reach** (양팔 판, 비전 없음)

```bash
# T1
ros2 launch fr3_husky_nn_policy dual_fr3_reach_policy.launch.py launch_move_group:=true shadow_mode:=true
# T2: ready로 옮긴 뒤 목표 x y z 입력 (예: 0.50 0.00 0.20)
ros2 run fr3_husky_task_manager move_to_joint
ros2 run fr3_husky_nn_policy reach_target_cli
```

체크포인트에 따라 `reach_policy_step_action`이 달라진다. [정책 패키지 README](../fr3_husky_nn_policy/README.md)의 Reach 절을 본다.

## 10. Husky 움직이기

팔은 지금 자세로 잡고 바퀴만 움직인다. **정책 launch나 `fr3_action_controller`를 먼저 끈다.**

**T1** 그리퍼가 없으면 `load_gripper:=false`로 바꾼다.

```bash
ros2 launch fr3_husky_controller fr3_husky_action_controller.launch.py robot_side:=dual load_gripper:=true launch_move_group:=false
```

`Configured and activated dual_fr3_husky_action_controller`를 확인한다.

**T2** 켜 둔다. 여기서 Ctrl+C를 누르면 바퀴 명령이 취소된다.

```bash
ros2 action send_goal /fr3_husky_husky_move fr3_husky_msgs/action/MobileMove "{}"
```

**T3** 약 0.2 m/s로 2 s 전진한 뒤 정지한다.

```bash
ros2 topic pub -r 10 --times 20 /cmd_vel geometry_msgs/msg/Twist "{linear: {x: 0.2}}" && \
ros2 topic pub -r 10 --times 10 /cmd_vel geometry_msgs/msg/Twist "{}"
```

- **명령 시간 초과(timeout)가 없다.** 보내기를 멈춰도 마지막 속도로 계속 간다. 0을 여러 번 보내서 멈춘다. 급하면 T2에서 Ctrl+C를 누르거나 조이스틱 버튼 5를 누른다(누르는 동안만 정지).
- 키보드: `python3 fr3_husky_controller/scripts/keyborad_husky_cmd.py`. w/s 직진 ±0.5 m/s, a/d 회전 ±1.0 rad/s, esc 종료. 다른 창에서 누른 키도 명령이 된다.
- 자세한 설명: [husky_mobile_move.md](husky_mobile_move.md), 측정 결과: [husky_base_sysid_summary.md](husky_base_sysid_summary.md)

## 11. MuJoCo로 먼저 보기

| 대상 | 방법 |
|---|---|
| 컨트롤러 launch 두 개 | `use_mujoco:=true` 추가 |
| Box | `use_mujoco:=true`. 박스와 `/box_pose`도 만들어 준다 |
| Reach | `use_mujoco:=true` |
| Cube, LiftCube | 인자는 있지만 launch가 큐브를 장면에 넣지 않는다 |
| Cabinet | `use_mujoco` 인자 없음 |

```bash
ros2 launch fr3_husky_nn_policy dual_fr3_boxlift_policy.launch.py use_mujoco:=true \
  model_path:=$PWD/fr3_husky_nn_policy/models/dual_fr3_boxlift_pregrasp_wide_rollalign_curriculum_realdrop_sysid3_s43_model5999.npz \
  box_size_m:="[0.310, 0.410, 0.280]" start_pose:=hover mujoco_hover_box:="[0.45, 0.0, 0.0]" goal_z_m:=0.20 \
  shadow_mode:=false
```

MuJoCo에서는 `box_pose_topic`과 `box_position_offset_m`을 주지 않는다. 다른 인자는 [MUJOCO.md](../MUJOCO.md)를 본다.

## 12. 문제 생길 때

| 증상 | 할 일 |
|---|---|
| `package 'franka_description' not found` | `jh_ws`를 source하지 않았다. [2절](#2-공통-준비) |
| 새 launch 인자가 무시됨, `/left_service_server`가 없음 | source 순서가 틀렸다. 새 터미널에서 다시 |
| `start_policy`는 성공인데 팔이 안 움직임 | `shadow_mode:=true`다. T1을 `false`로 다시 |
| `move_to_joint`가 MoveIt을 못 찾음 | T1에 `launch_move_group:=true` |
| `move_to_joint` 거부: `not available on the position command interface` | `policy_move_to_joint`를 쓴다 |
| `checkpoint trained for command_interface ...` | 모델과 launch 모드가 다르다. 로그에 나온 모드로 다시 |
| `arms are ... rad from the hover pose` | hover 이동을 다시 |
| `right arm is not at the training ready pose` | `move_to_joint`를 인자 없이 실행 |
| `open the right gripper first` | 그리퍼 열기 |
| 물체 pose가 `missing` / `stale` | `ros2 topic hz`로 비전 확인. Cabinet은 FK 노드 로그 확인 |
| `franka gripper ... action servers are not ready` | `load_gripper:=true`와 T1의 `Connected to gripper` 확인 |
| `use_estop=true but joystick is not connected` | `joy_node`가 안 떴다. 다른 터미널에서 `ros2 run joy joy_node` 뒤 T1을 다시 |
| `fault: joint state is stale` | reflex로 멈춘 것이다. 물체를 받친다 → Desk에서 에러를 푼다 → T1을 다시 띄운다 → **임계값, 필터, K를 다시 넣는다** |

## 13. 현재 제한

- **Husky를 주행하면서 정책을 추론할 수 없다.** Husky 컨트롤러에 정책 action이 없고 관절 상태 토픽도 다르다.
- **position 모드 정책은 Box만 있다.** Cube, Cabinet, LiftCube, Reach launch에는 `command_interface`가 없다.
- **모드 검사가 되는 모델은 일부다.** Box 모델 대부분에는 torque/position 정보가 없어서 다른 모드로 띄워도 경고만 나온다. 특히 `position_realdrop`은 position 전용인데 `effort`로 띄워도 막히지 않는다. Cube와 Cabinet 노드에는 모드 검사가 없다.
- `gripper_move`는 동작하지 않는다([2절](#그리퍼-명령)).
