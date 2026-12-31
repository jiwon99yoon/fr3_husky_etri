# 큐브 정책 비교 진행표 (12-31): C · A · nodelay

updated : 261231 (3판: 비전 수정 뒤 C 01부터 다시, C OOD 추가. 이 순서로는 실물에서 아직 돌려 보지 않음)

카메라 calibration과 자리 표시([experi_261231_cube_prep.md](experi_261231_cube_prep.md))를 끝낸 뒤, **세 정책을 같은 자리에서 돌려 비교하는 문서**다. [experi_261223_gripper.md](experi_261223_gripper.md) 2·4·5·7절에서 정책 비교만 뽑았다. 이 문서만 보고 위에서 아래로 하면 된다. 회차마다 모든 명령을 그대로 적었으니 블록을 하나씩 복사해 붙여 넣는다.

## 한눈에 보기

| 정책 | 학습 때 그리퍼 지연 | 그 밖의 차이 | 모델 파일 (`dual_fr3_pick_place_cube_...`) |
|---|---|---|---|
| **C** | 실측보다 넓게 (시작 지연 0.25–1.2 s) | 오른팔 실측 마찰 포함 | `prevact_sysid3dr_gripwide_s43_model5999` |
| **A** | 실측 정도 (0.42–0.9 s, 10%는 0.9–1.5 s) | 기본 팔 모델 | `prevact_s43_model5999` |
| **nodelay** | **없음** | 관측 38개(C·A는 37개), seed 42 | `settledr_nogripdelay_s42_model5999` |

| 비교 | 묻는 것 | sim 성공 (128개 중, 실측 그리퍼) | 실물 예상 |
|---|---|---|---|
| **C·A 대 nodelay** | 그리퍼 지연을 넣고 학습해야 하나 | C 127, A 128, nodelay **0** | C·A는 대부분 성공, nodelay는 0/5 근처 |
| C 대 A | 지연을 더 넓혀 학습하면 나은가 | 거의 같음 | 5–10회로는 차이가 안 보일 수 있다 |

| ☐ | 순서 | 회차 | 시간 |
|---|---|---|---|
| ☐ | 1. 준비 | – | 5분 |
| ☐ | 2. 블록 1: C → A → nodelay | 5 + 5 + 5 | 1시간 |
| ☐ | 2-1-2. C OOD (C 01–05 바로 뒤) | 5 | 15분 |
| ☐ | 3. 블록 2: A → C (시간이 되면) | 5 + 5 | 40분 |
| ☐ | 4. 집계 | – | 5분 |

블록 2에서 순서를 뒤집는 것은 시간이 지나며 생기는 변화(조명, 큐브 자리)가 한 정책에만 몰리지 않게 하려는 것이다.

### 이번 시험의 큐브 위치 오차

- 12-31 17시의 R1–R5 비전 확인은 `POSITION-DEPENDENT OFFSET`이었다(R2는 기울기 49°로 잘못 잰 값, 나머지는 x −1.9 – +0.2, y +0.5 – +0.9, z +0.8 – +1.7 cm). **2 cm까지는 괜찮다고 보고 다시 재지 않는다.** 보정값은 넣지 않는다(`[0, 0, 0]`).
- **그 뒤 비전 코드를 고쳤다**(`aruco_realsense` `e885a52`: R2·R5에서 마커 하나로 볼 때 큐브가 기울어 보이던 문제). 그 전의 C 5회와 shadow는 비교에 넣지 않고 `data/old_cube_261231_before_vision_fix/`로 옮겼다. **C 01부터 새로 센다.** 비전 PC도 이 커밋이어야 한다.
- 정책 사이 비교는 할 수 있다. **세 정책 모두 같은 테이프에, 같은 방법으로** 세우기 때문이다. 큐브 자리를 중간에 바꾸지 않는다.
- 성공률의 절댓값은 이 오차만큼 낮게 나올 수 있다. sim 숫자와 바로 견주지 않는다. 학습 때 비전 잡음은 약 1 cm다.
- 한 자리에서만 **세 정책이 모두** 실패하면 정책보다 그 자리의 위치 오차를 먼저 의심한다.

---

## 1. 준비

### 1-1. 시작 전 확인

- [ ] 왼팔 판, 오른팔 그리퍼(UMI 손끝). R1–R5 테이프가 붙어 있다.
- [ ] calibration 뒤로 Husky, 책상, 카메라를 움직이지 않았다.
- [ ] 책상 위에는 큐브만 있다. 책상 오른쪽 바닥에 부드러운 것을 깐다(nodelay에서 큐브가 떨어질 수 있다).
- [ ] 비상정지를 쥘 사람이 있다. 팔은 최대 약 2 rad/s로 **빠르게** 움직인다.

### 1-2. 터미널 네 개 열기

| 터미널 | 쓰는 곳 | 켜 두는 것 |
|---|---|---|
| **T1** | 정책 launch | 정책 하나를 하는 동안 계속 |
| **T2** | 자세, 그리퍼, 목표, 시작, 요약 | – |
| **T3** | **정지 전용** | 정지 명령을 쳐 두고 대기 |
| **T4** | bag 기록 | 한 회차 동안 |

**T1, T2, T3, T4 각각에 아래를 붙여 넣는다.** 터미널을 새로 열 때마다 다시 한다.

```bash
source ~/jh_ws/ros2_ws/install/setup.bash
source ~/jw_ws/install/setup.bash
cd ~/jw_ws/src/fr3_husky
```

### 1-3. 비전 PC

```bash
cd ~/jw_ws/src/aruco_realsense && python3 7_publish_cube_tf.py
```

- T1을 띄운 뒤 `fps`가 30 근처이고 `no TF` 경고가 없어야 한다. 시험이 끝날 때까지 그대로 둔다.
- `fps`가 몇 fps로 떨어지면 시험을 멈추고 카메라 전원과 USB를 다시 꽂는다. 이때 카메라 몸체를 건드리지 않는다.

---

## 2. 블록 1: C → A → nodelay

바로 가기
- C: [C 01 (R1)](#c01) · [C 02 (R2)](#c02) · [C 03 (R3)](#c03) · [C 04 (R4)](#c04) · [C 05 (R5)](#c05)
- A: [A 01 (R1)](#a01) · [A 02 (R2)](#a02) · [A 03 (R3)](#a03) · [A 04 (R4)](#a04) · [A 05 (R5)](#a05)
- nodelay: [nodelay 01 (R1)](#nodelay01) · [nodelay 02 (R2)](#nodelay02) · [nodelay 03 (R3)](#nodelay03) · [nodelay 04 (R4)](#nodelay04) · [nodelay 05 (R5)](#nodelay05)

**모든 회차에 공통**
- **실패한 회차도 다시 하지 않고 그대로 센다.** 통신 reflex도 실패로 적고 메모에 남긴다.
- **먼저 닫힘:** 손가락이 큐브에 닿기 전에 닫혀 큐브를 밀거나 놓치는 것.
- **떨림:** 내려놓고 열기 전 약 2초 동안 팔이 떠는 것.
- 큐브를 쥐었는지 확인하기 전에 들기 시작하는 것은 정상이다.
- 성공한 직후 그리퍼가 공중에서 다시 닫힐 수 있다. 다음 회차 ①에서 연다.

### 2-1. C (5회)

#### C 명령 모드 launch

**T1** (앞의 launch가 꺼져 있어야 한다)
```bash
ros2 launch fr3_husky_nn_policy dual_fr3_pick_place_cube_policy.launch.py shadow_mode:=false launch_move_group:=true \
  goal_xy_m:="[0.50, -0.34]" \
  model_path:=$HOME/jw_ws/src/fr3_husky/fr3_husky_nn_policy/models/dual_fr3_pick_place_cube_prevact_sysid3dr_gripwide_s43_model5999.npz
```
→ T1 로그에서 세 가지를 확인한다.
- `Loaded .../dual_fr3_pick_place_cube_prevact_sysid3dr_gripwide_s43_model5999.npz (37->8 tanh, real region, source 152e95e47b51...)`
- `mode=COMMAND`
- `[right_franka_gripper]: Connected to gripper`

그다음 비전 PC에서 `fps`가 30 근처이고 `no TF` 경고가 없는지 본다.

이 launch를 켜 둔 채 다섯 회차를 한다.

**T2 — 비전 확인 (C 01 전에 한 번, 비전 코드를 고쳤으므로)**

R1 테이프에 큐브를 세우고 실행한다. 로봇은 움직이지 않는다.
```bash
ros2 run fr3_husky_nn_policy cube_pose_check --seconds 5 --expect 0.50 -0.05 0.395 --expect-yaw 0 --label R1_before_C
```
→ `noise`, `tilt`, `dropouts`가 `OK`이고 `vs expected`의 차이가 2 cm 안이면 시작한다(1.5 cm를 넘으면 `FAIL`로 나오지만 2 cm까지는 진행한다).

<a id="c01"></a>

#### C 01 — R1: 큐브 (0.50, -0.05) → 목표 [0.50, -0.34]

**① T2 — 시작 자세, 그리퍼 열기**
```bash
ros2 run fr3_husky_task_manager move_to_joint
```
→ 두 팔이 시작 자세로 간다. 멈출 때까지 기다린다.

```bash
ros2 action send_goal /right_franka_gripper/move franka_msgs/action/Move "{width: 0.08, speed: 0.1}"
```
→ 끝에 `Goal finished with status: SUCCEEDED`

**② 큐브 놓기:** R1 테이프에 세운다(앞 모서리에서 10 cm, 가운데 선에서 오른쪽 5 cm). 50 × 50 mm 면이 바닥, 앞면이 책상 앞 모서리와 나란하게. 세운 뒤 손을 뗀다.

**③ T4 — bag 켜기**
```bash
mkdir -p ~/jw_ws/bags/pickplace_cube
ros2 bag record --include-hidden-topics \
  -o ~/jw_ws/bags/pickplace_cube/cube_pp_C_01_$(date +%m%d_%H%M%S) \
  /dual_fr3/joint_states /right_franka_robot_state_broadcaster/robot_state \
  /right_franka_gripper/joint_states /right_franka_gripper/grasp/_action/status /right_franka_gripper/move/_action/status \
  /policy_joint_command /cube_tf /rosout
```
→ `Subscribed to topic ...`이 토픽마다 한 줄씩, 모두 8줄 나온다. 켜 둔 채로 둔다.

**④ T3 — 정지 명령을 붙여 넣고 Enter는 누르지 않는다**
```bash
ros2 service call /ppo_pickplace_cube_policy_node/stop_policy std_srvs/srv/Trigger {}
```

**⑤ T2 — 목표 R1 넣기**
```bash
ros2 param set /ppo_pickplace_cube_policy_node goal_xy_m "[0.50, -0.34]"
```
→ `Set parameter successful`. 이 줄이 안 나오면 시작하지 않는다.

**⑥ 비상정지를 손에 쥔다 → T2 — 정책 시작** (팔이 **바로, 빠르게** 움직인다)
```bash
ros2 service call /ppo_pickplace_cube_policy_node/start_policy std_srvs/srv/Trigger {}
```
→ `success=True`. `success=False`면 메시지의 이유를 6절에서 찾아 고치고 ⑤부터 다시 한다. 거부된 것은 회차로 세지 않는다.

**⑦ 끝날 때까지 본다** (최대 14초). 위험하면 T3에서 Enter, 급하면 비상정지. 큐브가 넘어져도 노드는 스스로 멈추지 않는다.
→ T1에 `Final cube vs goal: ...`, `Session result appended to ...`

**⑧ T4 — Ctrl+C로 bag을 끈다.** T3에 정지 명령이 남아 있으면 Ctrl+C로 지운다.

**⑨ T2 — 회차 요약**
```bash
ros2 run fr3_husky_nn_policy cube_run_summary
```
→ 마지막 줄 `for the table: success . | xy . cm | tilt . | longest real gap . s | ...`을 5절 표의 **C 01** 줄에 옮긴다.
→ 직접 본 것도 적는다: 실패한 곳(쥐기 / 옮기기 / 놓기), 먼저 닫힘, 놓기 전 떨림(없음 / 조금 / 큼)

<a id="c02"></a>

#### C 02 — R2: 큐브 (0.47, 0.00) → 목표 [0.50, -0.30]

**① T2 — 시작 자세, 그리퍼 열기**
```bash
ros2 run fr3_husky_task_manager move_to_joint
```
→ 두 팔이 시작 자세로 간다. 멈출 때까지 기다린다.

```bash
ros2 action send_goal /right_franka_gripper/move franka_msgs/action/Move "{width: 0.08, speed: 0.1}"
```
→ 끝에 `Goal finished with status: SUCCEEDED`

**② 큐브 놓기:** R2 테이프에 세운다(앞 모서리에서 7 cm, 가운데 선 위). 50 × 50 mm 면이 바닥, 앞면이 책상 앞 모서리와 나란하게. 세운 뒤 손을 뗀다.

**③ T4 — bag 켜기**
```bash
mkdir -p ~/jw_ws/bags/pickplace_cube
ros2 bag record --include-hidden-topics \
  -o ~/jw_ws/bags/pickplace_cube/cube_pp_C_02_$(date +%m%d_%H%M%S) \
  /dual_fr3/joint_states /right_franka_robot_state_broadcaster/robot_state \
  /right_franka_gripper/joint_states /right_franka_gripper/grasp/_action/status /right_franka_gripper/move/_action/status \
  /policy_joint_command /cube_tf /rosout
```
→ `Subscribed to topic ...`이 토픽마다 한 줄씩, 모두 8줄 나온다. 켜 둔 채로 둔다.

**④ T3 — 정지 명령을 붙여 넣고 Enter는 누르지 않는다**
```bash
ros2 service call /ppo_pickplace_cube_policy_node/stop_policy std_srvs/srv/Trigger {}
```

**⑤ T2 — 목표 R2 넣기**
```bash
ros2 param set /ppo_pickplace_cube_policy_node goal_xy_m "[0.50, -0.30]"
```
→ `Set parameter successful`. 이 줄이 안 나오면 시작하지 않는다.

**⑥ 비상정지를 손에 쥔다 → T2 — 정책 시작** (팔이 **바로, 빠르게** 움직인다)
```bash
ros2 service call /ppo_pickplace_cube_policy_node/start_policy std_srvs/srv/Trigger {}
```
→ `success=True`. `success=False`면 메시지의 이유를 6절에서 찾아 고치고 ⑤부터 다시 한다. 거부된 것은 회차로 세지 않는다.

**⑦ 끝날 때까지 본다** (최대 14초). 위험하면 T3에서 Enter, 급하면 비상정지. 큐브가 넘어져도 노드는 스스로 멈추지 않는다.
→ T1에 `Final cube vs goal: ...`, `Session result appended to ...`

**⑧ T4 — Ctrl+C로 bag을 끈다.** T3에 정지 명령이 남아 있으면 Ctrl+C로 지운다.

**⑨ T2 — 회차 요약**
```bash
ros2 run fr3_husky_nn_policy cube_run_summary
```
→ 마지막 줄 `for the table: success . | xy . cm | tilt . | longest real gap . s | ...`을 5절 표의 **C 02** 줄에 옮긴다.
→ 직접 본 것도 적는다: 실패한 곳(쥐기 / 옮기기 / 놓기), 먼저 닫힘, 놓기 전 떨림(없음 / 조금 / 큼)

<a id="c03"></a>

#### C 03 — R3: 큐브 (0.50, -0.10) → 목표 [0.47, -0.42]

**① T2 — 시작 자세, 그리퍼 열기**
```bash
ros2 run fr3_husky_task_manager move_to_joint
```
→ 두 팔이 시작 자세로 간다. 멈출 때까지 기다린다.

```bash
ros2 action send_goal /right_franka_gripper/move franka_msgs/action/Move "{width: 0.08, speed: 0.1}"
```
→ 끝에 `Goal finished with status: SUCCEEDED`

**② 큐브 놓기:** R3 테이프에 세운다(앞 모서리에서 10 cm, 가운데 선에서 오른쪽 10 cm). 50 × 50 mm 면이 바닥, 앞면이 책상 앞 모서리와 나란하게. 세운 뒤 손을 뗀다.

**③ T4 — bag 켜기**
```bash
mkdir -p ~/jw_ws/bags/pickplace_cube
ros2 bag record --include-hidden-topics \
  -o ~/jw_ws/bags/pickplace_cube/cube_pp_C_03_$(date +%m%d_%H%M%S) \
  /dual_fr3/joint_states /right_franka_robot_state_broadcaster/robot_state \
  /right_franka_gripper/joint_states /right_franka_gripper/grasp/_action/status /right_franka_gripper/move/_action/status \
  /policy_joint_command /cube_tf /rosout
```
→ `Subscribed to topic ...`이 토픽마다 한 줄씩, 모두 8줄 나온다. 켜 둔 채로 둔다.

**④ T3 — 정지 명령을 붙여 넣고 Enter는 누르지 않는다**
```bash
ros2 service call /ppo_pickplace_cube_policy_node/stop_policy std_srvs/srv/Trigger {}
```

**⑤ T2 — 목표 R3 넣기**
```bash
ros2 param set /ppo_pickplace_cube_policy_node goal_xy_m "[0.47, -0.42]"
```
→ `Set parameter successful`. 이 줄이 안 나오면 시작하지 않는다.

**⑥ 비상정지를 손에 쥔다 → T2 — 정책 시작** (팔이 **바로, 빠르게** 움직인다)
```bash
ros2 service call /ppo_pickplace_cube_policy_node/start_policy std_srvs/srv/Trigger {}
```
→ `success=True`. `success=False`면 메시지의 이유를 6절에서 찾아 고치고 ⑤부터 다시 한다. 거부된 것은 회차로 세지 않는다.

**⑦ 끝날 때까지 본다** (최대 14초). 위험하면 T3에서 Enter, 급하면 비상정지. 큐브가 넘어져도 노드는 스스로 멈추지 않는다.
→ T1에 `Final cube vs goal: ...`, `Session result appended to ...`

**⑧ T4 — Ctrl+C로 bag을 끈다.** T3에 정지 명령이 남아 있으면 Ctrl+C로 지운다.

**⑨ T2 — 회차 요약**
```bash
ros2 run fr3_husky_nn_policy cube_run_summary
```
→ 마지막 줄 `for the table: success . | xy . cm | tilt . | longest real gap . s | ...`을 5절 표의 **C 03** 줄에 옮긴다.
→ 직접 본 것도 적는다: 실패한 곳(쥐기 / 옮기기 / 놓기), 먼저 닫힘, 놓기 전 떨림(없음 / 조금 / 큼)

<a id="c04"></a>

#### C 04 — R4: 큐브 (0.53, 0.04) → 목표 [0.53, -0.25]

**① T2 — 시작 자세, 그리퍼 열기**
```bash
ros2 run fr3_husky_task_manager move_to_joint
```
→ 두 팔이 시작 자세로 간다. 멈출 때까지 기다린다.

```bash
ros2 action send_goal /right_franka_gripper/move franka_msgs/action/Move "{width: 0.08, speed: 0.1}"
```
→ 끝에 `Goal finished with status: SUCCEEDED`

**② 큐브 놓기:** R4 테이프에 세운다(앞 모서리에서 13 cm, 가운데 선에서 **왼쪽** 4 cm). 50 × 50 mm 면이 바닥, 앞면이 책상 앞 모서리와 나란하게. 세운 뒤 손을 뗀다.

**③ T4 — bag 켜기**
```bash
mkdir -p ~/jw_ws/bags/pickplace_cube
ros2 bag record --include-hidden-topics \
  -o ~/jw_ws/bags/pickplace_cube/cube_pp_C_04_$(date +%m%d_%H%M%S) \
  /dual_fr3/joint_states /right_franka_robot_state_broadcaster/robot_state \
  /right_franka_gripper/joint_states /right_franka_gripper/grasp/_action/status /right_franka_gripper/move/_action/status \
  /policy_joint_command /cube_tf /rosout
```
→ `Subscribed to topic ...`이 토픽마다 한 줄씩, 모두 8줄 나온다. 켜 둔 채로 둔다.

**④ T3 — 정지 명령을 붙여 넣고 Enter는 누르지 않는다**
```bash
ros2 service call /ppo_pickplace_cube_policy_node/stop_policy std_srvs/srv/Trigger {}
```

**⑤ T2 — 목표 R4 넣기**
```bash
ros2 param set /ppo_pickplace_cube_policy_node goal_xy_m "[0.53, -0.25]"
```
→ `Set parameter successful`. 이 줄이 안 나오면 시작하지 않는다.

**⑥ 비상정지를 손에 쥔다 → T2 — 정책 시작** (팔이 **바로, 빠르게** 움직인다)
```bash
ros2 service call /ppo_pickplace_cube_policy_node/start_policy std_srvs/srv/Trigger {}
```
→ `success=True`. `success=False`면 메시지의 이유를 6절에서 찾아 고치고 ⑤부터 다시 한다. 거부된 것은 회차로 세지 않는다.

**⑦ 끝날 때까지 본다** (최대 14초). 위험하면 T3에서 Enter, 급하면 비상정지. 큐브가 넘어져도 노드는 스스로 멈추지 않는다.
→ T1에 `Final cube vs goal: ...`, `Session result appended to ...`

**⑧ T4 — Ctrl+C로 bag을 끈다.** T3에 정지 명령이 남아 있으면 Ctrl+C로 지운다.

**⑨ T2 — 회차 요약**
```bash
ros2 run fr3_husky_nn_policy cube_run_summary
```
→ 마지막 줄 `for the table: success . | xy . cm | tilt . | longest real gap . s | ...`을 5절 표의 **C 04** 줄에 옮긴다.
→ 직접 본 것도 적는다: 실패한 곳(쥐기 / 옮기기 / 놓기), 먼저 닫힘, 놓기 전 떨림(없음 / 조금 / 큼)

<a id="c05"></a>

#### C 05 — R5: 큐브 (0.46, -0.06) → 목표 [0.46, -0.45]

**① T2 — 시작 자세, 그리퍼 열기**
```bash
ros2 run fr3_husky_task_manager move_to_joint
```
→ 두 팔이 시작 자세로 간다. 멈출 때까지 기다린다.

```bash
ros2 action send_goal /right_franka_gripper/move franka_msgs/action/Move "{width: 0.08, speed: 0.1}"
```
→ 끝에 `Goal finished with status: SUCCEEDED`

**② 큐브 놓기:** R5 테이프에 세운다(앞 모서리에서 6 cm, 가운데 선에서 오른쪽 6 cm). 50 × 50 mm 면이 바닥, 앞면이 책상 앞 모서리와 나란하게. 세운 뒤 손을 뗀다.

**③ T4 — bag 켜기**
```bash
mkdir -p ~/jw_ws/bags/pickplace_cube
ros2 bag record --include-hidden-topics \
  -o ~/jw_ws/bags/pickplace_cube/cube_pp_C_05_$(date +%m%d_%H%M%S) \
  /dual_fr3/joint_states /right_franka_robot_state_broadcaster/robot_state \
  /right_franka_gripper/joint_states /right_franka_gripper/grasp/_action/status /right_franka_gripper/move/_action/status \
  /policy_joint_command /cube_tf /rosout
```
→ `Subscribed to topic ...`이 토픽마다 한 줄씩, 모두 8줄 나온다. 켜 둔 채로 둔다.

**④ T3 — 정지 명령을 붙여 넣고 Enter는 누르지 않는다**
```bash
ros2 service call /ppo_pickplace_cube_policy_node/stop_policy std_srvs/srv/Trigger {}
```

**⑤ T2 — 목표 R5 넣기**
```bash
ros2 param set /ppo_pickplace_cube_policy_node goal_xy_m "[0.46, -0.45]"
```
→ `Set parameter successful`. 이 줄이 안 나오면 시작하지 않는다.

**⑥ 비상정지를 손에 쥔다 → T2 — 정책 시작** (팔이 **바로, 빠르게** 움직인다)
```bash
ros2 service call /ppo_pickplace_cube_policy_node/start_policy std_srvs/srv/Trigger {}
```
→ `success=True`. `success=False`면 메시지의 이유를 6절에서 찾아 고치고 ⑤부터 다시 한다. 거부된 것은 회차로 세지 않는다.

**⑦ 끝날 때까지 본다** (최대 14초). 위험하면 T3에서 Enter, 급하면 비상정지. 큐브가 넘어져도 노드는 스스로 멈추지 않는다.
→ T1에 `Final cube vs goal: ...`, `Session result appended to ...`

**⑧ T4 — Ctrl+C로 bag을 끈다.** T3에 정지 명령이 남아 있으면 Ctrl+C로 지운다.

**⑨ T2 — 회차 요약**
```bash
ros2 run fr3_husky_nn_policy cube_run_summary
```
→ 마지막 줄 `for the table: success . | xy . cm | tilt . | longest real gap . s | ...`을 5절 표의 **C 05** 줄에 옮긴다.
→ 직접 본 것도 적는다: 실패한 곳(쥐기 / 옮기기 / 놓기), 먼저 닫힘, 놓기 전 떨림(없음 / 조금 / 큼)

### 2-1-2. C OOD (5회, C 01–05를 마친 뒤 같은 launch에서)

학습 범위 **밖**에서도 되는지 본다. T1은 끄지 않는다. 노드의 `allow_ood`를 켜면 시작 검사가 학습 범위 대신 넓은 범위를 쓴다.

바로 가기: [OOD 01](#cood01) · [OOD 02](#cood02) · [OOD 03](#cood03) · [OOD 04](#cood04) · [OOD 05](#cood05)

| 회 | 벗어난 것 | 큐브 시작 (x, y) | 목표 (x, y) |
|---|---|---|---|
| OOD 01 | 시작이 더 멀다 (x) | 0.59, −0.08 | 0.50, −0.34 |
| OOD 02 | 시작이 더 왼쪽 (y) | 0.50, 0.10 | 0.50, −0.34 |
| OOD 03 | 시작이 더 오른쪽 (y) | 0.50, −0.20 | 0.50, −0.34 |
| OOD 04 | 목표가 더 멀다 (x) | 0.50, −0.05 (R1) | 0.61, −0.30 |
| OOD 05 | 시작과 목표가 거꾸로 (오른쪽 → 왼쪽) | 0.50, −0.34 | 0.50, −0.05 |

한 회차에서 한 가지만 벗어나게 골랐다(05는 시작과 목표 둘 다). 자리마다 1회라 "된다/안 된다"를 보는 용도다. 성공률로 쓰려면 같은 자리를 여러 번 한다. 이 자리들의 sim 결과는 아직 없다.

**주의**
- **학습하지 않은 자리라 팔이 어떻게 움직일지 모른다.** 비상정지를 쥐고, 이상하면 바로 T3에서 Enter.
- `allow_ood`를 켜도 막는 것: 큐브나 목표가 x 0.425–0.65, y −0.50–0.12 밖, 오른팔 축에서 0.62 m 밖, 큐브와 목표가 10 cm 안, 큐브가 넘어짐, 팔이 시작 자세가 아님. 책상 끝과 왼팔 쪽은 이래서 막힌다.
- 노드는 두 팔의 충돌을 검사하지 않는다. OOD 02와 05에서는 오른손이 왼팔 쪽으로 간다.

**T2 — OOD 켜기 (한 번만)**
```bash
ros2 param set /ppo_pickplace_cube_policy_node allow_ood true
```
→ `Set parameter successful`, T1에 `allow_ood ON`. `Parameter not declared`가 나오면 T1이 옛 노드다. T1을 껐다 다시 띄운다.

<a id="cood01"></a>

#### C OOD 01 — O1: 큐브 (0.59, -0.08) → 목표 [0.50, -0.34]

**① T2 — 시작 자세, 그리퍼 열기**
```bash
ros2 run fr3_husky_task_manager move_to_joint
```
→ 두 팔이 시작 자세로 간다. 멈출 때까지 기다린다.

```bash
ros2 action send_goal /right_franka_gripper/move franka_msgs/action/Move "{width: 0.08, speed: 0.1}"
```
→ 끝에 `Goal finished with status: SUCCEEDED`

**② 큐브 놓기:** 줄자로 재서 세운다(앞 모서리에서 19 cm, 가운데 선에서 오른쪽 8 cm). 50 × 50 mm 면이 바닥, 앞면이 책상 앞 모서리와 나란하게. 세운 뒤 손을 뗀다.

**③ T4 — bag 켜기**
```bash
mkdir -p ~/jw_ws/bags/pickplace_cube
ros2 bag record --include-hidden-topics \
  -o ~/jw_ws/bags/pickplace_cube/cube_pp_Cood_01_$(date +%m%d_%H%M%S) \
  /dual_fr3/joint_states /right_franka_robot_state_broadcaster/robot_state \
  /right_franka_gripper/joint_states /right_franka_gripper/grasp/_action/status /right_franka_gripper/move/_action/status \
  /policy_joint_command /cube_tf /rosout
```
→ `Subscribed to topic ...`이 토픽마다 한 줄씩, 모두 8줄 나온다. 켜 둔 채로 둔다.

**④ T3 — 정지 명령을 붙여 넣고 Enter는 누르지 않는다**
```bash
ros2 service call /ppo_pickplace_cube_policy_node/stop_policy std_srvs/srv/Trigger {}
```

**⑤ T2 — 목표 O1 넣기**
```bash
ros2 param set /ppo_pickplace_cube_policy_node goal_xy_m "[0.50, -0.34]"
```
→ `Set parameter successful`. 이 줄이 안 나오면 시작하지 않는다.

**⑥ 비상정지를 손에 쥔다 → T2 — 정책 시작** (팔이 **바로, 빠르게** 움직인다)
```bash
ros2 service call /ppo_pickplace_cube_policy_node/start_policy std_srvs/srv/Trigger {}
```
→ `success=True`이고 메시지에 `OOD`가 있어야 한다. `success=False`면 메시지의 이유를 6절에서 찾아 고치고 ⑤부터 다시 한다. 거부된 것은 회차로 세지 않는다.

**⑦ 끝날 때까지 본다** (최대 14초). 위험하면 T3에서 Enter, 급하면 비상정지. 큐브가 넘어져도 노드는 스스로 멈추지 않는다.
→ T1에 `Final cube vs goal: ...`, `Session result appended to ...`

**⑧ T4 — Ctrl+C로 bag을 끈다.** T3에 정지 명령이 남아 있으면 Ctrl+C로 지운다.

**⑨ T2 — 회차 요약**
```bash
ros2 run fr3_husky_nn_policy cube_run_summary
```
→ 마지막 줄 `for the table: success . | xy . cm | tilt . | longest real gap . s | ...`을 5절 OOD 표의 **OOD 01** 줄에 옮긴다.
→ 직접 본 것도 적는다: 실패한 곳(쥐기 / 옮기기 / 놓기), 먼저 닫힘, 놓기 전 떨림(없음 / 조금 / 큼)

<a id="cood02"></a>

#### C OOD 02 — O2: 큐브 (0.50, 0.10) → 목표 [0.50, -0.34]

**① T2 — 시작 자세, 그리퍼 열기**
```bash
ros2 run fr3_husky_task_manager move_to_joint
```
→ 두 팔이 시작 자세로 간다. 멈출 때까지 기다린다.

```bash
ros2 action send_goal /right_franka_gripper/move franka_msgs/action/Move "{width: 0.08, speed: 0.1}"
```
→ 끝에 `Goal finished with status: SUCCEEDED`

**② 큐브 놓기:** 줄자로 재서 세운다(앞 모서리에서 10 cm, 가운데 선에서 **왼쪽** 10 cm). 50 × 50 mm 면이 바닥, 앞면이 책상 앞 모서리와 나란하게. 세운 뒤 손을 뗀다.

**③ T4 — bag 켜기**
```bash
mkdir -p ~/jw_ws/bags/pickplace_cube
ros2 bag record --include-hidden-topics \
  -o ~/jw_ws/bags/pickplace_cube/cube_pp_Cood_02_$(date +%m%d_%H%M%S) \
  /dual_fr3/joint_states /right_franka_robot_state_broadcaster/robot_state \
  /right_franka_gripper/joint_states /right_franka_gripper/grasp/_action/status /right_franka_gripper/move/_action/status \
  /policy_joint_command /cube_tf /rosout
```
→ `Subscribed to topic ...`이 토픽마다 한 줄씩, 모두 8줄 나온다. 켜 둔 채로 둔다.

**④ T3 — 정지 명령을 붙여 넣고 Enter는 누르지 않는다**
```bash
ros2 service call /ppo_pickplace_cube_policy_node/stop_policy std_srvs/srv/Trigger {}
```

**⑤ T2 — 목표 O2 넣기**
```bash
ros2 param set /ppo_pickplace_cube_policy_node goal_xy_m "[0.50, -0.34]"
```
→ `Set parameter successful`. 이 줄이 안 나오면 시작하지 않는다.

**⑥ 비상정지를 손에 쥔다 → T2 — 정책 시작** (팔이 **바로, 빠르게** 움직인다)
```bash
ros2 service call /ppo_pickplace_cube_policy_node/start_policy std_srvs/srv/Trigger {}
```
→ `success=True`이고 메시지에 `OOD`가 있어야 한다. `success=False`면 메시지의 이유를 6절에서 찾아 고치고 ⑤부터 다시 한다. 거부된 것은 회차로 세지 않는다.

**⑦ 끝날 때까지 본다** (최대 14초). 위험하면 T3에서 Enter, 급하면 비상정지. 큐브가 넘어져도 노드는 스스로 멈추지 않는다.
→ T1에 `Final cube vs goal: ...`, `Session result appended to ...`

**⑧ T4 — Ctrl+C로 bag을 끈다.** T3에 정지 명령이 남아 있으면 Ctrl+C로 지운다.

**⑨ T2 — 회차 요약**
```bash
ros2 run fr3_husky_nn_policy cube_run_summary
```
→ 마지막 줄 `for the table: success . | xy . cm | tilt . | longest real gap . s | ...`을 5절 OOD 표의 **OOD 02** 줄에 옮긴다.
→ 직접 본 것도 적는다: 실패한 곳(쥐기 / 옮기기 / 놓기), 먼저 닫힘, 놓기 전 떨림(없음 / 조금 / 큼)

<a id="cood03"></a>

#### C OOD 03 — O3: 큐브 (0.50, -0.20) → 목표 [0.50, -0.34]

**① T2 — 시작 자세, 그리퍼 열기**
```bash
ros2 run fr3_husky_task_manager move_to_joint
```
→ 두 팔이 시작 자세로 간다. 멈출 때까지 기다린다.

```bash
ros2 action send_goal /right_franka_gripper/move franka_msgs/action/Move "{width: 0.08, speed: 0.1}"
```
→ 끝에 `Goal finished with status: SUCCEEDED`

**② 큐브 놓기:** 줄자로 재서 세운다(앞 모서리에서 10 cm, 가운데 선에서 오른쪽 20 cm). 50 × 50 mm 면이 바닥, 앞면이 책상 앞 모서리와 나란하게. 세운 뒤 손을 뗀다.

**③ T4 — bag 켜기**
```bash
mkdir -p ~/jw_ws/bags/pickplace_cube
ros2 bag record --include-hidden-topics \
  -o ~/jw_ws/bags/pickplace_cube/cube_pp_Cood_03_$(date +%m%d_%H%M%S) \
  /dual_fr3/joint_states /right_franka_robot_state_broadcaster/robot_state \
  /right_franka_gripper/joint_states /right_franka_gripper/grasp/_action/status /right_franka_gripper/move/_action/status \
  /policy_joint_command /cube_tf /rosout
```
→ `Subscribed to topic ...`이 토픽마다 한 줄씩, 모두 8줄 나온다. 켜 둔 채로 둔다.

**④ T3 — 정지 명령을 붙여 넣고 Enter는 누르지 않는다**
```bash
ros2 service call /ppo_pickplace_cube_policy_node/stop_policy std_srvs/srv/Trigger {}
```

**⑤ T2 — 목표 O3 넣기**
```bash
ros2 param set /ppo_pickplace_cube_policy_node goal_xy_m "[0.50, -0.34]"
```
→ `Set parameter successful`. 이 줄이 안 나오면 시작하지 않는다.

**⑥ 비상정지를 손에 쥔다 → T2 — 정책 시작** (팔이 **바로, 빠르게** 움직인다)
```bash
ros2 service call /ppo_pickplace_cube_policy_node/start_policy std_srvs/srv/Trigger {}
```
→ `success=True`이고 메시지에 `OOD`가 있어야 한다. `success=False`면 메시지의 이유를 6절에서 찾아 고치고 ⑤부터 다시 한다. 거부된 것은 회차로 세지 않는다.

**⑦ 끝날 때까지 본다** (최대 14초). 위험하면 T3에서 Enter, 급하면 비상정지. 큐브가 넘어져도 노드는 스스로 멈추지 않는다.
→ T1에 `Final cube vs goal: ...`, `Session result appended to ...`

**⑧ T4 — Ctrl+C로 bag을 끈다.** T3에 정지 명령이 남아 있으면 Ctrl+C로 지운다.

**⑨ T2 — 회차 요약**
```bash
ros2 run fr3_husky_nn_policy cube_run_summary
```
→ 마지막 줄 `for the table: success . | xy . cm | tilt . | longest real gap . s | ...`을 5절 OOD 표의 **OOD 03** 줄에 옮긴다.
→ 직접 본 것도 적는다: 실패한 곳(쥐기 / 옮기기 / 놓기), 먼저 닫힘, 놓기 전 떨림(없음 / 조금 / 큼)

<a id="cood04"></a>

#### C OOD 04 — O4: 큐브 (0.50, -0.05) → 목표 [0.61, -0.30]

**① T2 — 시작 자세, 그리퍼 열기**
```bash
ros2 run fr3_husky_task_manager move_to_joint
```
→ 두 팔이 시작 자세로 간다. 멈출 때까지 기다린다.

```bash
ros2 action send_goal /right_franka_gripper/move franka_msgs/action/Move "{width: 0.08, speed: 0.1}"
```
→ 끝에 `Goal finished with status: SUCCEEDED`

**② 큐브 놓기:** 줄자로 재서 세운다(R1 테이프 자리: 앞 모서리에서 10 cm, 가운데 선에서 오른쪽 5 cm). 50 × 50 mm 면이 바닥, 앞면이 책상 앞 모서리와 나란하게. 세운 뒤 손을 뗀다.

**③ T4 — bag 켜기**
```bash
mkdir -p ~/jw_ws/bags/pickplace_cube
ros2 bag record --include-hidden-topics \
  -o ~/jw_ws/bags/pickplace_cube/cube_pp_Cood_04_$(date +%m%d_%H%M%S) \
  /dual_fr3/joint_states /right_franka_robot_state_broadcaster/robot_state \
  /right_franka_gripper/joint_states /right_franka_gripper/grasp/_action/status /right_franka_gripper/move/_action/status \
  /policy_joint_command /cube_tf /rosout
```
→ `Subscribed to topic ...`이 토픽마다 한 줄씩, 모두 8줄 나온다. 켜 둔 채로 둔다.

**④ T3 — 정지 명령을 붙여 넣고 Enter는 누르지 않는다**
```bash
ros2 service call /ppo_pickplace_cube_policy_node/stop_policy std_srvs/srv/Trigger {}
```

**⑤ T2 — 목표 O4 넣기**
```bash
ros2 param set /ppo_pickplace_cube_policy_node goal_xy_m "[0.61, -0.30]"
```
→ `Set parameter successful`. 이 줄이 안 나오면 시작하지 않는다.

**⑥ 비상정지를 손에 쥔다 → T2 — 정책 시작** (팔이 **바로, 빠르게** 움직인다)
```bash
ros2 service call /ppo_pickplace_cube_policy_node/start_policy std_srvs/srv/Trigger {}
```
→ `success=True`이고 메시지에 `OOD`가 있어야 한다. `success=False`면 메시지의 이유를 6절에서 찾아 고치고 ⑤부터 다시 한다. 거부된 것은 회차로 세지 않는다.

**⑦ 끝날 때까지 본다** (최대 14초). 위험하면 T3에서 Enter, 급하면 비상정지. 큐브가 넘어져도 노드는 스스로 멈추지 않는다.
→ T1에 `Final cube vs goal: ...`, `Session result appended to ...`

**⑧ T4 — Ctrl+C로 bag을 끈다.** T3에 정지 명령이 남아 있으면 Ctrl+C로 지운다.

**⑨ T2 — 회차 요약**
```bash
ros2 run fr3_husky_nn_policy cube_run_summary
```
→ 마지막 줄 `for the table: success . | xy . cm | tilt . | longest real gap . s | ...`을 5절 OOD 표의 **OOD 04** 줄에 옮긴다.
→ 직접 본 것도 적는다: 실패한 곳(쥐기 / 옮기기 / 놓기), 먼저 닫힘, 놓기 전 떨림(없음 / 조금 / 큼)

<a id="cood05"></a>

#### C OOD 05 — O5: 큐브 (0.50, -0.34) → 목표 [0.50, -0.05]

**① T2 — 시작 자세, 그리퍼 열기**
```bash
ros2 run fr3_husky_task_manager move_to_joint
```
→ 두 팔이 시작 자세로 간다. 멈출 때까지 기다린다.

```bash
ros2 action send_goal /right_franka_gripper/move franka_msgs/action/Move "{width: 0.08, speed: 0.1}"
```
→ 끝에 `Goal finished with status: SUCCEEDED`

**② 큐브 놓기:** 줄자로 재서 세운다(앞 모서리에서 10 cm, 가운데 선에서 오른쪽 34 cm). 50 × 50 mm 면이 바닥, 앞면이 책상 앞 모서리와 나란하게. 세운 뒤 손을 뗀다.

**③ T4 — bag 켜기**
```bash
mkdir -p ~/jw_ws/bags/pickplace_cube
ros2 bag record --include-hidden-topics \
  -o ~/jw_ws/bags/pickplace_cube/cube_pp_Cood_05_$(date +%m%d_%H%M%S) \
  /dual_fr3/joint_states /right_franka_robot_state_broadcaster/robot_state \
  /right_franka_gripper/joint_states /right_franka_gripper/grasp/_action/status /right_franka_gripper/move/_action/status \
  /policy_joint_command /cube_tf /rosout
```
→ `Subscribed to topic ...`이 토픽마다 한 줄씩, 모두 8줄 나온다. 켜 둔 채로 둔다.

**④ T3 — 정지 명령을 붙여 넣고 Enter는 누르지 않는다**
```bash
ros2 service call /ppo_pickplace_cube_policy_node/stop_policy std_srvs/srv/Trigger {}
```

**⑤ T2 — 목표 O5 넣기**
```bash
ros2 param set /ppo_pickplace_cube_policy_node goal_xy_m "[0.50, -0.05]"
```
→ `Set parameter successful`. 이 줄이 안 나오면 시작하지 않는다.

**⑥ 비상정지를 손에 쥔다 → T2 — 정책 시작** (팔이 **바로, 빠르게** 움직인다)
```bash
ros2 service call /ppo_pickplace_cube_policy_node/start_policy std_srvs/srv/Trigger {}
```
→ `success=True`이고 메시지에 `OOD`가 있어야 한다. `success=False`면 메시지의 이유를 6절에서 찾아 고치고 ⑤부터 다시 한다. 거부된 것은 회차로 세지 않는다.

**⑦ 끝날 때까지 본다** (최대 14초). 위험하면 T3에서 Enter, 급하면 비상정지. 큐브가 넘어져도 노드는 스스로 멈추지 않는다.
→ T1에 `Final cube vs goal: ...`, `Session result appended to ...`

**⑧ T4 — Ctrl+C로 bag을 끈다.** T3에 정지 명령이 남아 있으면 Ctrl+C로 지운다.

**⑨ T2 — 회차 요약**
```bash
ros2 run fr3_husky_nn_policy cube_run_summary
```
→ 마지막 줄 `for the table: success . | xy . cm | tilt . | longest real gap . s | ...`을 5절 OOD 표의 **OOD 05** 줄에 옮긴다.
→ 직접 본 것도 적는다: 실패한 곳(쥐기 / 옮기기 / 놓기), 먼저 닫힘, 놓기 전 떨림(없음 / 조금 / 큼)

**OOD가 끝나면 T2 — 반드시 끈다** (목표를 먼저 학습 범위로 되돌린다)
```bash
ros2 param set /ppo_pickplace_cube_policy_node goal_xy_m "[0.50, -0.34]"
ros2 param set /ppo_pickplace_cube_policy_node allow_ood false
```
→ `Set parameter successful` 두 번. T1을 다시 띄워도 꺼진 상태로 시작한다.

**C 01–05와 OOD가 모두 끝나면 T1을 Ctrl+C로 끈다.**

---

### 2-2. A (shadow 1회 + 5회)

#### A shadow — R1 (정책은 팔을 움직이지 않는다, bag 없음)

**① T1 — A shadow launch**
```bash
ros2 launch fr3_husky_nn_policy dual_fr3_pick_place_cube_policy.launch.py shadow_mode:=true launch_move_group:=true \
  goal_xy_m:="[0.50, -0.34]" \
  model_path:=$HOME/jw_ws/src/fr3_husky/fr3_husky_nn_policy/models/dual_fr3_pick_place_cube_prevact_s43_model5999.npz
```
→ T1 로그에서 세 가지를 확인한다.
- `Loaded .../dual_fr3_pick_place_cube_prevact_s43_model5999.npz (37->8 tanh, real region, source e70e56ad2514...)`
- `mode=SHADOW`
- `[right_franka_gripper]: Connected to gripper`

그다음 비전 PC에서 `fps`가 30 근처이고 `no TF` 경고가 없는지 본다.

**② T2 — 시작 자세, 그리퍼 열기** (shadow여도 이 두 명령은 **로봇이 실제로 움직인다**)
```bash
ros2 run fr3_husky_task_manager move_to_joint
```
→ 두 팔이 시작 자세로 간다. 멈출 때까지 기다린다.

```bash
ros2 action send_goal /right_franka_gripper/move franka_msgs/action/Move "{width: 0.08, speed: 0.1}"
```
→ 끝에 `Goal finished with status: SUCCEEDED`

**③ 큐브 놓기:** R1 테이프에 세운다(앞 모서리에서 10 cm, 가운데 선에서 오른쪽 5 cm). 50 × 50 mm 면이 바닥, 앞면이 책상 앞 모서리와 나란하게. 세운 뒤 손을 뗀다.

**④ T2 — 목표 넣기**
```bash
ros2 param set /ppo_pickplace_cube_policy_node goal_xy_m "[0.50, -0.34]"
```
→ `Set parameter successful`. 이 줄이 안 나오면 시작하지 않는다.

**⑤ T2 — shadow 시작**
```bash
ros2 service call /ppo_pickplace_cube_policy_node/start_policy std_srvs/srv/Trigger {}
```
→ `success=True, message='shadow session started ...'`. 14초 뒤 T1에 `Session result appended to ...`

**⑥ T2 — 정책이 본 큐브 자리 확인**
```bash
cd ~/jw_ws/src/fr3_husky
D=$(ls -td data/dual_fr3_pick_place_cube/2*/ | head -n 1); echo $D
python3 -c "import csv; r=next(csv.DictReader(open('${D}trace.csv'))); print('cube', [round(float(r[f'obs_{i}']), 3) for i in (15, 16, 17)])"
```
→ `cube [0.50, -0.05, 0.395]`에서 각각 2 cm 안이면 통과. 더 크면 큐브 자리와 비전을 보고 ③부터 다시 한다.

**⑦ T1 — Ctrl+C로 끈다.** 로봇 launch가 다 꺼진 뒤 아래로 간다.

#### A 명령 모드 launch

**T1** (앞의 launch가 꺼져 있어야 한다)
```bash
ros2 launch fr3_husky_nn_policy dual_fr3_pick_place_cube_policy.launch.py shadow_mode:=false launch_move_group:=true \
  goal_xy_m:="[0.50, -0.34]" \
  model_path:=$HOME/jw_ws/src/fr3_husky/fr3_husky_nn_policy/models/dual_fr3_pick_place_cube_prevact_s43_model5999.npz
```
→ T1 로그에서 세 가지를 확인한다.
- `Loaded .../dual_fr3_pick_place_cube_prevact_s43_model5999.npz (37->8 tanh, real region, source e70e56ad2514...)`
- `mode=COMMAND`
- `[right_franka_gripper]: Connected to gripper`

그다음 비전 PC에서 `fps`가 30 근처이고 `no TF` 경고가 없는지 본다.

이 launch를 켜 둔 채 다섯 회차를 한다.

<a id="a01"></a>

#### A 01 — R1: 큐브 (0.50, -0.05) → 목표 [0.50, -0.34]

**① T2 — 시작 자세, 그리퍼 열기**
```bash
ros2 run fr3_husky_task_manager move_to_joint
```
→ 두 팔이 시작 자세로 간다. 멈출 때까지 기다린다.

```bash
ros2 action send_goal /right_franka_gripper/move franka_msgs/action/Move "{width: 0.08, speed: 0.1}"
```
→ 끝에 `Goal finished with status: SUCCEEDED`

**② 큐브 놓기:** R1 테이프에 세운다(앞 모서리에서 10 cm, 가운데 선에서 오른쪽 5 cm). 50 × 50 mm 면이 바닥, 앞면이 책상 앞 모서리와 나란하게. 세운 뒤 손을 뗀다.

**③ T4 — bag 켜기**
```bash
mkdir -p ~/jw_ws/bags/pickplace_cube
ros2 bag record --include-hidden-topics \
  -o ~/jw_ws/bags/pickplace_cube/cube_pp_A_01_$(date +%m%d_%H%M%S) \
  /dual_fr3/joint_states /right_franka_robot_state_broadcaster/robot_state \
  /right_franka_gripper/joint_states /right_franka_gripper/grasp/_action/status /right_franka_gripper/move/_action/status \
  /policy_joint_command /cube_tf /rosout
```
→ `Subscribed to topic ...`이 토픽마다 한 줄씩, 모두 8줄 나온다. 켜 둔 채로 둔다.

**④ T3 — 정지 명령을 붙여 넣고 Enter는 누르지 않는다**
```bash
ros2 service call /ppo_pickplace_cube_policy_node/stop_policy std_srvs/srv/Trigger {}
```

**⑤ T2 — 목표 R1 넣기**
```bash
ros2 param set /ppo_pickplace_cube_policy_node goal_xy_m "[0.50, -0.34]"
```
→ `Set parameter successful`. 이 줄이 안 나오면 시작하지 않는다.

**⑥ 비상정지를 손에 쥔다 → T2 — 정책 시작** (팔이 **바로, 빠르게** 움직인다)
```bash
ros2 service call /ppo_pickplace_cube_policy_node/start_policy std_srvs/srv/Trigger {}
```
→ `success=True`. `success=False`면 메시지의 이유를 6절에서 찾아 고치고 ⑤부터 다시 한다. 거부된 것은 회차로 세지 않는다.

**⑦ 끝날 때까지 본다** (최대 14초). 위험하면 T3에서 Enter, 급하면 비상정지. 큐브가 넘어져도 노드는 스스로 멈추지 않는다.
→ T1에 `Final cube vs goal: ...`, `Session result appended to ...`

**⑧ T4 — Ctrl+C로 bag을 끈다.** T3에 정지 명령이 남아 있으면 Ctrl+C로 지운다.

**⑨ T2 — 회차 요약**
```bash
ros2 run fr3_husky_nn_policy cube_run_summary
```
→ 마지막 줄 `for the table: success . | xy . cm | tilt . | longest real gap . s | ...`을 5절 표의 **A 01** 줄에 옮긴다.
→ 직접 본 것도 적는다: 실패한 곳(쥐기 / 옮기기 / 놓기), 먼저 닫힘, 놓기 전 떨림(없음 / 조금 / 큼)

<a id="a02"></a>

#### A 02 — R2: 큐브 (0.47, 0.00) → 목표 [0.50, -0.30]

**① T2 — 시작 자세, 그리퍼 열기**
```bash
ros2 run fr3_husky_task_manager move_to_joint
```
→ 두 팔이 시작 자세로 간다. 멈출 때까지 기다린다.

```bash
ros2 action send_goal /right_franka_gripper/move franka_msgs/action/Move "{width: 0.08, speed: 0.1}"
```
→ 끝에 `Goal finished with status: SUCCEEDED`

**② 큐브 놓기:** R2 테이프에 세운다(앞 모서리에서 7 cm, 가운데 선 위). 50 × 50 mm 면이 바닥, 앞면이 책상 앞 모서리와 나란하게. 세운 뒤 손을 뗀다.

**③ T4 — bag 켜기**
```bash
mkdir -p ~/jw_ws/bags/pickplace_cube
ros2 bag record --include-hidden-topics \
  -o ~/jw_ws/bags/pickplace_cube/cube_pp_A_02_$(date +%m%d_%H%M%S) \
  /dual_fr3/joint_states /right_franka_robot_state_broadcaster/robot_state \
  /right_franka_gripper/joint_states /right_franka_gripper/grasp/_action/status /right_franka_gripper/move/_action/status \
  /policy_joint_command /cube_tf /rosout
```
→ `Subscribed to topic ...`이 토픽마다 한 줄씩, 모두 8줄 나온다. 켜 둔 채로 둔다.

**④ T3 — 정지 명령을 붙여 넣고 Enter는 누르지 않는다**
```bash
ros2 service call /ppo_pickplace_cube_policy_node/stop_policy std_srvs/srv/Trigger {}
```

**⑤ T2 — 목표 R2 넣기**
```bash
ros2 param set /ppo_pickplace_cube_policy_node goal_xy_m "[0.50, -0.30]"
```
→ `Set parameter successful`. 이 줄이 안 나오면 시작하지 않는다.

**⑥ 비상정지를 손에 쥔다 → T2 — 정책 시작** (팔이 **바로, 빠르게** 움직인다)
```bash
ros2 service call /ppo_pickplace_cube_policy_node/start_policy std_srvs/srv/Trigger {}
```
→ `success=True`. `success=False`면 메시지의 이유를 6절에서 찾아 고치고 ⑤부터 다시 한다. 거부된 것은 회차로 세지 않는다.

**⑦ 끝날 때까지 본다** (최대 14초). 위험하면 T3에서 Enter, 급하면 비상정지. 큐브가 넘어져도 노드는 스스로 멈추지 않는다.
→ T1에 `Final cube vs goal: ...`, `Session result appended to ...`

**⑧ T4 — Ctrl+C로 bag을 끈다.** T3에 정지 명령이 남아 있으면 Ctrl+C로 지운다.

**⑨ T2 — 회차 요약**
```bash
ros2 run fr3_husky_nn_policy cube_run_summary
```
→ 마지막 줄 `for the table: success . | xy . cm | tilt . | longest real gap . s | ...`을 5절 표의 **A 02** 줄에 옮긴다.
→ 직접 본 것도 적는다: 실패한 곳(쥐기 / 옮기기 / 놓기), 먼저 닫힘, 놓기 전 떨림(없음 / 조금 / 큼)

<a id="a03"></a>

#### A 03 — R3: 큐브 (0.50, -0.10) → 목표 [0.47, -0.42]

**① T2 — 시작 자세, 그리퍼 열기**
```bash
ros2 run fr3_husky_task_manager move_to_joint
```
→ 두 팔이 시작 자세로 간다. 멈출 때까지 기다린다.

```bash
ros2 action send_goal /right_franka_gripper/move franka_msgs/action/Move "{width: 0.08, speed: 0.1}"
```
→ 끝에 `Goal finished with status: SUCCEEDED`

**② 큐브 놓기:** R3 테이프에 세운다(앞 모서리에서 10 cm, 가운데 선에서 오른쪽 10 cm). 50 × 50 mm 면이 바닥, 앞면이 책상 앞 모서리와 나란하게. 세운 뒤 손을 뗀다.

**③ T4 — bag 켜기**
```bash
mkdir -p ~/jw_ws/bags/pickplace_cube
ros2 bag record --include-hidden-topics \
  -o ~/jw_ws/bags/pickplace_cube/cube_pp_A_03_$(date +%m%d_%H%M%S) \
  /dual_fr3/joint_states /right_franka_robot_state_broadcaster/robot_state \
  /right_franka_gripper/joint_states /right_franka_gripper/grasp/_action/status /right_franka_gripper/move/_action/status \
  /policy_joint_command /cube_tf /rosout
```
→ `Subscribed to topic ...`이 토픽마다 한 줄씩, 모두 8줄 나온다. 켜 둔 채로 둔다.

**④ T3 — 정지 명령을 붙여 넣고 Enter는 누르지 않는다**
```bash
ros2 service call /ppo_pickplace_cube_policy_node/stop_policy std_srvs/srv/Trigger {}
```

**⑤ T2 — 목표 R3 넣기**
```bash
ros2 param set /ppo_pickplace_cube_policy_node goal_xy_m "[0.47, -0.42]"
```
→ `Set parameter successful`. 이 줄이 안 나오면 시작하지 않는다.

**⑥ 비상정지를 손에 쥔다 → T2 — 정책 시작** (팔이 **바로, 빠르게** 움직인다)
```bash
ros2 service call /ppo_pickplace_cube_policy_node/start_policy std_srvs/srv/Trigger {}
```
→ `success=True`. `success=False`면 메시지의 이유를 6절에서 찾아 고치고 ⑤부터 다시 한다. 거부된 것은 회차로 세지 않는다.

**⑦ 끝날 때까지 본다** (최대 14초). 위험하면 T3에서 Enter, 급하면 비상정지. 큐브가 넘어져도 노드는 스스로 멈추지 않는다.
→ T1에 `Final cube vs goal: ...`, `Session result appended to ...`

**⑧ T4 — Ctrl+C로 bag을 끈다.** T3에 정지 명령이 남아 있으면 Ctrl+C로 지운다.

**⑨ T2 — 회차 요약**
```bash
ros2 run fr3_husky_nn_policy cube_run_summary
```
→ 마지막 줄 `for the table: success . | xy . cm | tilt . | longest real gap . s | ...`을 5절 표의 **A 03** 줄에 옮긴다.
→ 직접 본 것도 적는다: 실패한 곳(쥐기 / 옮기기 / 놓기), 먼저 닫힘, 놓기 전 떨림(없음 / 조금 / 큼)

<a id="a04"></a>

#### A 04 — R4: 큐브 (0.53, 0.04) → 목표 [0.53, -0.25]

**① T2 — 시작 자세, 그리퍼 열기**
```bash
ros2 run fr3_husky_task_manager move_to_joint
```
→ 두 팔이 시작 자세로 간다. 멈출 때까지 기다린다.

```bash
ros2 action send_goal /right_franka_gripper/move franka_msgs/action/Move "{width: 0.08, speed: 0.1}"
```
→ 끝에 `Goal finished with status: SUCCEEDED`

**② 큐브 놓기:** R4 테이프에 세운다(앞 모서리에서 13 cm, 가운데 선에서 **왼쪽** 4 cm). 50 × 50 mm 면이 바닥, 앞면이 책상 앞 모서리와 나란하게. 세운 뒤 손을 뗀다.

**③ T4 — bag 켜기**
```bash
mkdir -p ~/jw_ws/bags/pickplace_cube
ros2 bag record --include-hidden-topics \
  -o ~/jw_ws/bags/pickplace_cube/cube_pp_A_04_$(date +%m%d_%H%M%S) \
  /dual_fr3/joint_states /right_franka_robot_state_broadcaster/robot_state \
  /right_franka_gripper/joint_states /right_franka_gripper/grasp/_action/status /right_franka_gripper/move/_action/status \
  /policy_joint_command /cube_tf /rosout
```
→ `Subscribed to topic ...`이 토픽마다 한 줄씩, 모두 8줄 나온다. 켜 둔 채로 둔다.

**④ T3 — 정지 명령을 붙여 넣고 Enter는 누르지 않는다**
```bash
ros2 service call /ppo_pickplace_cube_policy_node/stop_policy std_srvs/srv/Trigger {}
```

**⑤ T2 — 목표 R4 넣기**
```bash
ros2 param set /ppo_pickplace_cube_policy_node goal_xy_m "[0.53, -0.25]"
```
→ `Set parameter successful`. 이 줄이 안 나오면 시작하지 않는다.

**⑥ 비상정지를 손에 쥔다 → T2 — 정책 시작** (팔이 **바로, 빠르게** 움직인다)
```bash
ros2 service call /ppo_pickplace_cube_policy_node/start_policy std_srvs/srv/Trigger {}
```
→ `success=True`. `success=False`면 메시지의 이유를 6절에서 찾아 고치고 ⑤부터 다시 한다. 거부된 것은 회차로 세지 않는다.

**⑦ 끝날 때까지 본다** (최대 14초). 위험하면 T3에서 Enter, 급하면 비상정지. 큐브가 넘어져도 노드는 스스로 멈추지 않는다.
→ T1에 `Final cube vs goal: ...`, `Session result appended to ...`

**⑧ T4 — Ctrl+C로 bag을 끈다.** T3에 정지 명령이 남아 있으면 Ctrl+C로 지운다.

**⑨ T2 — 회차 요약**
```bash
ros2 run fr3_husky_nn_policy cube_run_summary
```
→ 마지막 줄 `for the table: success . | xy . cm | tilt . | longest real gap . s | ...`을 5절 표의 **A 04** 줄에 옮긴다.
→ 직접 본 것도 적는다: 실패한 곳(쥐기 / 옮기기 / 놓기), 먼저 닫힘, 놓기 전 떨림(없음 / 조금 / 큼)

<a id="a05"></a>

#### A 05 — R5: 큐브 (0.46, -0.06) → 목표 [0.46, -0.45]

**① T2 — 시작 자세, 그리퍼 열기**
```bash
ros2 run fr3_husky_task_manager move_to_joint
```
→ 두 팔이 시작 자세로 간다. 멈출 때까지 기다린다.

```bash
ros2 action send_goal /right_franka_gripper/move franka_msgs/action/Move "{width: 0.08, speed: 0.1}"
```
→ 끝에 `Goal finished with status: SUCCEEDED`

**② 큐브 놓기:** R5 테이프에 세운다(앞 모서리에서 6 cm, 가운데 선에서 오른쪽 6 cm). 50 × 50 mm 면이 바닥, 앞면이 책상 앞 모서리와 나란하게. 세운 뒤 손을 뗀다.

**③ T4 — bag 켜기**
```bash
mkdir -p ~/jw_ws/bags/pickplace_cube
ros2 bag record --include-hidden-topics \
  -o ~/jw_ws/bags/pickplace_cube/cube_pp_A_05_$(date +%m%d_%H%M%S) \
  /dual_fr3/joint_states /right_franka_robot_state_broadcaster/robot_state \
  /right_franka_gripper/joint_states /right_franka_gripper/grasp/_action/status /right_franka_gripper/move/_action/status \
  /policy_joint_command /cube_tf /rosout
```
→ `Subscribed to topic ...`이 토픽마다 한 줄씩, 모두 8줄 나온다. 켜 둔 채로 둔다.

**④ T3 — 정지 명령을 붙여 넣고 Enter는 누르지 않는다**
```bash
ros2 service call /ppo_pickplace_cube_policy_node/stop_policy std_srvs/srv/Trigger {}
```

**⑤ T2 — 목표 R5 넣기**
```bash
ros2 param set /ppo_pickplace_cube_policy_node goal_xy_m "[0.46, -0.45]"
```
→ `Set parameter successful`. 이 줄이 안 나오면 시작하지 않는다.

**⑥ 비상정지를 손에 쥔다 → T2 — 정책 시작** (팔이 **바로, 빠르게** 움직인다)
```bash
ros2 service call /ppo_pickplace_cube_policy_node/start_policy std_srvs/srv/Trigger {}
```
→ `success=True`. `success=False`면 메시지의 이유를 6절에서 찾아 고치고 ⑤부터 다시 한다. 거부된 것은 회차로 세지 않는다.

**⑦ 끝날 때까지 본다** (최대 14초). 위험하면 T3에서 Enter, 급하면 비상정지. 큐브가 넘어져도 노드는 스스로 멈추지 않는다.
→ T1에 `Final cube vs goal: ...`, `Session result appended to ...`

**⑧ T4 — Ctrl+C로 bag을 끈다.** T3에 정지 명령이 남아 있으면 Ctrl+C로 지운다.

**⑨ T2 — 회차 요약**
```bash
ros2 run fr3_husky_nn_policy cube_run_summary
```
→ 마지막 줄 `for the table: success . | xy . cm | tilt . | longest real gap . s | ...`을 5절 표의 **A 05** 줄에 옮긴다.
→ 직접 본 것도 적는다: 실패한 곳(쥐기 / 옮기기 / 놓기), 먼저 닫힘, 놓기 전 떨림(없음 / 조금 / 큼)

**A 다섯 회차가 끝나면 T1을 Ctrl+C로 끈다.**

---

### 2-3. nodelay (shadow 1회 + 5회)

**이 정책은 큐브를 넘어뜨릴 것으로 예상한다.** sim에서는 손끝이 큐브 앞 1.5–1.9 cm에 와서야 닫기를 보내고, 손가락이 늦게 움직이는 동안 열린 손이 큐브를 민다.

- 넘어지면 바로 T3에서 Enter를 누른다. 그대로 두면 손끝이 책상을 누를 수 있다.
- 책상 오른쪽 바닥에 부드러운 것을 깔았는지 다시 본다.
- 세 번 연속 같은 모양으로 넘어뜨리고 큐브나 손끝이 상할 것 같으면 그만두고 `3/3 실패`로 적는다.

#### nodelay shadow — R1 (정책은 팔을 움직이지 않는다, bag 없음)

**① T1 — nodelay shadow launch**
```bash
ros2 launch fr3_husky_nn_policy dual_fr3_pick_place_cube_policy.launch.py shadow_mode:=true launch_move_group:=true \
  goal_xy_m:="[0.50, -0.34]" \
  model_path:=$HOME/jw_ws/src/fr3_husky/fr3_husky_nn_policy/models/dual_fr3_pick_place_cube_settledr_nogripdelay_s42_model5999.npz
```
→ T1 로그에서 세 가지를 확인한다.
- `Loaded .../dual_fr3_pick_place_cube_settledr_nogripdelay_s42_model5999.npz (38->8 tanh, in-flight obs, real region, source d476a5db9e8b...)`
- `mode=SHADOW`
- `[right_franka_gripper]: Connected to gripper`

그다음 비전 PC에서 `fps`가 30 근처이고 `no TF` 경고가 없는지 본다.

**② T2 — 시작 자세, 그리퍼 열기** (shadow여도 이 두 명령은 **로봇이 실제로 움직인다**)
```bash
ros2 run fr3_husky_task_manager move_to_joint
```
→ 두 팔이 시작 자세로 간다. 멈출 때까지 기다린다.

```bash
ros2 action send_goal /right_franka_gripper/move franka_msgs/action/Move "{width: 0.08, speed: 0.1}"
```
→ 끝에 `Goal finished with status: SUCCEEDED`

**③ 큐브 놓기:** R1 테이프에 세운다(앞 모서리에서 10 cm, 가운데 선에서 오른쪽 5 cm). 50 × 50 mm 면이 바닥, 앞면이 책상 앞 모서리와 나란하게. 세운 뒤 손을 뗀다.

**④ T2 — 목표 넣기**
```bash
ros2 param set /ppo_pickplace_cube_policy_node goal_xy_m "[0.50, -0.34]"
```
→ `Set parameter successful`. 이 줄이 안 나오면 시작하지 않는다.

**⑤ T2 — shadow 시작**
```bash
ros2 service call /ppo_pickplace_cube_policy_node/start_policy std_srvs/srv/Trigger {}
```
→ `success=True, message='shadow session started ...'`. 14초 뒤 T1에 `Session result appended to ...`

**⑥ T2 — 정책이 본 큐브 자리 확인**
```bash
cd ~/jw_ws/src/fr3_husky
D=$(ls -td data/dual_fr3_pick_place_cube/2*/ | head -n 1); echo $D
python3 -c "import csv; r=next(csv.DictReader(open('${D}trace.csv'))); print('cube', [round(float(r[f'obs_{i}']), 3) for i in (15, 16, 17)])"
```
→ `cube [0.50, -0.05, 0.395]`에서 각각 2 cm 안이면 통과. 더 크면 큐브 자리와 비전을 보고 ③부터 다시 한다.

**⑦ T1 — Ctrl+C로 끈다.** 로봇 launch가 다 꺼진 뒤 아래로 간다.

#### nodelay 명령 모드 launch

**T1** (앞의 launch가 꺼져 있어야 한다)
```bash
ros2 launch fr3_husky_nn_policy dual_fr3_pick_place_cube_policy.launch.py shadow_mode:=false launch_move_group:=true \
  goal_xy_m:="[0.50, -0.34]" \
  model_path:=$HOME/jw_ws/src/fr3_husky/fr3_husky_nn_policy/models/dual_fr3_pick_place_cube_settledr_nogripdelay_s42_model5999.npz
```
→ T1 로그에서 세 가지를 확인한다.
- `Loaded .../dual_fr3_pick_place_cube_settledr_nogripdelay_s42_model5999.npz (38->8 tanh, in-flight obs, real region, source d476a5db9e8b...)`
- `mode=COMMAND`
- `[right_franka_gripper]: Connected to gripper`

그다음 비전 PC에서 `fps`가 30 근처이고 `no TF` 경고가 없는지 본다.

이 launch를 켜 둔 채 다섯 회차를 한다.

<a id="nodelay01"></a>

#### nodelay 01 — R1: 큐브 (0.50, -0.05) → 목표 [0.50, -0.34]

**① T2 — 시작 자세, 그리퍼 열기**
```bash
ros2 run fr3_husky_task_manager move_to_joint
```
→ 두 팔이 시작 자세로 간다. 멈출 때까지 기다린다.

```bash
ros2 action send_goal /right_franka_gripper/move franka_msgs/action/Move "{width: 0.08, speed: 0.1}"
```
→ 끝에 `Goal finished with status: SUCCEEDED`

**② 큐브 놓기:** R1 테이프에 세운다(앞 모서리에서 10 cm, 가운데 선에서 오른쪽 5 cm). 50 × 50 mm 면이 바닥, 앞면이 책상 앞 모서리와 나란하게. 세운 뒤 손을 뗀다.

**③ 휴대폰 영상 시작**(옆에서, 손과 큐브가 함께 보이게) **→ T4 — bag 켜기**
```bash
mkdir -p ~/jw_ws/bags/pickplace_cube
ros2 bag record --include-hidden-topics \
  -o ~/jw_ws/bags/pickplace_cube/cube_pp_nodelay_01_$(date +%m%d_%H%M%S) \
  /dual_fr3/joint_states /right_franka_robot_state_broadcaster/robot_state \
  /right_franka_gripper/joint_states /right_franka_gripper/grasp/_action/status /right_franka_gripper/move/_action/status \
  /policy_joint_command /cube_tf /rosout
```
→ `Subscribed to topic ...`이 토픽마다 한 줄씩, 모두 8줄 나온다. 켜 둔 채로 둔다.

**④ T3 — 정지 명령을 붙여 넣고 Enter는 누르지 않는다**
```bash
ros2 service call /ppo_pickplace_cube_policy_node/stop_policy std_srvs/srv/Trigger {}
```

**⑤ T2 — 목표 R1 넣기**
```bash
ros2 param set /ppo_pickplace_cube_policy_node goal_xy_m "[0.50, -0.34]"
```
→ `Set parameter successful`. 이 줄이 안 나오면 시작하지 않는다.

**⑥ 비상정지를 손에 쥔다 → T2 — 정책 시작** (팔이 **바로, 빠르게** 움직인다)
```bash
ros2 service call /ppo_pickplace_cube_policy_node/start_policy std_srvs/srv/Trigger {}
```
→ `success=True`. `success=False`면 메시지의 이유를 6절에서 찾아 고치고 ⑤부터 다시 한다. 거부된 것은 회차로 세지 않는다.

**⑦ 큐브가 넘어지거나 밀려나면 바로 T3에서 Enter.** 노드는 스스로 멈추지 않는다. 손끝이 책상을 계속 누르면 비상정지한다. 넘어지지 않으면 끝날 때까지(최대 14초) 둔다.
→ T1에 `Final cube vs goal: ...`, `Session result appended to ...`

**⑧ T4 — Ctrl+C로 bag을 끈다.** T3에 정지 명령이 남아 있으면 Ctrl+C로 지운다. 휴대폰 영상도 끈다.

**⑨ T2 — 회차 요약**
```bash
ros2 run fr3_husky_nn_policy cube_run_summary
```
→ 마지막 줄 `for the table: success . | xy . cm | tilt . | longest real gap . s | ...`을 5절 표의 **nodelay 01** 줄에 옮긴다.
→ 직접 본 것도 적는다: 열린 손으로 밀어 넘어뜨림 / 닫다가 넘어뜨림 / 쥐었다 놓침, 정지한 때, 영상 파일 이름

<a id="nodelay02"></a>

#### nodelay 02 — R2: 큐브 (0.47, 0.00) → 목표 [0.50, -0.30]

**① T2 — 시작 자세, 그리퍼 열기**
```bash
ros2 run fr3_husky_task_manager move_to_joint
```
→ 두 팔이 시작 자세로 간다. 멈출 때까지 기다린다.

```bash
ros2 action send_goal /right_franka_gripper/move franka_msgs/action/Move "{width: 0.08, speed: 0.1}"
```
→ 끝에 `Goal finished with status: SUCCEEDED`

**② 큐브 놓기:** R2 테이프에 세운다(앞 모서리에서 7 cm, 가운데 선 위). 50 × 50 mm 면이 바닥, 앞면이 책상 앞 모서리와 나란하게. 세운 뒤 손을 뗀다.

**③ 휴대폰 영상 시작**(옆에서, 손과 큐브가 함께 보이게) **→ T4 — bag 켜기**
```bash
mkdir -p ~/jw_ws/bags/pickplace_cube
ros2 bag record --include-hidden-topics \
  -o ~/jw_ws/bags/pickplace_cube/cube_pp_nodelay_02_$(date +%m%d_%H%M%S) \
  /dual_fr3/joint_states /right_franka_robot_state_broadcaster/robot_state \
  /right_franka_gripper/joint_states /right_franka_gripper/grasp/_action/status /right_franka_gripper/move/_action/status \
  /policy_joint_command /cube_tf /rosout
```
→ `Subscribed to topic ...`이 토픽마다 한 줄씩, 모두 8줄 나온다. 켜 둔 채로 둔다.

**④ T3 — 정지 명령을 붙여 넣고 Enter는 누르지 않는다**
```bash
ros2 service call /ppo_pickplace_cube_policy_node/stop_policy std_srvs/srv/Trigger {}
```

**⑤ T2 — 목표 R2 넣기**
```bash
ros2 param set /ppo_pickplace_cube_policy_node goal_xy_m "[0.50, -0.30]"
```
→ `Set parameter successful`. 이 줄이 안 나오면 시작하지 않는다.

**⑥ 비상정지를 손에 쥔다 → T2 — 정책 시작** (팔이 **바로, 빠르게** 움직인다)
```bash
ros2 service call /ppo_pickplace_cube_policy_node/start_policy std_srvs/srv/Trigger {}
```
→ `success=True`. `success=False`면 메시지의 이유를 6절에서 찾아 고치고 ⑤부터 다시 한다. 거부된 것은 회차로 세지 않는다.

**⑦ 큐브가 넘어지거나 밀려나면 바로 T3에서 Enter.** 노드는 스스로 멈추지 않는다. 손끝이 책상을 계속 누르면 비상정지한다. 넘어지지 않으면 끝날 때까지(최대 14초) 둔다.
→ T1에 `Final cube vs goal: ...`, `Session result appended to ...`

**⑧ T4 — Ctrl+C로 bag을 끈다.** T3에 정지 명령이 남아 있으면 Ctrl+C로 지운다. 휴대폰 영상도 끈다.

**⑨ T2 — 회차 요약**
```bash
ros2 run fr3_husky_nn_policy cube_run_summary
```
→ 마지막 줄 `for the table: success . | xy . cm | tilt . | longest real gap . s | ...`을 5절 표의 **nodelay 02** 줄에 옮긴다.
→ 직접 본 것도 적는다: 열린 손으로 밀어 넘어뜨림 / 닫다가 넘어뜨림 / 쥐었다 놓침, 정지한 때, 영상 파일 이름

<a id="nodelay03"></a>

#### nodelay 03 — R3: 큐브 (0.50, -0.10) → 목표 [0.47, -0.42]

**① T2 — 시작 자세, 그리퍼 열기**
```bash
ros2 run fr3_husky_task_manager move_to_joint
```
→ 두 팔이 시작 자세로 간다. 멈출 때까지 기다린다.

```bash
ros2 action send_goal /right_franka_gripper/move franka_msgs/action/Move "{width: 0.08, speed: 0.1}"
```
→ 끝에 `Goal finished with status: SUCCEEDED`

**② 큐브 놓기:** R3 테이프에 세운다(앞 모서리에서 10 cm, 가운데 선에서 오른쪽 10 cm). 50 × 50 mm 면이 바닥, 앞면이 책상 앞 모서리와 나란하게. 세운 뒤 손을 뗀다.

**③ 휴대폰 영상 시작**(옆에서, 손과 큐브가 함께 보이게) **→ T4 — bag 켜기**
```bash
mkdir -p ~/jw_ws/bags/pickplace_cube
ros2 bag record --include-hidden-topics \
  -o ~/jw_ws/bags/pickplace_cube/cube_pp_nodelay_03_$(date +%m%d_%H%M%S) \
  /dual_fr3/joint_states /right_franka_robot_state_broadcaster/robot_state \
  /right_franka_gripper/joint_states /right_franka_gripper/grasp/_action/status /right_franka_gripper/move/_action/status \
  /policy_joint_command /cube_tf /rosout
```
→ `Subscribed to topic ...`이 토픽마다 한 줄씩, 모두 8줄 나온다. 켜 둔 채로 둔다.

**④ T3 — 정지 명령을 붙여 넣고 Enter는 누르지 않는다**
```bash
ros2 service call /ppo_pickplace_cube_policy_node/stop_policy std_srvs/srv/Trigger {}
```

**⑤ T2 — 목표 R3 넣기**
```bash
ros2 param set /ppo_pickplace_cube_policy_node goal_xy_m "[0.47, -0.42]"
```
→ `Set parameter successful`. 이 줄이 안 나오면 시작하지 않는다.

**⑥ 비상정지를 손에 쥔다 → T2 — 정책 시작** (팔이 **바로, 빠르게** 움직인다)
```bash
ros2 service call /ppo_pickplace_cube_policy_node/start_policy std_srvs/srv/Trigger {}
```
→ `success=True`. `success=False`면 메시지의 이유를 6절에서 찾아 고치고 ⑤부터 다시 한다. 거부된 것은 회차로 세지 않는다.

**⑦ 큐브가 넘어지거나 밀려나면 바로 T3에서 Enter.** 노드는 스스로 멈추지 않는다. 손끝이 책상을 계속 누르면 비상정지한다. 넘어지지 않으면 끝날 때까지(최대 14초) 둔다.
→ T1에 `Final cube vs goal: ...`, `Session result appended to ...`

**⑧ T4 — Ctrl+C로 bag을 끈다.** T3에 정지 명령이 남아 있으면 Ctrl+C로 지운다. 휴대폰 영상도 끈다.

**⑨ T2 — 회차 요약**
```bash
ros2 run fr3_husky_nn_policy cube_run_summary
```
→ 마지막 줄 `for the table: success . | xy . cm | tilt . | longest real gap . s | ...`을 5절 표의 **nodelay 03** 줄에 옮긴다.
→ 직접 본 것도 적는다: 열린 손으로 밀어 넘어뜨림 / 닫다가 넘어뜨림 / 쥐었다 놓침, 정지한 때, 영상 파일 이름

<a id="nodelay04"></a>

#### nodelay 04 — R4: 큐브 (0.53, 0.04) → 목표 [0.53, -0.25]

**① T2 — 시작 자세, 그리퍼 열기**
```bash
ros2 run fr3_husky_task_manager move_to_joint
```
→ 두 팔이 시작 자세로 간다. 멈출 때까지 기다린다.

```bash
ros2 action send_goal /right_franka_gripper/move franka_msgs/action/Move "{width: 0.08, speed: 0.1}"
```
→ 끝에 `Goal finished with status: SUCCEEDED`

**② 큐브 놓기:** R4 테이프에 세운다(앞 모서리에서 13 cm, 가운데 선에서 **왼쪽** 4 cm). 50 × 50 mm 면이 바닥, 앞면이 책상 앞 모서리와 나란하게. 세운 뒤 손을 뗀다.

**③ 휴대폰 영상 시작**(옆에서, 손과 큐브가 함께 보이게) **→ T4 — bag 켜기**
```bash
mkdir -p ~/jw_ws/bags/pickplace_cube
ros2 bag record --include-hidden-topics \
  -o ~/jw_ws/bags/pickplace_cube/cube_pp_nodelay_04_$(date +%m%d_%H%M%S) \
  /dual_fr3/joint_states /right_franka_robot_state_broadcaster/robot_state \
  /right_franka_gripper/joint_states /right_franka_gripper/grasp/_action/status /right_franka_gripper/move/_action/status \
  /policy_joint_command /cube_tf /rosout
```
→ `Subscribed to topic ...`이 토픽마다 한 줄씩, 모두 8줄 나온다. 켜 둔 채로 둔다.

**④ T3 — 정지 명령을 붙여 넣고 Enter는 누르지 않는다**
```bash
ros2 service call /ppo_pickplace_cube_policy_node/stop_policy std_srvs/srv/Trigger {}
```

**⑤ T2 — 목표 R4 넣기**
```bash
ros2 param set /ppo_pickplace_cube_policy_node goal_xy_m "[0.53, -0.25]"
```
→ `Set parameter successful`. 이 줄이 안 나오면 시작하지 않는다.

**⑥ 비상정지를 손에 쥔다 → T2 — 정책 시작** (팔이 **바로, 빠르게** 움직인다)
```bash
ros2 service call /ppo_pickplace_cube_policy_node/start_policy std_srvs/srv/Trigger {}
```
→ `success=True`. `success=False`면 메시지의 이유를 6절에서 찾아 고치고 ⑤부터 다시 한다. 거부된 것은 회차로 세지 않는다.

**⑦ 큐브가 넘어지거나 밀려나면 바로 T3에서 Enter.** 노드는 스스로 멈추지 않는다. 손끝이 책상을 계속 누르면 비상정지한다. 넘어지지 않으면 끝날 때까지(최대 14초) 둔다.
→ T1에 `Final cube vs goal: ...`, `Session result appended to ...`

**⑧ T4 — Ctrl+C로 bag을 끈다.** T3에 정지 명령이 남아 있으면 Ctrl+C로 지운다. 휴대폰 영상도 끈다.

**⑨ T2 — 회차 요약**
```bash
ros2 run fr3_husky_nn_policy cube_run_summary
```
→ 마지막 줄 `for the table: success . | xy . cm | tilt . | longest real gap . s | ...`을 5절 표의 **nodelay 04** 줄에 옮긴다.
→ 직접 본 것도 적는다: 열린 손으로 밀어 넘어뜨림 / 닫다가 넘어뜨림 / 쥐었다 놓침, 정지한 때, 영상 파일 이름

<a id="nodelay05"></a>

#### nodelay 05 — R5: 큐브 (0.46, -0.06) → 목표 [0.46, -0.45]

**① T2 — 시작 자세, 그리퍼 열기**
```bash
ros2 run fr3_husky_task_manager move_to_joint
```
→ 두 팔이 시작 자세로 간다. 멈출 때까지 기다린다.

```bash
ros2 action send_goal /right_franka_gripper/move franka_msgs/action/Move "{width: 0.08, speed: 0.1}"
```
→ 끝에 `Goal finished with status: SUCCEEDED`

**② 큐브 놓기:** R5 테이프에 세운다(앞 모서리에서 6 cm, 가운데 선에서 오른쪽 6 cm). 50 × 50 mm 면이 바닥, 앞면이 책상 앞 모서리와 나란하게. 세운 뒤 손을 뗀다.

**③ 휴대폰 영상 시작**(옆에서, 손과 큐브가 함께 보이게) **→ T4 — bag 켜기**
```bash
mkdir -p ~/jw_ws/bags/pickplace_cube
ros2 bag record --include-hidden-topics \
  -o ~/jw_ws/bags/pickplace_cube/cube_pp_nodelay_05_$(date +%m%d_%H%M%S) \
  /dual_fr3/joint_states /right_franka_robot_state_broadcaster/robot_state \
  /right_franka_gripper/joint_states /right_franka_gripper/grasp/_action/status /right_franka_gripper/move/_action/status \
  /policy_joint_command /cube_tf /rosout
```
→ `Subscribed to topic ...`이 토픽마다 한 줄씩, 모두 8줄 나온다. 켜 둔 채로 둔다.

**④ T3 — 정지 명령을 붙여 넣고 Enter는 누르지 않는다**
```bash
ros2 service call /ppo_pickplace_cube_policy_node/stop_policy std_srvs/srv/Trigger {}
```

**⑤ T2 — 목표 R5 넣기**
```bash
ros2 param set /ppo_pickplace_cube_policy_node goal_xy_m "[0.46, -0.45]"
```
→ `Set parameter successful`. 이 줄이 안 나오면 시작하지 않는다.

**⑥ 비상정지를 손에 쥔다 → T2 — 정책 시작** (팔이 **바로, 빠르게** 움직인다)
```bash
ros2 service call /ppo_pickplace_cube_policy_node/start_policy std_srvs/srv/Trigger {}
```
→ `success=True`. `success=False`면 메시지의 이유를 6절에서 찾아 고치고 ⑤부터 다시 한다. 거부된 것은 회차로 세지 않는다.

**⑦ 큐브가 넘어지거나 밀려나면 바로 T3에서 Enter.** 노드는 스스로 멈추지 않는다. 손끝이 책상을 계속 누르면 비상정지한다. 넘어지지 않으면 끝날 때까지(최대 14초) 둔다.
→ T1에 `Final cube vs goal: ...`, `Session result appended to ...`

**⑧ T4 — Ctrl+C로 bag을 끈다.** T3에 정지 명령이 남아 있으면 Ctrl+C로 지운다. 휴대폰 영상도 끈다.

**⑨ T2 — 회차 요약**
```bash
ros2 run fr3_husky_nn_policy cube_run_summary
```
→ 마지막 줄 `for the table: success . | xy . cm | tilt . | longest real gap . s | ...`을 5절 표의 **nodelay 05** 줄에 옮긴다.
→ 직접 본 것도 적는다: 열린 손으로 밀어 넘어뜨림 / 닫다가 넘어뜨림 / 쥐었다 놓침, 정지한 때, 영상 파일 이름

**nodelay 다섯 회차가 끝나면 T1을 Ctrl+C로 끈다.**

---

## 3. 블록 2: A → C (시간이 되면)

shadow 없이 바로 명령 모드로 한다. 자리는 다시 R1–R5, 회차 번호는 06–10이다.

바로 가기
- A: [A 06 (R1)](#a06) · [A 07 (R2)](#a07) · [A 08 (R3)](#a08) · [A 09 (R4)](#a09) · [A 10 (R5)](#a10)
- C: [C 06 (R1)](#c06) · [C 07 (R2)](#c07) · [C 08 (R3)](#c08) · [C 09 (R4)](#c09) · [C 10 (R5)](#c10)

### 3-1. A (5회)

#### A 명령 모드 launch

**T1** (앞의 launch가 꺼져 있어야 한다)
```bash
ros2 launch fr3_husky_nn_policy dual_fr3_pick_place_cube_policy.launch.py shadow_mode:=false launch_move_group:=true \
  goal_xy_m:="[0.50, -0.34]" \
  model_path:=$HOME/jw_ws/src/fr3_husky/fr3_husky_nn_policy/models/dual_fr3_pick_place_cube_prevact_s43_model5999.npz
```
→ T1 로그에서 세 가지를 확인한다.
- `Loaded .../dual_fr3_pick_place_cube_prevact_s43_model5999.npz (37->8 tanh, real region, source e70e56ad2514...)`
- `mode=COMMAND`
- `[right_franka_gripper]: Connected to gripper`

그다음 비전 PC에서 `fps`가 30 근처이고 `no TF` 경고가 없는지 본다.

이 launch를 켜 둔 채 다섯 회차를 한다.

<a id="a06"></a>

#### A 06 — R1: 큐브 (0.50, -0.05) → 목표 [0.50, -0.34]

**① T2 — 시작 자세, 그리퍼 열기**
```bash
ros2 run fr3_husky_task_manager move_to_joint
```
→ 두 팔이 시작 자세로 간다. 멈출 때까지 기다린다.

```bash
ros2 action send_goal /right_franka_gripper/move franka_msgs/action/Move "{width: 0.08, speed: 0.1}"
```
→ 끝에 `Goal finished with status: SUCCEEDED`

**② 큐브 놓기:** R1 테이프에 세운다(앞 모서리에서 10 cm, 가운데 선에서 오른쪽 5 cm). 50 × 50 mm 면이 바닥, 앞면이 책상 앞 모서리와 나란하게. 세운 뒤 손을 뗀다.

**③ T4 — bag 켜기**
```bash
mkdir -p ~/jw_ws/bags/pickplace_cube
ros2 bag record --include-hidden-topics \
  -o ~/jw_ws/bags/pickplace_cube/cube_pp_A_06_$(date +%m%d_%H%M%S) \
  /dual_fr3/joint_states /right_franka_robot_state_broadcaster/robot_state \
  /right_franka_gripper/joint_states /right_franka_gripper/grasp/_action/status /right_franka_gripper/move/_action/status \
  /policy_joint_command /cube_tf /rosout
```
→ `Subscribed to topic ...`이 토픽마다 한 줄씩, 모두 8줄 나온다. 켜 둔 채로 둔다.

**④ T3 — 정지 명령을 붙여 넣고 Enter는 누르지 않는다**
```bash
ros2 service call /ppo_pickplace_cube_policy_node/stop_policy std_srvs/srv/Trigger {}
```

**⑤ T2 — 목표 R1 넣기**
```bash
ros2 param set /ppo_pickplace_cube_policy_node goal_xy_m "[0.50, -0.34]"
```
→ `Set parameter successful`. 이 줄이 안 나오면 시작하지 않는다.

**⑥ 비상정지를 손에 쥔다 → T2 — 정책 시작** (팔이 **바로, 빠르게** 움직인다)
```bash
ros2 service call /ppo_pickplace_cube_policy_node/start_policy std_srvs/srv/Trigger {}
```
→ `success=True`. `success=False`면 메시지의 이유를 6절에서 찾아 고치고 ⑤부터 다시 한다. 거부된 것은 회차로 세지 않는다.

**⑦ 끝날 때까지 본다** (최대 14초). 위험하면 T3에서 Enter, 급하면 비상정지. 큐브가 넘어져도 노드는 스스로 멈추지 않는다.
→ T1에 `Final cube vs goal: ...`, `Session result appended to ...`

**⑧ T4 — Ctrl+C로 bag을 끈다.** T3에 정지 명령이 남아 있으면 Ctrl+C로 지운다.

**⑨ T2 — 회차 요약**
```bash
ros2 run fr3_husky_nn_policy cube_run_summary
```
→ 마지막 줄 `for the table: success . | xy . cm | tilt . | longest real gap . s | ...`을 5절 표의 **A 06** 줄에 옮긴다.
→ 직접 본 것도 적는다: 실패한 곳(쥐기 / 옮기기 / 놓기), 먼저 닫힘, 놓기 전 떨림(없음 / 조금 / 큼)

<a id="a07"></a>

#### A 07 — R2: 큐브 (0.47, 0.00) → 목표 [0.50, -0.30]

**① T2 — 시작 자세, 그리퍼 열기**
```bash
ros2 run fr3_husky_task_manager move_to_joint
```
→ 두 팔이 시작 자세로 간다. 멈출 때까지 기다린다.

```bash
ros2 action send_goal /right_franka_gripper/move franka_msgs/action/Move "{width: 0.08, speed: 0.1}"
```
→ 끝에 `Goal finished with status: SUCCEEDED`

**② 큐브 놓기:** R2 테이프에 세운다(앞 모서리에서 7 cm, 가운데 선 위). 50 × 50 mm 면이 바닥, 앞면이 책상 앞 모서리와 나란하게. 세운 뒤 손을 뗀다.

**③ T4 — bag 켜기**
```bash
mkdir -p ~/jw_ws/bags/pickplace_cube
ros2 bag record --include-hidden-topics \
  -o ~/jw_ws/bags/pickplace_cube/cube_pp_A_07_$(date +%m%d_%H%M%S) \
  /dual_fr3/joint_states /right_franka_robot_state_broadcaster/robot_state \
  /right_franka_gripper/joint_states /right_franka_gripper/grasp/_action/status /right_franka_gripper/move/_action/status \
  /policy_joint_command /cube_tf /rosout
```
→ `Subscribed to topic ...`이 토픽마다 한 줄씩, 모두 8줄 나온다. 켜 둔 채로 둔다.

**④ T3 — 정지 명령을 붙여 넣고 Enter는 누르지 않는다**
```bash
ros2 service call /ppo_pickplace_cube_policy_node/stop_policy std_srvs/srv/Trigger {}
```

**⑤ T2 — 목표 R2 넣기**
```bash
ros2 param set /ppo_pickplace_cube_policy_node goal_xy_m "[0.50, -0.30]"
```
→ `Set parameter successful`. 이 줄이 안 나오면 시작하지 않는다.

**⑥ 비상정지를 손에 쥔다 → T2 — 정책 시작** (팔이 **바로, 빠르게** 움직인다)
```bash
ros2 service call /ppo_pickplace_cube_policy_node/start_policy std_srvs/srv/Trigger {}
```
→ `success=True`. `success=False`면 메시지의 이유를 6절에서 찾아 고치고 ⑤부터 다시 한다. 거부된 것은 회차로 세지 않는다.

**⑦ 끝날 때까지 본다** (최대 14초). 위험하면 T3에서 Enter, 급하면 비상정지. 큐브가 넘어져도 노드는 스스로 멈추지 않는다.
→ T1에 `Final cube vs goal: ...`, `Session result appended to ...`

**⑧ T4 — Ctrl+C로 bag을 끈다.** T3에 정지 명령이 남아 있으면 Ctrl+C로 지운다.

**⑨ T2 — 회차 요약**
```bash
ros2 run fr3_husky_nn_policy cube_run_summary
```
→ 마지막 줄 `for the table: success . | xy . cm | tilt . | longest real gap . s | ...`을 5절 표의 **A 07** 줄에 옮긴다.
→ 직접 본 것도 적는다: 실패한 곳(쥐기 / 옮기기 / 놓기), 먼저 닫힘, 놓기 전 떨림(없음 / 조금 / 큼)

<a id="a08"></a>

#### A 08 — R3: 큐브 (0.50, -0.10) → 목표 [0.47, -0.42]

**① T2 — 시작 자세, 그리퍼 열기**
```bash
ros2 run fr3_husky_task_manager move_to_joint
```
→ 두 팔이 시작 자세로 간다. 멈출 때까지 기다린다.

```bash
ros2 action send_goal /right_franka_gripper/move franka_msgs/action/Move "{width: 0.08, speed: 0.1}"
```
→ 끝에 `Goal finished with status: SUCCEEDED`

**② 큐브 놓기:** R3 테이프에 세운다(앞 모서리에서 10 cm, 가운데 선에서 오른쪽 10 cm). 50 × 50 mm 면이 바닥, 앞면이 책상 앞 모서리와 나란하게. 세운 뒤 손을 뗀다.

**③ T4 — bag 켜기**
```bash
mkdir -p ~/jw_ws/bags/pickplace_cube
ros2 bag record --include-hidden-topics \
  -o ~/jw_ws/bags/pickplace_cube/cube_pp_A_08_$(date +%m%d_%H%M%S) \
  /dual_fr3/joint_states /right_franka_robot_state_broadcaster/robot_state \
  /right_franka_gripper/joint_states /right_franka_gripper/grasp/_action/status /right_franka_gripper/move/_action/status \
  /policy_joint_command /cube_tf /rosout
```
→ `Subscribed to topic ...`이 토픽마다 한 줄씩, 모두 8줄 나온다. 켜 둔 채로 둔다.

**④ T3 — 정지 명령을 붙여 넣고 Enter는 누르지 않는다**
```bash
ros2 service call /ppo_pickplace_cube_policy_node/stop_policy std_srvs/srv/Trigger {}
```

**⑤ T2 — 목표 R3 넣기**
```bash
ros2 param set /ppo_pickplace_cube_policy_node goal_xy_m "[0.47, -0.42]"
```
→ `Set parameter successful`. 이 줄이 안 나오면 시작하지 않는다.

**⑥ 비상정지를 손에 쥔다 → T2 — 정책 시작** (팔이 **바로, 빠르게** 움직인다)
```bash
ros2 service call /ppo_pickplace_cube_policy_node/start_policy std_srvs/srv/Trigger {}
```
→ `success=True`. `success=False`면 메시지의 이유를 6절에서 찾아 고치고 ⑤부터 다시 한다. 거부된 것은 회차로 세지 않는다.

**⑦ 끝날 때까지 본다** (최대 14초). 위험하면 T3에서 Enter, 급하면 비상정지. 큐브가 넘어져도 노드는 스스로 멈추지 않는다.
→ T1에 `Final cube vs goal: ...`, `Session result appended to ...`

**⑧ T4 — Ctrl+C로 bag을 끈다.** T3에 정지 명령이 남아 있으면 Ctrl+C로 지운다.

**⑨ T2 — 회차 요약**
```bash
ros2 run fr3_husky_nn_policy cube_run_summary
```
→ 마지막 줄 `for the table: success . | xy . cm | tilt . | longest real gap . s | ...`을 5절 표의 **A 08** 줄에 옮긴다.
→ 직접 본 것도 적는다: 실패한 곳(쥐기 / 옮기기 / 놓기), 먼저 닫힘, 놓기 전 떨림(없음 / 조금 / 큼)

<a id="a09"></a>

#### A 09 — R4: 큐브 (0.53, 0.04) → 목표 [0.53, -0.25]

**① T2 — 시작 자세, 그리퍼 열기**
```bash
ros2 run fr3_husky_task_manager move_to_joint
```
→ 두 팔이 시작 자세로 간다. 멈출 때까지 기다린다.

```bash
ros2 action send_goal /right_franka_gripper/move franka_msgs/action/Move "{width: 0.08, speed: 0.1}"
```
→ 끝에 `Goal finished with status: SUCCEEDED`

**② 큐브 놓기:** R4 테이프에 세운다(앞 모서리에서 13 cm, 가운데 선에서 **왼쪽** 4 cm). 50 × 50 mm 면이 바닥, 앞면이 책상 앞 모서리와 나란하게. 세운 뒤 손을 뗀다.

**③ T4 — bag 켜기**
```bash
mkdir -p ~/jw_ws/bags/pickplace_cube
ros2 bag record --include-hidden-topics \
  -o ~/jw_ws/bags/pickplace_cube/cube_pp_A_09_$(date +%m%d_%H%M%S) \
  /dual_fr3/joint_states /right_franka_robot_state_broadcaster/robot_state \
  /right_franka_gripper/joint_states /right_franka_gripper/grasp/_action/status /right_franka_gripper/move/_action/status \
  /policy_joint_command /cube_tf /rosout
```
→ `Subscribed to topic ...`이 토픽마다 한 줄씩, 모두 8줄 나온다. 켜 둔 채로 둔다.

**④ T3 — 정지 명령을 붙여 넣고 Enter는 누르지 않는다**
```bash
ros2 service call /ppo_pickplace_cube_policy_node/stop_policy std_srvs/srv/Trigger {}
```

**⑤ T2 — 목표 R4 넣기**
```bash
ros2 param set /ppo_pickplace_cube_policy_node goal_xy_m "[0.53, -0.25]"
```
→ `Set parameter successful`. 이 줄이 안 나오면 시작하지 않는다.

**⑥ 비상정지를 손에 쥔다 → T2 — 정책 시작** (팔이 **바로, 빠르게** 움직인다)
```bash
ros2 service call /ppo_pickplace_cube_policy_node/start_policy std_srvs/srv/Trigger {}
```
→ `success=True`. `success=False`면 메시지의 이유를 6절에서 찾아 고치고 ⑤부터 다시 한다. 거부된 것은 회차로 세지 않는다.

**⑦ 끝날 때까지 본다** (최대 14초). 위험하면 T3에서 Enter, 급하면 비상정지. 큐브가 넘어져도 노드는 스스로 멈추지 않는다.
→ T1에 `Final cube vs goal: ...`, `Session result appended to ...`

**⑧ T4 — Ctrl+C로 bag을 끈다.** T3에 정지 명령이 남아 있으면 Ctrl+C로 지운다.

**⑨ T2 — 회차 요약**
```bash
ros2 run fr3_husky_nn_policy cube_run_summary
```
→ 마지막 줄 `for the table: success . | xy . cm | tilt . | longest real gap . s | ...`을 5절 표의 **A 09** 줄에 옮긴다.
→ 직접 본 것도 적는다: 실패한 곳(쥐기 / 옮기기 / 놓기), 먼저 닫힘, 놓기 전 떨림(없음 / 조금 / 큼)

<a id="a10"></a>

#### A 10 — R5: 큐브 (0.46, -0.06) → 목표 [0.46, -0.45]

**① T2 — 시작 자세, 그리퍼 열기**
```bash
ros2 run fr3_husky_task_manager move_to_joint
```
→ 두 팔이 시작 자세로 간다. 멈출 때까지 기다린다.

```bash
ros2 action send_goal /right_franka_gripper/move franka_msgs/action/Move "{width: 0.08, speed: 0.1}"
```
→ 끝에 `Goal finished with status: SUCCEEDED`

**② 큐브 놓기:** R5 테이프에 세운다(앞 모서리에서 6 cm, 가운데 선에서 오른쪽 6 cm). 50 × 50 mm 면이 바닥, 앞면이 책상 앞 모서리와 나란하게. 세운 뒤 손을 뗀다.

**③ T4 — bag 켜기**
```bash
mkdir -p ~/jw_ws/bags/pickplace_cube
ros2 bag record --include-hidden-topics \
  -o ~/jw_ws/bags/pickplace_cube/cube_pp_A_10_$(date +%m%d_%H%M%S) \
  /dual_fr3/joint_states /right_franka_robot_state_broadcaster/robot_state \
  /right_franka_gripper/joint_states /right_franka_gripper/grasp/_action/status /right_franka_gripper/move/_action/status \
  /policy_joint_command /cube_tf /rosout
```
→ `Subscribed to topic ...`이 토픽마다 한 줄씩, 모두 8줄 나온다. 켜 둔 채로 둔다.

**④ T3 — 정지 명령을 붙여 넣고 Enter는 누르지 않는다**
```bash
ros2 service call /ppo_pickplace_cube_policy_node/stop_policy std_srvs/srv/Trigger {}
```

**⑤ T2 — 목표 R5 넣기**
```bash
ros2 param set /ppo_pickplace_cube_policy_node goal_xy_m "[0.46, -0.45]"
```
→ `Set parameter successful`. 이 줄이 안 나오면 시작하지 않는다.

**⑥ 비상정지를 손에 쥔다 → T2 — 정책 시작** (팔이 **바로, 빠르게** 움직인다)
```bash
ros2 service call /ppo_pickplace_cube_policy_node/start_policy std_srvs/srv/Trigger {}
```
→ `success=True`. `success=False`면 메시지의 이유를 6절에서 찾아 고치고 ⑤부터 다시 한다. 거부된 것은 회차로 세지 않는다.

**⑦ 끝날 때까지 본다** (최대 14초). 위험하면 T3에서 Enter, 급하면 비상정지. 큐브가 넘어져도 노드는 스스로 멈추지 않는다.
→ T1에 `Final cube vs goal: ...`, `Session result appended to ...`

**⑧ T4 — Ctrl+C로 bag을 끈다.** T3에 정지 명령이 남아 있으면 Ctrl+C로 지운다.

**⑨ T2 — 회차 요약**
```bash
ros2 run fr3_husky_nn_policy cube_run_summary
```
→ 마지막 줄 `for the table: success . | xy . cm | tilt . | longest real gap . s | ...`을 5절 표의 **A 10** 줄에 옮긴다.
→ 직접 본 것도 적는다: 실패한 곳(쥐기 / 옮기기 / 놓기), 먼저 닫힘, 놓기 전 떨림(없음 / 조금 / 큼)

**A 다섯 회차가 끝나면 T1을 Ctrl+C로 끈다.**

---

### 3-2. C (5회)

#### C 명령 모드 launch

**T1** (앞의 launch가 꺼져 있어야 한다)
```bash
ros2 launch fr3_husky_nn_policy dual_fr3_pick_place_cube_policy.launch.py shadow_mode:=false launch_move_group:=true \
  goal_xy_m:="[0.50, -0.34]" \
  model_path:=$HOME/jw_ws/src/fr3_husky/fr3_husky_nn_policy/models/dual_fr3_pick_place_cube_prevact_sysid3dr_gripwide_s43_model5999.npz
```
→ T1 로그에서 세 가지를 확인한다.
- `Loaded .../dual_fr3_pick_place_cube_prevact_sysid3dr_gripwide_s43_model5999.npz (37->8 tanh, real region, source 152e95e47b51...)`
- `mode=COMMAND`
- `[right_franka_gripper]: Connected to gripper`

그다음 비전 PC에서 `fps`가 30 근처이고 `no TF` 경고가 없는지 본다.

이 launch를 켜 둔 채 다섯 회차를 한다.

<a id="c06"></a>

#### C 06 — R1: 큐브 (0.50, -0.05) → 목표 [0.50, -0.34]

**① T2 — 시작 자세, 그리퍼 열기**
```bash
ros2 run fr3_husky_task_manager move_to_joint
```
→ 두 팔이 시작 자세로 간다. 멈출 때까지 기다린다.

```bash
ros2 action send_goal /right_franka_gripper/move franka_msgs/action/Move "{width: 0.08, speed: 0.1}"
```
→ 끝에 `Goal finished with status: SUCCEEDED`

**② 큐브 놓기:** R1 테이프에 세운다(앞 모서리에서 10 cm, 가운데 선에서 오른쪽 5 cm). 50 × 50 mm 면이 바닥, 앞면이 책상 앞 모서리와 나란하게. 세운 뒤 손을 뗀다.

**③ T4 — bag 켜기**
```bash
mkdir -p ~/jw_ws/bags/pickplace_cube
ros2 bag record --include-hidden-topics \
  -o ~/jw_ws/bags/pickplace_cube/cube_pp_C_06_$(date +%m%d_%H%M%S) \
  /dual_fr3/joint_states /right_franka_robot_state_broadcaster/robot_state \
  /right_franka_gripper/joint_states /right_franka_gripper/grasp/_action/status /right_franka_gripper/move/_action/status \
  /policy_joint_command /cube_tf /rosout
```
→ `Subscribed to topic ...`이 토픽마다 한 줄씩, 모두 8줄 나온다. 켜 둔 채로 둔다.

**④ T3 — 정지 명령을 붙여 넣고 Enter는 누르지 않는다**
```bash
ros2 service call /ppo_pickplace_cube_policy_node/stop_policy std_srvs/srv/Trigger {}
```

**⑤ T2 — 목표 R1 넣기**
```bash
ros2 param set /ppo_pickplace_cube_policy_node goal_xy_m "[0.50, -0.34]"
```
→ `Set parameter successful`. 이 줄이 안 나오면 시작하지 않는다.

**⑥ 비상정지를 손에 쥔다 → T2 — 정책 시작** (팔이 **바로, 빠르게** 움직인다)
```bash
ros2 service call /ppo_pickplace_cube_policy_node/start_policy std_srvs/srv/Trigger {}
```
→ `success=True`. `success=False`면 메시지의 이유를 6절에서 찾아 고치고 ⑤부터 다시 한다. 거부된 것은 회차로 세지 않는다.

**⑦ 끝날 때까지 본다** (최대 14초). 위험하면 T3에서 Enter, 급하면 비상정지. 큐브가 넘어져도 노드는 스스로 멈추지 않는다.
→ T1에 `Final cube vs goal: ...`, `Session result appended to ...`

**⑧ T4 — Ctrl+C로 bag을 끈다.** T3에 정지 명령이 남아 있으면 Ctrl+C로 지운다.

**⑨ T2 — 회차 요약**
```bash
ros2 run fr3_husky_nn_policy cube_run_summary
```
→ 마지막 줄 `for the table: success . | xy . cm | tilt . | longest real gap . s | ...`을 5절 표의 **C 06** 줄에 옮긴다.
→ 직접 본 것도 적는다: 실패한 곳(쥐기 / 옮기기 / 놓기), 먼저 닫힘, 놓기 전 떨림(없음 / 조금 / 큼)

<a id="c07"></a>

#### C 07 — R2: 큐브 (0.47, 0.00) → 목표 [0.50, -0.30]

**① T2 — 시작 자세, 그리퍼 열기**
```bash
ros2 run fr3_husky_task_manager move_to_joint
```
→ 두 팔이 시작 자세로 간다. 멈출 때까지 기다린다.

```bash
ros2 action send_goal /right_franka_gripper/move franka_msgs/action/Move "{width: 0.08, speed: 0.1}"
```
→ 끝에 `Goal finished with status: SUCCEEDED`

**② 큐브 놓기:** R2 테이프에 세운다(앞 모서리에서 7 cm, 가운데 선 위). 50 × 50 mm 면이 바닥, 앞면이 책상 앞 모서리와 나란하게. 세운 뒤 손을 뗀다.

**③ T4 — bag 켜기**
```bash
mkdir -p ~/jw_ws/bags/pickplace_cube
ros2 bag record --include-hidden-topics \
  -o ~/jw_ws/bags/pickplace_cube/cube_pp_C_07_$(date +%m%d_%H%M%S) \
  /dual_fr3/joint_states /right_franka_robot_state_broadcaster/robot_state \
  /right_franka_gripper/joint_states /right_franka_gripper/grasp/_action/status /right_franka_gripper/move/_action/status \
  /policy_joint_command /cube_tf /rosout
```
→ `Subscribed to topic ...`이 토픽마다 한 줄씩, 모두 8줄 나온다. 켜 둔 채로 둔다.

**④ T3 — 정지 명령을 붙여 넣고 Enter는 누르지 않는다**
```bash
ros2 service call /ppo_pickplace_cube_policy_node/stop_policy std_srvs/srv/Trigger {}
```

**⑤ T2 — 목표 R2 넣기**
```bash
ros2 param set /ppo_pickplace_cube_policy_node goal_xy_m "[0.50, -0.30]"
```
→ `Set parameter successful`. 이 줄이 안 나오면 시작하지 않는다.

**⑥ 비상정지를 손에 쥔다 → T2 — 정책 시작** (팔이 **바로, 빠르게** 움직인다)
```bash
ros2 service call /ppo_pickplace_cube_policy_node/start_policy std_srvs/srv/Trigger {}
```
→ `success=True`. `success=False`면 메시지의 이유를 6절에서 찾아 고치고 ⑤부터 다시 한다. 거부된 것은 회차로 세지 않는다.

**⑦ 끝날 때까지 본다** (최대 14초). 위험하면 T3에서 Enter, 급하면 비상정지. 큐브가 넘어져도 노드는 스스로 멈추지 않는다.
→ T1에 `Final cube vs goal: ...`, `Session result appended to ...`

**⑧ T4 — Ctrl+C로 bag을 끈다.** T3에 정지 명령이 남아 있으면 Ctrl+C로 지운다.

**⑨ T2 — 회차 요약**
```bash
ros2 run fr3_husky_nn_policy cube_run_summary
```
→ 마지막 줄 `for the table: success . | xy . cm | tilt . | longest real gap . s | ...`을 5절 표의 **C 07** 줄에 옮긴다.
→ 직접 본 것도 적는다: 실패한 곳(쥐기 / 옮기기 / 놓기), 먼저 닫힘, 놓기 전 떨림(없음 / 조금 / 큼)

<a id="c08"></a>

#### C 08 — R3: 큐브 (0.50, -0.10) → 목표 [0.47, -0.42]

**① T2 — 시작 자세, 그리퍼 열기**
```bash
ros2 run fr3_husky_task_manager move_to_joint
```
→ 두 팔이 시작 자세로 간다. 멈출 때까지 기다린다.

```bash
ros2 action send_goal /right_franka_gripper/move franka_msgs/action/Move "{width: 0.08, speed: 0.1}"
```
→ 끝에 `Goal finished with status: SUCCEEDED`

**② 큐브 놓기:** R3 테이프에 세운다(앞 모서리에서 10 cm, 가운데 선에서 오른쪽 10 cm). 50 × 50 mm 면이 바닥, 앞면이 책상 앞 모서리와 나란하게. 세운 뒤 손을 뗀다.

**③ T4 — bag 켜기**
```bash
mkdir -p ~/jw_ws/bags/pickplace_cube
ros2 bag record --include-hidden-topics \
  -o ~/jw_ws/bags/pickplace_cube/cube_pp_C_08_$(date +%m%d_%H%M%S) \
  /dual_fr3/joint_states /right_franka_robot_state_broadcaster/robot_state \
  /right_franka_gripper/joint_states /right_franka_gripper/grasp/_action/status /right_franka_gripper/move/_action/status \
  /policy_joint_command /cube_tf /rosout
```
→ `Subscribed to topic ...`이 토픽마다 한 줄씩, 모두 8줄 나온다. 켜 둔 채로 둔다.

**④ T3 — 정지 명령을 붙여 넣고 Enter는 누르지 않는다**
```bash
ros2 service call /ppo_pickplace_cube_policy_node/stop_policy std_srvs/srv/Trigger {}
```

**⑤ T2 — 목표 R3 넣기**
```bash
ros2 param set /ppo_pickplace_cube_policy_node goal_xy_m "[0.47, -0.42]"
```
→ `Set parameter successful`. 이 줄이 안 나오면 시작하지 않는다.

**⑥ 비상정지를 손에 쥔다 → T2 — 정책 시작** (팔이 **바로, 빠르게** 움직인다)
```bash
ros2 service call /ppo_pickplace_cube_policy_node/start_policy std_srvs/srv/Trigger {}
```
→ `success=True`. `success=False`면 메시지의 이유를 6절에서 찾아 고치고 ⑤부터 다시 한다. 거부된 것은 회차로 세지 않는다.

**⑦ 끝날 때까지 본다** (최대 14초). 위험하면 T3에서 Enter, 급하면 비상정지. 큐브가 넘어져도 노드는 스스로 멈추지 않는다.
→ T1에 `Final cube vs goal: ...`, `Session result appended to ...`

**⑧ T4 — Ctrl+C로 bag을 끈다.** T3에 정지 명령이 남아 있으면 Ctrl+C로 지운다.

**⑨ T2 — 회차 요약**
```bash
ros2 run fr3_husky_nn_policy cube_run_summary
```
→ 마지막 줄 `for the table: success . | xy . cm | tilt . | longest real gap . s | ...`을 5절 표의 **C 08** 줄에 옮긴다.
→ 직접 본 것도 적는다: 실패한 곳(쥐기 / 옮기기 / 놓기), 먼저 닫힘, 놓기 전 떨림(없음 / 조금 / 큼)

<a id="c09"></a>

#### C 09 — R4: 큐브 (0.53, 0.04) → 목표 [0.53, -0.25]

**① T2 — 시작 자세, 그리퍼 열기**
```bash
ros2 run fr3_husky_task_manager move_to_joint
```
→ 두 팔이 시작 자세로 간다. 멈출 때까지 기다린다.

```bash
ros2 action send_goal /right_franka_gripper/move franka_msgs/action/Move "{width: 0.08, speed: 0.1}"
```
→ 끝에 `Goal finished with status: SUCCEEDED`

**② 큐브 놓기:** R4 테이프에 세운다(앞 모서리에서 13 cm, 가운데 선에서 **왼쪽** 4 cm). 50 × 50 mm 면이 바닥, 앞면이 책상 앞 모서리와 나란하게. 세운 뒤 손을 뗀다.

**③ T4 — bag 켜기**
```bash
mkdir -p ~/jw_ws/bags/pickplace_cube
ros2 bag record --include-hidden-topics \
  -o ~/jw_ws/bags/pickplace_cube/cube_pp_C_09_$(date +%m%d_%H%M%S) \
  /dual_fr3/joint_states /right_franka_robot_state_broadcaster/robot_state \
  /right_franka_gripper/joint_states /right_franka_gripper/grasp/_action/status /right_franka_gripper/move/_action/status \
  /policy_joint_command /cube_tf /rosout
```
→ `Subscribed to topic ...`이 토픽마다 한 줄씩, 모두 8줄 나온다. 켜 둔 채로 둔다.

**④ T3 — 정지 명령을 붙여 넣고 Enter는 누르지 않는다**
```bash
ros2 service call /ppo_pickplace_cube_policy_node/stop_policy std_srvs/srv/Trigger {}
```

**⑤ T2 — 목표 R4 넣기**
```bash
ros2 param set /ppo_pickplace_cube_policy_node goal_xy_m "[0.53, -0.25]"
```
→ `Set parameter successful`. 이 줄이 안 나오면 시작하지 않는다.

**⑥ 비상정지를 손에 쥔다 → T2 — 정책 시작** (팔이 **바로, 빠르게** 움직인다)
```bash
ros2 service call /ppo_pickplace_cube_policy_node/start_policy std_srvs/srv/Trigger {}
```
→ `success=True`. `success=False`면 메시지의 이유를 6절에서 찾아 고치고 ⑤부터 다시 한다. 거부된 것은 회차로 세지 않는다.

**⑦ 끝날 때까지 본다** (최대 14초). 위험하면 T3에서 Enter, 급하면 비상정지. 큐브가 넘어져도 노드는 스스로 멈추지 않는다.
→ T1에 `Final cube vs goal: ...`, `Session result appended to ...`

**⑧ T4 — Ctrl+C로 bag을 끈다.** T3에 정지 명령이 남아 있으면 Ctrl+C로 지운다.

**⑨ T2 — 회차 요약**
```bash
ros2 run fr3_husky_nn_policy cube_run_summary
```
→ 마지막 줄 `for the table: success . | xy . cm | tilt . | longest real gap . s | ...`을 5절 표의 **C 09** 줄에 옮긴다.
→ 직접 본 것도 적는다: 실패한 곳(쥐기 / 옮기기 / 놓기), 먼저 닫힘, 놓기 전 떨림(없음 / 조금 / 큼)

<a id="c10"></a>

#### C 10 — R5: 큐브 (0.46, -0.06) → 목표 [0.46, -0.45]

**① T2 — 시작 자세, 그리퍼 열기**
```bash
ros2 run fr3_husky_task_manager move_to_joint
```
→ 두 팔이 시작 자세로 간다. 멈출 때까지 기다린다.

```bash
ros2 action send_goal /right_franka_gripper/move franka_msgs/action/Move "{width: 0.08, speed: 0.1}"
```
→ 끝에 `Goal finished with status: SUCCEEDED`

**② 큐브 놓기:** R5 테이프에 세운다(앞 모서리에서 6 cm, 가운데 선에서 오른쪽 6 cm). 50 × 50 mm 면이 바닥, 앞면이 책상 앞 모서리와 나란하게. 세운 뒤 손을 뗀다.

**③ T4 — bag 켜기**
```bash
mkdir -p ~/jw_ws/bags/pickplace_cube
ros2 bag record --include-hidden-topics \
  -o ~/jw_ws/bags/pickplace_cube/cube_pp_C_10_$(date +%m%d_%H%M%S) \
  /dual_fr3/joint_states /right_franka_robot_state_broadcaster/robot_state \
  /right_franka_gripper/joint_states /right_franka_gripper/grasp/_action/status /right_franka_gripper/move/_action/status \
  /policy_joint_command /cube_tf /rosout
```
→ `Subscribed to topic ...`이 토픽마다 한 줄씩, 모두 8줄 나온다. 켜 둔 채로 둔다.

**④ T3 — 정지 명령을 붙여 넣고 Enter는 누르지 않는다**
```bash
ros2 service call /ppo_pickplace_cube_policy_node/stop_policy std_srvs/srv/Trigger {}
```

**⑤ T2 — 목표 R5 넣기**
```bash
ros2 param set /ppo_pickplace_cube_policy_node goal_xy_m "[0.46, -0.45]"
```
→ `Set parameter successful`. 이 줄이 안 나오면 시작하지 않는다.

**⑥ 비상정지를 손에 쥔다 → T2 — 정책 시작** (팔이 **바로, 빠르게** 움직인다)
```bash
ros2 service call /ppo_pickplace_cube_policy_node/start_policy std_srvs/srv/Trigger {}
```
→ `success=True`. `success=False`면 메시지의 이유를 6절에서 찾아 고치고 ⑤부터 다시 한다. 거부된 것은 회차로 세지 않는다.

**⑦ 끝날 때까지 본다** (최대 14초). 위험하면 T3에서 Enter, 급하면 비상정지. 큐브가 넘어져도 노드는 스스로 멈추지 않는다.
→ T1에 `Final cube vs goal: ...`, `Session result appended to ...`

**⑧ T4 — Ctrl+C로 bag을 끈다.** T3에 정지 명령이 남아 있으면 Ctrl+C로 지운다.

**⑨ T2 — 회차 요약**
```bash
ros2 run fr3_husky_nn_policy cube_run_summary
```
→ 마지막 줄 `for the table: success . | xy . cm | tilt . | longest real gap . s | ...`을 5절 표의 **C 10** 줄에 옮긴다.
→ 직접 본 것도 적는다: 실패한 곳(쥐기 / 옮기기 / 놓기), 먼저 닫힘, 놓기 전 떨림(없음 / 조금 / 큼)

**C 다섯 회차가 끝나면 T1을 Ctrl+C로 끈다.**

---

## 4. 집계

T2에서 한다. 파일을 읽기만 하고, 회차 표는 `/tmp`에 쓴다.

**① 정책별 성공 수.** `SINCE`보다 뒤에 시작한 명령 모드 회차만 센다. 학습 범위 밖에서 시작한 회차는 `C OOD`로 따로 나온다. 비교에 넣지 않을 시험 삼아 돌린 회차가 있으면 `SINCE`를 그 뒤로 바꾼다.

```bash
export SINCE=20261231_174500
ros2 run fr3_husky_nn_policy cube_run_summary --all data/dual_fr3_pick_place_cube > /tmp/cube_compare.tsv
python3 - <<'EOF'
import csv, json, os
from collections import defaultdict
alias = {"prevact_sysid3dr_gripwide_s43": "C", "prevact_s43": "A", "settledr_nogripdelay_s42": "nodelay"}
g = defaultdict(list)
for r in csv.DictReader(open("/tmp/cube_compare.tsv"), delimiter="\t"):
    run = os.path.basename((r.get("run") or "").rstrip("/"))
    if r.get("mode") != "command" or run < os.environ["SINCE"]:
        continue
    k = r["model"].replace("dual_fr3_pick_place_cube_", "").split("_model")[0]
    meta = json.load(open(f"data/dual_fr3_pick_place_cube/{run}/metadata.json"))
    g[alias.get(k, k) + (" OOD" if meta.get("ood") else "")].append((run, r))
print(f"{'policy':<9}{'success':>9}{'xy cm median':>14}{'gap while holding':>19}")
for p, rs in sorted(g.items()):
    ok = sum(r["success"] in ("True", "1") for _, r in rs)
    xy = sorted(float(r["error_xy_cm"]) for _, r in rs)
    gap = sum(int(r["n_gaps_holding"] or 0) > 0 for _, r in rs)
    print(f"{p:<9}{ok:>5}/{len(rs):<3}{xy[len(xy) // 2]:>14.1f}{gap:>15}/{len(rs)}")
    for run, r in rs:
        print(f"    {run[:15]}  success {r['success']:<5} xy {float(r['error_xy_cm']):5.1f} cm  {r['end']}")
EOF
```

**② 닫기를 언제, 얼마나 떨어져서 보냈나.** 그리퍼 지연을 배웠는지 직접 보여 주는 값이라 **성공 수만큼 중요하다.**

```bash
python3 - <<'EOF'
import csv, json, os
from pathlib import Path
alias = {"prevact_sysid3dr_gripwide_s43": "C", "prevact_s43": "A", "settledr_nogripdelay_s42": "nodelay"}
num = lambda v: float(v) if v not in ("", None) else float("nan")
print(f"{'run':<17}{'policy':<14}{'close sent s':>13}{'distance cm':>13}{'fingers move s':>16}{'distance cm':>13}")
for d in sorted(Path("data/dual_fr3_pick_place_cube").glob("2*/")):
    if d.name < os.environ["SINCE"] or not (d / "gripper_events.csv").exists():
        continue
    meta = json.loads((d / "metadata.json").read_text())
    if meta.get("mode") != "command":
        continue
    k = Path(meta["model_path"]).name.replace("dual_fr3_pick_place_cube_", "").split("_model")[0]
    rows = list(csv.DictReader(open(d / "trace.csv")))
    t = [num(r["elapsed_s"]) for r in rows]
    dist = [100 * sum(num(r[f"obs_{i}"]) ** 2 for i in (22, 23, 24)) ** 0.5 for r in rows]
    width = [num(r["finger_width_m"]) for r in rows]
    send = next((num(e["elapsed_s"]) for e in csv.DictReader(open(d / "gripper_events.csv"))
                 if e["event"] == "send" and e["command"] == "grasp"), None)
    head = f"{d.name[:15]:<17}{alias.get(k, k) + (' OOD' if meta.get('ood') else ''):<14}"
    if send is None:
        print(head + "  no close command"); continue
    i = min(range(len(t)), key=lambda j: abs(t[j] - send))
    m = next((j for j in range(i, len(t)) if width[j] < width[i] - 0.002), None)
    print(head + f"{send:>13.2f}{dist[i]:>13.1f}" + (f"{t[m]:>16.2f}{dist[m]:>13.1f}" if m is not None else "   did not move"))
EOF
```

- sim 예상: C는 **15–21 cm** 떨어져서 미리 보내고, nodelay는 **1.5–1.9 cm**까지 가서 보낸다.
- `close sent`와 `fingers move`의 차이가 그날 실제 그리퍼 시작 지연이다. 12-08 실측은 0.3–1.1 s다.

### 어떻게 읽나

| 결과 | 결론 |
|---|---|
| C·A 대부분 성공, nodelay 0–1/5, 닫기 거리가 sim처럼 갈림 | **그리퍼 지연을 넣고 학습해야 한다**는 실물 근거 |
| nodelay도 여러 번 성공 | sim 예상과 다르다. ②의 거리와 실제 지연부터 본다 |
| C·A도 많이 실패 | 어디서 실패했는지 본다. 같은 자리에서만 실패하면 위치 오차 탓일 수 있다. R1–R5를 다시 재고 C를 다시 한다 |
| C와 A의 차이가 1–2회 | 이 회차 수로는 **차이가 있다고 말할 수 없다** |

- C와 A는 지연 범위와 팔 마찰이 함께 다르다. 차이가 나도 어느 쪽 덕분인지는 알 수 없다.
- nodelay는 C·A와 지연 말고 관측과 seed도 다르다. 그래서 ②의 닫기 거리를 함께 근거로 쓴다.
- 결과 문서는 [experi_261210_results.md](experi_261210_results.md)의 형식을 따른다.

---

## 5. 기록 표

날짜·시작 시각 ______, 비전 fps ______, 비상정지 담당 ______

| 블록 | 정책 | 회 | 자리 | 성공 | xy cm | 기울기 ° | 가장 긴 끊김 s | 실패한 곳 | 먼저 닫힘 | 떨림 | 메모 (영상) |
|---|---|---|---|---|---|---|---|---|---|---|---|
| 1 | C | 01 | R1 |  |  |  |  |  |  |  |  |
| 1 | C | 02 | R2 |  |  |  |  |  |  |  |  |
| 1 | C | 03 | R3 |  |  |  |  |  |  |  |  |
| 1 | C | 04 | R4 |  |  |  |  |  |  |  |  |
| 1 | C | 05 | R5 |  |  |  |  |  |  |  |  |
| 1 | A | 01 | R1 |  |  |  |  |  |  |  |  |
| 1 | A | 02 | R2 |  |  |  |  |  |  |  |  |
| 1 | A | 03 | R3 |  |  |  |  |  |  |  |  |
| 1 | A | 04 | R4 |  |  |  |  |  |  |  |  |
| 1 | A | 05 | R5 |  |  |  |  |  |  |  |  |
| 1 | nodelay | 01 | R1 |  |  |  |  |  |  |  |  |
| 1 | nodelay | 02 | R2 |  |  |  |  |  |  |  |  |
| 1 | nodelay | 03 | R3 |  |  |  |  |  |  |  |  |
| 1 | nodelay | 04 | R4 |  |  |  |  |  |  |  |  |
| 1 | nodelay | 05 | R5 |  |  |  |  |  |  |  |  |
| 2 | A | 06 | R1 |  |  |  |  |  |  |  |  |
| 2 | A | 07 | R2 |  |  |  |  |  |  |  |  |
| 2 | A | 08 | R3 |  |  |  |  |  |  |  |  |
| 2 | A | 09 | R4 |  |  |  |  |  |  |  |  |
| 2 | A | 10 | R5 |  |  |  |  |  |  |  |  |
| 2 | C | 06 | R1 |  |  |  |  |  |  |  |  |
| 2 | C | 07 | R2 |  |  |  |  |  |  |  |  |
| 2 | C | 08 | R3 |  |  |  |  |  |  |  |  |
| 2 | C | 09 | R4 |  |  |  |  |  |  |  |  |
| 2 | C | 10 | R5 |  |  |  |  |  |  |  |  |

**OOD**

| 정책 | 회 | 벗어난 것 | 성공 | xy cm | 기울기 ° | 실패한 곳 | 메모 (영상) |
|---|---|---|---|---|---|---|---|
| C | OOD 01 | 시작 더 멀리 | | | | | |
| C | OOD 02 | 시작 더 왼쪽 | | | | | |
| C | OOD 03 | 시작 더 오른쪽 | | | | | |
| C | OOD 04 | 목표 더 멀리 | | | | | |
| C | OOD 05 | 오른쪽 → 왼쪽 | | | | | |

## 6. 문제 생길 때

| 증상 | 할 일 |
|---|---|
| `cube (...) outside the trained x ...` | 큐브가 테이프 자리인지 본다. **R5는 비전에 x 0.441로 보여 경계(0.44)에 가깝다.** 거부되면 모든 정책에서 R5를 똑같이 1 cm 안쪽에 놓고 메모에 적는다 |
| `cube tilt ... deg (> 20)` | 큐브를 세운다. 서 있는데도 나오면 마커와 조명을 본다(R2에서 49°로 읽힌 적이 있다) |
| `right arm is not at the training ready pose` | T2 `ros2 run fr3_husky_task_manager move_to_joint` |
| `open the right gripper first` | T2 `ros2 action send_goal /right_franka_gripper/move franka_msgs/action/Move "{width: 0.08, speed: 0.1}"` |
| `cube pose is stale` | 비전 노드의 fps, 마커 가림 |
| 목표를 넣을 때 `Set parameter successful`이 안 나옴 | 앞 회차가 아직 도는지, T1이 떠 있는지 본다 |
| `full region`이 나옴 | 옛 launch다. `fr3_husky_nn_policy`를 다시 빌드한다 |
| 그리퍼가 오류로 멈춤 | T2 `ros2 service call /right_franka_gripper/stop std_srvs/srv/Trigger {}` → 회차 ①의 그리퍼 열기를 다시 |
| `communication_constraints_violation` | 회차는 실패로 적고 T1을 다시 띄운다. 시각을 적는다 |

## 7. 파일

| 무엇 | 어디 |
|---|---|
| 회차 기록 | `data/dual_fr3_pick_place_cube/<날짜_시각>_KST/` |
| 결과 한 줄씩 | `experi_result/dual_fr3_pick_place_cube/results_*.csv` |
| bag | `~/jw_ws/bags/pickplace_cube/` |
| 자리 확인 값 | `data/cube_pose_check/20261231/summary.csv` |

5070으로 옮길 때는 [experi_261223_gripper.md](experi_261223_gripper.md) 6절을 쓴다. 비전 지연·가림 시험(`vis` 대 `novis`)은 두 모델이 로봇 PC에 없어 여기서는 하지 않는다.
