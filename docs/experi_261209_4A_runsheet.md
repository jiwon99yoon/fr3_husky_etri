# 12-09 4절 4A 진행표 (`docs/experi_261209.md` 4절을 회차 순서로 펼친 것)

- 블록 1: 목표 z 0.20, realdrop → sysid3 → sysid3dr. sysid3·sysid3dr은 처음이라 shadow 1회 먼저.
- 블록 2: 목표 z 0.30, 순서 거꾸로 sysid3dr → sysid3 → realdrop. shadow 없음.
- 정책 하나당 P1–P5 5회, 총 30회.
- `fault: joint state is stale`(reflex)이면: 그 회차 실패 → Desk 에러 풀기 → T1 다시 launch → T2 임계값 → 같은 회차를 다시 할지 기록.

## 0. 터미널 준비 (T1–T4 각각, 열 때마다)
```bash
source ~/jh_ws/ros2_ws/install/setup.bash
source ~/jw_ws/install/setup.bash
cd ~/jw_ws/src/fr3_husky
```
**T4만 추가로:**
```bash
boxbag() { mkdir -p ~/jw_ws/bags && ros2 bag record -o ~/jw_ws/bags/boxeval_$1_$2_$(date +%m%d_%H%M%S) \
  /box_tf /dual_fr3/joint_states /policy_joint_command /rosout \
  /left_franka_robot_state_broadcaster/robot_state /right_franka_robot_state_broadcaster/robot_state \
  /left_franka_robot_state_broadcaster/external_wrench_in_base_frame /right_franka_robot_state_broadcaster/external_wrench_in_base_frame; }
type boxbag | head -1
```
→ `boxbag is a function`

---
# 블록 1 (목표 z 0.20)

## 1. 블록 1 · realdrop

**T1 — 본 launch**
```bash
ros2 launch fr3_husky_nn_policy dual_fr3_boxlift_policy.launch.py \
  model_path:=$HOME/jw_ws/src/fr3_husky/fr3_husky_nn_policy/models/dual_fr3_boxlift_pregrasp_wide_rollalign_curriculum_realdrop_model5999.npz \
  box_size_m:="[0.310, 0.410, 0.280]" start_pose:=hover goal_z_m:=0.20 launch_move_group:=true \
  box_pose_topic:=/box_tf box_position_offset_m:="[0.0, 0.0, -0.03]" log_task_name:=dual_fr3_boxlift_torque_eval \
  shadow_mode:=false
```
→ `Loaded ...` 줄의 run 이름이 `curriculum_realdrop_5070`, 같은 줄에 `start pregrasp_table (3956 table rows) + hover`.

**T2 (T1이 다 뜬 뒤): 충돌 임계값 양팔 → 비전**
```bash
ros2 service call /left_service_server/set_force_torque_collision_behavior franka_msgs/srv/SetForceTorqueCollisionBehavior \
  "{lower_torque_thresholds_nominal: [100.0, 100.0, 100.0, 100.0, 100.0, 80.0, 80.0], upper_torque_thresholds_nominal: [100.0, 100.0, 100.0, 100.0, 100.0, 80.0, 80.0], \
    lower_force_thresholds_nominal: [100.0, 100.0, 100.0, 100.0, 100.0, 100.0], upper_force_thresholds_nominal: [100.0, 100.0, 100.0, 100.0, 100.0, 100.0]}"
ros2 service call /right_service_server/set_force_torque_collision_behavior franka_msgs/srv/SetForceTorqueCollisionBehavior \
  "{lower_torque_thresholds_nominal: [100.0, 100.0, 100.0, 100.0, 100.0, 80.0, 80.0], upper_torque_thresholds_nominal: [100.0, 100.0, 100.0, 100.0, 100.0, 80.0, 80.0], \
    lower_force_thresholds_nominal: [100.0, 100.0, 100.0, 100.0, 100.0, 100.0], upper_force_thresholds_nominal: [100.0, 100.0, 100.0, 100.0, 100.0, 100.0]}"
ros2 topic hz /box_tf
```
→ 두 응답 `success=True`, `/box_tf` 약 30 Hz → Ctrl+C.

#### realdrop 01 — 박스 P1 (x 0.45, y +0.00)

**① T2 — 박스 치우고 hover**
```bash
ros2 run fr3_husky_task_manager move_to_joint \
  --left-target-positions 0.1170 0.9006 -0.1363 -1.9593 -1.0052 1.5076 0.4869 \
  --right-target-positions -0.1170 0.9006 0.1363 -1.9593 1.0052 1.5076 1.0839
```

**② 박스를 P1 (x 0.45, y +0.00)에 놓기 (긴 변 좌우, 판 아래로 앞에서 낮게) → T2 시작 검사**
```bash
ros2 run fr3_husky_nn_policy boxlift_start_helper --seconds 8
```
→ `hover ... inside`, `start PASS now (hover)`, `policy input x, y` ≈ (0.45, +0.00) ±1 cm. 아니면 박스 옮기고 다시.

**③ T4 — bag 켜기**
```bash
boxbag realdrop 01
```

**④ T3 — 시작**
```bash
ros2 service call /ppo_boxlift_policy_node/start_policy std_srvs/srv/Trigger {}
```
→ `hover start, goal [...]`. T1에 `Session result appended`(약 6 s)까지 손대지 않는다.

**⑤ 박스 아래를 손으로 받친 뒤 T3 — 정지**
```bash
ros2 service call /ppo_boxlift_policy_node/stop_policy std_srvs/srv/Trigger {}
```
→ T1의 `Timing [ms] ... inference ..., q_to_command ...` 줄을 기록 표에 옮긴다(정책마다 첫 회차만).

**⑥ T4 Ctrl+C** → 기록: 들었나 / 미끄럼 / 기울기 / 박스 회전 / reflex

#### realdrop 02 — 박스 P2 (x 0.42, y -0.05)

**① T2 — 박스 치우고 hover**
```bash
ros2 run fr3_husky_task_manager move_to_joint \
  --left-target-positions 0.1170 0.9006 -0.1363 -1.9593 -1.0052 1.5076 0.4869 \
  --right-target-positions -0.1170 0.9006 0.1363 -1.9593 1.0052 1.5076 1.0839
```

**② 박스를 P2 (x 0.42, y -0.05)에 놓기 (긴 변 좌우, 판 아래로 앞에서 낮게) → T2 시작 검사**
```bash
ros2 run fr3_husky_nn_policy boxlift_start_helper --seconds 8
```
→ `hover ... inside`, `start PASS now (hover)`, `policy input x, y` ≈ (0.42, -0.05) ±1 cm. 아니면 박스 옮기고 다시.

**③ T4 — bag 켜기**
```bash
boxbag realdrop 02
```

**④ T3 — 시작**
```bash
ros2 service call /ppo_boxlift_policy_node/start_policy std_srvs/srv/Trigger {}
```
→ `hover start, goal [...]`. T1에 `Session result appended`(약 6 s)까지 손대지 않는다.

**⑤ 박스 아래를 손으로 받친 뒤 T3 — 정지**
```bash
ros2 service call /ppo_boxlift_policy_node/stop_policy std_srvs/srv/Trigger {}
```

**⑥ T4 Ctrl+C** → 기록: 들었나 / 미끄럼 / 기울기 / 박스 회전 / reflex

#### realdrop 03 — 박스 P3 (x 0.48, y +0.05)

**① T2 — 박스 치우고 hover**
```bash
ros2 run fr3_husky_task_manager move_to_joint \
  --left-target-positions 0.1170 0.9006 -0.1363 -1.9593 -1.0052 1.5076 0.4869 \
  --right-target-positions -0.1170 0.9006 0.1363 -1.9593 1.0052 1.5076 1.0839
```

**② 박스를 P3 (x 0.48, y +0.05)에 놓기 (긴 변 좌우, 판 아래로 앞에서 낮게) → T2 시작 검사**
```bash
ros2 run fr3_husky_nn_policy boxlift_start_helper --seconds 8
```
→ `hover ... inside`, `start PASS now (hover)`, `policy input x, y` ≈ (0.48, +0.05) ±1 cm. 아니면 박스 옮기고 다시.

**③ T4 — bag 켜기**
```bash
boxbag realdrop 03
```

**④ T3 — 시작**
```bash
ros2 service call /ppo_boxlift_policy_node/start_policy std_srvs/srv/Trigger {}
```
→ `hover start, goal [...]`. T1에 `Session result appended`(약 6 s)까지 손대지 않는다.

**⑤ 박스 아래를 손으로 받친 뒤 T3 — 정지**
```bash
ros2 service call /ppo_boxlift_policy_node/stop_policy std_srvs/srv/Trigger {}
```

**⑥ T4 Ctrl+C** → 기록: 들었나 / 미끄럼 / 기울기 / 박스 회전 / reflex

#### realdrop 04 — 박스 P4 (x 0.42, y +0.05)

**① T2 — 박스 치우고 hover**
```bash
ros2 run fr3_husky_task_manager move_to_joint \
  --left-target-positions 0.1170 0.9006 -0.1363 -1.9593 -1.0052 1.5076 0.4869 \
  --right-target-positions -0.1170 0.9006 0.1363 -1.9593 1.0052 1.5076 1.0839
```

**② 박스를 P4 (x 0.42, y +0.05)에 놓기 (긴 변 좌우, 판 아래로 앞에서 낮게) → T2 시작 검사**
```bash
ros2 run fr3_husky_nn_policy boxlift_start_helper --seconds 8
```
→ `hover ... inside`, `start PASS now (hover)`, `policy input x, y` ≈ (0.42, +0.05) ±1 cm. 아니면 박스 옮기고 다시.

**③ T4 — bag 켜기**
```bash
boxbag realdrop 04
```

**④ T3 — 시작**
```bash
ros2 service call /ppo_boxlift_policy_node/start_policy std_srvs/srv/Trigger {}
```
→ `hover start, goal [...]`. T1에 `Session result appended`(약 6 s)까지 손대지 않는다.

**⑤ 박스 아래를 손으로 받친 뒤 T3 — 정지**
```bash
ros2 service call /ppo_boxlift_policy_node/stop_policy std_srvs/srv/Trigger {}
```

**⑥ T4 Ctrl+C** → 기록: 들었나 / 미끄럼 / 기울기 / 박스 회전 / reflex

#### realdrop 05 — 박스 P5 (x 0.48, y -0.05)

**① T2 — 박스 치우고 hover**
```bash
ros2 run fr3_husky_task_manager move_to_joint \
  --left-target-positions 0.1170 0.9006 -0.1363 -1.9593 -1.0052 1.5076 0.4869 \
  --right-target-positions -0.1170 0.9006 0.1363 -1.9593 1.0052 1.5076 1.0839
```

**② 박스를 P5 (x 0.48, y -0.05)에 놓기 (긴 변 좌우, 판 아래로 앞에서 낮게) → T2 시작 검사**
```bash
ros2 run fr3_husky_nn_policy boxlift_start_helper --seconds 8
```
→ `hover ... inside`, `start PASS now (hover)`, `policy input x, y` ≈ (0.48, -0.05) ±1 cm. 아니면 박스 옮기고 다시.

**③ T4 — bag 켜기**
```bash
boxbag realdrop 05
```

**④ T3 — 시작**
```bash
ros2 service call /ppo_boxlift_policy_node/start_policy std_srvs/srv/Trigger {}
```
→ `hover start, goal [...]`. T1에 `Session result appended`(약 6 s)까지 손대지 않는다.

**⑤ 박스 아래를 손으로 받친 뒤 T3 — 정지**
```bash
ros2 service call /ppo_boxlift_policy_node/stop_policy std_srvs/srv/Trigger {}
```

**⑥ T4 Ctrl+C** → 기록: 들었나 / 미끄럼 / 기울기 / 박스 회전 / reflex

**정책 바꾸기:** 박스 치우기 → T3 정지 한 번 더 → **T1 Ctrl+C**
```bash
ros2 service call /ppo_boxlift_policy_node/stop_policy std_srvs/srv/Trigger {}
```

## 2. 블록 1 · sysid3

### shadow (bag 없음)
**T1 — shadow launch**
```bash
ros2 launch fr3_husky_nn_policy dual_fr3_boxlift_policy.launch.py \
  model_path:=$HOME/jw_ws/src/fr3_husky/fr3_husky_nn_policy/models/dual_fr3_boxlift_pregrasp_wide_rollalign_curriculum_realdrop_sysid3_s43_model5999.npz \
  box_size_m:="[0.310, 0.410, 0.280]" start_pose:=hover goal_z_m:=0.20 launch_move_group:=true \
  box_pose_topic:=/box_tf box_position_offset_m:="[0.0, 0.0, -0.03]" log_task_name:=dual_fr3_boxlift_torque_eval \
  shadow_mode:=true
```
→ `Loaded ...` 줄의 run 이름이 `curriculum_realdrop_sysid3_5070_s43`, 같은 줄에 `start pregrasp_table (3956 table rows) + hover`.

**T2 (T1이 다 뜬 뒤): 충돌 임계값 양팔 → 비전**
```bash
ros2 service call /left_service_server/set_force_torque_collision_behavior franka_msgs/srv/SetForceTorqueCollisionBehavior \
  "{lower_torque_thresholds_nominal: [100.0, 100.0, 100.0, 100.0, 100.0, 80.0, 80.0], upper_torque_thresholds_nominal: [100.0, 100.0, 100.0, 100.0, 100.0, 80.0, 80.0], \
    lower_force_thresholds_nominal: [100.0, 100.0, 100.0, 100.0, 100.0, 100.0], upper_force_thresholds_nominal: [100.0, 100.0, 100.0, 100.0, 100.0, 100.0]}"
ros2 service call /right_service_server/set_force_torque_collision_behavior franka_msgs/srv/SetForceTorqueCollisionBehavior \
  "{lower_torque_thresholds_nominal: [100.0, 100.0, 100.0, 100.0, 100.0, 80.0, 80.0], upper_torque_thresholds_nominal: [100.0, 100.0, 100.0, 100.0, 100.0, 80.0, 80.0], \
    lower_force_thresholds_nominal: [100.0, 100.0, 100.0, 100.0, 100.0, 100.0], upper_force_thresholds_nominal: [100.0, 100.0, 100.0, 100.0, 100.0, 100.0]}"
ros2 topic hz /box_tf
```
→ 두 응답 `success=True`, `/box_tf` 약 30 Hz → Ctrl+C.

#### sysid3 shadow — 박스 P1 (x 0.45, y +0.00) · bag 없음

**① T2 — 박스 치우고 hover**
```bash
ros2 run fr3_husky_task_manager move_to_joint \
  --left-target-positions 0.1170 0.9006 -0.1363 -1.9593 -1.0052 1.5076 0.4869 \
  --right-target-positions -0.1170 0.9006 0.1363 -1.9593 1.0052 1.5076 1.0839
```

**② 박스를 P1 (x 0.45, y +0.00)에 놓기 (긴 변 좌우, 판 아래로 앞에서 낮게) → T2 시작 검사**
```bash
ros2 run fr3_husky_nn_policy boxlift_start_helper --seconds 8
```
→ `hover ... inside`, `start PASS now (hover)`, `policy input x, y` ≈ (0.45, +0.00) ±1 cm. 아니면 박스 옮기고 다시.

**④ T3 — 시작**
```bash
ros2 service call /ppo_boxlift_policy_node/start_policy std_srvs/srv/Trigger {}
```
→ `hover start, goal [...]`. T1에 `Session result appended`(약 6 s)까지 손대지 않는다. shadow 판정: 관절 목표 변화 step당 ≤ 0.1 rad, 판이 박스 쪽으로 내려가는 목표.

**⑤ 박스 아래를 손으로 받친 뒤 T3 — 정지**
```bash
ros2 service call /ppo_boxlift_policy_node/stop_policy std_srvs/srv/Trigger {}
```

→ 통과하면 박스 치우고 **T1 Ctrl+C** → 아래 본 launch.

### 본 실행

**T1 — 본 launch**
```bash
ros2 launch fr3_husky_nn_policy dual_fr3_boxlift_policy.launch.py \
  model_path:=$HOME/jw_ws/src/fr3_husky/fr3_husky_nn_policy/models/dual_fr3_boxlift_pregrasp_wide_rollalign_curriculum_realdrop_sysid3_s43_model5999.npz \
  box_size_m:="[0.310, 0.410, 0.280]" start_pose:=hover goal_z_m:=0.20 launch_move_group:=true \
  box_pose_topic:=/box_tf box_position_offset_m:="[0.0, 0.0, -0.03]" log_task_name:=dual_fr3_boxlift_torque_eval \
  shadow_mode:=false
```
→ `Loaded ...` 줄의 run 이름이 `curriculum_realdrop_sysid3_5070_s43`, 같은 줄에 `start pregrasp_table (3956 table rows) + hover`.

**T2 (T1이 다 뜬 뒤): 충돌 임계값 양팔 → 비전**
```bash
ros2 service call /left_service_server/set_force_torque_collision_behavior franka_msgs/srv/SetForceTorqueCollisionBehavior \
  "{lower_torque_thresholds_nominal: [100.0, 100.0, 100.0, 100.0, 100.0, 80.0, 80.0], upper_torque_thresholds_nominal: [100.0, 100.0, 100.0, 100.0, 100.0, 80.0, 80.0], \
    lower_force_thresholds_nominal: [100.0, 100.0, 100.0, 100.0, 100.0, 100.0], upper_force_thresholds_nominal: [100.0, 100.0, 100.0, 100.0, 100.0, 100.0]}"
ros2 service call /right_service_server/set_force_torque_collision_behavior franka_msgs/srv/SetForceTorqueCollisionBehavior \
  "{lower_torque_thresholds_nominal: [100.0, 100.0, 100.0, 100.0, 100.0, 80.0, 80.0], upper_torque_thresholds_nominal: [100.0, 100.0, 100.0, 100.0, 100.0, 80.0, 80.0], \
    lower_force_thresholds_nominal: [100.0, 100.0, 100.0, 100.0, 100.0, 100.0], upper_force_thresholds_nominal: [100.0, 100.0, 100.0, 100.0, 100.0, 100.0]}"
ros2 topic hz /box_tf
```
→ 두 응답 `success=True`, `/box_tf` 약 30 Hz → Ctrl+C.

#### sysid3 01 — 박스 P1 (x 0.45, y +0.00)

**① T2 — 박스 치우고 hover**
```bash
ros2 run fr3_husky_task_manager move_to_joint \
  --left-target-positions 0.1170 0.9006 -0.1363 -1.9593 -1.0052 1.5076 0.4869 \
  --right-target-positions -0.1170 0.9006 0.1363 -1.9593 1.0052 1.5076 1.0839
```

**② 박스를 P1 (x 0.45, y +0.00)에 놓기 (긴 변 좌우, 판 아래로 앞에서 낮게) → T2 시작 검사**
```bash
ros2 run fr3_husky_nn_policy boxlift_start_helper --seconds 8
```
→ `hover ... inside`, `start PASS now (hover)`, `policy input x, y` ≈ (0.45, +0.00) ±1 cm. 아니면 박스 옮기고 다시.

**③ T4 — bag 켜기**
```bash
boxbag sysid3 01
```

**④ T3 — 시작**
```bash
ros2 service call /ppo_boxlift_policy_node/start_policy std_srvs/srv/Trigger {}
```
→ `hover start, goal [...]`. T1에 `Session result appended`(약 6 s)까지 손대지 않는다.

**⑤ 박스 아래를 손으로 받친 뒤 T3 — 정지**
```bash
ros2 service call /ppo_boxlift_policy_node/stop_policy std_srvs/srv/Trigger {}
```
→ T1의 `Timing [ms] ... inference ..., q_to_command ...` 줄을 기록 표에 옮긴다(정책마다 첫 회차만).

**⑥ T4 Ctrl+C** → 기록: 들었나 / 미끄럼 / 기울기 / 박스 회전 / reflex

#### sysid3 02 — 박스 P2 (x 0.42, y -0.05)

**① T2 — 박스 치우고 hover**
```bash
ros2 run fr3_husky_task_manager move_to_joint \
  --left-target-positions 0.1170 0.9006 -0.1363 -1.9593 -1.0052 1.5076 0.4869 \
  --right-target-positions -0.1170 0.9006 0.1363 -1.9593 1.0052 1.5076 1.0839
```

**② 박스를 P2 (x 0.42, y -0.05)에 놓기 (긴 변 좌우, 판 아래로 앞에서 낮게) → T2 시작 검사**
```bash
ros2 run fr3_husky_nn_policy boxlift_start_helper --seconds 8
```
→ `hover ... inside`, `start PASS now (hover)`, `policy input x, y` ≈ (0.42, -0.05) ±1 cm. 아니면 박스 옮기고 다시.

**③ T4 — bag 켜기**
```bash
boxbag sysid3 02
```

**④ T3 — 시작**
```bash
ros2 service call /ppo_boxlift_policy_node/start_policy std_srvs/srv/Trigger {}
```
→ `hover start, goal [...]`. T1에 `Session result appended`(약 6 s)까지 손대지 않는다.

**⑤ 박스 아래를 손으로 받친 뒤 T3 — 정지**
```bash
ros2 service call /ppo_boxlift_policy_node/stop_policy std_srvs/srv/Trigger {}
```

**⑥ T4 Ctrl+C** → 기록: 들었나 / 미끄럼 / 기울기 / 박스 회전 / reflex

#### sysid3 03 — 박스 P3 (x 0.48, y +0.05)

**① T2 — 박스 치우고 hover**
```bash
ros2 run fr3_husky_task_manager move_to_joint \
  --left-target-positions 0.1170 0.9006 -0.1363 -1.9593 -1.0052 1.5076 0.4869 \
  --right-target-positions -0.1170 0.9006 0.1363 -1.9593 1.0052 1.5076 1.0839
```

**② 박스를 P3 (x 0.48, y +0.05)에 놓기 (긴 변 좌우, 판 아래로 앞에서 낮게) → T2 시작 검사**
```bash
ros2 run fr3_husky_nn_policy boxlift_start_helper --seconds 8
```
→ `hover ... inside`, `start PASS now (hover)`, `policy input x, y` ≈ (0.48, +0.05) ±1 cm. 아니면 박스 옮기고 다시.

**③ T4 — bag 켜기**
```bash
boxbag sysid3 03
```

**④ T3 — 시작**
```bash
ros2 service call /ppo_boxlift_policy_node/start_policy std_srvs/srv/Trigger {}
```
→ `hover start, goal [...]`. T1에 `Session result appended`(약 6 s)까지 손대지 않는다.

**⑤ 박스 아래를 손으로 받친 뒤 T3 — 정지**
```bash
ros2 service call /ppo_boxlift_policy_node/stop_policy std_srvs/srv/Trigger {}
```

**⑥ T4 Ctrl+C** → 기록: 들었나 / 미끄럼 / 기울기 / 박스 회전 / reflex

#### sysid3 04 — 박스 P4 (x 0.42, y +0.05)

**① T2 — 박스 치우고 hover**
```bash
ros2 run fr3_husky_task_manager move_to_joint \
  --left-target-positions 0.1170 0.9006 -0.1363 -1.9593 -1.0052 1.5076 0.4869 \
  --right-target-positions -0.1170 0.9006 0.1363 -1.9593 1.0052 1.5076 1.0839
```

**② 박스를 P4 (x 0.42, y +0.05)에 놓기 (긴 변 좌우, 판 아래로 앞에서 낮게) → T2 시작 검사**
```bash
ros2 run fr3_husky_nn_policy boxlift_start_helper --seconds 8
```
→ `hover ... inside`, `start PASS now (hover)`, `policy input x, y` ≈ (0.42, +0.05) ±1 cm. 아니면 박스 옮기고 다시.

**③ T4 — bag 켜기**
```bash
boxbag sysid3 04
```

**④ T3 — 시작**
```bash
ros2 service call /ppo_boxlift_policy_node/start_policy std_srvs/srv/Trigger {}
```
→ `hover start, goal [...]`. T1에 `Session result appended`(약 6 s)까지 손대지 않는다.

**⑤ 박스 아래를 손으로 받친 뒤 T3 — 정지**
```bash
ros2 service call /ppo_boxlift_policy_node/stop_policy std_srvs/srv/Trigger {}
```

**⑥ T4 Ctrl+C** → 기록: 들었나 / 미끄럼 / 기울기 / 박스 회전 / reflex

#### sysid3 05 — 박스 P5 (x 0.48, y -0.05)

**① T2 — 박스 치우고 hover**
```bash
ros2 run fr3_husky_task_manager move_to_joint \
  --left-target-positions 0.1170 0.9006 -0.1363 -1.9593 -1.0052 1.5076 0.4869 \
  --right-target-positions -0.1170 0.9006 0.1363 -1.9593 1.0052 1.5076 1.0839
```

**② 박스를 P5 (x 0.48, y -0.05)에 놓기 (긴 변 좌우, 판 아래로 앞에서 낮게) → T2 시작 검사**
```bash
ros2 run fr3_husky_nn_policy boxlift_start_helper --seconds 8
```
→ `hover ... inside`, `start PASS now (hover)`, `policy input x, y` ≈ (0.48, -0.05) ±1 cm. 아니면 박스 옮기고 다시.

**③ T4 — bag 켜기**
```bash
boxbag sysid3 05
```

**④ T3 — 시작**
```bash
ros2 service call /ppo_boxlift_policy_node/start_policy std_srvs/srv/Trigger {}
```
→ `hover start, goal [...]`. T1에 `Session result appended`(약 6 s)까지 손대지 않는다.

**⑤ 박스 아래를 손으로 받친 뒤 T3 — 정지**
```bash
ros2 service call /ppo_boxlift_policy_node/stop_policy std_srvs/srv/Trigger {}
```

**⑥ T4 Ctrl+C** → 기록: 들었나 / 미끄럼 / 기울기 / 박스 회전 / reflex

**정책 바꾸기:** 박스 치우기 → T3 정지 한 번 더 → **T1 Ctrl+C**
```bash
ros2 service call /ppo_boxlift_policy_node/stop_policy std_srvs/srv/Trigger {}
```

## 3. 블록 1 · sysid3dr

### shadow (bag 없음)
**T1 — shadow launch**
```bash
ros2 launch fr3_husky_nn_policy dual_fr3_boxlift_policy.launch.py \
  model_path:=$HOME/jw_ws/src/fr3_husky/fr3_husky_nn_policy/models/dual_fr3_boxlift_pregrasp_wide_rollalign_curriculum_realdrop_sysid3_dr_s43_model5999.npz \
  box_size_m:="[0.310, 0.410, 0.280]" start_pose:=hover goal_z_m:=0.20 launch_move_group:=true \
  box_pose_topic:=/box_tf box_position_offset_m:="[0.0, 0.0, -0.03]" log_task_name:=dual_fr3_boxlift_torque_eval \
  shadow_mode:=true
```
→ `Loaded ...` 줄의 run 이름이 `curriculum_realdrop_sysid3_dr_4090_s43`, 같은 줄에 `start pregrasp_table (3956 table rows) + hover`.

**T2 (T1이 다 뜬 뒤): 충돌 임계값 양팔 → 비전**
```bash
ros2 service call /left_service_server/set_force_torque_collision_behavior franka_msgs/srv/SetForceTorqueCollisionBehavior \
  "{lower_torque_thresholds_nominal: [100.0, 100.0, 100.0, 100.0, 100.0, 80.0, 80.0], upper_torque_thresholds_nominal: [100.0, 100.0, 100.0, 100.0, 100.0, 80.0, 80.0], \
    lower_force_thresholds_nominal: [100.0, 100.0, 100.0, 100.0, 100.0, 100.0], upper_force_thresholds_nominal: [100.0, 100.0, 100.0, 100.0, 100.0, 100.0]}"
ros2 service call /right_service_server/set_force_torque_collision_behavior franka_msgs/srv/SetForceTorqueCollisionBehavior \
  "{lower_torque_thresholds_nominal: [100.0, 100.0, 100.0, 100.0, 100.0, 80.0, 80.0], upper_torque_thresholds_nominal: [100.0, 100.0, 100.0, 100.0, 100.0, 80.0, 80.0], \
    lower_force_thresholds_nominal: [100.0, 100.0, 100.0, 100.0, 100.0, 100.0], upper_force_thresholds_nominal: [100.0, 100.0, 100.0, 100.0, 100.0, 100.0]}"
ros2 topic hz /box_tf
```
→ 두 응답 `success=True`, `/box_tf` 약 30 Hz → Ctrl+C.

#### sysid3dr shadow — 박스 P1 (x 0.45, y +0.00) · bag 없음

**① T2 — 박스 치우고 hover**
```bash
ros2 run fr3_husky_task_manager move_to_joint \
  --left-target-positions 0.1170 0.9006 -0.1363 -1.9593 -1.0052 1.5076 0.4869 \
  --right-target-positions -0.1170 0.9006 0.1363 -1.9593 1.0052 1.5076 1.0839
```

**② 박스를 P1 (x 0.45, y +0.00)에 놓기 (긴 변 좌우, 판 아래로 앞에서 낮게) → T2 시작 검사**
```bash
ros2 run fr3_husky_nn_policy boxlift_start_helper --seconds 8
```
→ `hover ... inside`, `start PASS now (hover)`, `policy input x, y` ≈ (0.45, +0.00) ±1 cm. 아니면 박스 옮기고 다시.

**④ T3 — 시작**
```bash
ros2 service call /ppo_boxlift_policy_node/start_policy std_srvs/srv/Trigger {}
```
→ `hover start, goal [...]`. T1에 `Session result appended`(약 6 s)까지 손대지 않는다. shadow 판정: 관절 목표 변화 step당 ≤ 0.1 rad, 판이 박스 쪽으로 내려가는 목표.

**⑤ 박스 아래를 손으로 받친 뒤 T3 — 정지**
```bash
ros2 service call /ppo_boxlift_policy_node/stop_policy std_srvs/srv/Trigger {}
```

→ 통과하면 박스 치우고 **T1 Ctrl+C** → 아래 본 launch.

### 본 실행

**T1 — 본 launch**
```bash
ros2 launch fr3_husky_nn_policy dual_fr3_boxlift_policy.launch.py \
  model_path:=$HOME/jw_ws/src/fr3_husky/fr3_husky_nn_policy/models/dual_fr3_boxlift_pregrasp_wide_rollalign_curriculum_realdrop_sysid3_dr_s43_model5999.npz \
  box_size_m:="[0.310, 0.410, 0.280]" start_pose:=hover goal_z_m:=0.20 launch_move_group:=true \
  box_pose_topic:=/box_tf box_position_offset_m:="[0.0, 0.0, -0.03]" log_task_name:=dual_fr3_boxlift_torque_eval \
  shadow_mode:=false
```
→ `Loaded ...` 줄의 run 이름이 `curriculum_realdrop_sysid3_dr_4090_s43`, 같은 줄에 `start pregrasp_table (3956 table rows) + hover`.

**T2 (T1이 다 뜬 뒤): 충돌 임계값 양팔 → 비전**
```bash
ros2 service call /left_service_server/set_force_torque_collision_behavior franka_msgs/srv/SetForceTorqueCollisionBehavior \
  "{lower_torque_thresholds_nominal: [100.0, 100.0, 100.0, 100.0, 100.0, 80.0, 80.0], upper_torque_thresholds_nominal: [100.0, 100.0, 100.0, 100.0, 100.0, 80.0, 80.0], \
    lower_force_thresholds_nominal: [100.0, 100.0, 100.0, 100.0, 100.0, 100.0], upper_force_thresholds_nominal: [100.0, 100.0, 100.0, 100.0, 100.0, 100.0]}"
ros2 service call /right_service_server/set_force_torque_collision_behavior franka_msgs/srv/SetForceTorqueCollisionBehavior \
  "{lower_torque_thresholds_nominal: [100.0, 100.0, 100.0, 100.0, 100.0, 80.0, 80.0], upper_torque_thresholds_nominal: [100.0, 100.0, 100.0, 100.0, 100.0, 80.0, 80.0], \
    lower_force_thresholds_nominal: [100.0, 100.0, 100.0, 100.0, 100.0, 100.0], upper_force_thresholds_nominal: [100.0, 100.0, 100.0, 100.0, 100.0, 100.0]}"
ros2 topic hz /box_tf
```
→ 두 응답 `success=True`, `/box_tf` 약 30 Hz → Ctrl+C.

#### sysid3dr 01 — 박스 P1 (x 0.45, y +0.00)

**① T2 — 박스 치우고 hover**
```bash
ros2 run fr3_husky_task_manager move_to_joint \
  --left-target-positions 0.1170 0.9006 -0.1363 -1.9593 -1.0052 1.5076 0.4869 \
  --right-target-positions -0.1170 0.9006 0.1363 -1.9593 1.0052 1.5076 1.0839
```

**② 박스를 P1 (x 0.45, y +0.00)에 놓기 (긴 변 좌우, 판 아래로 앞에서 낮게) → T2 시작 검사**
```bash
ros2 run fr3_husky_nn_policy boxlift_start_helper --seconds 8
```
→ `hover ... inside`, `start PASS now (hover)`, `policy input x, y` ≈ (0.45, +0.00) ±1 cm. 아니면 박스 옮기고 다시.

**③ T4 — bag 켜기**
```bash
boxbag sysid3dr 01
```

**④ T3 — 시작**
```bash
ros2 service call /ppo_boxlift_policy_node/start_policy std_srvs/srv/Trigger {}
```
→ `hover start, goal [...]`. T1에 `Session result appended`(약 6 s)까지 손대지 않는다.

**⑤ 박스 아래를 손으로 받친 뒤 T3 — 정지**
```bash
ros2 service call /ppo_boxlift_policy_node/stop_policy std_srvs/srv/Trigger {}
```
→ T1의 `Timing [ms] ... inference ..., q_to_command ...` 줄을 기록 표에 옮긴다(정책마다 첫 회차만).

**⑥ T4 Ctrl+C** → 기록: 들었나 / 미끄럼 / 기울기 / 박스 회전 / reflex

#### sysid3dr 02 — 박스 P2 (x 0.42, y -0.05)

**① T2 — 박스 치우고 hover**
```bash
ros2 run fr3_husky_task_manager move_to_joint \
  --left-target-positions 0.1170 0.9006 -0.1363 -1.9593 -1.0052 1.5076 0.4869 \
  --right-target-positions -0.1170 0.9006 0.1363 -1.9593 1.0052 1.5076 1.0839
```

**② 박스를 P2 (x 0.42, y -0.05)에 놓기 (긴 변 좌우, 판 아래로 앞에서 낮게) → T2 시작 검사**
```bash
ros2 run fr3_husky_nn_policy boxlift_start_helper --seconds 8
```
→ `hover ... inside`, `start PASS now (hover)`, `policy input x, y` ≈ (0.42, -0.05) ±1 cm. 아니면 박스 옮기고 다시.

**③ T4 — bag 켜기**
```bash
boxbag sysid3dr 02
```

**④ T3 — 시작**
```bash
ros2 service call /ppo_boxlift_policy_node/start_policy std_srvs/srv/Trigger {}
```
→ `hover start, goal [...]`. T1에 `Session result appended`(약 6 s)까지 손대지 않는다.

**⑤ 박스 아래를 손으로 받친 뒤 T3 — 정지**
```bash
ros2 service call /ppo_boxlift_policy_node/stop_policy std_srvs/srv/Trigger {}
```

**⑥ T4 Ctrl+C** → 기록: 들었나 / 미끄럼 / 기울기 / 박스 회전 / reflex

#### sysid3dr 03 — 박스 P3 (x 0.48, y +0.05)

**① T2 — 박스 치우고 hover**
```bash
ros2 run fr3_husky_task_manager move_to_joint \
  --left-target-positions 0.1170 0.9006 -0.1363 -1.9593 -1.0052 1.5076 0.4869 \
  --right-target-positions -0.1170 0.9006 0.1363 -1.9593 1.0052 1.5076 1.0839
```

**② 박스를 P3 (x 0.48, y +0.05)에 놓기 (긴 변 좌우, 판 아래로 앞에서 낮게) → T2 시작 검사**
```bash
ros2 run fr3_husky_nn_policy boxlift_start_helper --seconds 8
```
→ `hover ... inside`, `start PASS now (hover)`, `policy input x, y` ≈ (0.48, +0.05) ±1 cm. 아니면 박스 옮기고 다시.

**③ T4 — bag 켜기**
```bash
boxbag sysid3dr 03
```

**④ T3 — 시작**
```bash
ros2 service call /ppo_boxlift_policy_node/start_policy std_srvs/srv/Trigger {}
```
→ `hover start, goal [...]`. T1에 `Session result appended`(약 6 s)까지 손대지 않는다.

**⑤ 박스 아래를 손으로 받친 뒤 T3 — 정지**
```bash
ros2 service call /ppo_boxlift_policy_node/stop_policy std_srvs/srv/Trigger {}
```

**⑥ T4 Ctrl+C** → 기록: 들었나 / 미끄럼 / 기울기 / 박스 회전 / reflex

#### sysid3dr 04 — 박스 P4 (x 0.42, y +0.05)

**① T2 — 박스 치우고 hover**
```bash
ros2 run fr3_husky_task_manager move_to_joint \
  --left-target-positions 0.1170 0.9006 -0.1363 -1.9593 -1.0052 1.5076 0.4869 \
  --right-target-positions -0.1170 0.9006 0.1363 -1.9593 1.0052 1.5076 1.0839
```

**② 박스를 P4 (x 0.42, y +0.05)에 놓기 (긴 변 좌우, 판 아래로 앞에서 낮게) → T2 시작 검사**
```bash
ros2 run fr3_husky_nn_policy boxlift_start_helper --seconds 8
```
→ `hover ... inside`, `start PASS now (hover)`, `policy input x, y` ≈ (0.42, +0.05) ±1 cm. 아니면 박스 옮기고 다시.

**③ T4 — bag 켜기**
```bash
boxbag sysid3dr 04
```

**④ T3 — 시작**
```bash
ros2 service call /ppo_boxlift_policy_node/start_policy std_srvs/srv/Trigger {}
```
→ `hover start, goal [...]`. T1에 `Session result appended`(약 6 s)까지 손대지 않는다.

**⑤ 박스 아래를 손으로 받친 뒤 T3 — 정지**
```bash
ros2 service call /ppo_boxlift_policy_node/stop_policy std_srvs/srv/Trigger {}
```

**⑥ T4 Ctrl+C** → 기록: 들었나 / 미끄럼 / 기울기 / 박스 회전 / reflex

#### sysid3dr 05 — 박스 P5 (x 0.48, y -0.05)

**① T2 — 박스 치우고 hover**
```bash
ros2 run fr3_husky_task_manager move_to_joint \
  --left-target-positions 0.1170 0.9006 -0.1363 -1.9593 -1.0052 1.5076 0.4869 \
  --right-target-positions -0.1170 0.9006 0.1363 -1.9593 1.0052 1.5076 1.0839
```

**② 박스를 P5 (x 0.48, y -0.05)에 놓기 (긴 변 좌우, 판 아래로 앞에서 낮게) → T2 시작 검사**
```bash
ros2 run fr3_husky_nn_policy boxlift_start_helper --seconds 8
```
→ `hover ... inside`, `start PASS now (hover)`, `policy input x, y` ≈ (0.48, -0.05) ±1 cm. 아니면 박스 옮기고 다시.

**③ T4 — bag 켜기**
```bash
boxbag sysid3dr 05
```

**④ T3 — 시작**
```bash
ros2 service call /ppo_boxlift_policy_node/start_policy std_srvs/srv/Trigger {}
```
→ `hover start, goal [...]`. T1에 `Session result appended`(약 6 s)까지 손대지 않는다.

**⑤ 박스 아래를 손으로 받친 뒤 T3 — 정지**
```bash
ros2 service call /ppo_boxlift_policy_node/stop_policy std_srvs/srv/Trigger {}
```

**⑥ T4 Ctrl+C** → 기록: 들었나 / 미끄럼 / 기울기 / 박스 회전 / reflex

**정책 바꾸기:** 박스 치우기 → T3 정지 한 번 더 → **T1 Ctrl+C**
```bash
ros2 service call /ppo_boxlift_policy_node/stop_policy std_srvs/srv/Trigger {}
```

---
# 블록 2 (목표 z 0.30)

## 4. 블록 2 · sysid3dr

**T1 — 본 launch**
```bash
ros2 launch fr3_husky_nn_policy dual_fr3_boxlift_policy.launch.py \
  model_path:=$HOME/jw_ws/src/fr3_husky/fr3_husky_nn_policy/models/dual_fr3_boxlift_pregrasp_wide_rollalign_curriculum_realdrop_sysid3_dr_s43_model5999.npz \
  box_size_m:="[0.310, 0.410, 0.280]" start_pose:=hover goal_z_m:=0.30 launch_move_group:=true \
  box_pose_topic:=/box_tf box_position_offset_m:="[0.0, 0.0, -0.03]" log_task_name:=dual_fr3_boxlift_torque_eval \
  shadow_mode:=false
```
→ `Loaded ...` 줄의 run 이름이 `curriculum_realdrop_sysid3_dr_4090_s43`, 같은 줄에 `start pregrasp_table (3956 table rows) + hover`.

**T2 (T1이 다 뜬 뒤): 충돌 임계값 양팔 → 비전**
```bash
ros2 service call /left_service_server/set_force_torque_collision_behavior franka_msgs/srv/SetForceTorqueCollisionBehavior \
  "{lower_torque_thresholds_nominal: [100.0, 100.0, 100.0, 100.0, 100.0, 80.0, 80.0], upper_torque_thresholds_nominal: [100.0, 100.0, 100.0, 100.0, 100.0, 80.0, 80.0], \
    lower_force_thresholds_nominal: [100.0, 100.0, 100.0, 100.0, 100.0, 100.0], upper_force_thresholds_nominal: [100.0, 100.0, 100.0, 100.0, 100.0, 100.0]}"
ros2 service call /right_service_server/set_force_torque_collision_behavior franka_msgs/srv/SetForceTorqueCollisionBehavior \
  "{lower_torque_thresholds_nominal: [100.0, 100.0, 100.0, 100.0, 100.0, 80.0, 80.0], upper_torque_thresholds_nominal: [100.0, 100.0, 100.0, 100.0, 100.0, 80.0, 80.0], \
    lower_force_thresholds_nominal: [100.0, 100.0, 100.0, 100.0, 100.0, 100.0], upper_force_thresholds_nominal: [100.0, 100.0, 100.0, 100.0, 100.0, 100.0]}"
ros2 topic hz /box_tf
```
→ 두 응답 `success=True`, `/box_tf` 약 30 Hz → Ctrl+C.

#### sysid3dr 06 — 박스 P1 (x 0.45, y +0.00)

**① T2 — 박스 치우고 hover**
```bash
ros2 run fr3_husky_task_manager move_to_joint \
  --left-target-positions 0.1170 0.9006 -0.1363 -1.9593 -1.0052 1.5076 0.4869 \
  --right-target-positions -0.1170 0.9006 0.1363 -1.9593 1.0052 1.5076 1.0839
```

**② 박스를 P1 (x 0.45, y +0.00)에 놓기 (긴 변 좌우, 판 아래로 앞에서 낮게) → T2 시작 검사**
```bash
ros2 run fr3_husky_nn_policy boxlift_start_helper --seconds 8
```
→ `hover ... inside`, `start PASS now (hover)`, `policy input x, y` ≈ (0.45, +0.00) ±1 cm. 아니면 박스 옮기고 다시.

**③ T4 — bag 켜기**
```bash
boxbag sysid3dr 06
```

**④ T3 — 시작**
```bash
ros2 service call /ppo_boxlift_policy_node/start_policy std_srvs/srv/Trigger {}
```
→ `hover start, goal [...]`. T1에 `Session result appended`(약 6 s)까지 손대지 않는다.

**⑤ 박스 아래를 손으로 받친 뒤 T3 — 정지**
```bash
ros2 service call /ppo_boxlift_policy_node/stop_policy std_srvs/srv/Trigger {}
```

**⑥ T4 Ctrl+C** → 기록: 들었나 / 미끄럼 / 기울기 / 박스 회전 / reflex

#### sysid3dr 07 — 박스 P2 (x 0.42, y -0.05)

**① T2 — 박스 치우고 hover**
```bash
ros2 run fr3_husky_task_manager move_to_joint \
  --left-target-positions 0.1170 0.9006 -0.1363 -1.9593 -1.0052 1.5076 0.4869 \
  --right-target-positions -0.1170 0.9006 0.1363 -1.9593 1.0052 1.5076 1.0839
```

**② 박스를 P2 (x 0.42, y -0.05)에 놓기 (긴 변 좌우, 판 아래로 앞에서 낮게) → T2 시작 검사**
```bash
ros2 run fr3_husky_nn_policy boxlift_start_helper --seconds 8
```
→ `hover ... inside`, `start PASS now (hover)`, `policy input x, y` ≈ (0.42, -0.05) ±1 cm. 아니면 박스 옮기고 다시.

**③ T4 — bag 켜기**
```bash
boxbag sysid3dr 07
```

**④ T3 — 시작**
```bash
ros2 service call /ppo_boxlift_policy_node/start_policy std_srvs/srv/Trigger {}
```
→ `hover start, goal [...]`. T1에 `Session result appended`(약 6 s)까지 손대지 않는다.

**⑤ 박스 아래를 손으로 받친 뒤 T3 — 정지**
```bash
ros2 service call /ppo_boxlift_policy_node/stop_policy std_srvs/srv/Trigger {}
```

**⑥ T4 Ctrl+C** → 기록: 들었나 / 미끄럼 / 기울기 / 박스 회전 / reflex

#### sysid3dr 08 — 박스 P3 (x 0.48, y +0.05)

**① T2 — 박스 치우고 hover**
```bash
ros2 run fr3_husky_task_manager move_to_joint \
  --left-target-positions 0.1170 0.9006 -0.1363 -1.9593 -1.0052 1.5076 0.4869 \
  --right-target-positions -0.1170 0.9006 0.1363 -1.9593 1.0052 1.5076 1.0839
```

**② 박스를 P3 (x 0.48, y +0.05)에 놓기 (긴 변 좌우, 판 아래로 앞에서 낮게) → T2 시작 검사**
```bash
ros2 run fr3_husky_nn_policy boxlift_start_helper --seconds 8
```
→ `hover ... inside`, `start PASS now (hover)`, `policy input x, y` ≈ (0.48, +0.05) ±1 cm. 아니면 박스 옮기고 다시.

**③ T4 — bag 켜기**
```bash
boxbag sysid3dr 08
```

**④ T3 — 시작**
```bash
ros2 service call /ppo_boxlift_policy_node/start_policy std_srvs/srv/Trigger {}
```
→ `hover start, goal [...]`. T1에 `Session result appended`(약 6 s)까지 손대지 않는다.

**⑤ 박스 아래를 손으로 받친 뒤 T3 — 정지**
```bash
ros2 service call /ppo_boxlift_policy_node/stop_policy std_srvs/srv/Trigger {}
```

**⑥ T4 Ctrl+C** → 기록: 들었나 / 미끄럼 / 기울기 / 박스 회전 / reflex

#### sysid3dr 09 — 박스 P4 (x 0.42, y +0.05)

**① T2 — 박스 치우고 hover**
```bash
ros2 run fr3_husky_task_manager move_to_joint \
  --left-target-positions 0.1170 0.9006 -0.1363 -1.9593 -1.0052 1.5076 0.4869 \
  --right-target-positions -0.1170 0.9006 0.1363 -1.9593 1.0052 1.5076 1.0839
```

**② 박스를 P4 (x 0.42, y +0.05)에 놓기 (긴 변 좌우, 판 아래로 앞에서 낮게) → T2 시작 검사**
```bash
ros2 run fr3_husky_nn_policy boxlift_start_helper --seconds 8
```
→ `hover ... inside`, `start PASS now (hover)`, `policy input x, y` ≈ (0.42, +0.05) ±1 cm. 아니면 박스 옮기고 다시.

**③ T4 — bag 켜기**
```bash
boxbag sysid3dr 09
```

**④ T3 — 시작**
```bash
ros2 service call /ppo_boxlift_policy_node/start_policy std_srvs/srv/Trigger {}
```
→ `hover start, goal [...]`. T1에 `Session result appended`(약 6 s)까지 손대지 않는다.

**⑤ 박스 아래를 손으로 받친 뒤 T3 — 정지**
```bash
ros2 service call /ppo_boxlift_policy_node/stop_policy std_srvs/srv/Trigger {}
```

**⑥ T4 Ctrl+C** → 기록: 들었나 / 미끄럼 / 기울기 / 박스 회전 / reflex

#### sysid3dr 10 — 박스 P5 (x 0.48, y -0.05)

**① T2 — 박스 치우고 hover**
```bash
ros2 run fr3_husky_task_manager move_to_joint \
  --left-target-positions 0.1170 0.9006 -0.1363 -1.9593 -1.0052 1.5076 0.4869 \
  --right-target-positions -0.1170 0.9006 0.1363 -1.9593 1.0052 1.5076 1.0839
```

**② 박스를 P5 (x 0.48, y -0.05)에 놓기 (긴 변 좌우, 판 아래로 앞에서 낮게) → T2 시작 검사**
```bash
ros2 run fr3_husky_nn_policy boxlift_start_helper --seconds 8
```
→ `hover ... inside`, `start PASS now (hover)`, `policy input x, y` ≈ (0.48, -0.05) ±1 cm. 아니면 박스 옮기고 다시.

**③ T4 — bag 켜기**
```bash
boxbag sysid3dr 10
```

**④ T3 — 시작**
```bash
ros2 service call /ppo_boxlift_policy_node/start_policy std_srvs/srv/Trigger {}
```
→ `hover start, goal [...]`. T1에 `Session result appended`(약 6 s)까지 손대지 않는다.

**⑤ 박스 아래를 손으로 받친 뒤 T3 — 정지**
```bash
ros2 service call /ppo_boxlift_policy_node/stop_policy std_srvs/srv/Trigger {}
```

**⑥ T4 Ctrl+C** → 기록: 들었나 / 미끄럼 / 기울기 / 박스 회전 / reflex

**정책 바꾸기:** 박스 치우기 → T3 정지 한 번 더 → **T1 Ctrl+C**
```bash
ros2 service call /ppo_boxlift_policy_node/stop_policy std_srvs/srv/Trigger {}
```

## 5. 블록 2 · sysid3

**T1 — 본 launch**
```bash
ros2 launch fr3_husky_nn_policy dual_fr3_boxlift_policy.launch.py \
  model_path:=$HOME/jw_ws/src/fr3_husky/fr3_husky_nn_policy/models/dual_fr3_boxlift_pregrasp_wide_rollalign_curriculum_realdrop_sysid3_s43_model5999.npz \
  box_size_m:="[0.310, 0.410, 0.280]" start_pose:=hover goal_z_m:=0.30 launch_move_group:=true \
  box_pose_topic:=/box_tf box_position_offset_m:="[0.0, 0.0, -0.03]" log_task_name:=dual_fr3_boxlift_torque_eval \
  shadow_mode:=false
```
→ `Loaded ...` 줄의 run 이름이 `curriculum_realdrop_sysid3_5070_s43`, 같은 줄에 `start pregrasp_table (3956 table rows) + hover`.

**T2 (T1이 다 뜬 뒤): 충돌 임계값 양팔 → 비전**
```bash
ros2 service call /left_service_server/set_force_torque_collision_behavior franka_msgs/srv/SetForceTorqueCollisionBehavior \
  "{lower_torque_thresholds_nominal: [100.0, 100.0, 100.0, 100.0, 100.0, 80.0, 80.0], upper_torque_thresholds_nominal: [100.0, 100.0, 100.0, 100.0, 100.0, 80.0, 80.0], \
    lower_force_thresholds_nominal: [100.0, 100.0, 100.0, 100.0, 100.0, 100.0], upper_force_thresholds_nominal: [100.0, 100.0, 100.0, 100.0, 100.0, 100.0]}"
ros2 service call /right_service_server/set_force_torque_collision_behavior franka_msgs/srv/SetForceTorqueCollisionBehavior \
  "{lower_torque_thresholds_nominal: [100.0, 100.0, 100.0, 100.0, 100.0, 80.0, 80.0], upper_torque_thresholds_nominal: [100.0, 100.0, 100.0, 100.0, 100.0, 80.0, 80.0], \
    lower_force_thresholds_nominal: [100.0, 100.0, 100.0, 100.0, 100.0, 100.0], upper_force_thresholds_nominal: [100.0, 100.0, 100.0, 100.0, 100.0, 100.0]}"
ros2 topic hz /box_tf
```
→ 두 응답 `success=True`, `/box_tf` 약 30 Hz → Ctrl+C.

#### sysid3 06 — 박스 P1 (x 0.45, y +0.00)

**① T2 — 박스 치우고 hover**
```bash
ros2 run fr3_husky_task_manager move_to_joint \
  --left-target-positions 0.1170 0.9006 -0.1363 -1.9593 -1.0052 1.5076 0.4869 \
  --right-target-positions -0.1170 0.9006 0.1363 -1.9593 1.0052 1.5076 1.0839
```

**② 박스를 P1 (x 0.45, y +0.00)에 놓기 (긴 변 좌우, 판 아래로 앞에서 낮게) → T2 시작 검사**
```bash
ros2 run fr3_husky_nn_policy boxlift_start_helper --seconds 8
```
→ `hover ... inside`, `start PASS now (hover)`, `policy input x, y` ≈ (0.45, +0.00) ±1 cm. 아니면 박스 옮기고 다시.

**③ T4 — bag 켜기**
```bash
boxbag sysid3 06
```

**④ T3 — 시작**
```bash
ros2 service call /ppo_boxlift_policy_node/start_policy std_srvs/srv/Trigger {}
```
→ `hover start, goal [...]`. T1에 `Session result appended`(약 6 s)까지 손대지 않는다.

**⑤ 박스 아래를 손으로 받친 뒤 T3 — 정지**
```bash
ros2 service call /ppo_boxlift_policy_node/stop_policy std_srvs/srv/Trigger {}
```

**⑥ T4 Ctrl+C** → 기록: 들었나 / 미끄럼 / 기울기 / 박스 회전 / reflex

#### sysid3 07 — 박스 P2 (x 0.42, y -0.05)

**① T2 — 박스 치우고 hover**
```bash
ros2 run fr3_husky_task_manager move_to_joint \
  --left-target-positions 0.1170 0.9006 -0.1363 -1.9593 -1.0052 1.5076 0.4869 \
  --right-target-positions -0.1170 0.9006 0.1363 -1.9593 1.0052 1.5076 1.0839
```

**② 박스를 P2 (x 0.42, y -0.05)에 놓기 (긴 변 좌우, 판 아래로 앞에서 낮게) → T2 시작 검사**
```bash
ros2 run fr3_husky_nn_policy boxlift_start_helper --seconds 8
```
→ `hover ... inside`, `start PASS now (hover)`, `policy input x, y` ≈ (0.42, -0.05) ±1 cm. 아니면 박스 옮기고 다시.

**③ T4 — bag 켜기**
```bash
boxbag sysid3 07
```

**④ T3 — 시작**
```bash
ros2 service call /ppo_boxlift_policy_node/start_policy std_srvs/srv/Trigger {}
```
→ `hover start, goal [...]`. T1에 `Session result appended`(약 6 s)까지 손대지 않는다.

**⑤ 박스 아래를 손으로 받친 뒤 T3 — 정지**
```bash
ros2 service call /ppo_boxlift_policy_node/stop_policy std_srvs/srv/Trigger {}
```

**⑥ T4 Ctrl+C** → 기록: 들었나 / 미끄럼 / 기울기 / 박스 회전 / reflex

#### sysid3 08 — 박스 P3 (x 0.48, y +0.05)

**① T2 — 박스 치우고 hover**
```bash
ros2 run fr3_husky_task_manager move_to_joint \
  --left-target-positions 0.1170 0.9006 -0.1363 -1.9593 -1.0052 1.5076 0.4869 \
  --right-target-positions -0.1170 0.9006 0.1363 -1.9593 1.0052 1.5076 1.0839
```

**② 박스를 P3 (x 0.48, y +0.05)에 놓기 (긴 변 좌우, 판 아래로 앞에서 낮게) → T2 시작 검사**
```bash
ros2 run fr3_husky_nn_policy boxlift_start_helper --seconds 8
```
→ `hover ... inside`, `start PASS now (hover)`, `policy input x, y` ≈ (0.48, +0.05) ±1 cm. 아니면 박스 옮기고 다시.

**③ T4 — bag 켜기**
```bash
boxbag sysid3 08
```

**④ T3 — 시작**
```bash
ros2 service call /ppo_boxlift_policy_node/start_policy std_srvs/srv/Trigger {}
```
→ `hover start, goal [...]`. T1에 `Session result appended`(약 6 s)까지 손대지 않는다.

**⑤ 박스 아래를 손으로 받친 뒤 T3 — 정지**
```bash
ros2 service call /ppo_boxlift_policy_node/stop_policy std_srvs/srv/Trigger {}
```

**⑥ T4 Ctrl+C** → 기록: 들었나 / 미끄럼 / 기울기 / 박스 회전 / reflex

#### sysid3 09 — 박스 P4 (x 0.42, y +0.05)

**① T2 — 박스 치우고 hover**
```bash
ros2 run fr3_husky_task_manager move_to_joint \
  --left-target-positions 0.1170 0.9006 -0.1363 -1.9593 -1.0052 1.5076 0.4869 \
  --right-target-positions -0.1170 0.9006 0.1363 -1.9593 1.0052 1.5076 1.0839
```

**② 박스를 P4 (x 0.42, y +0.05)에 놓기 (긴 변 좌우, 판 아래로 앞에서 낮게) → T2 시작 검사**
```bash
ros2 run fr3_husky_nn_policy boxlift_start_helper --seconds 8
```
→ `hover ... inside`, `start PASS now (hover)`, `policy input x, y` ≈ (0.42, +0.05) ±1 cm. 아니면 박스 옮기고 다시.

**③ T4 — bag 켜기**
```bash
boxbag sysid3 09
```

**④ T3 — 시작**
```bash
ros2 service call /ppo_boxlift_policy_node/start_policy std_srvs/srv/Trigger {}
```
→ `hover start, goal [...]`. T1에 `Session result appended`(약 6 s)까지 손대지 않는다.

**⑤ 박스 아래를 손으로 받친 뒤 T3 — 정지**
```bash
ros2 service call /ppo_boxlift_policy_node/stop_policy std_srvs/srv/Trigger {}
```

**⑥ T4 Ctrl+C** → 기록: 들었나 / 미끄럼 / 기울기 / 박스 회전 / reflex

#### sysid3 10 — 박스 P5 (x 0.48, y -0.05)

**① T2 — 박스 치우고 hover**
```bash
ros2 run fr3_husky_task_manager move_to_joint \
  --left-target-positions 0.1170 0.9006 -0.1363 -1.9593 -1.0052 1.5076 0.4869 \
  --right-target-positions -0.1170 0.9006 0.1363 -1.9593 1.0052 1.5076 1.0839
```

**② 박스를 P5 (x 0.48, y -0.05)에 놓기 (긴 변 좌우, 판 아래로 앞에서 낮게) → T2 시작 검사**
```bash
ros2 run fr3_husky_nn_policy boxlift_start_helper --seconds 8
```
→ `hover ... inside`, `start PASS now (hover)`, `policy input x, y` ≈ (0.48, -0.05) ±1 cm. 아니면 박스 옮기고 다시.

**③ T4 — bag 켜기**
```bash
boxbag sysid3 10
```

**④ T3 — 시작**
```bash
ros2 service call /ppo_boxlift_policy_node/start_policy std_srvs/srv/Trigger {}
```
→ `hover start, goal [...]`. T1에 `Session result appended`(약 6 s)까지 손대지 않는다.

**⑤ 박스 아래를 손으로 받친 뒤 T3 — 정지**
```bash
ros2 service call /ppo_boxlift_policy_node/stop_policy std_srvs/srv/Trigger {}
```

**⑥ T4 Ctrl+C** → 기록: 들었나 / 미끄럼 / 기울기 / 박스 회전 / reflex

**정책 바꾸기:** 박스 치우기 → T3 정지 한 번 더 → **T1 Ctrl+C**
```bash
ros2 service call /ppo_boxlift_policy_node/stop_policy std_srvs/srv/Trigger {}
```

## 6. 블록 2 · realdrop

**T1 — 본 launch**
```bash
ros2 launch fr3_husky_nn_policy dual_fr3_boxlift_policy.launch.py \
  model_path:=$HOME/jw_ws/src/fr3_husky/fr3_husky_nn_policy/models/dual_fr3_boxlift_pregrasp_wide_rollalign_curriculum_realdrop_model5999.npz \
  box_size_m:="[0.310, 0.410, 0.280]" start_pose:=hover goal_z_m:=0.30 launch_move_group:=true \
  box_pose_topic:=/box_tf box_position_offset_m:="[0.0, 0.0, -0.03]" log_task_name:=dual_fr3_boxlift_torque_eval \
  shadow_mode:=false
```
→ `Loaded ...` 줄의 run 이름이 `curriculum_realdrop_5070`, 같은 줄에 `start pregrasp_table (3956 table rows) + hover`.

**T2 (T1이 다 뜬 뒤): 충돌 임계값 양팔 → 비전**
```bash
ros2 service call /left_service_server/set_force_torque_collision_behavior franka_msgs/srv/SetForceTorqueCollisionBehavior \
  "{lower_torque_thresholds_nominal: [100.0, 100.0, 100.0, 100.0, 100.0, 80.0, 80.0], upper_torque_thresholds_nominal: [100.0, 100.0, 100.0, 100.0, 100.0, 80.0, 80.0], \
    lower_force_thresholds_nominal: [100.0, 100.0, 100.0, 100.0, 100.0, 100.0], upper_force_thresholds_nominal: [100.0, 100.0, 100.0, 100.0, 100.0, 100.0]}"
ros2 service call /right_service_server/set_force_torque_collision_behavior franka_msgs/srv/SetForceTorqueCollisionBehavior \
  "{lower_torque_thresholds_nominal: [100.0, 100.0, 100.0, 100.0, 100.0, 80.0, 80.0], upper_torque_thresholds_nominal: [100.0, 100.0, 100.0, 100.0, 100.0, 80.0, 80.0], \
    lower_force_thresholds_nominal: [100.0, 100.0, 100.0, 100.0, 100.0, 100.0], upper_force_thresholds_nominal: [100.0, 100.0, 100.0, 100.0, 100.0, 100.0]}"
ros2 topic hz /box_tf
```
→ 두 응답 `success=True`, `/box_tf` 약 30 Hz → Ctrl+C.

#### realdrop 06 — 박스 P1 (x 0.45, y +0.00)

**① T2 — 박스 치우고 hover**
```bash
ros2 run fr3_husky_task_manager move_to_joint \
  --left-target-positions 0.1170 0.9006 -0.1363 -1.9593 -1.0052 1.5076 0.4869 \
  --right-target-positions -0.1170 0.9006 0.1363 -1.9593 1.0052 1.5076 1.0839
```

**② 박스를 P1 (x 0.45, y +0.00)에 놓기 (긴 변 좌우, 판 아래로 앞에서 낮게) → T2 시작 검사**
```bash
ros2 run fr3_husky_nn_policy boxlift_start_helper --seconds 8
```
→ `hover ... inside`, `start PASS now (hover)`, `policy input x, y` ≈ (0.45, +0.00) ±1 cm. 아니면 박스 옮기고 다시.

**③ T4 — bag 켜기**
```bash
boxbag realdrop 06
```

**④ T3 — 시작**
```bash
ros2 service call /ppo_boxlift_policy_node/start_policy std_srvs/srv/Trigger {}
```
→ `hover start, goal [...]`. T1에 `Session result appended`(약 6 s)까지 손대지 않는다.

**⑤ 박스 아래를 손으로 받친 뒤 T3 — 정지**
```bash
ros2 service call /ppo_boxlift_policy_node/stop_policy std_srvs/srv/Trigger {}
```

**⑥ T4 Ctrl+C** → 기록: 들었나 / 미끄럼 / 기울기 / 박스 회전 / reflex

#### realdrop 07 — 박스 P2 (x 0.42, y -0.05)

**① T2 — 박스 치우고 hover**
```bash
ros2 run fr3_husky_task_manager move_to_joint \
  --left-target-positions 0.1170 0.9006 -0.1363 -1.9593 -1.0052 1.5076 0.4869 \
  --right-target-positions -0.1170 0.9006 0.1363 -1.9593 1.0052 1.5076 1.0839
```

**② 박스를 P2 (x 0.42, y -0.05)에 놓기 (긴 변 좌우, 판 아래로 앞에서 낮게) → T2 시작 검사**
```bash
ros2 run fr3_husky_nn_policy boxlift_start_helper --seconds 8
```
→ `hover ... inside`, `start PASS now (hover)`, `policy input x, y` ≈ (0.42, -0.05) ±1 cm. 아니면 박스 옮기고 다시.

**③ T4 — bag 켜기**
```bash
boxbag realdrop 07
```

**④ T3 — 시작**
```bash
ros2 service call /ppo_boxlift_policy_node/start_policy std_srvs/srv/Trigger {}
```
→ `hover start, goal [...]`. T1에 `Session result appended`(약 6 s)까지 손대지 않는다.

**⑤ 박스 아래를 손으로 받친 뒤 T3 — 정지**
```bash
ros2 service call /ppo_boxlift_policy_node/stop_policy std_srvs/srv/Trigger {}
```

**⑥ T4 Ctrl+C** → 기록: 들었나 / 미끄럼 / 기울기 / 박스 회전 / reflex

#### realdrop 08 — 박스 P3 (x 0.48, y +0.05)

**① T2 — 박스 치우고 hover**
```bash
ros2 run fr3_husky_task_manager move_to_joint \
  --left-target-positions 0.1170 0.9006 -0.1363 -1.9593 -1.0052 1.5076 0.4869 \
  --right-target-positions -0.1170 0.9006 0.1363 -1.9593 1.0052 1.5076 1.0839
```

**② 박스를 P3 (x 0.48, y +0.05)에 놓기 (긴 변 좌우, 판 아래로 앞에서 낮게) → T2 시작 검사**
```bash
ros2 run fr3_husky_nn_policy boxlift_start_helper --seconds 8
```
→ `hover ... inside`, `start PASS now (hover)`, `policy input x, y` ≈ (0.48, +0.05) ±1 cm. 아니면 박스 옮기고 다시.

**③ T4 — bag 켜기**
```bash
boxbag realdrop 08
```

**④ T3 — 시작**
```bash
ros2 service call /ppo_boxlift_policy_node/start_policy std_srvs/srv/Trigger {}
```
→ `hover start, goal [...]`. T1에 `Session result appended`(약 6 s)까지 손대지 않는다.

**⑤ 박스 아래를 손으로 받친 뒤 T3 — 정지**
```bash
ros2 service call /ppo_boxlift_policy_node/stop_policy std_srvs/srv/Trigger {}
```

**⑥ T4 Ctrl+C** → 기록: 들었나 / 미끄럼 / 기울기 / 박스 회전 / reflex

#### realdrop 09 — 박스 P4 (x 0.42, y +0.05)

**① T2 — 박스 치우고 hover**
```bash
ros2 run fr3_husky_task_manager move_to_joint \
  --left-target-positions 0.1170 0.9006 -0.1363 -1.9593 -1.0052 1.5076 0.4869 \
  --right-target-positions -0.1170 0.9006 0.1363 -1.9593 1.0052 1.5076 1.0839
```

**② 박스를 P4 (x 0.42, y +0.05)에 놓기 (긴 변 좌우, 판 아래로 앞에서 낮게) → T2 시작 검사**
```bash
ros2 run fr3_husky_nn_policy boxlift_start_helper --seconds 8
```
→ `hover ... inside`, `start PASS now (hover)`, `policy input x, y` ≈ (0.42, +0.05) ±1 cm. 아니면 박스 옮기고 다시.

**③ T4 — bag 켜기**
```bash
boxbag realdrop 09
```

**④ T3 — 시작**
```bash
ros2 service call /ppo_boxlift_policy_node/start_policy std_srvs/srv/Trigger {}
```
→ `hover start, goal [...]`. T1에 `Session result appended`(약 6 s)까지 손대지 않는다.

**⑤ 박스 아래를 손으로 받친 뒤 T3 — 정지**
```bash
ros2 service call /ppo_boxlift_policy_node/stop_policy std_srvs/srv/Trigger {}
```

**⑥ T4 Ctrl+C** → 기록: 들었나 / 미끄럼 / 기울기 / 박스 회전 / reflex

#### realdrop 10 — 박스 P5 (x 0.48, y -0.05)

**① T2 — 박스 치우고 hover**
```bash
ros2 run fr3_husky_task_manager move_to_joint \
  --left-target-positions 0.1170 0.9006 -0.1363 -1.9593 -1.0052 1.5076 0.4869 \
  --right-target-positions -0.1170 0.9006 0.1363 -1.9593 1.0052 1.5076 1.0839
```

**② 박스를 P5 (x 0.48, y -0.05)에 놓기 (긴 변 좌우, 판 아래로 앞에서 낮게) → T2 시작 검사**
```bash
ros2 run fr3_husky_nn_policy boxlift_start_helper --seconds 8
```
→ `hover ... inside`, `start PASS now (hover)`, `policy input x, y` ≈ (0.48, -0.05) ±1 cm. 아니면 박스 옮기고 다시.

**③ T4 — bag 켜기**
```bash
boxbag realdrop 10
```

**④ T3 — 시작**
```bash
ros2 service call /ppo_boxlift_policy_node/start_policy std_srvs/srv/Trigger {}
```
→ `hover start, goal [...]`. T1에 `Session result appended`(약 6 s)까지 손대지 않는다.

**⑤ 박스 아래를 손으로 받친 뒤 T3 — 정지**
```bash
ros2 service call /ppo_boxlift_policy_node/stop_policy std_srvs/srv/Trigger {}
```

**⑥ T4 Ctrl+C** → 기록: 들었나 / 미끄럼 / 기울기 / 박스 회전 / reflex

---
# 끝
박스 치우기 → T3 정지 → T1 Ctrl+C. 집계·옮기기는 문서 4-7.
