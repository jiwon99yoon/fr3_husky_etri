# 실물 세션: 큐브 pick-place 38D 모델(ft42 model_7998) — 그리퍼 grasp 폭 probe, shadow, 명령 모드

updated : 261208

**이 문서만 보고 한다.** 명령은 모두 그대로 복사해 붙여 넣으면 된다. `<...>` 같은 빈칸은 없다.
- 터미널 이름(T1~T4)은 블록 위에 적혀 있다.
- 블록 하나를 통째로 붙여 넣는다.
- 시작(`start_policy`)과 정지(`stop_policy`)는 **따로** 붙여 넣는다.
- 비전 노드(`/cube_tf`)를 띄우는 명령만 이 저장소에 없다. 11-09 세션과 같은 방법으로 띄운다.

## 왜 하나

12-08 sim 후보 **ft42 model_7998**(38D in-flight 관측)을 실물에 처음 올린다. 같은 세션에서 그리퍼 probe를 먼저 해서 아래 세 가지를 본다.

1. **grasp를 큐브에 막혔을 때 결과가 늦는 1 s는 노드 설정 탓인가.** 11-09에는 손가락이 큐브에 막혀 멈춘 뒤 결과까지 1.0–1.2 s, 빈손이면 0.10–0.26 s였다. 노드가 grasp 목표 폭을 0.0으로 보내서 생긴 대기라면, 목표 폭을 큐브 폭(0.047)으로 주면 줄어든다(1절 G0–G4).
2. **오늘 그리퍼의 시작 지연(명령 → 손가락 움직임)이 0.3 s 밑으로 내려가는가.**
   - 7998은 시작 0.05–0.2 s에 grasp를 보내고, 시작 지연이 지나 손이 큐브에 닿을 때 닫히도록 타이밍을 맞춘다. 11-09 실물 model_4000도 0.06 s에 보냈다.
   - 그래서 시작 지연이 학습(0.42–0.9 s)보다 짧으면 손이 닿기 전에 닫힌다. sim(128 env) 성공 수는 시작 지연별로 0.3 s 123, 0.2 s 112, 0.1 s 17, 0 s 2다.
   - 1절 probe 표의 `onset ms`로 본다. 0.3 s 밑이 나오면 예비 모델 FastOnset(4-B)도 시험한다. FastOnset은 0 s에서도 99, 0.1 s 119다.
3. **7998이 실물에서 되는가, 놓기 전에 팔이 떠는가(3절).**
   - sim 영상에서는 큐브를 목표에 내려놓은 뒤 손이 실제로 열릴 때까지 1.0–1.4 s 동안 쥔 채 기다리고, 그동안 팔이 조금씩 떤다.
   - 기다리는 이유: 처음 보낸 grasp의 결과(위 1번의 1 s)가 와야 열기를 보낼 수 있고, 열기에도 시작 지연이 있다.
   - 실물에서도 떠는지는 bag으로 남긴다. 5070의 sim 떨림 측정과 같은 방법으로 비교한다.

sim 결과(실물 배치 범위, 실측 그리퍼·비전 지연, 128 env, 결정적)

| 모델 | 실측 | 느린 시작 0.9–1.5 s | 짧은 grasp 결과 0.1–0.3 s | 빠른 시작 0.2–0.42 s | 빠른 시작 0–0.2 s | 쥘 때 큐브 기울기 | 손가락-책상 접촉 |
|---|---|---|---|---|---|---|---|
| ft42 model_7998 (**1순위**) | 125 | 126 | 125 | 122 | 47 | 3° | 14 env, 최대 37 N |
| FastOnset model_9997 (예비) | 128 | 120 | 128 | 125 | 119 | 10–16° | 62 env, 최대 97 N |
| 이전 37D 모델 (11-13 model_5999, 실물 미시험, 비교용) | 112 | 59 | 108 | 68 | — | 5° | 93 env, 최대 106 N |

## 한눈에 보기

| 순서 | 무엇 | T1 | 시간 |
|---|---|---|---|
| 0 | pull, 빌드, 시험, 모델 확인 | — | 10분 |
| 1 | 그리퍼 probe G0–G4 (+ 선택 G5): 책상 위 grasp 자세에서 오른손만 열고 닫기 | 컨트롤러 + 그리퍼 | 35분 |
| 2 | 7998 shadow (명령 안 나감): R1, R4 | pick-place launch, shadow | 10분 |
| 3 | 7998 명령 모드: R1–R5 × 2회, 시도마다 bag | pick-place launch, 명령 | 50분 |
| 4-A | (G1 결과가 짧을 때) 7998 + grasp 목표 폭 0.047: R1–R5 × 1회 | 그대로 | 20분 |
| 4-B | (grasp 시작 지연 최소가 0.3 s 밑일 때) FastOnset: R1–R5 × 1회 | FastOnset launch | 25분 |
| 5 | 5070으로 옮기기 | — | 10분 |

**1절이 끝나면 4절 갈림길을 정한다.**

| 1절 결과 | 할 것 |
|---|---|
| ② G1 grasp `settle ms` ≤ 400 이고 ① G0 약 1000 | 3절 뒤 4-A |
| ②–④가 ①과 비슷(약 1000) | 4-A 하지 않음(설정으로 못 줄임) |
| ①–④ grasp `onset ms` 최소 < 300 | 3절 뒤 4-B. 3절에서 손이 큐브에 닿기 전에 닫히면 3절을 멈추고 바로 4-B |
| ①–④ grasp `onset ms` 최소 ≥ 300 | 4-B 하지 않음 |

## 시험 쌍 (큐브 → 목표, 모두 학습 범위 안, 목표와 10 cm 이상)

| 쌍 | 큐브 중심 x, y (base) | 목표 `goal_xy_m` | 거리 |
|---|---|---|---|
| R1 | 0.50, −0.05 | [0.50, −0.34] | 29 cm |
| R2 | 0.47, 0.00 | [0.50, −0.30] | 30 cm |
| R3 | 0.50, −0.10 | [0.47, −0.42] | 32 cm |
| R4 | 0.53, 0.04 | [0.53, −0.25] | 29 cm |
| R5 | 0.46, −0.06 | [0.46, −0.45] | 39 cm |

- 학습 범위: 큐브 x 0.44–0.56, y −0.14–0.06 (노드가 ±1 cm까지 받음), 목표 x 0.44–0.56, y −0.47–−0.21. 노드가 38D 모델을 읽으면 이 범위로 검사한다(`trained_region: auto`).
- 큐브는 세워서(50 × 50 mm 면이 바닥) yaw 0°(면이 base x축과 평행)로 놓는다. 학습은 yaw ±45°까지 했다.
- 책상: 캐비닛 75 cm 책상, 앞 모서리 base x 0.40, 윗면 base z 0.345.

---

# 빠른 실행

| 터미널 | 하는 일 |
|---|---|
| T1 | 1절: 컨트롤러 + 그리퍼 서버. 2절부터: pick-place launch(컨트롤러 + 정책 노드) |
| T2 | 짧은 명령: 자세 이동, 그리퍼 열기, 목표, 시작·정지, 확인 |
| T3 | 1절: probe(시험마다 새로). 3절부터: bag(시도마다 새로) |
| T4 | 비전 노드(`/cube_tf`), 2절부터 |

**모든 터미널 공통 (터미널을 열 때마다 한 번)**

```bash
source ~/jh_ws/ros2_ws/install/setup.bash
source ~/jw_ws/install/setup.bash
cd ~/jw_ws/src/fr3_husky
```

**명령 모드 시도 하나의 흐름:** T2 ready·열기 → 큐브 세우기 → T3 bag → T2 목표·시작 → (14 s 안에 끝남) T1에 `Session result appended to ...` → T3 Ctrl+C → 기록 표.

정책을 중간에 멈출 때 (T2):
```bash
ros2 service call /ppo_pickplace_cube_policy_node/stop_policy std_srvs/srv/Trigger {}
```

## 0. 준비 (로봇 실험 전, 한 번)

**bag을 기록하는 동안에는 빌드하지 않는다.**

```bash
cd ~/jw_ws/src/fr3_husky
git status --short | grep -v '^??'
git pull
```
- 첫 명령은 아무것도 출력하지 않아야 한다(로컬 변경 없음).
- `M` 줄이 나왔거나 pull이 `Your local changes ... would be overwritten`으로 멈추면, 아래를 쓴다.
  ```bash
  git stash && git pull && git stash pop
  ```
- pull 출력에 `pickplace_cube_core.py`, `dual_fr3_pick_place_cube_inflight_tight15_ft42_model7998.npz`, `dual_fr3_cube_inflight_session_experi_step.md`가 보여야 한다.

```bash
cd ~/jw_ws && colcon build --symlink-install --packages-select fr3_husky_nn_policy && source install/setup.bash
cd ~/jw_ws/src/fr3_husky
python3 -m pytest -q fr3_husky_nn_policy/test/test_pickplace_cube_core.py
ls fr3_husky_nn_policy/models/ | grep inflight
ros2 pkg executables fr3_husky_nn_policy | grep gripper_latency_probe
df -h ~
```
→ `Finished <<< fr3_husky_nn_policy`

→ `10 passed`

→ 모델 네 줄: `dual_fr3_pick_place_cube_inflight_fastonset_model9997.npz`, `...fastonset_model9997.yaml`, `...tight15_ft42_model7998.npz`, `...tight15_ft42_model7998.yaml`

→ `fr3_husky_nn_policy gripper_latency_probe`

- [ ] 남은 공간 10 GB 이상 (bag 시도 하나 약 20 s, 수십 MB)
- [ ] 오른손 손끝이 **UMI 팁**이다(11-09와 같음)
- [ ] 책상이 pick-place 배치 그대로다: 캐비닛 75 cm 책상, 수납장 치움, 앞 모서리 base x 0.40, 윗면 base z 0.345
- [ ] 11-09 큐브(50 × 50 × 100 mm, 90 g)와 비전 마커
- [ ] 비상정지

## 1. 그리퍼 probe (35분)

팔은 처음에 책상 위 grasp 자세로 옮긴 뒤 움직이지 않는다. 오른손 그리퍼만 열고 닫는다.

### 1-1. 컨트롤러 + 그리퍼 서버

T1:
```bash
ros2 launch fr3_husky_controller fr3_action_controller.launch.py robot_side:=dual load_gripper:=true command_interface:=effort
```
- launch 로그에 `[left_franka_gripper]: Connected to gripper`와 `[right_franka_gripper]: Connected to gripper`가 나와야 한다.

T2 (그리퍼 action이 떴는지):
```bash
ros2 action list | grep right_franka_gripper
```
→ 네 줄: `/right_franka_gripper/grasp`, `/right_franka_gripper/gripper_action`, `/right_franka_gripper/homing`, `/right_franka_gripper/move`

### 1-2. R0 → 책상 위 grasp 자세 (W1 → W2 → W3, 한 블록씩)

| 자세 | 오른손 TCP (base x, y, z) | 뜻 |
|---|---|---|
| R0 | 0.307, −0.215, 0.413 | 책상 앞(앞 모서리 x 0.40 바깥). 학습 ready 자세와 같다 |
| W1 | 0.307, −0.215, 0.500 | R0에서 위로 9 cm |
| W2 | 0.470, −0.215, 0.495 | 책상 위로 앞으로, 책상 윗면에서 15 cm |
| W3 | 0.470, −0.215, 0.395 | 아래로 10 cm. 책상 윗면에서 5 cm = 선 큐브 중심 높이 |

- 손 방향(손이 아래, 손가락은 base y로 닫힘)은 R0 그대로다. j2·j4·j6만 바뀐다. 왼팔은 R0 그대로다.
- `move_to_joint`는 MoveIt으로 경로를 계획한다(속도 0.1배). MoveIt은 책상을 모르므로 자세마다 블록을 따로 보내고, 손이 책상 쪽으로 내려가면 비상정지한다.

T2 (R0):
```bash
ros2 run fr3_husky_task_manager move_to_joint \
  --left-target-positions -0.5236 -0.7854 0.0 -2.3562 0.0 1.5708 0.7854 \
  --right-target-positions 0.5236 -0.7854 0.0 -2.3562 0.0 1.5708 0.7854
```

T2 (W1: 위로):
```bash
ros2 run fr3_husky_task_manager move_to_joint \
  --left-target-positions -0.5236 -0.7854 0.0 -2.3562 0.0 1.5708 0.7854 \
  --right-target-positions 0.5236 -0.7021 0.0 -2.0737 0.0 1.3716 0.7854
```

T2 (W2: 책상 위로):
```bash
ros2 run fr3_husky_task_manager move_to_joint \
  --left-target-positions -0.5236 -0.7854 0.0 -2.3562 0.0 1.5708 0.7854 \
  --right-target-positions 0.5236 -0.2309 0.0 -1.7031 0.0 1.4722 0.7854
```

T2 (W3: 쥐는 높이로):
```bash
ros2 run fr3_husky_task_manager move_to_joint \
  --left-target-positions -0.5236 -0.7854 0.0 -2.3562 0.0 1.5708 0.7854 \
  --right-target-positions 0.5236 -0.2868 0.0 -2.0183 0.0 1.7316 0.7854
```
- W3에서 손가락 끝이 책상에 닿지 않고 떠 있어야 한다. 닿았거나 1 cm보다 가까우면 W2 블록으로 올려 책상 높이를 확인한다.

### 1-3. 오른손 열기, 큐브 넣기, 쥔 폭 확인 (한 번)

T2:
```bash
ros2 action send_goal /right_franka_gripper/move franka_msgs/action/Move "{width: 0.08, speed: 0.1}"
```
→ `Goal finished with status: SUCCEEDED`

T2:
```bash
ros2 topic echo /right_franka_gripper/joint_states --once
```
→ `position`의 두 값이 약 0.0375–0.0378 (다 연 폭 75–75.5 mm)

큐브를 책상 위에 세워, 열린 손가락 사이로 **x 방향(로봇 쪽 또는 먼 쪽)에서 밀어 넣는다.** 큐브 면을 손가락 패드와 평행하게, 두 패드 사이 가운데에 둔다(큐브 중심 base 0.47, −0.215). 넣은 뒤 손을 뗀다.

T2:
```bash
ros2 action send_goal /right_franka_gripper/grasp franka_msgs/action/Grasp "{width: 0.0, speed: 0.1, force: 30.0, epsilon: {inner: 0.08, outer: 0.08}}"
```
→ `Goal finished with status: SUCCEEDED`

T2:
```bash
ros2 topic echo /right_franka_gripper/joint_states --once
```
→ `position` 두 값이 **0.0233–0.0239** (쥔 폭 46.6–47.8 mm, 11-09는 0.0235). 이 범위 밖이면 ②–④·⑥은 하지 않고 ①·⑤만 한다.

T2 (다시 열기):
```bash
ros2 action send_goal /right_franka_gripper/move franka_msgs/action/Move "{width: 0.08, speed: 0.1}"
```

### 1-4. probe (시험마다 1분)

- 각 시험은 열기 → (grasp → 1 s → 열기 → 1 s) × 회수다. 열려도(75 mm) 큐브(50 mm)는 서 있으니 시험 동안 손대지 않는다.
- 질문 `right gripper will open/close 10 x 1 times. Fingers clear (nothing between them unless intended)? [y/N]`에 큐브가 가운데 서 있고 손이 떨어져 있으면 `y`.
- 끝나면 표가 나온다. **grasp 줄과 open 줄**의 `onset ms`, grasp 줄의 `result ms`, `settle ms`(폭이 마지막으로 바뀐 때 → 결과), `end width mm`를 기록 표에 적는다.
- 시험 사이에 큐브가 쓰러졌거나 한쪽 패드에 붙어 있으면 다시 가운데에 세운다.

T3 (① G0: 지금 노드 설정, 목표 0.000 ε 0.080):
```bash
DAY=$(date +%Y%m%d)
ros2 run fr3_husky_nn_policy gripper_latency_probe --side right --cycles 10 --speeds 0.1 --force 30 \
  --grasp-width 0.0 --epsilon 0.08 --open-width 0.08 \
  --out ~/jw_ws/src/fr3_husky/data/gripper_latency/${DAY}_G0_w000_e080
```
→ grasp 줄 10개 모두 `success True`, 약 1900–2300 ms, `width 75.x -> 47.x mm`. 표의 grasp `settle ms` 약 1000–1200 (11-09와 같으면)

T3 (② G1: 목표 = 큐브 폭, 0.047 ε 0.010):
```bash
DAY=$(date +%Y%m%d)
ros2 run fr3_husky_nn_policy gripper_latency_probe --side right --cycles 10 --speeds 0.1 --force 30 \
  --grasp-width 0.047 --epsilon 0.01 --open-width 0.08 \
  --out ~/jw_ws/src/fr3_husky/data/gripper_latency/${DAY}_G1_w047_e010
```
→ grasp 줄 10개 모두 `success True`, `width 75.x -> 47.x mm`. 가설이 맞으면 grasp `settle ms`가 약 100–300으로 줄고 `result ms`가 약 1000 ms 짧아진다.

T3 (③ G2: 차이 7 mm, 목표 0.040 ε 0.010):
```bash
DAY=$(date +%Y%m%d)
ros2 run fr3_husky_nn_policy gripper_latency_probe --side right --cycles 10 --speeds 0.1 --force 30 \
  --grasp-width 0.040 --epsilon 0.01 --open-width 0.08 \
  --out ~/jw_ws/src/fr3_husky/data/gripper_latency/${DAY}_G2_w040_e010
```

T3 (④ G3: 차이 27 mm, 목표 0.020 ε 0.030):
```bash
DAY=$(date +%Y%m%d)
ros2 run fr3_husky_nn_policy gripper_latency_probe --side right --cycles 10 --speeds 0.1 --force 30 \
  --grasp-width 0.020 --epsilon 0.03 --open-width 0.08 \
  --out ~/jw_ws/src/fr3_husky/data/gripper_latency/${DAY}_G3_w020_e030
```

⑤ G4 빈손: **큐브를 손가락 사이에서 x 방향으로 빼내 책상 밖에 둔다.**

T3:
```bash
DAY=$(date +%Y%m%d)
ros2 run fr3_husky_nn_policy gripper_latency_probe --side right --cycles 5 --speeds 0.1 --force 30 \
  --grasp-width 0.0 --epsilon 0.08 --open-width 0.08 \
  --out ~/jw_ws/src/fr3_husky/data/gripper_latency/${DAY}_G4_empty_w000_e080
```
→ grasp 줄 5개 `success True`, `width 75.x -> 0.x mm`, grasp `settle ms` 약 100–300 (11-08과 같으면)

⑥ G5 (선택, ②–④에서 settle이 줄었을 때만): 큐브를 1-3처럼 다시 손가락 사이에 세운다.

T3:
```bash
DAY=$(date +%Y%m%d)
ros2 run fr3_husky_nn_policy gripper_latency_probe --side right --cycles 10 --speeds 0.1 --force 60 \
  --grasp-width 0.047 --epsilon 0.01 --open-width 0.08 \
  --out ~/jw_ws/src/fr3_husky/data/gripper_latency/${DAY}_G5_w047_e010_f60
```

probe 중간에 멈출 때: T3에서 **Ctrl+C**. 손가락이 닫힌 채 멈췄으면 T2에서:
```bash
ros2 service call /right_franka_gripper/stop std_srvs/srv/Trigger {}
ros2 action send_goal /right_franka_gripper/move franka_msgs/action/Move "{width: 0.08, speed: 0.1}"
```

### 1-5. 끝: 열고, 큐브 빼고, R0으로

T2 (열기):
```bash
ros2 action send_goal /right_franka_gripper/move franka_msgs/action/Move "{width: 0.08, speed: 0.1}"
```
큐브가 손가락 사이에 있으면 x 방향으로 빼낸다.

T2 (W2):
```bash
ros2 run fr3_husky_task_manager move_to_joint \
  --left-target-positions -0.5236 -0.7854 0.0 -2.3562 0.0 1.5708 0.7854 \
  --right-target-positions 0.5236 -0.2309 0.0 -1.7031 0.0 1.4722 0.7854
```

T2 (W1):
```bash
ros2 run fr3_husky_task_manager move_to_joint \
  --left-target-positions -0.5236 -0.7854 0.0 -2.3562 0.0 1.5708 0.7854 \
  --right-target-positions 0.5236 -0.7021 0.0 -2.0737 0.0 1.3716 0.7854
```

T2 (R0):
```bash
ros2 run fr3_husky_task_manager move_to_joint \
  --left-target-positions -0.5236 -0.7854 0.0 -2.3562 0.0 1.5708 0.7854 \
  --right-target-positions 0.5236 -0.7854 0.0 -2.3562 0.0 1.5708 0.7854
```
그 다음 **T1 Ctrl+C**.

### 1-6. 기록 표 (probe)

| 시험 | 성공 / 회수 | grasp onset ms (중앙 [최소–최대]) | open onset ms (중앙 [최소–최대]) | grasp result ms | grasp settle ms | end width mm |
|---|---|---|---|---|---|---|
| ① G0 목표 0.000 ε 0.080 | / 10 | | | | | |
| ② G1 목표 0.047 ε 0.010 | / 10 | | | | | |
| ③ G2 목표 0.040 ε 0.010 | / 10 | | | | | |
| ④ G3 목표 0.020 ε 0.030 | / 10 | | | | | |
| ⑤ G4 빈손 | / 5 | | | | | |
| ⑥ G5 60 N (선택) | / 10 | | | | | |

이 표로 **4절 갈림길**(한눈에 보기 아래 표)을 정한다.

## 2. 7998 shadow (10분, 팔·그리퍼 명령 안 나감)

T1:
```bash
ros2 launch fr3_husky_nn_policy dual_fr3_pick_place_cube_policy.launch.py shadow_mode:=true launch_move_group:=true \
  goal_xy_m:="[0.50, -0.34]" \
  model_path:=$PWD/fr3_husky_nn_policy/models/dual_fr3_pick_place_cube_inflight_tight15_ft42_model7998.npz
```
기대 출력:
- `Loaded .../dual_fr3_pick_place_cube_inflight_tight15_ft42_model7998.npz (38->8 tanh, in-flight obs, real region, source 21cbff07b2e7...)`
- `mode=SHADOW`
- RViz의 `~/range_markers`(학습 영역)가 실물 배치 범위(큐브 x 0.44–0.56, y −0.14–0.06)로 보인다.

T4: 비전 노드(`/cube_tf`)를 11-09처럼 띄운다. 그 다음 T2에서 확인한다.

T2:
```bash
ros2 topic hz /cube_tf
```
→ 꾸준히 나오면 Ctrl+C

T2:
```bash
ros2 run fr3_husky_task_manager move_to_joint
ros2 action send_goal /right_franka_gripper/move franka_msgs/action/Move "{width: 0.08, speed: 0.1}"
```
- `move_to_joint` 기본값이 학습 ready 자세다(오른팔 0.5236 −0.7854 0 −2.3562 0 1.5708 0.7854).

큐브를 **R1 (x 0.50, y −0.05)**에 세운다.

T2:
```bash
ros2 topic echo /cube_tf --once
```
→ 세운 큐브면 base z ≈ 0.395. 0.445 근처면 큐브 중심이 아니라 마커 윗면 pose를 내는 것이다(비전을 고치거나 T1을 `object_position_offset_m:="[0.0, 0.0, -0.05]"`를 붙여 다시 띄운다).

T2 (R1 shadow 시작):
```bash
ros2 param set /ppo_pickplace_cube_policy_node goal_xy_m "[0.50, -0.34]"
ros2 service call /ppo_pickplace_cube_policy_node/start_policy std_srvs/srv/Trigger {}
```
→ `Set parameter successful`, 이어서 `success=True, message='shadow session started ... (inference and logging only, no commands)'`

→ T1에 `FK vs TF right link7: x.xx mm`(3 mm 넘으면 거부), 14 s 뒤 `Session result appended to ...`

T2 (확인):
```bash
cd ~/jw_ws/src/fr3_husky/data/dual_fr3_pick_place_cube && D=$(ls -t | head -n 1) && echo $D
head -n 3 $D/gripper_events.csv
python3 -c "import csv; r=next(csv.DictReader(open('$D/trace.csv'))); print({k: round(float(r[k]), 4) for k in r if k.startswith('obs_') and 28 <= int(k[4:]) <= 37})"
cd ~/jw_ws/src/fr3_husky
```
→ `gripper_events.csv` 첫 이벤트가 시작 0.05–0.2 s 근처의 `would_send` `grasp`(sim과 같은 미리 닫기)

→ 첫 행 `obs_28`–`obs_34`는 0 근처, `obs_35` = 1.0, `obs_36` = 0.0, `obs_37` = 0.0

- shadow에서는 팔이 움직이지 않는다. 그래서 2번째 tick부터 `obs_28`–`obs_34`(보낸 목표 − q)가 0.1·행동 크기로 남는다. sim과 다른 것이 정상이고, shadow에서는 처음 1–3 tick의 행동 방향(큐브 쪽인지)만 본다.
- shadow는 그리퍼 goal을 보내지 않고 바로 끝난 것으로 친다. 그래서 `obs_36`, `obs_37`은 계속 0이다.

큐브를 **R4 (x 0.53, y 0.04)**에 세운다. 학습 범위의 y 끝(0.06) 근처라 노드가 받는지 본다.

T2 (R4 shadow 시작):
```bash
ros2 param set /ppo_pickplace_cube_policy_node goal_xy_m "[0.53, -0.25]"
ros2 service call /ppo_pickplace_cube_policy_node/start_policy std_srvs/srv/Trigger {}
```
→ `shadow session started`. `cube (...) outside the trained ...`로 거부되면 큐브를 y 0.03 쪽으로 1 cm 옮겨 다시 보낸다.

## 3. 7998 명령 모드 (50분, R1–R5 × 2회, 시도마다 bag)

**비상정지를 손에 둔다.** 관절이 sim처럼 최대 약 2 rad/s로 움직인다.

T1: **Ctrl+C**로 shadow를 끄고 다시 띄운다.
```bash
ros2 launch fr3_husky_nn_policy dual_fr3_pick_place_cube_policy.launch.py shadow_mode:=false launch_move_group:=true \
  goal_xy_m:="[0.50, -0.34]" \
  model_path:=$PWD/fr3_husky_nn_policy/models/dual_fr3_pick_place_cube_inflight_tight15_ft42_model7998.npz
```
→ `Loaded ...model7998.npz (38->8 tanh, in-flight obs, real region, ...)`, `mode=COMMAND`

T3 (처음 한 번, bag 토픽이 다 있는지):
```bash
ros2 topic list --include-hidden-topics | grep -E '^/(dual_fr3/joint_states|right_franka_robot_state_broadcaster/robot_state|right_franka_gripper/(joint_states|grasp/_action/status|move/_action/status)|policy_joint_command|cube_tf|rosout)$'
```
→ 7줄. 빠진 것이 있으면 그 노드(제어기, 그리퍼, 비전)를 확인한다.

### 시도마다

**① T2: ready, 그리퍼 열기**
```bash
ros2 run fr3_husky_task_manager move_to_joint
ros2 action send_goal /right_franka_gripper/move franka_msgs/action/Move "{width: 0.08, speed: 0.1}"
```

**② 큐브를 쌍의 시작 위치에 세운다** (R1 x 0.50 y −0.05, R2 0.47 0.00, R3 0.50 −0.10, R4 0.53 0.04, R5 0.46 −0.06).

**③ T3: bag 켜기 (start 전에)**
```bash
mkdir -p ~/jw_ws/bags/pickplace_cube && ros2 bag record --include-hidden-topics -o ~/jw_ws/bags/pickplace_cube/cube_pp_$(date +%m%d_%H%M%S) \
  /dual_fr3/joint_states /right_franka_robot_state_broadcaster/robot_state \
  /right_franka_gripper/joint_states /right_franka_gripper/grasp/_action/status /right_franka_gripper/move/_action/status \
  /policy_joint_command /cube_tf /rosout
```

**④ T2: 목표와 시작 (쌍 블록 하나)**

R1:
```bash
ros2 param set /ppo_pickplace_cube_policy_node goal_xy_m "[0.50, -0.34]"
ros2 service call /ppo_pickplace_cube_policy_node/start_policy std_srvs/srv/Trigger {}
```

R2:
```bash
ros2 param set /ppo_pickplace_cube_policy_node goal_xy_m "[0.50, -0.30]"
ros2 service call /ppo_pickplace_cube_policy_node/start_policy std_srvs/srv/Trigger {}
```

R3:
```bash
ros2 param set /ppo_pickplace_cube_policy_node goal_xy_m "[0.47, -0.42]"
ros2 service call /ppo_pickplace_cube_policy_node/start_policy std_srvs/srv/Trigger {}
```

R4:
```bash
ros2 param set /ppo_pickplace_cube_policy_node goal_xy_m "[0.53, -0.25]"
ros2 service call /ppo_pickplace_cube_policy_node/start_policy std_srvs/srv/Trigger {}
```

R5:
```bash
ros2 param set /ppo_pickplace_cube_policy_node goal_xy_m "[0.46, -0.45]"
ros2 service call /ppo_pickplace_cube_policy_node/start_policy std_srvs/srv/Trigger {}
```

**⑤ 끝나면** T1에 `Success at x.xx s`(성공 때), `Final cube vs goal: ...`, `Session result appended to ...`가 나온다. 그때 **T3 Ctrl+C**로 bag을 끈다. 기록 표에 적는다.

### 볼 것 (sim에서 정상인 동작)

- **시작하자마자 grasp를 보낸다.** sim에서 시작 0.05–0.2 s에 보내고, 시작 지연 뒤 손이 큐브에 닿을 때 닫힌다. 정상이다.
  - 손가락이 큐브에 닿기 전에 닫혀 큐브를 밀거나 놓치면 시작 지연이 학습보다 짧은 것이다. 메모에 "먼저 닫힘"이라 적고, 두 번 나오면 3절을 멈추고 4-B로 간다.
- **운반 중 열기 요청:** grasp 결과를 받기 전에 열기를 요청해 두고 결과 직후 연다(노드 큐). 그래서 큐브를 목표에 내려놓은 뒤 손이 약 1–1.4 s 멈췄다가 연다. 정상이다.
- **그 멈춤 동안 팔이 떠는지** 본다(sim에서는 조금 떤다). 기록 표의 "놓기 전 떨림"에 없음 / 조금 / 큼으로 적는다. 크면(큐브가 쓰러질 정도) 비상정지한다.
- **낮게 쥐기:** 책상 가까이 내려가 쥔다. 손가락과 책상 사이를 본다(sim 최대 37 N).
- **끝:** 성공이 0.5 s 이어지면 노드가 팔을 그 자세로 세운다(`stop_on_success_s`). 성공한 순간 공중에서 그리퍼를 다시 닫는 경우가 있다. 다음 시도 전에 ①로 연다.
- 그 밖에는 14 s, `stop_policy`, joint state 끊김, 그리퍼 goal 거부에서 멈춘다.

### 기록 표 (명령 모드)

| 회 | 모델 | 쌍 | 성공 | 끝난 이유 | 최종 xy 오차 cm | 큐브 기울기 | 놓기 전 떨림 | 먼저 닫힘 | 메모 |
|---|---|---|---|---|---|---|---|---|---|
| 1 | 7998 | R1 | | | | | | | |
| 2 | 7998 | R2 | | | | | | | |
| 3 | 7998 | R3 | | | | | | | |
| 4 | 7998 | R4 | | | | | | | |
| 5 | 7998 | R5 | | | | | | | |
| 6 | 7998 | R1 | | | | | | | |
| 7 | 7998 | R2 | | | | | | | |
| 8 | 7998 | R3 | | | | | | | |
| 9 | 7998 | R4 | | | | | | | |
| 10 | 7998 | R5 | | | | | | | |

`Final cube vs goal`과 `results.csv`의 `error_xy_norm`, `tilt_deg`를 적는다.

## 4. 갈림길 (1절 결과로 정한 것만)

### 4-A. 7998 + grasp 목표 폭 0.047 (G1 settle이 ≤ 400 ms일 때, R1–R5 × 1회)

T1은 3절 그대로 둔다. 노드는 그리퍼 goal을 보낼 때마다 파라미터를 다시 읽는다.

T2:
```bash
ros2 param set /ppo_pickplace_cube_policy_node grasp_width_m 0.047
ros2 param set /ppo_pickplace_cube_policy_node grasp_epsilon_m 0.01
```
→ `Set parameter successful` 두 번

3절 "시도마다" ①–⑤를 R1–R5로 한 번씩 한다(bag 포함). 기록 표 모델 칸에 `7998 w047`.
- 기대: 큐브를 내려놓은 뒤 손이 멈추는 시간이 1–1.4 s에서 약 0.3–0.5 s로 준다. sim은 grasp 결과 0.1 s에서도 125/128이다(학습 DR 0.1–1.25 s).
- 볼 것: 들어 올릴 때 큐브가 손가락 사이에서 미끄러지지 않는지. 미끄러지면 그 시도를 메모하고 4-A를 멈춘다.

끝나면 원래대로 (T2):
```bash
ros2 param set /ppo_pickplace_cube_policy_node grasp_width_m 0.0
ros2 param set /ppo_pickplace_cube_policy_node grasp_epsilon_m 0.08
```

### 4-B. FastOnset (grasp 시작 지연 최소가 300 ms 밑이거나 3절에서 "먼저 닫힘"이 나왔을 때, R1–R5 × 1회)

T1: **Ctrl+C**로 끄고 FastOnset으로 다시 띄운다.
```bash
ros2 launch fr3_husky_nn_policy dual_fr3_pick_place_cube_policy.launch.py shadow_mode:=false launch_move_group:=true \
  goal_xy_m:="[0.50, -0.34]" \
  model_path:=$PWD/fr3_husky_nn_policy/models/dual_fr3_pick_place_cube_inflight_fastonset_model9997.npz
```
→ `Loaded .../dual_fr3_pick_place_cube_inflight_fastonset_model9997.npz (38->8 tanh, in-flight obs, real region, source e6f5856cee56...)`, `mode=COMMAND`

3절 "시도마다" ①–⑤를 R1–R5로 한 번씩 한다(bag 포함). 기록 표 모델 칸에 `FastOnset`.
- FastOnset은 쥘 때 큐브를 7998보다 많이 기울이고(sim 10–16°) 손가락이 책상에 더 자주 닿는다(sim 최대 97 N). 손가락-책상 사이를 더 지켜본다.

## 5. 5070으로 옮기기 (세션 끝)

**자정을 넘기면 `DAY`가 바뀐다.** 그때는 첫 줄의 `DAY=$(date +%Y%m%d)`를 세션 날짜 숫자로 바꾸지 말고, 두 날짜에 대해 한 번씩 돌린다(`DAY=$(date -d yesterday +%Y%m%d)`로 한 번 더).

ssh 연결을 하나 열어 둔다(비밀번호 한 번, 30분 유지).
```bash
ssh -p 50020 -o ControlMaster=auto -o ControlPath=$HOME/.ssh/cm-%r@%h:%p -o ControlPersist=30m dyros@147.46.148.135 echo ok
```
→ `ok`

```bash
DAY=$(date +%Y%m%d); RD=$(date +%Y-%m-%d); D=dyros@147.46.148.135
S="ssh -p 50020 -o ControlPath=$HOME/.ssh/cm-%r@%h:%p"
E=/home/dyros/etri_ws/src/fr3_husky_etri/data
cd ~/jw_ws/src/fr3_husky
$S $D "mkdir -p $E/gripper_latency $E/dual_fr3_pick_place_cube $E/ros_logs/pickplace_cube_${DAY} /home/dyros/bags/pickplace_cube_${DAY}"
rsync -av -e "$S" data/gripper_latency/${DAY}_* $D:$E/gripper_latency/
rsync -av -e "$S" data/dual_fr3_pick_place_cube/${DAY}_* $D:$E/dual_fr3_pick_place_cube/
rsync -av -e "$S" experi_result/dual_fr3_pick_place_cube/results.csv $D:$E/dual_fr3_pick_place_cube/results_${DAY}.csv
rsync -av -e "$S" ~/.ros/log/${RD}-* $D:$E/ros_logs/pickplace_cube_${DAY}/
rsync -av -e "$S" ~/jw_ws/bags/pickplace_cube/ $D:/home/dyros/bags/pickplace_cube_${DAY}/
```
→ rsync 다섯 개가 모두 `sent ... received ...`로 끝난다.

확인 (두 줄의 해시가 같으면 bag이 다 간 것이다):
```bash
(cd ~/jw_ws/bags/pickplace_cube && find . -type f -printf "%P %s\n" | sort | md5sum)
$S $D "cd /home/dyros/bags/pickplace_cube_${DAY} && find . -type f -printf '%P %s\n' | sort | md5sum"
```

같으면 로봇 PC의 bag을 지운다(세션 로그 `data/`는 저장소에 둔다):
```bash
rm -rf ~/jw_ws/bags/pickplace_cube
```

기록 표 두 개(1-6, 3절)는 사진이나 텍스트로 5070에 보낸다.

---

# 상세

## 문제 생길 때

| 증상 | 조치 |
|---|---|
| T3 probe: `/right_franka_gripper/move action server not available` 또는 `no /right_franka_gripper/joint_states ...` | T1 launch에 `load_gripper:=true`가 있는지, T1 로그에 `[right_franka_gripper]: Connected to gripper`가 있는지 본다. 없으면 T1을 껐다 다시 띄운다 |
| probe grasp 줄 `success False`, `width ... -> 0.x mm` | 큐브가 손가락 사이에 없었거나 쓰러졌다. 다시 세우고 그 시험을 처음부터(같은 명령, 새 폴더) |
| probe grasp 줄 `success False`, `width ... -> 47.x mm` (②–④, ⑥) | 쥔 폭이 성공 범위 밖이다. 1-3의 쥔 폭을 다시 본다 |
| probe `(no result within 6 s)` / T1에 `[right_franka_gripper]` `[ERROR]` | T2: `ros2 service call /right_franka_gripper/stop std_srvs/srv/Trigger {}` → `ros2 action send_goal /right_franka_gripper/move franka_msgs/action/Move "{width: 0.08, speed: 0.1}"`. 그래도 안 되면 `ros2 action send_goal /right_franka_gripper/homing franka_msgs/action/Homing {}` |
| W3에서 손가락 끝이 책상에 닿음 | W2 블록으로 올린다. 책상 윗면이 base z 0.345인지 본다 |
| T1 pick-place launch가 `goal ... outside` 류로 뜨지 않음 | `goal_xy_m:="[0.50, -0.34]"`가 launch 줄에 있는지 본다(기본 [0.50, −0.20]은 38D 학습 범위 밖) |
| start 거부 `cube (...) outside the trained x (0.44, 0.56), y (-0.14, 0.06)` | 큐브 위치(±1 cm까지 받음) |
| start 거부 `goal is ... m from the cube (trained >= 0.1 m)` | 시험 쌍의 큐브·목표인지 본다 |
| start 거부 `cube centre z ... is not a standing cube` | 책상 높이, 또는 비전이 마커 pose를 냄(0.445 근처) |
| start 거부 `cube tilt ... deg (> 20)` | 큐브를 세운다 |
| start 거부 `right arm is not at the training ready pose` | T2 `ros2 run fr3_husky_task_manager move_to_joint` |
| start 거부 `open the right gripper first` | T2 `ros2 action send_goal /right_franka_gripper/move franka_msgs/action/Move "{width: 0.08, speed: 0.1}"` |
| start 거부 `waiting for the cube pose` / `cube pose is stale` | 비전 노드, 마커 가림 |
| start 거부 `FK link7 is ... mm from TF link7` | URDF·TF 확인 |
| start 거부 `franka gripper grasp/move action servers are not ready` | 그리퍼 노드가 떴는지(T1 로그) |

## 38D 관측 (노드가 actor 입력 크기를 보고 고른다)

| 번호 | 37D (model_4000) | 38D (7998, FastOnset) |
|---|---|---|
| 0–27 | 같음: 관절 위치 − ready, 손가락 폭, 관절 속도, 큐브 위치·quat, 큐브 − TCP, 목표 | 같음 |
| 28–34 | 이전 행동 팔 7 | 지난 tick에 보낸 팔 목표 − 지금 q (시작 때 0) |
| 35 | 이전 행동 그리퍼 | 마지막으로 보낸 그리퍼 goal (grasp −1, open +1, 첫 전송 전 +1) |
| 36 | 그리퍼 진행 중 | 같음 |
| 37 | 없음 | 진행 중 goal을 보낸 뒤 지난 s (없으면 0, 3 s에서 자름) |

sim 대조(12-08): 노드 코드로 만든 38D 관측과 sim 관측의 차이는 모든 칸에서 최대 2.4e-7이다. npz와 torch 정책의 행동 차이는 7998 1.9e-5, FastOnset 6.1e-5다.

## 5070에서 볼 것 (데이터가 오면)

- probe: G0–G4의 grasp settle, grasp·open 시작 지연 분포 → sim 그리퍼 모델(시작 지연 0.42–0.9 s, 막힌 grasp 결과 0.8–1.25 s)과 비교.
- 명령 모드 trace·bag: 큐브를 내려놓은 뒤 열릴 때까지의 시간, 그동안 TCP 흔들림(2차 차분 RMS, 방향 바뀜 횟수), 비전 pose 나이 → 같은 지표의 sim 값과 비교.
- 시작 직후 grasp 전송 시각, 손가락이 큐브에 닿은 시각 → 미리 닫기 타이밍이 실물에서도 맞는지.

## 변경 기록

- 261208: 처음 씀. 그리퍼 grasp 폭 probe(261207 절차)와 큐브 38D 모델(ft42 model_7998) shadow·명령 모드, 예비 FastOnset(model_9997)을 한 세션으로 묶음.
