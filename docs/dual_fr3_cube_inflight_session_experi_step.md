# 실물 세션 2: 큐브 pick-place 38D 모델(ft42 model_7998) — 팔로 자리 표시·비전 확인, 명령 모드

updated : 261208 (2차: 12-08 probe·shadow 결과 반영)

**이 문서만 보고 한다.** 명령은 모두 그대로 복사해 붙여 넣으면 된다. `<...>` 같은 빈칸은 없다.
- 터미널 이름(T1~T5)은 블록 위에 적혀 있다.
- 블록 하나를 통째로 붙여 넣는다.
- 시작(`start_policy`)과 정지(`stop_policy`)는 **따로** 붙여 넣는다.
- 비전 노드(`/cube_tf`)를 띄우는 명령만 이 저장소에 없다. 12-08 세션과 같은 방법으로 띄운다.

## 12-08(1차)에 알게 된 것

**그리퍼 probe** (오른손 UMI 팁, 큐브 50 mm, 30 N, 0.1 m/s, 중앙값 [최소–최대]):

| | 손가락 움직임 처음 보임 | grasp 결과 | 손가락 멈춤 → 결과 | 쥔 폭 |
|---|---|---|---|---|
| 11-09 | 0.68 s | 2.05 s | 1.0–1.2 s | 47.0 mm |
| 12-08 G0–G3 (목표 폭 0.000–0.047) | 0.78–0.97 s [0.64–1.09] | 2.66–2.76 s | **1.43–1.51 s** [0.79–2.27] | **41.7 mm** |
| 12-08 open | 0.92–1.00 s | 1.51–1.57 s | — | 76.4 mm |

- 손가락이 큐브에 막힌 뒤 결과까지의 대기(1.4–1.5 s)는 grasp 목표 폭·ε와 관계없다. 노드 설정으로 줄일 수 없으니 **4-A(목표 폭 0.047)는 없앴다.**
- 시작 지연 최소가 0.3 s 이상이다. 7998이 약한 0.2 s 밑은 나오지 않았으니 **FastOnset은 3절에서 "먼저 닫힘"이 두 번 나올 때만** 한다.
- 쥔 폭이 11-09보다 5 mm 좁다(UMI 팁이 더 휜다). 그래서 정책이 보는 손가락 관측은 손가락 하나당 3.3 mm 작아진다.

**오늘 그리퍼로 sim을 다시 돌렸다** (5070, 128 env, 결정적, 실물 배치 범위, 실측 비전 지연·끊김):

| 모델 | 학습 조건 | 오늘 시간(시작 지연 0.3–1.1 s, 막힌 grasp 결과 1.3–2.3 s) | 손가락 관측 −3.3 mm | 둘 다 | 둘 다, 손가락 −6 mm |
|---|---|---|---|---|---|
| ft42 model_7998 (**1순위**) | 125 | 127 | 123 | 126 | 127 |
| ft43 model_7998 (참고) | 127 | — | — | 125 | — |
| FastOnset model_9997 (예비) | 128 | — | — | 126 | — |

→ 오늘 그리퍼에서도 7998을 그대로 쓴다. 재학습하지 않는다. 오늘 시간에서 sim은 큐브를 내려놓은 뒤 손이 열릴 때까지 **중앙 1.8 s** 쥔 채 기다린다(학습 조건 1.2 s).

**shadow R1** (팔은 움직이지 않음):
- 관측 배치·비전 나이(stamp 71 ms)는 정상이다. 정지 큐브의 흔들림은 x 표준편차 4.5 mm로 학습 잡음(1 cm) 안이다.
- 그리퍼 이벤트가 없던 것은 정상이다. 정책은 큐브가 손끝에서 약 0.2 m 안으로 들어와야 닫기를 요청한다(실물 관측으로 확인). shadow에서는 팔이 다가가지 않아 큐브가 37 cm 떨어져 있었다.
- **큐브가 R1 (0.50, −0.05)이 아니라 (0.569, 0.046)으로 보였다.** 놓은 자리가 틀렸는지 비전 보정이 틀렸는지 알 수 없다.
  - +y는 로봇의 **왼팔 쪽**이다. 책상 건너편에서 로봇을 마주 보면 +y가 내 오른쪽이다.
  - 그래서 이번에는 **팔 손끝으로 자리를 잡고**(1절), 그 자리에서 비전 pose를 잰다.
- R4는 비전이 튀어서(같은 큐브가 6–10 cm씩 다른 곳, 기울기 21–55°) 시작하지 못했다.

**카메라 TF** (5070에서 URDF와 대조):
- 12-08에 준 static TF `mobile_base → base_link`(항등)는 맞다. husky URDF의 `base_link`(카메라 보정 `TF_base2cam.yaml`의 기준)와 jw_ws URDF의 `mobile_base`는 같은 자리다. 두 URDF 모두 팔 받침 `base`가 그 점에서 (0.345, 0, 0.26)에 있다. 12-08에 큐브 z가 0.396으로 맞게 나온 것도 이와 맞는다.
- 로봇 PC의 커밋 안 된 `TF_base2cam.yaml`(translation x 약 +0.32 m)을 **그대로 쓴다.**
  - 카메라 위치만 0.32 m 다르면 보이는 모든 점이 x로 0.32 m 옮겨진다.
  - 저장소 값이었다면 12-08 R1 큐브가 x 약 0.25로 보였을 것이다. 책상 앞 모서리(x 0.40)보다 로봇 쪽, 즉 책상 밖이다. 그래서 저장소 값은 오늘 카메라 자리와 맞지 않는다.
  - 남은 어긋남(x +6.9 cm, y +9.6 cm)은 1절에서 팔로 놓은 큐브로 잰다.

## 이번 세션에서 볼 것

1. **비전이 큐브 위치를 1.5 cm 안으로 맞게 내는가(1절).** 팔로 큐브를 R1–R5 자리에 가운데 맞춰 놓고, 비전 pose와 비교한다. 자리마다 테이프로 표시한다.
2. **7998이 실물에서 되는가(3절).** sim에서는 시작 0.05–0.2 s에 grasp를 보내고(미리 닫기), 시작 지연 동안 손이 내려가 큐브에 닿을 때 닫힌다.
3. **놓기 전에 쥔 채 기다리는 약 2 s 동안 팔이 떠는가(3절).** sim에서는 큐브가 책상에 닿은 채 쥐고 기다리는 동안 팔 행동이 step마다 25–28 % 뒤집힌다. TCP 흔들림은 약 0.8 mm다. 실물에서 같은지 bag으로 남긴다.

## 한눈에 보기

| 순서 | 무엇 | T1 | 시간 |
|---|---|---|---|
| 0 | pull, 빌드, 시험, TF 변경 기록 | — | 10분 |
| 1 | 팔로 R1–R5 자리 잡기 → 큐브 가운데 맞추기 → 비전 비교 → 테이프 표시, 마지막에 판정(`--report`) | pick-place launch (shadow) | 30분 |
| 2 | 7998 shadow R1: 노드가 보는 큐브 위치 확인 | 그대로 | 5분 |
| 3 | 7998 명령 모드: R1–R5 × 2회, 시도마다 bag | pick-place launch (명령) | 50분 |
| 4 | (3절에서 "먼저 닫힘" 두 번일 때만) FastOnset: R1–R5 × 1회 | FastOnset launch | 25분 |
| 5 | 5070으로 옮기기 | — | 10분 |

**1절 판정(`--report` 마지막 줄)으로 다음을 정한다.**

| `--report` 마지막 줄 | 할 것 |
|---|---|
| `RESULT ALL OK` | 2절 |
| `RESULT CONSTANT OFFSET` (모든 자리에서 같은 방향·크기로 어긋남) | 2절. 노드가 보정값을 쓴다 |
| `RESULT POSITION-DEPENDENT OFFSET` (자리마다 다르게 어긋남) | 카메라 보정(회전)이 틀렸다. **정책을 돌리지 않는다.** 1-5로 팔을 치우고 5절로 데이터만 옮긴다. 카메라를 다시 보정한 뒤 1절부터 다시 한다 |
| 위 줄 앞에 `VISION UNSTABLE at R4` 같은 줄 | 그 자리는 비전이 흔들린다. 마커·조명을 고쳐 그 자리만 다시 재거나, 3절에서 그 쌍을 뺀다 |

## 시험 쌍 (큐브 → 목표, 모두 학습 범위 안, 목표와 10 cm 이상)

| 쌍 | 큐브 중심 x, y (base) | 목표 `goal_xy_m` | 거리 |
|---|---|---|---|
| R1 | 0.50, −0.05 | [0.50, −0.34] | 29 cm |
| R2 | 0.47, 0.00 | [0.50, −0.30] | 30 cm |
| R3 | 0.50, −0.10 | [0.47, −0.42] | 32 cm |
| R4 | 0.53, 0.04 | [0.53, −0.25] | 29 cm |
| R5 | 0.46, −0.06 | [0.46, −0.45] | 39 cm |

- base 원점은 두 팔 받침 사이 가운데다. +x는 책상 쪽(앞), **+y는 왼팔 쪽**이다. 오른팔 받침은 y −0.215에 있다.
- 학습 범위: 큐브 x 0.44–0.56, y −0.14–0.06 (노드가 ±1 cm까지 받음), 목표 x 0.44–0.56, y −0.47–−0.21.
- 큐브는 세워서(50 × 50 mm 면이 바닥) 놓는다. 면이 base x축과 평행(yaw 0°)이다. 1절에서 팔로 맞추면 저절로 그렇게 된다.
- 책상: 캐비닛 75 cm 책상, 앞 모서리 base x 0.40, 윗면 base z 0.345.

---

# 빠른 실행

| 터미널 | 하는 일 |
|---|---|
| T1 | pick-place launch (컨트롤러 + 그리퍼 + MoveIt + 정책 노드). 1–2절은 shadow, 3절부터 명령 |
| T2 | 짧은 명령: 자세 이동, 그리퍼, 비전 확인, 목표, 시작·정지 |
| T3 | 3절: bag(시도마다 새로) |
| T4 | 비전 노드(`/cube_tf`) |
| T5 | (12-08처럼 필요할 때만) `mobile_base → base_link` static TF |

**모든 터미널 공통 (터미널을 열 때마다 한 번)**

```bash
source ~/jh_ws/ros2_ws/install/setup.bash
source ~/jw_ws/install/setup.bash
cd ~/jw_ws/src/fr3_husky
```

**명령 모드 시도 하나의 흐름:** T2 ready·열기 → 큐브를 테이프 자리에 → T3 bag → T2 목표·시작 → (14 s 안에 끝남) T1에 `Session result appended to ...` → T3 Ctrl+C → 기록 표.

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
- 첫 명령은 아무것도 출력하지 않거나, 12-08의 `M fr3_husky_description/config/TF_base2cam.yaml` 한 줄만 출력해야 한다.
- `M` 줄이 나왔거나 pull이 `Your local changes ... would be overwritten`으로 멈추면, 아래를 쓴다.
  ```bash
  git stash && git pull && git stash pop
  ```
- pull 출력에 `cube_pose_check.py`, `dual_fr3_cube_inflight_session_experi_step.md`가 보여야 한다.
- 오늘 그리퍼 겹침 probe를 먼저 해서 이미 pull했으면 `Already up to date.`가 나온다. 정상이다. 아래 블록은 그대로 다 한다(빌드는 다시 해도 된다, 카메라 보정 파일 기록은 꼭 한다).

```bash
cd ~/jw_ws && colcon build --symlink-install --packages-select fr3_husky_nn_policy && source install/setup.bash
cd ~/jw_ws/src/fr3_husky
python3 -m pytest -q fr3_husky_nn_policy/test/test_pickplace_cube_core.py fr3_husky_nn_policy/test/test_cube_pose_check.py
ls fr3_husky_nn_policy/models/ | grep inflight
ros2 pkg executables fr3_husky_nn_policy | grep cube_pose_check
df -h ~
```
→ `Finished <<< fr3_husky_nn_policy`

→ `15 passed`

→ 모델 네 줄: `dual_fr3_pick_place_cube_inflight_fastonset_model9997.npz`, `...fastonset_model9997.yaml`, `...tight15_ft42_model7998.npz`, `...tight15_ft42_model7998.yaml`

→ `fr3_husky_nn_policy cube_pose_check`

카메라 보정 파일 기록 (오늘 쓰는 값을 5070으로 보낸다):
```bash
cd ~/jw_ws/src/fr3_husky
mkdir -p data/cube_pose_check
rm -f data/cube_pose_check/object_position_offset_m.txt
cp fr3_husky_description/config/TF_base2cam.yaml data/cube_pose_check/TF_base2cam_used_$(date +%Y%m%d).yaml
git diff fr3_husky_description/config/TF_base2cam.yaml > data/cube_pose_check/TF_base2cam_local_$(date +%Y%m%d).diff
git diff --quiet fr3_husky_description/config/TF_base2cam.yaml && echo "TF: repo version" || echo "TF: LOCAL CHANGE"
```
→ `TF: LOCAL CHANGE` (12-08과 같은 로컬 값)
- `TF: repo version`이 나오면 12-08의 로컬 수정이 없어진 것이다. 그대로 1절을 하면 큐브가 로봇 쪽으로 약 30 cm 당겨져 보이고, `--report`가 큰 보정값을 낸다. 그 경우 1절 R1 비전 블록까지만 하고 5070에 알린다.

- [ ] 남은 공간 10 GB 이상 (bag 시도 하나 약 20 s, 수십 MB)
- [ ] 오른손 손끝이 **UMI 팁**이다. 12-08에 쥔 폭이 11-09보다 5 mm 좁았다. 팁이 휘었거나 헐거우면 사진을 찍어 둔다
- [ ] 책상이 pick-place 배치 그대로다: 캐비닛 75 cm 책상, 수납장 치움, 앞 모서리 base x 0.40, 윗면 base z 0.345
- [ ] 큐브(50 × 50 × 100 mm, 90 g)와 비전 마커
- [ ] 테이프(마스킹 테이프)와 펜: 1절에서 R1–R5 자리를 책상에 표시한다
- [ ] 비상정지

## 1. 팔로 자리 표시 + 비전 확인 (30분)

자리마다 팔이 손끝을 그 자리 위에 내린다. 열린 손가락 사이에 큐브를 세우고, 그리퍼로 한 번 쥐었다 놓아 가운데에 맞춘다(손가락이 닫히며 큐브를 손가락 사이 가운데로 민다). 팔을 치운 뒤 비전 pose를 그 자리와 비교한다.

### 1-1. launch, 비전

T1:
```bash
ros2 launch fr3_husky_nn_policy dual_fr3_pick_place_cube_policy.launch.py shadow_mode:=true launch_move_group:=true \
  goal_xy_m:="[0.50, -0.34]" \
  model_path:=$PWD/fr3_husky_nn_policy/models/dual_fr3_pick_place_cube_inflight_tight15_ft42_model7998.npz
```
- `Loaded .../dual_fr3_pick_place_cube_inflight_tight15_ft42_model7998.npz (38->8 tanh, in-flight obs, real region, source 21cbff07b2e7...)`
- `mode=SHADOW`
- launch 로그에 `[right_franka_gripper]: Connected to gripper`

T4: 비전 노드(`/cube_tf`)를 12-08처럼 띄운다.

T5 (12-08처럼 `mobile_base → base_link` static TF가 필요할 때만):
```bash
ros2 run tf2_ros static_transform_publisher --frame-id mobile_base --child-frame-id base_link
```

T2:
```bash
ros2 topic hz /cube_tf
```
→ 꾸준히 나오면 Ctrl+C

### 1-2. R0 → W1, 그리퍼 열기

| 자세 | 오른손 TCP (base x, y, z) | 뜻 |
|---|---|---|
| R0 | 0.307, −0.215, 0.413 | 학습 ready 자세. 책상 앞(앞 모서리 x 0.40 바깥) |
| W1 | 0.307, −0.215, 0.500 | R0에서 위로 9 cm. 비전 잴 때 팔을 여기 둔다 |
| Rn 위 | 큐브 자리 x, y, 0.495 | 큐브 자리 위, 손끝이 책상 윗면에서 15 cm |
| Rn 아래 | 큐브 자리 x, y, 0.395 | 손끝 = 선 큐브 중심 높이(책상에서 5 cm) |

- 손 방향(손이 아래, 손가락은 base y로 닫힘)은 R0과 같다. 왼팔은 R0 그대로다.
- `move_to_joint`는 MoveIt으로 경로를 계획한다(속도 0.1배). MoveIt은 책상을 모른다. 자세마다 블록을 따로 보내고, 손이 책상 쪽으로 내려가면 비상정지한다. 위 자세 사이 이동에서 손끝은 0.495 아래로 내려가지 않는다(관절 직선 보간으로 계산).

T2 (R0, ready):
```bash
ros2 run fr3_husky_task_manager move_to_joint
```

T2 (W1):
```bash
ros2 run fr3_husky_task_manager move_to_joint \
  --left-target-positions -0.5236 -0.7854 0.0 -2.3562 0.0 1.5708 0.7854 \
  --right-target-positions 0.5236 -0.7021 0.0 -2.0737 0.0 1.3716 0.7854
```

T2 (열기):
```bash
ros2 action send_goal /right_franka_gripper/move franka_msgs/action/Move "{width: 0.08, speed: 0.1}"
```
→ `Goal finished with status: SUCCEEDED`

### 1-3. 자리 하나의 순서 (R1부터 R5까지 같다)

1. 큐브를 책상에서 치운다(손에 든다).
2. T2 **Rn 위** 블록.
3. T2 **Rn 아래** 블록. 손끝이 책상에 닿지 않고 떠 있어야 한다.
4. 큐브를 세워 열린 손가락 사이로 **x 방향(로봇 쪽 또는 먼 쪽)에서 밀어 넣는다.** 큐브 면을 손가락 패드와 평행하게 두고, x로는 패드 가운데에 맞춘다. 넣은 뒤 손을 뗀다.
5. T2 **쥐었다 놓기** 블록. 손가락이 닫히며 큐브를 y로 가운데에 맞추고, 다시 연다.
6. T2 **Rn 위 → W1** 블록. 큐브는 그 자리에 서 있어야 한다. 쓰러졌으면 4로 돌아간다.
7. T2 **Rn 비전** 블록(10 s, 큐브를 건드리지 않는다).
8. 큐브 밑면 모서리 두 곳(대각선)에 ㄱ자로 테이프를 붙이고 `Rn`이라 쓴다. 3절에서는 이 테이프에 맞춰 큐브를 놓는다.

T2 (쥐었다 놓기, 모든 자리 공통):
```bash
ros2 action send_goal /right_franka_gripper/grasp franka_msgs/action/Grasp "{width: 0.0, speed: 0.1, force: 30.0, epsilon: {inner: 0.08, outer: 0.08}}"
ros2 action send_goal /right_franka_gripper/move franka_msgs/action/Move "{width: 0.08, speed: 0.1}"
```
→ `Goal finished with status: SUCCEEDED` 두 번

**비전 블록의 기대 출력** (모든 자리 공통):
```
== R1: 2xx poses
  TF base <- (비전 프레임): xyz [...], quat xyzw [...]
  x    mean +0.5xxx ...
OK   noise: xy std x.x mm (<= 5), xy range xx mm (<= 30), max jump x.x cm
OK   tilt: mean x.x, max x.x deg (<= 10 ...)
OK   dropouts: 0 gaps > 0.2 s, longest xx ms, rate xx.x Hz
OK   vs expected: dx +x.x, dy +x.x, dz +x.x cm (|dxy| x.x <= 1.5, |dz| <= 1.5)
OK   yaw vs expected: +x.x deg (<= 5, folded to +-45)
saved .../data/cube_pose_check/2026xxxx/R1_xxxxxx.csv (+ a line in summary.csv)
```
- `FAIL`이 있어도 다음 자리로 넘어간다. 판정은 1-4에서 한 번에 한다.
- `FAIL NO POSES`면 비전 노드·마커를 본다. `poses skipped: no TF base <- ...`면 T5 블록을 띄우고 그 자리의 비전 블록만 다시 한다.
- TF 줄(`TF base <- 프레임: xyz ...`)의 프레임 이름과 xyz를 적어 둔다.
  - 프레임이 `base_link`면 xyz가 약 [-0.345, 0.0, -0.26]이어야 한다(팔 받침에서 본 Husky 본체 기준점).
  - `pose already in base`면 비전 노드가 base pose를 직접 낸 것이다.

**R1** (0.50, −0.05)

T2 (R1 위):
```bash
ros2 run fr3_husky_task_manager move_to_joint \
  --left-target-positions -0.5236 -0.7854 0.0 -2.3562 0.0 1.5708 0.7854 \
  --right-target-positions 0.8423 -0.0495 0.0 -1.5035 0.0 1.4540 1.1041
```

T2 (R1 아래):
```bash
ros2 run fr3_husky_task_manager move_to_joint \
  --left-target-positions -0.5236 -0.7854 0.0 -2.3562 0.0 1.5708 0.7854 \
  --right-target-positions 0.8423 -0.1127 0.0 -1.8362 0.0 1.7235 1.1041
```

큐브 넣기 → T2 쥐었다 놓기 블록.

T2 (R1 위 → W1):
```bash
ros2 run fr3_husky_task_manager move_to_joint \
  --left-target-positions -0.5236 -0.7854 0.0 -2.3562 0.0 1.5708 0.7854 \
  --right-target-positions 0.8423 -0.0495 0.0 -1.5035 0.0 1.4540 1.1041
ros2 run fr3_husky_task_manager move_to_joint \
  --left-target-positions -0.5236 -0.7854 0.0 -2.3562 0.0 1.5708 0.7854 \
  --right-target-positions 0.5236 -0.7021 0.0 -2.0737 0.0 1.3716 0.7854
```

T2 (R1 비전):
```bash
ros2 run fr3_husky_nn_policy cube_pose_check --seconds 10 --expect 0.50 -0.05 0.395 --expect-yaw 0 --label R1
```

테이프 `R1`.

**R2** (0.47, 0.00)

T2 (R2 위):
```bash
ros2 run fr3_husky_task_manager move_to_joint \
  --left-target-positions -0.5236 -0.7854 0.0 -2.3562 0.0 1.5708 0.7854 \
  --right-target-positions 0.9526 -0.0818 0.0 -1.5411 0.0 1.4593 1.2144
```

T2 (R2 아래):
```bash
ros2 run fr3_husky_task_manager move_to_joint \
  --left-target-positions -0.5236 -0.7854 0.0 -2.3562 0.0 1.5708 0.7854 \
  --right-target-positions 0.9526 -0.1428 0.0 -1.8695 0.0 1.7267 1.2144
```

큐브 넣기 → T2 쥐었다 놓기 블록.

T2 (R2 위 → W1):
```bash
ros2 run fr3_husky_task_manager move_to_joint \
  --left-target-positions -0.5236 -0.7854 0.0 -2.3562 0.0 1.5708 0.7854 \
  --right-target-positions 0.9526 -0.0818 0.0 -1.5411 0.0 1.4593 1.2144
ros2 run fr3_husky_task_manager move_to_joint \
  --left-target-positions -0.5236 -0.7854 0.0 -2.3562 0.0 1.5708 0.7854 \
  --right-target-positions 0.5236 -0.7021 0.0 -2.0737 0.0 1.3716 0.7854
```

T2 (R2 비전):
```bash
ros2 run fr3_husky_nn_policy cube_pose_check --seconds 10 --expect 0.47 0.00 0.395 --expect-yaw 0 --label R2
```

테이프 `R2`.

**R3** (0.50, −0.10)

T2 (R3 위):
```bash
ros2 run fr3_husky_task_manager move_to_joint \
  --left-target-positions -0.5236 -0.7854 0.0 -2.3562 0.0 1.5708 0.7854 \
  --right-target-positions 0.7497 -0.0943 0.0 -1.5554 0.0 1.4611 1.0115
```

T2 (R3 아래):
```bash
ros2 run fr3_husky_task_manager move_to_joint \
  --left-target-positions -0.5236 -0.7854 0.0 -2.3562 0.0 1.5708 0.7854 \
  --right-target-positions 0.7497 -0.1545 0.0 -1.8823 0.0 1.7277 1.0115
```

큐브 넣기 → T2 쥐었다 놓기 블록.

T2 (R3 위 → W1):
```bash
ros2 run fr3_husky_task_manager move_to_joint \
  --left-target-positions -0.5236 -0.7854 0.0 -2.3562 0.0 1.5708 0.7854 \
  --right-target-positions 0.7497 -0.0943 0.0 -1.5554 0.0 1.4611 1.0115
ros2 run fr3_husky_task_manager move_to_joint \
  --left-target-positions -0.5236 -0.7854 0.0 -2.3562 0.0 1.5708 0.7854 \
  --right-target-positions 0.5236 -0.7021 0.0 -2.0737 0.0 1.3716 0.7854
```

T2 (R3 비전):
```bash
ros2 run fr3_husky_nn_policy cube_pose_check --seconds 10 --expect 0.50 -0.10 0.395 --expect-yaw 0 --label R3
```

테이프 `R3`.

**R4** (0.53, 0.04) — 12-08에 비전이 튄 자리

T2 (R4 위):
```bash
ros2 run fr3_husky_task_manager move_to_joint \
  --left-target-positions -0.5236 -0.7854 0.0 -2.3562 0.0 1.5708 0.7854 \
  --right-target-positions 0.9720 0.1781 0.0 -1.2125 0.0 1.3905 1.2338
```

T2 (R4 아래):
```bash
ros2 run fr3_husky_task_manager move_to_joint \
  --left-target-positions -0.5236 -0.7854 0.0 -2.3562 0.0 1.5708 0.7854 \
  --right-target-positions 0.9720 0.0859 0.0 -1.5980 0.0 1.6839 1.2338
```

큐브 넣기 → T2 쥐었다 놓기 블록.

T2 (R4 위 → W1):
```bash
ros2 run fr3_husky_task_manager move_to_joint \
  --left-target-positions -0.5236 -0.7854 0.0 -2.3562 0.0 1.5708 0.7854 \
  --right-target-positions 0.9720 0.1781 0.0 -1.2125 0.0 1.3905 1.2338
ros2 run fr3_husky_task_manager move_to_joint \
  --left-target-positions -0.5236 -0.7854 0.0 -2.3562 0.0 1.5708 0.7854 \
  --right-target-positions 0.5236 -0.7021 0.0 -2.0737 0.0 1.3716 0.7854
```

T2 (R4 비전):
```bash
ros2 run fr3_husky_nn_policy cube_pose_check --seconds 10 --expect 0.53 0.04 0.395 --expect-yaw 0 --label R4
```

테이프 `R4`.

**R5** (0.46, −0.06)

T2 (R5 위):
```bash
ros2 run fr3_husky_task_manager move_to_joint \
  --left-target-positions -0.5236 -0.7854 0.0 -2.3562 0.0 1.5708 0.7854 \
  --right-target-positions 0.8486 -0.1829 0.0 -1.6531 0.0 1.4702 1.1104
```

T2 (R5 아래):
```bash
ros2 run fr3_husky_task_manager move_to_joint \
  --left-target-positions -0.5236 -0.7854 0.0 -2.3562 0.0 1.5708 0.7854 \
  --right-target-positions 0.8486 -0.2396 0.0 -1.9715 0.0 1.7319 1.1104
```

큐브 넣기 → T2 쥐었다 놓기 블록.

T2 (R5 위 → W1):
```bash
ros2 run fr3_husky_task_manager move_to_joint \
  --left-target-positions -0.5236 -0.7854 0.0 -2.3562 0.0 1.5708 0.7854 \
  --right-target-positions 0.8486 -0.1829 0.0 -1.6531 0.0 1.4702 1.1104
ros2 run fr3_husky_task_manager move_to_joint \
  --left-target-positions -0.5236 -0.7854 0.0 -2.3562 0.0 1.5708 0.7854 \
  --right-target-positions 0.5236 -0.7021 0.0 -2.0737 0.0 1.3716 0.7854
```

T2 (R5 비전):
```bash
ros2 run fr3_husky_nn_policy cube_pose_check --seconds 10 --expect 0.46 -0.06 0.395 --expect-yaw 0 --label R5
```

테이프 `R5`.

### 1-4. 판정

T2:
```bash
ros2 run fr3_husky_nn_policy cube_pose_check --report
```
기대 출력:
```
label   dx    dy    dz cm | noise tilt gaps yaw | offset applied
R1      +x.x  +x.x  +x.x | ok ok ok ok | 0.0000 0.0000 0.0000
...
mean offset dx ..., dy ..., dz ... cm; largest |dxy| x.x cm; spread around the mean x.x cm
RESULT ...
wrote [..., ..., ...] to .../data/cube_pose_check/object_position_offset_m.txt
```
- 마지막 `RESULT` 줄로 한눈에 보기 아래의 판정 표를 따른다.
- `RESULT ALL OK`, `RESULT CONSTANT OFFSET`이면 노드가 쓸 보정값이 `object_position_offset_m.txt`에 적힌다(ALL OK면 `[0.000, 0.000, 0.000]`). 2·3절은 이 파일을 읽는다.
- `RESULT POSITION-DEPENDENT OFFSET`이면 이 파일을 지운다. 그러면 3절 launch가 실패해 정책이 돌지 않는다.
- 같은 자리를 다시 재면(같은 `--label`) 마지막 것만 쓴다. 다시 잰 뒤 이 블록을 다시 붙여 넣는다.

### 1-5. 팔을 ready로

T2:
```bash
ros2 run fr3_husky_task_manager move_to_joint
```

## 2. 7998 shadow R1 (5분, 팔·그리퍼 명령 안 나감)

노드가 보정값을 쓰는지, 노드가 보는 큐브 위치가 R1인지 본다.

T2 (보정값을 노드에 넣기):
```bash
OFS=$(cat ~/jw_ws/src/fr3_husky/data/cube_pose_check/object_position_offset_m.txt) && echo "offset $OFS" && \
  ros2 param set /ppo_pickplace_cube_policy_node object_position_offset_m "$OFS"
```
→ `offset [...]`(1-4 `wrote` 줄과 같은 값), `Set parameter successful`

T2 (ready, 열기):
```bash
ros2 run fr3_husky_task_manager move_to_joint
ros2 action send_goal /right_franka_gripper/move franka_msgs/action/Move "{width: 0.08, speed: 0.1}"
```

큐브를 **R1 테이프**에 세운다.

T2 (R1 shadow 시작):
```bash
ros2 param set /ppo_pickplace_cube_policy_node goal_xy_m "[0.50, -0.34]"
ros2 service call /ppo_pickplace_cube_policy_node/start_policy std_srvs/srv/Trigger {}
```
→ `Set parameter successful`, 이어서 `success=True, message='shadow session started ... (inference and logging only, no commands)'`

→ T1에 `FK vs TF right link7: x.xx mm`(3 mm 넘으면 거부), 14 s 뒤 `Session result appended to ...`

T2 (확인):
```bash
cd ~/jw_ws/src/fr3_husky/data/dual_fr3_pick_place_cube && D=$(ls -td 2*/ | head -n 1) && echo $D
python3 -c "import csv; r=next(csv.DictReader(open('$D/trace.csv'))); print('cube', [round(float(r[f'obs_{i}']), 3) for i in (15, 16, 17)], 'obs35-37', [round(float(r[f'obs_{i}']), 3) for i in (35, 36, 37)])"
cd ~/jw_ws/src/fr3_husky
```
→ `cube [0.50, -0.05, 0.395]`에서 각 1.5 cm 안, `obs35-37 [1.0, 0.0, 0.0]`

- shadow에서는 팔이 다가가지 않으므로 그리퍼 이벤트(`gripper_events.csv`)가 비어 있는 것이 정상이다. 정책은 큐브가 손끝에서 약 0.2 m 안에 들어와야 닫기를 요청한다.

## 3. 7998 명령 모드 (50분, R1–R5 × 2회, 시도마다 bag)

**비상정지를 손에 둔다.** 관절이 sim처럼 최대 약 2 rad/s로 움직인다.

T1: **Ctrl+C**로 shadow를 끄고 명령 모드로 다시 띄운다(보정값 파일을 읽는다).
```bash
ros2 launch fr3_husky_nn_policy dual_fr3_pick_place_cube_policy.launch.py shadow_mode:=false launch_move_group:=true \
  goal_xy_m:="[0.50, -0.34]" \
  object_position_offset_m:="$(cat ~/jw_ws/src/fr3_husky/data/cube_pose_check/object_position_offset_m.txt)" \
  model_path:=$PWD/fr3_husky_nn_policy/models/dual_fr3_pick_place_cube_inflight_tight15_ft42_model7998.npz
```
→ `Loaded ...model7998.npz (38->8 tanh, in-flight obs, real region, ...)`, `mode=COMMAND`

- `cat: ... No such file or directory`로 launch가 실패하면 1-4 판정이 `POSITION-DEPENDENT`였거나 1-4를 하지 않은 것이다. 명령 모드를 하지 않는다.

T2 (보정값 확인):
```bash
ros2 param get /ppo_pickplace_cube_policy_node object_position_offset_m
```
→ 1-4 `wrote` 줄과 같은 값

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

**② 큐브를 쌍의 테이프 자리에 세운다** (R1–R5, 1절에서 붙인 테이프).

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

### 볼 것 (sim에서 정상인 동작, 오늘 그리퍼 시간 기준)

- **시작하자마자 grasp를 보낸다.** sim에서 시작 0.05–0.2 s에 보내고, 시작 지연(오늘 0.5–1.0 s) 동안 손이 내려가 큐브에 닿을 때 닫힌다. 정상이다.
  - 손가락이 큐브에 닿기 전에 닫혀 큐브를 밀거나 놓치면 메모에 "먼저 닫힘"이라 적는다. 두 번 나오면 3절을 멈추고 4절로 간다.
- **쥔 채 들어 옮긴다.** grasp 결과(보낸 뒤 약 2.7 s)를 받기 전에 들기 시작하는 것이 정상이다.
- **내려놓은 뒤 쥔 채 약 2 s 기다렸다가 연다.** 열기 요청은 미리 해 두지만, grasp 결과가 와야 열기를 보낼 수 있고 열기에도 시작 지연이 있다. sim(오늘 그리퍼)에서 내려놓은 뒤 열릴 때까지 중앙 1.8 s다.
- **그 기다림 동안 팔이 떠는지** 본다(sim에서는 조금 떤다). 기록 표의 "놓기 전 떨림"에 없음 / 조금 / 큼으로 적는다. 크면(큐브가 쓰러질 정도) 비상정지한다.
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

## 4. FastOnset (3절에서 "먼저 닫힘"이 두 번 나왔을 때만, R1–R5 × 1회)

T1: **Ctrl+C**로 끄고 FastOnset으로 다시 띄운다.
```bash
ros2 launch fr3_husky_nn_policy dual_fr3_pick_place_cube_policy.launch.py shadow_mode:=false launch_move_group:=true \
  goal_xy_m:="[0.50, -0.34]" \
  object_position_offset_m:="$(cat ~/jw_ws/src/fr3_husky/data/cube_pose_check/object_position_offset_m.txt)" \
  model_path:=$PWD/fr3_husky_nn_policy/models/dual_fr3_pick_place_cube_inflight_fastonset_model9997.npz
```
→ `Loaded .../dual_fr3_pick_place_cube_inflight_fastonset_model9997.npz (38->8 tanh, in-flight obs, real region, source e6f5856cee56...)`, `mode=COMMAND`

3절 "시도마다" ①–⑤를 R1–R5로 한 번씩 한다(bag 포함). 기록 표 모델 칸에 `FastOnset`.
- FastOnset은 grasp를 7998보다 늦게(sim 0.25–0.3 s) 보내서 시작 지연이 짧아도 손이 먼저 닫히지 않는다. 대신 쥘 때 큐브를 더 기울이고(sim 10–16°) 손가락이 책상에 더 자주 닿는다(sim 최대 97 N). 손가락-책상 사이를 더 지켜본다.

## 5. 5070으로 옮기기 (세션 끝)

**자정을 넘기면 `DAY`가 바뀐다.** 그때는 블록을 두 번 돌린다. 한 번은 그대로, 한 번은 첫 줄을 `DAY=$(date -d yesterday +%Y%m%d); RD=$(date -d yesterday +%Y-%m-%d); D=dyros@147.46.148.135`로 바꿔서.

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
$S $D "mkdir -p $E/cube_pose_check $E/dual_fr3_pick_place_cube $E/ros_logs/pickplace_cube_${DAY} /home/dyros/bags/pickplace_cube_${DAY}"
rsync -av -e "$S" data/cube_pose_check/ $D:$E/cube_pose_check/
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

3절 기록 표와 0절 `TF:` 줄을 사진이나 텍스트로 5070에 보낸다.

---

# 상세

## 문제 생길 때

| 증상 | 조치 |
|---|---|
| `cube_pose_check`가 `FAIL NO POSES` | 비전 노드가 떴는지(T4), 마커가 카메라에 보이는지. 팔이 W1이 아니면 W1 블록 |
| `cube_pose_check`가 `poses skipped: no TF base <- ...` | T5 static TF 블록을 띄우고 다시 |
| 비전 블록 `FAIL noise` / `FAIL tilt` / `FAIL dropouts` | 그 자리에서 비전이 흔들린다(12-08 R4). 조명·마커 각도를 바꿔 그 자리만 다시 잰다. 안 되면 3절에서 그 쌍을 뺀다 |
| 비전 블록 `FAIL yaw` | 큐브가 손가락에 맞춰 돌지 않았거나(1-3의 4–5 다시) 마커가 큐브 면과 어긋나 붙어 있다. yaw만 틀리면 정책은 돈다(학습 ±45°) |
| Rn 아래에서 손끝이 책상에 닿음 | Rn 위 블록으로 올린다. 책상 윗면이 base z 0.345인지 본다 |
| 쥐었다 놓기에서 큐브가 쓰러짐 | 열기 블록 뒤 1-3의 4부터 다시 |
| T1 pick-place launch가 `goal ... outside` 류로 뜨지 않음 | `goal_xy_m:="[0.50, -0.34]"`가 launch 줄에 있는지 본다(기본 [0.50, −0.20]은 38D 학습 범위 밖) |
| T1 명령 모드 launch가 `cat: ... No such file`로 실패 | 1-4 판정이 `POSITION-DEPENDENT`였거나 1-4를 하지 않았다 |
| start 거부 `cube (...) outside the trained x (0.44, 0.56), y (-0.14, 0.06)` | 큐브가 테이프 자리인지, 2절 보정값이 들어갔는지(`ros2 param get ... object_position_offset_m`) |
| start 거부 `goal is ... m from the cube (trained >= 0.1 m)` | 시험 쌍의 큐브·목표인지 본다 |
| start 거부 `cube centre z ... is not a standing cube` | 책상 높이, 또는 비전이 마커 pose를 냄(0.445 근처) |
| start 거부 `cube tilt ... deg (> 20)` | 큐브를 세운다. 서 있는데도 나오면 그 자리 비전이 흔들린다 |
| start 거부 `right arm is not at the training ready pose` | T2 `ros2 run fr3_husky_task_manager move_to_joint` |
| start 거부 `open the right gripper first` | T2 `ros2 action send_goal /right_franka_gripper/move franka_msgs/action/Move "{width: 0.08, speed: 0.1}"` |
| start 거부 `waiting for the cube pose` / `cube pose is stale` | 비전 노드, 마커 가림 |
| start 거부 `FK link7 is ... mm from TF link7` | URDF·TF 확인 |
| start 거부 `franka gripper grasp/move action servers are not ready` | 그리퍼 노드가 떴는지(T1 로그) |
| 그리퍼가 `[ERROR]`로 멈춤 | T2: `ros2 service call /right_franka_gripper/stop std_srvs/srv/Trigger {}` → `ros2 action send_goal /right_franka_gripper/move franka_msgs/action/Move "{width: 0.08, speed: 0.1}"`. 그래도 안 되면 `ros2 action send_goal /right_franka_gripper/homing franka_msgs/action/Homing {}` |
| launch 직후 `communication_constraints_violation` reflex (12-08에 두 번, 움직이기 전) | T1 Ctrl+C 후 다시 띄운다. 움직이는 중에 나면 기록한다 |

## 1절 자세의 관절값

- 손이 아래를 보고 손가락이 base y로 닫히도록 j6 = j2 − j4, j7 = j1 + 0.2618로 두었다. j3 = j5 = 0이다.
- 오른팔 받침(base (0, −0.215, 0), yaw −30°)과 FR3 FK, UMI TCP 0.2844로 계산했다. 노드의 TCP 계산과 같다.
- R0(ready)은 TCP (0.307, −0.215, 0.413)이다.

| 자세 | 오른팔 j1–j7 | TCP (base) |
|---|---|---|
| W1 | 0.5236 −0.7021 0 −2.0737 0 1.3716 0.7854 | 0.307, −0.215, 0.500 |
| R1 위 / 아래 | 0.8423 −0.0495 / −0.1127 0 −1.5035 / −1.8362 0 1.4540 / 1.7235 1.1041 | 0.50, −0.05, 0.495 / 0.395 |
| R2 위 / 아래 | 0.9526 −0.0818 / −0.1428 0 −1.5411 / −1.8695 0 1.4593 / 1.7267 1.2144 | 0.47, 0.00 |
| R3 위 / 아래 | 0.7497 −0.0943 / −0.1545 0 −1.5554 / −1.8823 0 1.4611 / 1.7277 1.0115 | 0.50, −0.10 |
| R4 위 / 아래 | 0.9720 0.1781 / 0.0859 0 −1.2125 / −1.5980 0 1.3905 / 1.6839 1.2338 | 0.53, 0.04 |
| R5 위 / 아래 | 0.8486 −0.1829 / −0.2396 0 −1.6531 / −1.9715 0 1.4702 / 1.7319 1.1104 | 0.46, −0.06 |

## 38D 관측 (노드가 actor 입력 크기를 보고 고른다)

| 번호 | 37D (model_4000) | 38D (7998, FastOnset) |
|---|---|---|
| 0–27 | 같음: 관절 위치 − ready 7, 손가락 폭 1, 관절 속도 7, 큐브 위치 3(15–17)·quat 4, 큐브 − TCP 3, 목표 3 | 같음 |
| 28–34 | 이전 행동 팔 7 | 지난 tick에 보낸 팔 목표 − 지금 q (시작 때 0) |
| 35 | 이전 행동 그리퍼 | 마지막으로 보낸 그리퍼 goal (grasp −1, open +1, 첫 전송 전 +1) |
| 36 | 그리퍼 진행 중 | 같음 |
| 37 | 없음 | 진행 중 goal을 보낸 뒤 지난 s (없으면 0, 3 s에서 자름) |

sim 대조(12-08): 노드 코드로 만든 38D 관측과 sim 관측의 차이는 모든 칸에서 최대 2.4e-7이다. npz와 torch 정책의 행동 차이는 7998 1.9e-5, FastOnset 6.1e-5다.

## 5070에서 볼 것 (데이터가 오면)

- `cube_pose_check`: 자리별 어긋남과 흔들림. 어긋남이 자리마다 다르면 카메라 보정을 5070에서 다시 맞춰 본다.
- 명령 모드 trace·bag:
  - 큐브를 내려놓은 뒤 열릴 때까지의 시간.
  - 그동안 TCP 흔들림(행동이 step마다 뒤집히는 비율, 고주파 TCP 흔들림).
  - 비전 pose 나이.
  - 위 셋을 같은 지표의 sim 값과 비교한다.
- 시작 직후 grasp 전송 시각, 손가락이 큐브에 닿은 시각 → 미리 닫기 타이밍이 실물에서도 맞는지.

## 변경 기록

- 261208: 처음 씀. 그리퍼 grasp 폭 probe(261207 절차)와 큐브 38D 모델(ft42 model_7998) shadow·명령 모드, 예비 FastOnset(model_9997)을 한 세션으로 묶음.
- 261208 (2차): 12-08 결과 반영.
  - 그리퍼 probe 절을 뺐다(결과는 위 표, 절차는 이 파일의 이전 판).
  - 4-A(목표 폭)를 없앴고, 4-B(FastOnset)를 "먼저 닫힘" 조건만 남겼다.
  - 팔로 R1–R5 자리를 잡고 비전을 재는 1절과 `cube_pose_check`를 넣었다. 보정값은 파일로 노드에 넘긴다.
  - 0절: 그리퍼 겹침 probe를 먼저 했을 때 pull 출력(`Already up to date.`)을 적었다.
  - 카메라 TF: `mobile_base → base_link` 별칭이 맞음을 확인했고, 로봇 PC의 로컬 `TF_base2cam.yaml`을 그대로 쓴다(저장소 값으로 바꿔 보는 단계는 넣지 않음).
  - 오늘 그리퍼로 다시 돌린 sim 평가를 넣고, 놓기 전 기다림을 약 2 s로 고쳤다.
