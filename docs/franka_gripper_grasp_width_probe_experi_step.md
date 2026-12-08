# 실물 그리퍼 probe: grasp 목표 폭에 따라 "손가락이 멈춘 뒤 결과까지" 시간이 바뀌는가

updated : 261207

**이 문서만 보고 한다.** 명령은 모두 그대로 복사해 붙여 넣으면 된다. `<...>` 같은 빈칸은 없다.
- 터미널 이름(T1~T3)은 블록 위에 적혀 있다.
- 블록 하나를 통째로 붙여 넣는다.
- 팔은 처음에 R0으로 한 번 옮긴 뒤 움직이지 않는다. 오른손 그리퍼만 열고 닫는다.

## 왜 하나

큐브 pick-and-place(11-09)에서 grasp 하나가 보내고 결과가 오기까지 약 2.1 s 걸렸다. 나눠 보면 다음과 같다.
- ROS 전달 26 ms, 결과 반환 1 ms 미만. 나머지 약 2.1 s는 그리퍼 서버 안의 libfranka `grasp()` 실행 시간이다.
- 그 안에서 손가락이 움직이기 시작하기까지 0.42–0.84 s, 큐브에 닿기까지 0.75–0.95 s가 걸린다.
- **큐브에 닿아 손가락이 멈춘 뒤 결과까지 1.0–1.2 s가 더 걸린다.** 이 동안 폭은 0.1 mm도 바뀌지 않는다.
- 같은 grasp를 빈손으로 하면(손가락끼리 닿을 때까지 닫힘) 멈춘 뒤 결과까지 0.10–0.26 s다(11-08).

가설: 노드는 grasp를 **목표 폭 0.0, ε 0.08 m**로 보낸다(`grasp_width_m`, `grasp_epsilon_m` 기본값).
- 빈손이면 손가락이 목표 폭에 닿으니 바로 끝난다.
- 큐브를 쥐면 목표보다 47 mm 앞에서 막힌다. 손 펌웨어가 "막혔다 = 쥐었다"로 판단하기까지 약 1 s를 기다리는 것 같다.

가설이 맞다면 그 1 s는 우리 설정 때문이고, 목표 폭을 큐브 폭(0.047)으로 주면 줄어든다. 틀리다면 물체를 쥐는 것 자체(힘 올리기·확인)에 걸리는 시간이라 설정으로는 줄일 수 없다. 이 문서는 이것을 가린다.

배경 (코드로 확인한 것)
- 그리퍼 서버(`franka_gripper_node`)는 Franka 공식 franka_ros2 코드다. 명령은 libfranka `Gripper::grasp()`/`move()`이고, TCP로 보낸 뒤 손이 결과를 줄 때까지 기다린다(`tcpBlockingReceiveResponse`).
- Franka Hand는 FCI 1 kHz 실시간 루프에 들어가지 않는다(매뉴얼: "Franka Hand does not work with real time commands").
- 폭 토픽은 약 11 Hz로 나오지만 값은 0.2–0.25 s마다만 바뀐다. 서버는 매번 새 UDP 상태를 읽으므로(`readOnce`가 버퍼를 비우고 다음 패킷을 기다림), 손이 보내는 폭 값 자체가 그 주기로 바뀌는 것으로 본다. 그래서 아래 settle 값의 해상도는 약 0.2 s다. 차이가 1 s 단위면 충분히 보인다.

## 한눈에 보기

| 순서 | 무엇 | 시간 |
|---|---|---|
| 0 | 세션 준비 | 5분 |
| 1 | T1 launch(토크 모드, 그리퍼 켬), R0 → 책상 위 grasp 자세(W1 → W2 → W3), 큐브 넣기, 그리퍼 확인 | 15분 |
| 2-①~⑤ | probe 5개 (큐브는 책상 위 손가락 사이에 세워 둠, 10회씩, 빈손 5회) | 15분 |
| 2-⑥ | (선택) 힘 60 N | 3분 |
| 3 | 5070으로 옮기기 | 5분 |

probe 조건 (오른손, UMI 팁, 11-09의 50 × 50 × 100 mm 큐브를 pick-place 책상 위에 세워 둠, 속도 0.1 m/s)

| 시험 | 큐브 | grasp 목표 폭 | ε (안·밖) | 힘 | 멈춘 폭과 목표의 차이 | 보는 것 |
|---|---|---|---|---|---|---|
| ① G0 | 있음 | 0.000 | 0.080 | 30 N | 47 mm | 지금 노드 설정. 11-09 재현(멈춘 뒤 1.0–1.2 s) |
| ② G1 | 있음 | 0.047 | 0.010 | 30 N | 0 | 목표 = 큐브 폭이면 줄어드는가 |
| ③ G2 | 있음 | 0.040 | 0.010 | 30 N | 7 mm | 차이가 작을 때 |
| ④ G3 | 있음 | 0.020 | 0.030 | 30 N | 27 mm | 차이가 중간일 때 |
| ⑤ G4 | 없음 | 0.000 | 0.080 | 30 N | 0 (손가락끼리) | 같은 날 빈손 기준(11-08: 0.10–0.26 s) |
| ⑥ G5 (선택) | 있음 | 0.047 | 0.010 | 60 N | 0 | 힘이 크면 늘어나는가 |

- 성공 조건은 libfranka 규칙 `(목표 − ε안) < 폭 < (목표 + ε밖)`이다. 큐브를 쥔 폭 46.9–47.7 mm는 ①–④, ⑥ 모두 성공 범위 안이다.
- ①을 먼저 해서 11-09와 비슷한지 본다(11-09는 큐브를 손으로 받쳤다). 비교는 오늘 ①–⑤끼리 한다.

---

# 빠른 실행

| 터미널 | 하는 일 |
|---|---|
| T1 | 컨트롤러 + 양손 그리퍼 서버 (처음부터 끝까지 켜 둠) |
| T2 | 짧은 명령: R0·책상 위 자세 이동, 그리퍼 열기, 확인 |
| T3 | probe (시험마다 새로) |

**모든 터미널 공통 (터미널을 열 때마다 한 번)**

```bash
source ~/jh_ws/ros2_ws/install/setup.bash
source ~/jw_ws/install/setup.bash
cd ~/jw_ws/src/fr3_husky
```

**probe 시험 하나의 흐름:** 큐브가 책상 위 손가락 사이에 서 있는지 본다 → T3 probe 붙여 넣기 → 질문에 `y` → 1분 동안 손대지 않는다 → T3에 표가 나오면 기록 표에 적는다.

중간에 멈출 때: T3에서 **Ctrl+C**. 그때까지 기록한 것은 저장되고 표도 나온다. 손가락이 닫힌 채 멈췄으면 T2에서:
```bash
ros2 service call /right_franka_gripper/stop std_srvs/srv/Trigger {}
ros2 action send_goal /right_franka_gripper/move franka_msgs/action/Move "{width: 0.08, speed: 0.1}"
```

## 0. 준비 (한 번)

빌드할 것은 없다. probe(`gripper_latency_probe`)는 11-08부터 있던 그대로이고, 조건은 명령줄 옵션으로만 바꾼다.

```bash
df -h ~
ros2 pkg executables fr3_husky_nn_policy | grep gripper_latency_probe
```
→ `fr3_husky_nn_policy gripper_latency_probe`

- [ ] 오른손 손끝이 **UMI 팁**이다(11-09와 같음)
- [ ] 책상이 pick-place(11-09) 배치 그대로다: 캐비닛 75 cm 책상, 수납장 치움, **앞 모서리 base x 0.40, 윗면 base z 0.345**
- [ ] 11-09 큐브(50 × 50 × 100 mm, 90 g)를 손에 들고 있다(책상 위에는 아직 두지 않는다)
- [ ] 비상정지

## 1. T1 launch, 책상 위 grasp 자세, 큐브 넣기, 그리퍼 확인

**① 컨트롤러 + 그리퍼**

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

**② R0으로 이동**

T2:
```bash
ros2 run fr3_husky_task_manager move_to_joint \
  --left-target-positions -0.5236 -0.7854 0.0 -2.3562 0.0 1.5708 0.7854 \
  --right-target-positions 0.5236 -0.7854 0.0 -2.3562 0.0 1.5708 0.7854
```
- 양팔이 멈추면 끝이다. **T1은 끄지 않는다**(그리퍼 서버가 T1 안에 있다).

**③ 오른팔만 책상 위 grasp 자세로 (W1 → W2 → W3, 한 블록씩)**

오른팔의 방향(손이 아래, 손가락은 base y로 닫힘)은 R0 그대로 두고 손끝 위치만 옮긴다. j2·j4·j6만 바뀐다. 왼팔은 R0 그대로다. 손끝 중앙(UMI TCP) 위치는 다음과 같다(노드의 FK로 계산).

| 자세 | TCP (base x, y, z) | 뜻 |
|---|---|---|
| R0 | 0.307, −0.215, 0.413 | 책상 앞(앞 모서리 x 0.40 바깥) |
| W1 | 0.307, −0.215, 0.500 | R0에서 위로 9 cm |
| W2 | 0.470, −0.215, 0.495 | 책상 위로 앞으로, 책상 윗면에서 15 cm |
| W3 | 0.470, −0.215, 0.395 | 아래로 10 cm. 책상 윗면에서 5 cm = 선 큐브 중심 높이(sim 학습의 쥐는 높이) |

- 두 자세 사이를 관절 공간 직선으로 가면, 책상 위(x ≥ 0.39)에서 TCP는 늘 책상 윗면에서 5 cm 이상이고 손 기울기는 0°다.
- 단, `move_to_joint`는 MoveIt으로 경로를 계획한다(속도 0.1배). MoveIt은 책상을 모르므로 경로가 직선에서 벗어날 수 있다. 자세마다 블록을 따로 보내고, 손이 책상 쪽으로 내려가면 비상정지한다.
- 11-09 실제 grasp에서 결과가 온 때의 TCP는 책상 위 1–2 cm였다. 그래서 W3의 5 cm는 여유가 있다.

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
- W3에서 손가락 끝이 책상에 닿지 않고 떠 있어야 한다. 닿았거나 1 cm보다 가까우면 W2로 돌아가(위 W2 블록) 책상 높이를 확인한다.

**④ 오른손 열기, 폭 토픽 확인**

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

**⑤ 큐브 넣기, 쥔 폭 확인 (한 번)**

- 큐브를 책상 위에 세워, 열린 손가락 사이로 **x 방향(로봇 쪽 또는 먼 쪽)에서 밀어 넣는다.** 손가락은 base y 방향으로 닫히므로 그 사이 틈은 x 방향으로 열려 있다.
- 큐브 면이 손가락 패드와 평행하게, 두 패드 사이 가운데에 둔다. 큐브 중심은 base (0.47, −0.215), 앞 모서리에서 7 cm 안쪽이다(pick-place 학습 영역 x 0.45–0.65 안).
- 넣은 뒤 손을 뗀다. 그리퍼가 닫힐 때 사람 손이 근처에 없게 한다.

T2:
```bash
ros2 action send_goal /right_franka_gripper/grasp franka_msgs/action/Grasp "{width: 0.0, speed: 0.1, force: 30.0, epsilon: {inner: 0.08, outer: 0.08}}"
```
→ `Goal finished with status: SUCCEEDED`

T2:
```bash
ros2 topic echo /right_franka_gripper/joint_states --once
```
→ `position` 두 값이 **0.0233–0.0239**(쥔 폭 46.6–47.8 mm, 11-09는 0.0235)
- 이 범위 밖이면 손끝이나 큐브가 11-09와 다르다. 이 문서의 ②–④ 목표 폭이 맞지 않으므로 멈추고 손끝·큐브를 확인한다.

T2 (다시 열기):
```bash
ros2 action send_goal /right_franka_gripper/move franka_msgs/action/Move "{width: 0.08, speed: 0.1}"
```

## 2. probe (시험마다 1분, 큐브는 책상 위 손가락 사이에 세워 둔다)

- 팔은 W3에 그대로 있고 오른손 그리퍼만 열고 닫는다.
- 각 시험은 열기 → (grasp → 1 s → 열기 → 1 s) × 회수다. 열려도(75 mm) 큐브(50 mm)는 책상 위에 서 있으니 시험 동안 손대지 않는다.
- 시험 사이에 큐브가 쓰러졌거나 한쪽 패드에 붙어 있으면 다시 가운데에 세운다.
- 질문 `right gripper will open/close 10 x 1 times. Fingers clear (nothing between them unless intended)? [y/N]`에 큐브가 가운데 서 있고 손이 떨어져 있으면 `y`를 친다.
- 한 줄씩 나오는 출력 예: `  cycle 0 grasp speed 0.100 -> width 0.000 ... accepted True, success True, 2045 ms, width 75.5 -> 47.7 mm`
- 끝나면 표가 나온다. **grasp 줄**의 `result ms`와 `settle ms`(손가락 폭이 마지막으로 바뀐 때 → 결과), `end width mm`를 기록 표에 적는다.
- 저장 위치: `~/jw_ws/src/fr3_husky/data/gripper_latency/<날짜>_G?_.../<시각>/` (명령이 날짜를 채운다)

### 2-① G0: 지금 노드 설정 (목표 0.000, ε 0.080)

큐브가 손가락 사이 가운데에 서 있는지 본다.

T3:
```bash
DAY=$(date +%Y%m%d)
ros2 run fr3_husky_nn_policy gripper_latency_probe --side right --cycles 10 --speeds 0.1 --force 30 \
  --grasp-width 0.0 --epsilon 0.08 --open-width 0.08 \
  --out ~/jw_ws/src/fr3_husky/data/gripper_latency/${DAY}_G0_w000_e080
```
→ grasp 줄 10개가 모두 `success True`, 약 1900–2300 ms, `width 75.x -> 47.x mm`
→ 표의 grasp `settle ms` 약 1000–1200 (11-09와 같으면)

### 2-② G1: 목표 = 큐브 폭 (목표 0.047, ε 0.010)

큐브가 손가락 사이 가운데에 서 있는지 본다.

T3:
```bash
DAY=$(date +%Y%m%d)
ros2 run fr3_husky_nn_policy gripper_latency_probe --side right --cycles 10 --speeds 0.1 --force 30 \
  --grasp-width 0.047 --epsilon 0.01 --open-width 0.08 \
  --out ~/jw_ws/src/fr3_husky/data/gripper_latency/${DAY}_G1_w047_e010
```
→ grasp 줄 10개가 모두 `success True`, `width 75.x -> 47.x mm`
→ 가설이 맞으면 grasp `settle ms`가 약 100–300으로 줄고, `result ms`가 약 1000 ms 짧아진다.

### 2-③ G2: 차이 7 mm (목표 0.040, ε 0.010)

큐브가 손가락 사이 가운데에 서 있는지 본다.

T3:
```bash
DAY=$(date +%Y%m%d)
ros2 run fr3_husky_nn_policy gripper_latency_probe --side right --cycles 10 --speeds 0.1 --force 30 \
  --grasp-width 0.040 --epsilon 0.01 --open-width 0.08 \
  --out ~/jw_ws/src/fr3_husky/data/gripper_latency/${DAY}_G2_w040_e010
```
→ grasp 줄 10개가 모두 `success True`, `width 75.x -> 47.x mm`

### 2-④ G3: 차이 27 mm (목표 0.020, ε 0.030)

큐브가 손가락 사이 가운데에 서 있는지 본다.

T3:
```bash
DAY=$(date +%Y%m%d)
ros2 run fr3_husky_nn_policy gripper_latency_probe --side right --cycles 10 --speeds 0.1 --force 30 \
  --grasp-width 0.020 --epsilon 0.03 --open-width 0.08 \
  --out ~/jw_ws/src/fr3_husky/data/gripper_latency/${DAY}_G3_w020_e030
```
→ grasp 줄 10개가 모두 `success True`, `width 75.x -> 47.x mm`

### 2-⑤ G4: 빈손 기준 (목표 0.000, ε 0.080, 큐브 없음)

**큐브를 손가락 사이에서 x 방향으로 빼내 책상 밖에 둔다**(손가락은 열려 있다).

T3:
```bash
DAY=$(date +%Y%m%d)
ros2 run fr3_husky_nn_policy gripper_latency_probe --side right --cycles 5 --speeds 0.1 --force 30 \
  --grasp-width 0.0 --epsilon 0.08 --open-width 0.08 \
  --out ~/jw_ws/src/fr3_husky/data/gripper_latency/${DAY}_G4_empty_w000_e080
```
→ grasp 줄 5개가 `success True`, `width 75.x -> 0.x mm`
→ grasp `settle ms` 약 100–300 (11-08과 같으면)

### 2-⑥ (선택) G5: 목표 = 큐브 폭, 힘 60 N

②–④에서 settle이 줄었을 때만 한다. 힘을 올리면 결과가 늦어지는지 본다. 60 N은 Franka Hand 연속 힘 범위(30–70 N) 안이다. 큐브를 1-⑤처럼 다시 손가락 사이에 세운다.

T3:
```bash
DAY=$(date +%Y%m%d)
ros2 run fr3_husky_nn_policy gripper_latency_probe --side right --cycles 10 --speeds 0.1 --force 60 \
  --grasp-width 0.047 --epsilon 0.01 --open-width 0.08 \
  --out ~/jw_ws/src/fr3_husky/data/gripper_latency/${DAY}_G5_w047_e010_f60
```
→ grasp 줄 10개가 모두 `success True`

### 2-⑦ 끝: 열고, 큐브 빼고, R0으로

T2 (열어 두기):
```bash
ros2 action send_goal /right_franka_gripper/move franka_msgs/action/Move "{width: 0.08, speed: 0.1}"
```
큐브가 손가락 사이에 있으면 x 방향으로 빼낸다.

T2 (W2: 위로):
```bash
ros2 run fr3_husky_task_manager move_to_joint \
  --left-target-positions -0.5236 -0.7854 0.0 -2.3562 0.0 1.5708 0.7854 \
  --right-target-positions 0.5236 -0.2309 0.0 -1.7031 0.0 1.4722 0.7854
```

T2 (W1: 책상 앞으로):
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

### 기록 표

| 시험 | 성공 / 회수 | grasp result ms (중앙 [최소–최대]) | grasp settle ms (중앙 [최소–최대]) | end width mm | 메모 |
|---|---|---|---|---|---|
| ① G0 목표 0.000 ε 0.080 | / 10 | | | | |
| ② G1 목표 0.047 ε 0.010 | / 10 | | | | |
| ③ G2 목표 0.040 ε 0.010 | / 10 | | | | |
| ④ G3 목표 0.020 ε 0.030 | / 10 | | | | |
| ⑤ G4 빈손 | / 5 | | | | |
| ⑥ G5 60 N (선택) | / 10 | | | | |

### 결과 읽는 법

| 결과 | 뜻 | 다음 |
|---|---|---|
| ② G1 settle ≤ 0.4 s, ① G0 약 1 s | 1 s는 목표 폭을 큐브보다 작게 준 탓(막힌 것을 '쥐었다'로 판단하기까지 기다림) | pick-place에서 `grasp_width_m 0.047`, `grasp_epsilon_m 0.01`로 쥐고 들어 올릴 때 미끄러지지 않는지 본다(아래 "다음 세션"). 그러면 실물 busy가 sim(model_4000의 끝 확인 0.3–0.4 s)에 가까워진다 |
| ③·④가 ①과 ② 사이이고 차이(7 → 27 → 47 mm)에 따라 늘어남 | 남은 거리만큼 기다림 | 위와 같음 |
| ①–④ 모두 약 1 s, ⑤만 짧음 | 물체를 쥐는 것 자체(힘 올리기·확인)에 걸리는 시간 | 설정으로 못 줄인다. sim 끝 확인을 실측(0.8–1.2 s)으로 둔다(dual_fr3_lab 큐브 `-Curriculum` 학습은 이미 0.8–1.2 s) |
| ⑥이 ②보다 김 | 힘 올리는 시간 | 정책이 쓰는 힘(30 N)과 같이 정한다 |

### 다음 세션 (pick-place에서 쓸 때)

정책 노드는 그리퍼 goal을 보낼 때마다 파라미터를 다시 읽는다. 그래서 T1의 pick-place launch를 띄운 뒤 아래만 보내면 다음 grasp부터 적용된다(IDLE·RUNNING 상관없이 받는다).
```bash
ros2 param set /ppo_pickplace_cube_policy_node grasp_width_m 0.047
ros2 param set /ppo_pickplace_cube_policy_node grasp_epsilon_m 0.01
```
→ `Set parameter successful` 두 번

## 3. 5070으로 옮기기

ssh 연결을 하나 열어 둔다(비밀번호 한 번, 30분 유지).

```bash
ssh -p 50020 -o ControlMaster=auto -o ControlPath=$HOME/.ssh/cm-%r@%h:%p -o ControlPersist=30m dyros@147.46.148.135 echo ok
```
→ `ok`

오늘 probe 결과와 launch 로그(그리퍼 서버의 `Received Grasping request` / `Gripper Grasping succeeded` 시각)를 보낸다.

```bash
DAY=$(date +%Y%m%d); RD=$(date +%Y-%m-%d); D=dyros@147.46.148.135
S="ssh -p 50020 -o ControlPath=$HOME/.ssh/cm-%r@%h:%p"
E=/home/dyros/etri_ws/src/fr3_husky_etri/data
cd ~/jw_ws/src/fr3_husky
$S $D "mkdir -p $E/gripper_latency $E/ros_logs/gripper_probe_${DAY}"
rsync -av -e "$S" data/gripper_latency/${DAY}_* $D:$E/gripper_latency/
rsync -av -e "$S" ~/.ros/log/${RD}-* $D:$E/ros_logs/gripper_probe_${DAY}/
```
→ 마지막 두 rsync가 `sent ... received ...`로 끝난다.

확인 (양쪽 목록이 같으면 다 간 것이다):
```bash
(cd ~/jw_ws/src/fr3_husky/data/gripper_latency && find ${DAY}_* -type f -printf "%p %s\n" | sort | md5sum)
$S $D "cd $E/gripper_latency && find ${DAY}_* -type f -printf '%p %s\n' | sort | md5sum"
```

---

# 상세

## 문제 생길 때

| 증상 | 조치 |
|---|---|
| T3: `/right_franka_gripper/move action server not available (robot launch with load_gripper:=true?)` | T1 launch에 `load_gripper:=true`가 있는지, T1 로그에 `[right_franka_gripper]: Connected to gripper`가 있는지 본다. 없으면 T1을 껐다 다시 띄운다 |
| T3: `no /right_franka_gripper/joint_states with ('right_fr3_finger_joint1', 'right_fr3_finger_joint2')` | 위와 같음 |
| W3에서 손가락 끝이 책상에 닿음 / 1 cm보다 가까움 | W2 블록으로 올린다. 책상 윗면이 base z 0.345(실물 바닥에서 약 0.725 m)인지, 75 cm 책상인지 본다 |
| move_to_joint가 끝나지 않거나 팔이 멈춤(충돌 감지) | T1 로그를 본다. 손이 책상·큐브에 걸렸으면 큐브를 빼고 W2 → W1 → R0 블록 순서로 돌아간다 |
| grasp 줄 `success False`, `width ... -> 0.x mm` | 큐브가 손가락 사이에 없었거나 쓰러졌다. 큐브를 다시 세우고 그 시험을 처음부터 다시 한다(같은 명령, 새 폴더가 생긴다) |
| grasp 줄 `success False`, `width ... -> 47.x mm` (②–④, ⑥) | 쥔 폭이 성공 범위 밖이다. 1-⑤의 쥔 폭을 다시 본다 |
| `(no result within 6 s)` | 손이 멈췄다. T2에서 `ros2 service call /right_franka_gripper/stop std_srvs/srv/Trigger {}` → `ros2 action send_goal /right_franka_gripper/move franka_msgs/action/Move "{width: 0.08, speed: 0.1}"`. 그래도 안 되면 `ros2 action send_goal /right_franka_gripper/homing franka_msgs/action/Homing {}` |
| T1에 `[right_franka_gripper]` 이름으로 `[ERROR]` 줄이 나옴 | 위의 homing을 한 번 하고, 그 시험을 다시 한다 |
| 1-⑤ 쥔 폭이 0.0233–0.0239 밖 | 손끝(UMI 팁)과 큐브가 11-09와 같은지 본다. 다르면 ②–④·⑥을 하지 않고 ①·⑤만 한다 |

## 분석 다시 돌리기 (로봇 PC)

```bash
ros2 run fr3_husky_nn_policy gripper_latency_probe --analyze ~/jw_ws/src/fr3_husky/data/gripper_latency/$(date +%Y%m%d)_G1_w047_e010/$(ls ~/jw_ws/src/fr3_husky/data/gripper_latency/$(date +%Y%m%d)_G1_w047_e010 | tail -n 1)
```
- 각 폴더의 `summary.csv`에 명령마다 `onset_s`, `t90_s`, `result_s`, `settle_s`, `width_end_m`이 있다. `widths.csv`는 받은 폭 전부, `events.csv`는 send·accept·result 시각(ns)이다.

## 변경 기록

- 261207: 처음 씀. 11-09 큐브 grasp의 "멈춘 뒤 1.0–1.2 s"와 11-08 빈손 0.10–0.26 s 차이를 grasp 목표 폭으로 가리는 절차.
- 261207: 큐브를 손으로 받치는 대신 pick-place 책상 위에 세워 두게 바꿈. 오른팔 W1·W2·W3 관절값(노드 FK로 IK, TCP 0.47, −0.215, 책상 위 5 cm)을 넣음.
