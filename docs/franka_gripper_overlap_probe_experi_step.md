# 실물 그리퍼 probe 2: 실행 중에 새 명령을 보내면 손은 어떻게 하는가

updated : 261208

**이 문서만 보고 한다.** 명령은 모두 그대로 복사해 붙여 넣으면 된다. `<...>` 같은 빈칸은 없다.
- 터미널 이름(T1~T3)은 블록 위에 적혀 있다.
- 블록 하나를 통째로 붙여 넣는다.
- 팔은 처음에 W3(책상 위 쥐는 자세)로 한 번 옮긴 뒤 움직이지 않는다. 오른손 그리퍼만 열고 닫는다.
- 12-08 probe(G0–G4)와 같은 자리, 같은 큐브다.

## 왜 하나

pick-place 노드는 그리퍼 goal 하나를 보내면 **결과(result)가 올 때까지 다음 goal을 보내지 않는다.** 그동안 정책이 요청을 바꾸면 마지막 요청만 남겨 두었다가 결과 뒤에 보낸다(`GripperCommandQueue`). sim 그리퍼도 같은 규칙으로 학습했다.

이 규칙은 잰 것이 아니다.
- 11-07 lift 세션에서 grasp가 끝나기 전에 보낸 open이 grasp 결과 뒤에야 움직인 것처럼 보였다. 하지만 그 한 번은 열기 시작 지연(0.5–0.9 s)만으로도 설명된다. 판단할 수 없다.
- 11-09 큐브 세션 로그를 보면 이 규칙이 실제로 기다리게 만든다. 정책이 1.2–1.3 s에 열기를 요청했는데, grasp 결과(2.2 s)를 기다렸다가 2.26 s에야 open을 보냈다. 약 1 s를 기다린 것이다. 12-08에는 큐브를 쥔 grasp의 결과가 2.7 s라 더 길다.

손이 실행 중에 새 명령을 받으면 어떻게 하는지에 따라 할 일이 달라진다.

| 손의 동작 | 뜻 | 노드 |
|---|---|---|
| (a) 앞 명령을 끊고 새 명령을 한다 | 기다릴 필요가 없다 | 바로 보내면 놓기가 최대 1.4 s 빨라진다 → 노드 옵션 + sim 모델 수정 |
| (b) 앞 명령이 끝날 때까지 새 명령을 미룬다 | 손 안에서도 차례를 지킨다 | 지금 규칙과 결과가 같다. 바꿀 이유 없음 |
| (c) 새 명령을 거부하거나 에러를 낸다 | 겹쳐 보내면 안 된다 | 지금 규칙이 맞다 |

franka_gripper 서버는 새 goal을 받으면 따로 실행한다(앞 goal을 취소하지 않는다). cancel을 보내면 `Gripper::stop()`을 부르고 앞 goal을 끝낸다. 그래서 겹쳐 보내기(overlap)와 취소 후 보내기(cancel)를 따로 잰다.
- 서버(goal마다 스레드, 명령 실행에 잠금 없음)와 libfranka(응답을 명령 번호로 구분, TCP 잠금은 읽기 한 번마다)는 둘 다 두 번째 명령을 막지 않는다. 그래서 overlap의 결과는 손 펌웨어의 동작이다.

같은 세션에서 **무작위 요청 기록**(random)도 남긴다. 5070에서 이 요청을 sim 그리퍼 모델에 그대로 넣어 손가락 폭·결과 시각을 비교한다(재생 검증). 팔 토크 재생 검증(11-25)의 그리퍼판이다.

## 한눈에 보기

| 순서 | 무엇 | 시간 |
|---|---|---|
| 0 | pull·빌드, 테스트 | 5분 |
| 1 | T1 launch, R0 → W1 → W2 → W3, 열기, 큐브 넣기, 쥔 폭 확인 | 15분 |
| 2-① | overlap: 큐브 grasp 중에 open (B는 A 뒤 0.3 / 0.9 / 1.6 / 2.3 s), 3회씩 | 2분 |
| 2-② | cancel: 큐브 grasp를 취소하고 바로 open, 같은 시점 | 2분 |
| 2-③ | overlap: open 중에 다시 grasp (0.3 / 0.7 / 1.0 / 1.4 s), 3회씩 | 2분 |
| 2-④ | random(노드 규칙): 무작위 요청 120 s, 큐브 | 2분 |
| 2-⑤ | (선택) random(바로 보내기): 60 s, 큐브. 2-①에 에러가 없을 때만 | 1분 |
| 2-⑥ | 큐브 빼고: overlap 빈손 grasp 중에 open | 2분 |
| 2-⑦ | (선택) 빈손 속도 0.2 m/s: 0.1이 최대인가 | 1분 |
| 2-⑧ | 열기, W2 → W1 → R0, T1 끄기 | 3분 |
| 3 | 5070으로 옮기기 | 5분 |

이 문서에서 쓰는 이름
- **A**: 먼저 보낸 goal. **B**: A가 끝나기 전에 보낸 goal(반대 명령).
- **delay**: A를 보낸 뒤 B를 보내기까지의 시간이다. 큐브 grasp는 보낸 뒤 약 0.7 s에 움직이기 시작해 약 1.1 s에 큐브에 닿고, 약 2.7 s에 결과가 온다(12-08 G0). 그래서 0.3은 "아직 안 움직임", 0.9는 "닫는 중", 1.6과 2.3은 "큐브를 쥐고 결과를 기다리는 중"이다.

---

# 빠른 실행

| 터미널 | 하는 일 |
|---|---|
| T1 | 컨트롤러 + 양손 그리퍼 서버 (처음부터 끝까지 켜 둠) |
| T2 | 짧은 명령: 자세 이동, 그리퍼 열기·확인 |
| T3 | probe (시험마다 새로) |

**모든 터미널 공통 (터미널을 열 때마다 한 번)**

```bash
source ~/jh_ws/ros2_ws/install/setup.bash
source ~/jw_ws/install/setup.bash
cd ~/jw_ws/src/fr3_husky
```

**probe 시험 하나의 흐름:** 큐브가 손가락 사이에 서 있는지 본다 → T3 probe 블록 붙여 넣기 → 질문에 `y` → 끝날 때까지 손대지 않는다 → 표가 나오면 기록 표에 적는다. **T1에 `[right_franka_gripper]` 이름의 `[ERROR]`/`[WARN]` 줄이 나오면 그대로 복사해 둔다**(이 시험에서 가장 중요한 단서다).

중간에 멈출 때: T3에서 **Ctrl+C**. 그때까지 기록한 것은 저장되고 표도 나온다. 손가락이 닫힌 채 멈췄으면 T2에서:
```bash
ros2 service call /right_franka_gripper/stop std_srvs/srv/Trigger {}
ros2 action send_goal /right_franka_gripper/move franka_msgs/action/Move "{width: 0.08, speed: 0.1}"
```

## 0. 준비 (한 번)

```bash
cd ~/jw_ws/src/fr3_husky
git status --short | grep -v '^??'
git pull
```
- 첫 명령은 아무것도 출력하지 않거나, `M fr3_husky_description/config/TF_base2cam.yaml` 한 줄만 출력해야 한다.
- `M` 줄이 나왔거나 pull이 `Your local changes ... would be overwritten`으로 멈추면, 아래를 쓴다.
  ```bash
  git stash && git pull && git stash pop
  ```
- pull 출력에 `gripper_latency_probe.py`, `test_gripper_latency_probe.py`, `franka_gripper_overlap_probe_experi_step.md`가 보여야 한다.
- 오늘 큐브 세션 2차를 먼저 해서 이미 pull했으면 `Already up to date.`가 나온다. 정상이다. 아래 블록은 그대로 다 한다.

```bash
cd ~/jw_ws && colcon build --symlink-install --packages-select fr3_husky_nn_policy && source install/setup.bash
cd ~/jw_ws/src/fr3_husky
python3 -m pytest -q fr3_husky_nn_policy/test/test_gripper_latency_probe.py fr3_husky_nn_policy/test/test_pickplace_cube_core.py
ros2 run fr3_husky_nn_policy gripper_latency_probe --help | grep -E "^\s+--(mode|queue|pair)"
df -h ~
```
→ `Finished <<< fr3_husky_nn_policy`

→ `14 passed` (그리퍼 probe 4개 + 큐브 노드 10개)

→ 세 줄: `--mode {sequence,overlap,cancel,random}`, `--pair {grasp-open,open-grasp}`, `--queue {latest,preempt,cancel}`

- [ ] 오른손 손끝이 **UMI 팁**이다(12-08과 같음)
- [ ] 책상이 pick-place 배치 그대로다: 75 cm 책상, **앞 모서리 base x 0.40, 윗면 base z 0.345**
- [ ] 50 × 50 × 100 mm 큐브(90 g)를 손에 들고 있다(책상 위에는 아직 두지 않는다)
- [ ] 비상정지

## 1. T1 launch, 책상 위 쥐는 자세, 큐브 넣기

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

**③ 오른팔만 책상 위 쥐는 자세로 (W1 → W2 → W3, 한 블록씩)**

오른팔의 방향(손이 아래, 손가락은 base y로 닫힘)은 R0 그대로 두고 손끝 위치만 옮긴다. 왼팔은 R0 그대로다.

| 자세 | TCP (base x, y, z) | 뜻 |
|---|---|---|
| R0 | 0.307, −0.215, 0.413 | 책상 앞(앞 모서리 x 0.40 바깥) |
| W1 | 0.307, −0.215, 0.500 | R0에서 위로 9 cm |
| W2 | 0.470, −0.215, 0.495 | 책상 위로 앞으로, 책상 윗면에서 15 cm |
| W3 | 0.470, −0.215, 0.395 | 아래로 10 cm. 책상 윗면에서 5 cm = 선 큐브 중심 높이 |

- `move_to_joint`는 MoveIt으로 경로를 계획한다(속도 0.1배). MoveIt은 책상을 모르므로 경로가 직선에서 벗어날 수 있다. 자세마다 블록을 따로 보내고, 손이 책상 쪽으로 내려가면 비상정지한다.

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
→ `position`의 두 값이 약 0.0375–0.0382 (다 연 폭 75–76.5 mm)

**⑤ 큐브 넣기, 쥔 폭 확인 (한 번)**

- 큐브를 책상 위에 세워, 열린 손가락 사이로 **x 방향(로봇 쪽 또는 먼 쪽)에서 밀어 넣는다.** 손가락은 base y 방향으로 닫히므로 그 사이 틈은 x 방향으로 열려 있다.
- 큐브 면이 손가락 패드와 평행하게, 두 패드 사이 가운데에 둔다. 큐브 중심은 base (0.47, −0.215)다.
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
→ `position` 두 값이 **0.0205–0.0240**(쥔 폭 41–48 mm. 12-08은 41.7 mm, 11-09는 47 mm)
- 이 범위 밖이면 큐브가 패드 가운데에 없거나 손끝이 다르다. 열고(아래 블록) 큐브를 다시 세운 뒤 이 grasp를 다시 한다.

T2 (다시 열기):
```bash
ros2 action send_goal /right_franka_gripper/move franka_msgs/action/Move "{width: 0.08, speed: 0.1}"
```

## 2. probe (큐브는 책상 위 손가락 사이에 세워 둔다)

- 팔은 W3에 그대로 있고 오른손 그리퍼만 열고 닫는다. 열려도(75 mm) 큐브(50 mm)는 책상 위에 서 있으니 시험 동안 손대지 않는다.
- 시험 사이에 큐브가 쓰러졌거나 한쪽 패드에 붙어 있으면 다시 가운데에 세운다.
- 질문 `right gripper will ... Fingers clear (nothing between them unless intended)? [y/N]`에 큐브가 가운데 서 있고 손이 떨어져 있으면 `y`를 친다.
- 저장 위치: `~/jw_ws/src/fr3_husky/data/gripper_latency/<날짜>_<시험 이름>/<시각>/` (명령이 날짜를 채운다)

overlap·cancel 출력 읽기
- 한 쌍마다 한 줄: `  overlap delay 1.60 s cycle 0: grasp ... A succeeded (2700 ms), B open succeeded (1500 ms), width now 75.6 mm`
  - `A ...`: 먼저 보낸 goal의 끝 상태(`succeeded` / `canceled` / `aborted`)와 보낸 뒤 결과까지 걸린 시간.
  - `B ...`: 나중 goal의 끝 상태와 시간.
- 끝나면 delay마다 한 줄씩 표가 나온다. 열은 `A status`(개수), `A result s`, `B onset s`(B를 보낸 뒤 손가락이 B 방향으로 돌기까지), `B start - A result s`(0보다 작으면 A 결과 전에 B를 시작), `verdicts`다.
- `verdicts`의 뜻

| verdict | 뜻 |
|---|---|
| `B waited for A's result` | A가 정상으로 끝난 뒤 B를 시작했다. 손 안에서도 차례를 지킨다 (b) |
| `A cut short` | A가 `aborted`/`canceled`로 끝났다. B가 A를 끊었다 (a) |
| `A ended at B's send` | A가 `succeeded`인데 B를 보낸 뒤 0.3 s 안에 끝났다. 끊긴 것일 수 있다 |
| `B started before A's result` | 손가락은 이미 B를 하는데 A 결과는 나중에 왔다. (a)와 같은 뜻 |
| `B refused` | B가 받아들여지지 않았거나 움직임 없이 `aborted`로 끝났다 (c) |
| `B no motion` | B가 할 일이 없었다(예: 아직 안 닫힌 손에 open) |

### 2-① overlap: 큐브 grasp 중에 open (취소 없이)

큐브가 손가락 사이 가운데에 서 있는지 본다. 손가락은 열려 있다.

T3:
```bash
DAY=$(date +%Y%m%d)
ros2 run fr3_husky_nn_policy gripper_latency_probe --side right --mode overlap --pair grasp-open \
  --delays 0.3 0.9 1.6 2.3 --cycles 3 --speeds 0.1 --force 30 --grasp-width 0.0 --epsilon 0.08 --open-width 0.08 \
  --out ~/jw_ws/src/fr3_husky/data/gripper_latency/${DAY}_O1_overlap_grasp_open_cube
```
→ 질문: `right gripper will run 12 grasp-open pairs (B sent while A runs, no cancel). ...` → `y`
→ 쌍 12개, 각각 앞에 `cycle -1 open ...` 한 줄(열어서 시작)
→ 끝에 표 4줄(delay 0.30 / 0.90 / 1.60 / 2.30)
- 2분 안에 끝난다. 한 쌍이 `(timeout)`으로 끝나면 손이 멈춘 것이다. "문제 생길 때"의 복구를 하고 이 시험을 다시 한다.

### 2-② cancel: 큐브 grasp를 취소하고 바로 open

T3:
```bash
DAY=$(date +%Y%m%d)
ros2 run fr3_husky_nn_policy gripper_latency_probe --side right --mode cancel --pair grasp-open \
  --delays 0.3 0.9 1.6 2.3 --cycles 3 --speeds 0.1 --force 30 --grasp-width 0.0 --epsilon 0.08 --open-width 0.08 \
  --out ~/jw_ws/src/fr3_husky/data/gripper_latency/${DAY}_C1_cancel_grasp_open_cube
```
→ 질문: `right gripper will run 12 grasp-open pairs (A cancelled, then B). ...` → `y`
→ A는 `canceled`로 끝나야 한다. delay 0.9에서는 손가락이 닫히다 멈춘 자리에서 열린다.

### 2-③ overlap: open 중에 다시 grasp

손을 닫았다 여는 중에 다시 닫으라고 하는 경우다(정책이 놓으려다 마음을 바꿈). 시작할 때 probe가 큐브를 먼저 쥔다.

T3:
```bash
DAY=$(date +%Y%m%d)
ros2 run fr3_husky_nn_policy gripper_latency_probe --side right --mode overlap --pair open-grasp \
  --delays 0.3 0.7 1.0 1.4 --cycles 3 --speeds 0.1 --force 30 --grasp-width 0.0 --epsilon 0.08 --open-width 0.08 \
  --out ~/jw_ws/src/fr3_husky/data/gripper_latency/${DAY}_O2_overlap_open_grasp_cube
```
→ 질문: `right gripper will run 12 open-grasp pairs (B sent while A runs, no cancel). ...` → `y`
→ 쌍마다 앞에 `cycle -1 grasp ...` 한 줄(쥐어서 시작), 끝나면 손이 큐브를 쥐고 있다.

T2 (다음 시험 전에 열기):
```bash
ros2 action send_goal /right_franka_gripper/move franka_msgs/action/Move "{width: 0.08, speed: 0.1}"
```

### 2-④ random(노드 규칙): 무작위 요청 120 s

정책처럼 20 Hz로 열기/닫기 요청을 무작위로 바꾸고, pick-place 노드와 같은 규칙(한 번에 goal 하나, 결과 뒤에 마지막 요청)으로 보낸다. 이것을 5070에서 sim 그리퍼에 그대로 재생한다.

T3:
```bash
DAY=$(date +%Y%m%d)
ros2 run fr3_husky_nn_policy gripper_latency_probe --side right --mode random --queue latest --duration 120 --seed 1 \
  --speeds 0.1 --force 30 --grasp-width 0.0 --epsilon 0.08 --open-width 0.08 \
  --out ~/jw_ws/src/fr3_husky/data/gripper_latency/${DAY}_R1_random_latest_cube
```
→ 질문: `right gripper will open/close at random for 120 s (queue latest). ...` → `y`
→ 끝 줄: `run ...: queue latest, 약 100–130 request changes, 약 35–55 goals (succeeded ...); 0 sent while another goal ran`
- 마지막 `0 sent while another goal ran`이 노드 규칙대로 보냈다는 뜻이다.

### 2-⑤ (선택) random(바로 보내기): 60 s

**2-①의 T1에 `[ERROR]`가 없고, 2-① 표에 `(timeout)`이 없을 때만 한다.** 요청이 바뀔 때마다 앞 goal이 끝났는지 보지 않고 바로 보낸다. 노드 규칙을 바꾸면 실물에서 생길 일이다.

T3:
```bash
DAY=$(date +%Y%m%d)
ros2 run fr3_husky_nn_policy gripper_latency_probe --side right --mode random --queue preempt --duration 60 --seed 2 \
  --speeds 0.1 --force 30 --grasp-width 0.0 --epsilon 0.08 --open-width 0.08 \
  --out ~/jw_ws/src/fr3_husky/data/gripper_latency/${DAY}_R2_random_preempt_cube
```
→ 끝 줄의 `... sent while another goal ran: previous goal ended ...`가 앞 goal이 어떻게 끝났는지다(`aborted`가 많으면 끊긴 것).

### 2-⑥ 큐브 빼고: overlap 빈손 grasp 중에 open

**큐브를 손가락 사이에서 x 방향으로 빼내 책상 밖에 둔다**(손가락은 열려 있다). 빈손 grasp는 약 1.9 s에 결과가 오므로 delay를 조금 당긴다.

T3:
```bash
DAY=$(date +%Y%m%d)
ros2 run fr3_husky_nn_policy gripper_latency_probe --side right --mode overlap --pair grasp-open \
  --delays 0.3 0.9 1.4 1.8 --cycles 3 --speeds 0.1 --force 30 --grasp-width 0.0 --epsilon 0.08 --open-width 0.08 \
  --out ~/jw_ws/src/fr3_husky/data/gripper_latency/${DAY}_O3_overlap_grasp_open_empty
```
→ 질문에 `y`. 손가락끼리 닿을 때까지 닫힌다.

### 2-⑦ (선택) 빈손 속도 0.2 m/s

노드는 0.1 m/s로 보낸다. Franka Hand 사양은 손가락 하나 50 mm/s(폭 0.1 m/s)다. 0.2를 줘도 0.1로 잘리는지 본다. 큐브는 빠져 있다.

T3:
```bash
DAY=$(date +%Y%m%d)
ros2 run fr3_husky_nn_policy gripper_latency_probe --side right --cycles 3 --speeds 0.1 0.2 --force 30 \
  --grasp-width 0.0 --epsilon 0.08 --open-width 0.08 \
  --out ~/jw_ws/src/fr3_husky/data/gripper_latency/${DAY}_S1_speed_empty
```
→ 끝 표의 `speed m/s` 열: 0.100 줄과 0.200 줄. 0.200 줄의 값이 약 0.10이면 0.1이 최대다.

### 2-⑧ 끝: 열고, W2 → W1 → R0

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

overlap·cancel은 delay마다 표의 `verdicts`를 그대로 옮겨 적는다.

| 시험 | delay 0.3 | delay 0.9 (2-③ 0.7) | delay 1.6 (2-③ 1.0, 2-⑥ 1.4) | delay 2.3 (2-③ 1.4, 2-⑥ 1.8) | T1 에러 줄 |
|---|---|---|---|---|---|
| 2-① overlap 큐브 grasp→open | | | | | |
| 2-② cancel 큐브 grasp→open | | | | | |
| 2-③ overlap 큐브 open→grasp | | | | | |
| 2-⑥ overlap 빈손 grasp→open | | | | | |

| 시험 | 끝 줄 |
|---|---|
| 2-④ random latest | |
| 2-⑤ random preempt (선택) | |
| 2-⑦ 속도 0.2 (선택) | 0.200 줄의 speed m/s: |

### 결과 읽는 법 (2-①의 delay 1.6·2.3이 핵심: 큐브를 쥔 뒤 결과를 기다리는 동안 open)

| 2-① delay 1.6·2.3 | 뜻 | 다음 (5070) |
|---|---|---|
| `A cut short` / `A ended at B's send` / `B started before A's result`가 대부분, T1 에러 없음 | (a) 손이 새 명령으로 앞 명령을 끊는다 | 노드에 "바로 보내기" 옵션을 넣고, sim 그리퍼에 같은 모델을 넣어 지금 정책(7998)을 재학습 없이 평가한다 |
| `B waited for A's result`가 대부분 | (b) 손이 차례를 지킨다 | 지금 노드 규칙과 결과가 같다. 2-②(cancel)의 B onset이 짧으면 "취소 후 보내기"만 후보로 남는다 |
| `B refused`가 있거나 T1에 에러 | (c) 겹쳐 보내면 안 된다 | 지금 규칙이 맞다. 2-②로 취소 후 보내기만 본다 |

2-②(cancel)에서 볼 것
- `A status`가 `canceled`이고 `B onset s`가 2-①의 정상 open 시작(약 0.6–0.8 s)과 비슷하면, 취소 후 바로 보내는 데 추가 비용이 없다.
- `B onset s`가 1 s를 넘으면 stop 자체가 시간을 먹는다.

## 3. 5070으로 옮기기

ssh 연결을 하나 열어 둔다(비밀번호 한 번, 30분 유지).

```bash
ssh -p 50020 -o ControlMaster=auto -o ControlPath=$HOME/.ssh/cm-%r@%h:%p -o ControlPersist=30m dyros@147.46.148.135 echo ok
```
→ `ok`

오늘 probe 결과와 launch 로그(그리퍼 서버가 남긴 `Received ... request`, 에러 줄)를 보낸다.

```bash
DAY=$(date +%Y%m%d); RD=$(date +%Y-%m-%d); D=dyros@147.46.148.135
S="ssh -p 50020 -o ControlPath=$HOME/.ssh/cm-%r@%h:%p"
E=/home/dyros/etri_ws/src/fr3_husky_etri/data
cd ~/jw_ws/src/fr3_husky
$S $D "mkdir -p $E/gripper_latency $E/ros_logs/gripper_overlap_${DAY}"
rsync -av -e "$S" data/gripper_latency/${DAY}_* $D:$E/gripper_latency/
rsync -av -e "$S" ~/.ros/log/${RD}-* $D:$E/ros_logs/gripper_overlap_${DAY}/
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
| T3: `error: argument --mode: invalid choice` 또는 `unrecognized arguments: --mode` | 0절의 pull·빌드가 안 됐다. 0절을 다시 하고 `source ~/jw_ws/install/setup.bash`를 한다 |
| 한 쌍이 `(timeout)`으로 끝남 | 손이 멈췄다. T2에서 `ros2 service call /right_franka_gripper/stop std_srvs/srv/Trigger {}` → `ros2 action send_goal /right_franka_gripper/move franka_msgs/action/Move "{width: 0.08, speed: 0.1}"`. 그래도 안 되면 `ros2 action send_goal /right_franka_gripper/homing franka_msgs/action/Homing {}`. 그 뒤 그 시험을 처음부터 다시 한다(새 폴더가 생긴다). 처음 것도 지우지 않는다 |
| T1에 `[right_franka_gripper]` 이름으로 `[ERROR]` 줄이 나옴 | 줄을 복사해 기록 표에 적는다(결과다). 다음 시험 전에 위의 stop → move 열기를 한 번 한다. homing이 필요할 만큼 멈췄으면 2-⑤(바로 보내기)는 하지 않는다 |
| W3에서 손가락 끝이 책상에 닿음 / 1 cm보다 가까움 | W2 블록으로 올린다. 책상 윗면이 base z 0.345인지, 75 cm 책상인지 본다 |
| 큐브가 쓰러졌거나 한쪽 패드에 붙음 | 열린 상태에서 다시 가운데 세운다. 시험 도중이면 끝나고 그 시험을 다시 한다 |
| 1-⑤ 쥔 폭이 0.0205–0.0240 밖 | 큐브를 다시 가운데 세우고 다시 쥔다. 계속 밖이면 손끝·큐브를 사진으로 남기고 2절을 그대로 한다(결과에는 영향이 작다) |

## 분석 다시 돌리기 (로봇 PC)

```bash
D=~/jw_ws/src/fr3_husky/data/gripper_latency/$(date +%Y%m%d)_O1_overlap_grasp_open_cube
ros2 run fr3_husky_nn_policy gripper_latency_probe --analyze $D/$(ls $D | tail -n 1)
```
- overlap·cancel 폴더에는 `pairs.csv`(쌍마다 상태·시각·verdict), random 폴더에는 `random_goals.csv`와 `requests.csv`(20 Hz 요청)가 생긴다. `widths.csv`는 받은 폭 전부, `events.csv`는 goal마다 send·accept·result·cancel 시각(ns)과 상태다.

## 변경 기록

- 261208: 처음 씀. 노드의 "결과까지 기다림" 규칙의 근거를 재는 절차(overlap / cancel / open 중 grasp / 빈손), sim 재생 검증용 무작위 요청(노드 규칙), 선택으로 바로 보내기·속도 0.2.
- 261208 (2): 0절에 큐브 세션 2차와 어느 쪽을 먼저 해도 되게 pull 출력(`Already up to date.`)을 적었다.
