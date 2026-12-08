# Franka Hand 그리퍼 실물 결과: 실행 중 새 명령(겹침)과 sim 재생 검증 (2026-12-08 실험·분석)

## 한눈에 보기

실험 절차는 [franka_gripper_overlap_probe_experi_step.md](franka_gripper_overlap_probe_experi_step.md)(저녁, 겹침 probe)와 [franka_gripper_grasp_width_probe_experi_step.md](franka_gripper_grasp_width_probe_experi_step.md)(오전, G0–G4)다. 이 문서는 두 세션의 결과와, 그 데이터로 sim 그리퍼 모델을 검증한 결과다.
- 묻고 싶었던 것: ① 그리퍼가 일하는 중에 새 명령을 받으면 손은 어떻게 하는가(노드의 "결과 뒤 마지막 요청" 규칙이 맞는가), ② sim 그리퍼 모델이 실물 명령 흐름을 그대로 재현하는가.
- 손끝: 오른손 UMI 팁. **11-09에는 팁에 패드가 붙어 있었고, 12-08은 패드를 뗀 상태다.** 앞으로 실물 기준은 12-08 팁이다.

| # | 결론 | 근거 |
|---|---|---|
| 1 | **패드를 뗀 뒤 손가락이 멈춘 뒤 결과까지가 길어졌다.** 움직이기 시작하는 시점은 그대로다. | 큐브 쥐기 send→result 11-09 2.05–2.17 s → 12-08 2.70–2.76 s, 열기 1.22–1.28 → 1.40–1.56 s, 움직임 시작 0.71–0.75 s(11-09 0.55–0.66). 쥔 폭 47.0 → 41.7 mm (1절) |
| 2 | **sim 그리퍼를 12-08 팁에 맞췄고, 재생으로 확인했다.** 기존 sim(11-09 모델)은 12-08 쥐기를 하나도 재현하지 못했다. | 실물이 sim p5–p95 안: 오전 쥐기 0/40 → 38/40, 열기 11/40 → 40/40, 저녁 R1 쥐기 0/25 → 24/25, 열기 17/24 → 23/24 (2절) |
| 3 | **노드 큐 규칙은 sim과 같다.** 같은 요청 흐름에서 같은 goal이 같은 시각에 나간다. | goal 수가 같은 env 94–100 %, 보내는 시각 차이 p50 0–0.1 s. R1(노드 규칙 120 s): 49 goal 모두 성공, 실행 중 보낸 goal 0 (2절) |
| 4 | **실행 중에 반대 명령을 보내면 손은 앞 명령을 대개 끊지만, 새 동작은 정상보다 빨리 시작하지 않는다.** 결과를 기다리는 중이면 대개 그 결과를 기다린다. | 새 동작 시작(B 보낸 뒤): 앞 명령이 움직이기 전이면 1.3–1.5 s(앞 동작이 먼저 진행됨), 움직이는 중이면 0.7–1.3 s, 결과 대기 중이면 앞 결과 + 0.1–0.75 s. 정상 시작은 0.71–0.75 s (3절) |
| 5 | **"바로 보내기"(preempt)로 바꿀 이유가 없다.** 빨라지는 것은 0.5 s 이하이고, 정책이 배운 타이밍이 깨진다. | 쥐는 중(1.6 s)에 보낸 열기: 바로 보내기 2.72–3.53 s(중앙 2.99) 대 노드 규칙 약 3.45 s. R2(바로 보내기 60 s): 59 goal 중 40 aborted, 새 goal 시작 1.27 s (4절) |
| 6 | **cancel은 쓰지 않는다.** 취소하면 그리퍼 노드가 죽을 수 있다(서버 버그). | `gripper_->stop()`이 try/catch 밖이라 `franka::CommandException`("Command aborted!")으로 프로세스 종료(exit −6). C1 0.3 s에서도 B open 3개 중 2개 aborted (5절) |
| 7 | **손가락 속도는 0.1 m/s가 상한이다.** | 0.2 m/s를 명령해도 실제 0.099–0.117 m/s, 결과 시간도 같다 (6절) |
| 8 | **배포 후보는 12-08 팁에서도 된다. 재학습은 필요 없다.** | 12-08 팁 모델 sim(128 env): ft42 7998 125, ft43 7998 124, FastOnset 9997 127, ft42 더 느린 그리퍼 125 (7절) |

**바뀐 것(코드):**
- dual_fr3_lab: 평가용 task `...-RealRange-SettleDR-Tip1208-Play-v0`(38D)와 `-PrevAct-Tip1208-Play-v0`, `-NoElapsed-Tip1208-Play-v0`(37D)를 만들었다. 평가 도구 옵션 없이 12-08 팁 모델로 평가한다. 학습 DR은 그대로다.
- dual_fr3_lab: 평가 도구 `--free_settle`, 재생 도구 `scripts/tools/gripper_replay.py`·`gripper_replay_sim.py`, 그림 `scripts/tools/plot_gripper_overlap.py`.
- 노드·로봇 PC: 바꾼 것 없음. 노드 규칙을 그대로 쓰고 cancel을 쓰지 않는다.

---

## 0. 데이터와 방법

| 항목 | 값 |
|---|---|
| 손 | 오른손 Franka Hand, UMI 팁(패드 없음), 쥐는 힘 30 N, 속도 0.1 m/s, grasp 목표 폭 0.0 / ε 0.08 |
| 자세 | W3: 오른팔 `0.5236 -0.2868 0.0 -2.0183 0.0 1.7316 0.7854`, UMI TCP base (0.47, −0.215, 0.395) = 책상 위에 선 큐브 중심. 팔은 움직이지 않고 손만 열고 닫는다 |
| 큐브 | 50 × 50 × 100 mm, 90 g, 손가락 사이에 세워 둠 |
| 데이터 | `data/gripper_latency/20261208_{G0..G4}_*`(오전), `20261208_{O1,C1,O2,R1,R2,O3,S1}_*`(저녁), launch 로그 `data/ros_logs/gripper_overlap_20261208/` |
| 11-09 비교 데이터 | `data/gripper_latency/2026110{8,9}_*`(probe 4회), `data/dual_fr3_pick_place_cube/20261109_*`(정책 세션 12개, trace 20 Hz) |
| 분석 | 로봇 PC `gripper_latency_probe --analyze`(pairs.csv, random_goals.csv), dual_fr3_lab `scripts/tools/gripper_replay.py`, `gripper_replay_sim.py`, `plot_gripper_overlap.py` (9절) |

| 저녁 시험 | 무엇 | 설정 |
|---|---|---|
| O1 | 큐브 grasp(A) 중에 open(B) | B를 A 뒤 0.3 / 0.9 / 1.6 / 2.3 s, 3회씩 |
| C1 | 큐브 grasp를 cancel하고 바로 open | 같은 시점. 0.9 s 첫 회에 노드가 죽음 |
| O2 | 큐브 open(A) 중에 grasp(B) | 0.3 / 0.7 / 1.0 / 1.4 s, 3회씩 |
| R1 | 무작위 요청 120 s, **노드 규칙**(결과 뒤 마지막 요청) | seed 1, 유지 시간 짧게 0.05–0.4 s / 길게 0.4–3.0 s 반반 |
| R2 | 무작위 요청 60 s, **바로 보내기**(요청이 바뀌면 즉시 새 goal) | seed 2 |
| O3 | 빈손 grasp(A) 중에 open(B) | 0.3 / 0.9 / 1.4 / 1.8 s, 3회씩. 큐브를 낀 채 잘못 시작한 첫 시도(쌍 0개)는 지웠다 |
| S1 | 빈손 속도 0.1 / 0.2 m/s | 3회씩 |

이 문서에서 쓰는 이름
- **A**: 먼저 보낸 goal. **B**: A가 끝나기 전에 보낸 반대 명령. **delay**: A를 보낸 뒤 B를 보내기까지.
- **시작(onset)**: 명령을 보낸 뒤 손가락이 움직이기 시작한 시각. 폭 값(약 0.27 s마다 바뀜)이 1 mm 넘게 변한 점을 0.1 m/s로 거꾸로 이어 구한다.
- **손가락이 B로 돈 시각**: 손가락이 B 방향으로 움직이기 시작한 시각. 그림에서는 A를 보낸 시각 기준이다.
- **send→result**: 노드가 goal을 보낸 뒤 서버 결과가 오기까지. 손가락이 멈춘 뒤 결과까지를 **settle**이라 부른다.

franka_gripper 서버는 goal마다 스레드를 따로 띄우고 명령 사이에 잠금이 없다. libfranka도 명령 번호로 응답을 찾아 동시 명령을 막지 않는다. 그래서 겹침 결과는 **Hand 펌웨어의 동작**이다.

---

## 1. 손끝: 11-09(패드) 대 12-08(패드 없음)

| 항목 | 11-09 (패드) | 12-08 오전 probe | 12-08 저녁 R1 | 기존 sim (11-09 모델) |
|---|---|---|---|---|
| 큐브 쥐기 send→result | 2.05–2.17 s | 2.76 s [2.42–3.57] | 2.70 s [2.52–2.86] | 2.10 s [1.75–2.40] |
| 열기 send→result | 1.22–1.28 s | 1.56 s [1.22–1.71] | 1.40 s [1.32–2.00] | 1.25 s [1.00–1.50] |
| 빈손 쥐기 send→result | 1.79 s (11-08) | 1.95 s [1.81–2.03] | — | 1.70 s |
| 움직임 시작 (관측) | 0.55–0.66 s | 0.73 s [0.56–0.87] | 0.71 / 0.75 s | 0.68 s |
| 50 mm 큐브 쥔 폭 | 47.0 mm | 41.7 mm | 41.5 mm | 48.0 mm |

중앙값 [최소–최대]. 오전과 저녁 두 세션이 같은 값을 냈다. 날마다 흔들리는 것이 아니라 손끝이 바뀐 결과로 본다.
- 패드가 없으면 손가락이 큐브에 한쪽 약 2.6 mm 더 들어간다. 정책이 보는 손가락 관측은 sim보다 한쪽 3.2 mm 작다.
- 결과가 늦게 오는 이유(Hand 안의 쥐기 판정)는 이 데이터로는 알 수 없다. 오전 G0–G3에서 grasp 목표 폭·ε를 바꿔도 막힌 grasp의 settle은 1.43–1.51 s로 같았다.
- 팁을 다시 바꾸면(패드를 붙이는 것 포함) 그리퍼 시간과 쥔 폭이 함께 바뀐다. 바꾸면 R1(2분)을 다시 돌려 sim 모델을 확인한다.

---

## 2. sim 재생 검증

실물 기록의 20 Hz 열기/닫기 요청을 그대로 sim 그리퍼(Isaac, 64 env = 지연 DR 64번 뽑기)에 넣고, 실물과 같은 방법으로 시작·send→result·결과 때 폭을 잰다. 큐브는 실물처럼 손가락 사이에 세워 둔다. 노드 큐(결과 뒤 마지막 요청)는 sim 그리퍼 action에 들어 있다.

**12-08 팁 그리퍼 모델(새 평가 기본값):** 시작 지연 0.3–1.1 s, 큐브에 막힌 settle 1.3–2.0 s, 목표 폭까지 간 멈춤(열기·빈손) settle 0.1–0.5 s, 쥔 손가락 관측 −3.2 mm. 기존 모델(11-09)은 시작 0.42–0.9 s, 막힌 settle 0.8–1.25 s, 멈춤 settle 0–0.2 s.

| 실물 (send→result) | 회수 | 기존 sim: 범위 안 / 아래 / 위 | 12-08 팁 모델: 범위 안 / 아래 / 위 |
|---|---|---|---|
| 12-08 오전 큐브 쥐기 | 40 | 0 / 0 / 40 | **38** / 0 / 2 |
| 12-08 오전 열기 | 40 | 11 / 0 / 29 | **40** / 0 / 0 |
| 12-08 저녁 R1 큐브 쥐기 | 25 | 0 / 0 / 25 | **24** / 0 / 1 |
| 12-08 저녁 R1 열기 | 24 | 17 / 0 / 7 | **23** / 0 / 1 |
| 11-09 정책 세션 큐브 쥐기 | 11 | 11 / 0 / 0 | 0 / 11 / 0 |
| 11-09 정책 세션 열기 | 14 | 13 / 0 / 0 | 13 / 0 / 0 |

범위 = 같은 명령의 sim p5–p95. 움직임 시작은 두 모델 모두 오전 probe의 95–100 %, 저녁 R1의 88–96 %가 범위 안이다. R1에서 범위 아래로 나온 것은 0.09 s처럼 물리적으로 너무 빠른 값으로, 측정이 튄 것으로 보인다. 11-09 쥐기가 12-08 모델에서 범위 아래로 나오는 것은 손끝이 달라서다.

**노드 큐 확인(11-09 정책 세션 12개 + 12-08 probe):** 같은 요청 흐름에서 sim이 보낸 goal 수가 실물과 같은 env가 94–100 %, 보내는 시각 차이가 p50 0–0.1 s, p95 0.2–0.48 s다(probe는 100 %, p95 0.05 s 이하).

![재생: 실물 명령을 기존 sim 모델(11-09)에 넣었을 때. 막대 = sim p5–p95, 세로선 = sim 중앙값, 점 = 실물. 왼쪽부터 움직임 시작, send→result, 결과 때 폭](figures/franka_gripper_1208_replay_1109model.png)

![재생: 12-08 팁 모델. 12-08 쥐기·열기가 범위 안으로 들어온다](figures/franka_gripper_1208_replay_tip1208.png)

---

## 3. 실행 중에 새 명령을 보내면

| 시험 | B delay | A 결과 | B 시작 (B 보낸 뒤) | 판정 |
|---|---|---|---|---|
| O1 큐브 grasp → open | 0.3 s | aborted 3 | 1.39 s | 앞 동작(닫기)이 16–29 mm(큐브까지) 간 뒤 연다 |
| | 0.9 s | aborted 3 | 0.71 s (1회 1.87) | 닫는 중이면 정상 시간에 돈다 |
| | 1.6 s | succeeded 2 / aborted 1 | 1.39 s | 2회는 A 결과 전에 열기 시작 |
| | 2.3 s | succeeded 3 | 1.05 s | A 결과를 기다림 (A 결과 + 0.09–0.65 s) |
| O2 큐브 open → grasp | 0.3 s | aborted 3 | 1.28 s | 앞 동작(열기)이 11–26 mm 간 뒤 닫는다 |
| | 0.7 s | aborted 2 / succeeded 1 | 1.13 s | |
| | 1.0 s | succeeded 2 / aborted 1 | 1.17 s | 대개 A 결과 + 약 0.6 s |
| | 1.4 s | succeeded 3 | 0.76 s | A가 B 보낼 때 막 끝남 |
| O3 빈손 grasp → open | 0.3 s | aborted 3 | 1.49 s | 앞 동작이 25–75 mm 간 뒤 연다 |
| | 0.9 s | aborted 3 | 1.25 s | |
| | 1.4 s | succeeded 2 / aborted 1 | 1.19 s | |
| | 1.8 s | succeeded 3 | 0.70 s | A가 B 보낼 때 막 끝남 |

B 시작은 3회 중앙값. 모든 쌍에서 B는 받아들여졌고(거부 0) 서버 에러도 없었다.

정리하면:
- **앞 명령이 아직 움직이기 전**(보낸 뒤 0.3 s)에 반대 명령을 보내면, 앞 명령의 동작이 그대로 시작해 진행된다. 손가락은 A를 보낸 뒤 1.5–2.2 s에야 B로 돈다. A의 결과는 aborted로 온다.
- **앞 명령이 움직이는 중**이면 B는 거의 정상 시간(0.7 s)에 시작한다. 빈손은 0.9–1.3 s로 조금 늦다.
- **앞 명령이 결과를 기다리는 중**(쥔 뒤 settle)이면 대개 그 결과를 기다리거나(A succeeded), 결과 직전에 B를 시작한다.
- B 시작은 가장 빨라도 0.65 s로, 정상 시작(R1 중앙 0.71–0.75 s)과 같은 수준이다. "새 명령이 앞 명령을 정상보다 빨리 덮어쓴다"는 동작은 없다.

![겹침 probe 폭 기록: 행 = O1(큐브 grasp→open), O3(빈손 grasp→open), O2(큐브 open→grasp), 열 = B delay. 검은 선 = 손가락 폭(3회), 주황 점선 = B 보냄, 파란 점 = A 결과, 주황 네모 = B 결과](figures/franka_gripper_1208_overlap_traces.png)

![손가락이 B로 돈 시각(A 보낸 뒤) 대 B를 보낸 시각. 점선 = B 보냄 + 0.72 s(R1의 정상 시작). 거의 모든 점이 점선 위(같거나 늦음)](figures/franka_gripper_1208_overlap_turn_time.png)

---

## 4. 노드 규칙 대 바로 보내기

| 시험 | 요청 변화 | goal | 결과 | 실행 중 보낸 goal | 시작 (중앙) | send→result (중앙) |
|---|---|---|---|---|---|---|
| R1 노드 규칙 (120 s) | 117 | 49 | 모두 succeeded | 0 | 쥐기 0.71 s / 열기 0.75 s | 쥐기 2.70 s / 열기 1.40 s |
| R2 바로 보내기 (60 s) | 59 | 59 | aborted 40, succeeded 19 | 46 | 쥐기 0.97 s / 열기 1.02 s, 실행 중 보낸 것은 1.27 s | 쥐기 2.44 s / 열기 2.22 s |

R2에서 실행 중에 보낸 46개 중 앞 goal은 aborted 35, succeeded 11이었다. 앞 goal의 결과는 새 goal을 보낸 뒤 2.05 s(중앙)에 왔다. 노드는 죽지 않았다.

**정책에서 문제가 되는 경우는 큐브를 쥔 뒤 settle 동안 열기를 요청하는 경우다.** 11-09 실물 정책은 grasp를 보낸 뒤 1.16–1.32 s에 열기를 요청했다. 그 열기는 grasp 결과 뒤에 나가 2.26 s에 보내졌다. 정책은 이 대기를 알고 운반 중에 미리 열기를 요청한다.
- 노드 규칙: 열기는 grasp 결과(12-08 팁 2.70 s) 뒤에 나가고, 손가락은 grasp를 보낸 뒤 약 3.45 s에 연다.
- 바로 보내기: O1 1.6 s 쌍에서 손가락은 grasp를 보낸 뒤 2.72–3.53 s(중앙 2.99 s)에 열었다. 빨라지는 것은 0.5 s 이하이고, 운반 중에 미리 요청한 열기가 그만큼 일찍 실행된다. 정책이 배운 타이밍과 다르다.

→ 노드는 지금 규칙을 쓴다. sim에도 "덮어쓰기" 모델을 넣지 않는다.

---

## 5. cancel: 그리퍼 노드가 죽는다

C1 0.9 s 첫 회(로봇 PC 시계 21:08)에 오른손 그리퍼 노드가 죽었다.

```
[franka_gripper_node-10] terminate called after throwing an instance of 'franka::CommandException'
[franka_gripper_node-10]   what():  libfranka gripper: Command aborted!
[ERROR] [franka_gripper_node-10]: process has died [pid 250302, exit code -6, ...]
```

원인은 `franka_ros2/franka_gripper`의 goal 실행 함수다(5070의 같은 코드 기준 `include/franka_gripper/gripper_action_server.hpp` 162–163행, `src/gripper_action_server.cpp` 221–222행).

```cpp
if (goal_handle->is_canceling()) {
  gripper_->stop();          // try/catch 밖: 새 move가 stop을 끊으면 CommandException
  auto result = result_future.get();
```

grasp, stop, 새 move가 서로 끊으면서 stop이 던진 예외를 아무도 잡지 않아 프로세스가 종료된다. 노드가 죽기 전 0.3 s 3회도 B(open) 2개가 aborted였고, 성공한 1개는 3.8 s 걸렸다. 노드가 없던 동안의 쌍(0.9 s 나머지, 1.6 s)은 무효다.
- cancel을 쓰려면 `stop()`을 try/catch로 감싸는 패치가 필요하다. 지금은 cancel을 쓰지 않으므로 패치하지 않았다.

참고: 12-08의 모든 launch에서 왼손 그리퍼 노드는 `Connection to FCI refused`로 시작하자마자 죽었다(오른손 시험과는 무관). 왼손 그리퍼를 쓰는 작업 전에는 왼팔 Desk의 FCI 상태를 확인한다.

---

## 6. 손가락 속도

| 명령 | 속도 명령 | 실제 속도 | send→result |
|---|---|---|---|
| 빈손 grasp | 0.1 m/s | 0.115 m/s | 1.90 s |
| | 0.2 m/s | 0.099 m/s | 1.95 s |
| open | 0.1 m/s | 0.100 m/s | 1.87 s |
| | 0.2 m/s | 0.117 m/s | 1.67 s |

3회 중앙값, 속도는 두 손가락 폭의 변화율. 0.1 m/s가 상한이고, 속도를 올려 시간을 줄일 수는 없다. 이 run의 폭 값은 284 ms(p95 392 ms)마다 바뀌었다. sim의 폭 관측 유지 0.2–0.35 s와 비슷하다.

---

## 7. 배포 후보 평가 (sim, 12-08 팁 모델)

`...-RealRange-SettleDR-Tip1208-Play-v0`, 128 env, seed 42, 실물 범위(시작·목표 자리)와 실측 비전 지연·끊김 포함.

| 정책 | 성공 /128 | 비고 |
|---|---|---|
| Tight15 ft42 model_7998 (실물 1순위) | **125** | 11-09 모델에서 125 |
| Tight15 ft43 model_7998 | 124 | |
| FastOnset model_9997 | 127 | 쥘 때 큐브 기울기 10–16°(ft42 3°), 손가락-책상 접촉이 많다 |
| ft42, 더 느린 그리퍼 (막힌 settle 1.5–2.5, 멈춤 settle 0.3–0.7 s) | 125 | |
| ft42, 팔 11-17 토크 sysID (armature·마찰·점성) | 124 | sim 팔 마찰은 0.2 Nm, 실측은 0.56–1.13 Nm |
| ft42, 팔 sysID 마찰 ×1.5 / ×2.0 | 128 / 126 | |

128 env 한 번의 차이(±2–3)는 seed 잡음 수준이다. 팔 마찰을 실측(이상)으로 바꿔도 떨어지지 않는다. 재학습 없이 ft42를 그대로 쓴다. 실물 세션 2([dual_fr3_cube_inflight_session_experi_step.md](dual_fr3_cube_inflight_session_experi_step.md))의 정책은 바뀌지 않는다.

---

## 8. 남은 것

- **학습 DR.** 학습 DR(막힌 settle 0.1–1.25 s, 멈춤 settle 0–0.2 s)은 12-08 팁을 덮지 않는다. 배포 후보가 12-08 팁에서도 되므로 급하지 않다. 다음 학습에서 어떻게 넓힐지는 따로 정한다.
- **cancel 패치.** cancel이 필요해지면 franka_gripper `stop()`을 try/catch로 감싸고 C1을 다시 한다.
- **비전 보정.** 정책 세션은 카메라 재보정 뒤 세션 2 절차서 1절부터 한다.

---

## 9. 다시 돌리기

로봇 PC, 쌍·goal 표 다시 만들기:
```bash
cd ~/jw_ws/src/fr3_husky
ros2 run fr3_husky_nn_policy gripper_latency_probe --analyze data/gripper_latency/20261208_O1_overlap_grasp_open_cube/20261208_210657_KST
```

5070(dual_fr3_lab), 재생 검증:
```bash
cd ~/dual_fr3_lab
PY=~/anaconda3/envs/isaac_601_300b2/bin/python
E=~/etri_ws/src/fr3_husky_etri/data
$PY scripts/tools/gripper_replay.py extract $E/gripper_latency/2026110[89]_* $E/gripper_latency/20261208_G*/* \
  $E/dual_fr3_pick_place_cube/20261109_* --out logs/gripper_replay/1208/timelines.json
$PY scripts/tools/gripper_replay_sim.py --headless --timelines logs/gripper_replay/1208/timelines.json \
  --out logs/gripper_replay/1208/sim_tip1208.npz --label "12-08 tips" --delay 0.3 1.1 --settle 1.3 2.0 --free_settle 0.1 0.5
$PY scripts/tools/gripper_replay.py compare --timelines logs/gripper_replay/1208/timelines.json \
  --sim logs/gripper_replay/1208/sim_tip1208.npz --out logs/gripper_replay/1208/tip1208
```
저녁 R1은 `extract $E/gripper_latency/20261208_R1_random_latest_cube/20261208_211551_KST`로 따로 뽑았다(`logs/gripper_replay/1208pm/`). 바로 보내기(R2)와 겹침 시험은 sim이 모델링하지 않는 규칙이라 extract가 건너뛴다.

5070, 겹침 그림:
```bash
$PY scripts/tools/plot_gripper_overlap.py $E/gripper_latency docs/figures_tmp --day 20261208
```

5070, 정책 평가(12-08 팁):
```bash
$PY scripts/tools/eval_dual_fr3_pick_place_grasp.py --headless --num_envs 128 --seed 42 --keep_terminations \
  --task Isaac-PickPlace-Cube-DualFR3-UMI-Curriculum-NoNear-NoTilt-GripperRealRamp-InFlightRep-RealRange-SettleDR-Tip1208-Play-v0 \
  --checkpoint logs/rsl_rl/dual_fr3_pick_place_cube_curriculum_realrange_settledr/2026-12-08_08-27-43_settledr_tight15_ft42_5070/model_7998.pt
```

---

## 변경 기록

- 261208: 처음 씀. 12-08 오전 G0–G4와 저녁 겹침 probe(O1·C1·O2·R1·R2·O3·S1) 결과, 11-09 대 12-08 손끝, sim 재생 검증, 12-08 팁 그리퍼 모델과 배포 후보 평가.
