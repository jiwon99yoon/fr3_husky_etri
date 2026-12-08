# 위치 제어 조사·분석: 추종기, Franka K, 다른 로봇·논문

updated : 261130

2026-11-30 작성. 위치 모드(20 Hz 정책 목표 → 1 kHz 추종기 → Franka 관절 임피던스)에서 보인 떨림이 추종기 탓인지 Franka 내부 강성 K 탓인지 나누고, 다른 위치 제어 로봇과 논문이 K를 어떻게 다루는지 정리한다. 끝에 실로봇에서 할 것(토크 모드 추론, 위치 모드 K 추정)을 적는다.

## 요약

- **11-17 실물의 자유 공간 떨림("툭툭·덜덜")은 추종기가 만든 명령이 원인이었다.** K는 그 명령을 걸러 주지 않고 그대로 따라 했을 뿐이다. 20 Hz 대역 가속도가 추종기 출력에 이미 있었고(5.00 rad/s²), 실측(4.11)과 거의 같았다.
- 추종기를 고친 뒤(11-17 밤) 4.11 → 1.74로 줄었지만 토크 모드(0.84)의 2배가 남아 있다. 선형 보간이 50 ms마다 속도 계단을 만들기 때문이다.
- **같은 q_d를 유지할 때는 떨지 않는다.** 위치 모드 hold의 q 변동은 0.04 mrad로 토크 모드(0.34 mrad)보다 작다.
- **sim 위치 정책이 접촉 중에 보이는 10 Hz 떨림은 다른 현상이다.** 정책과 강한 K 사이 고리의 이득이 원인이고, 고칠 곳은 K와 정책 주기다.
- **K를 사용자에게 여는 것은 Franka뿐이다.** UR·RB는 내부 강성을 열지 않고, 궤적 층(UR `lookahead_time`·`gain`)으로 매끄럽게 만든다. 우리 추종기가 그 층에 해당한다.
- **논문들도 같은 방향이다.** 강한 관절 위치 제어는 sim2real이 나쁘고, 주된 실패는 고주파 진동이다. 해결책은 강성 낮추기, 정책 주기 낮추기, 필터다. Tune to Learn(RSS 2026, FR3)은 stiff 이득이 SysID 오차는 가장 작은데 transfer는 가장 나쁘다고 보고했다.
- **sim 액추에이터가 모드마다 다르다(12-08).** 토크 모드는 explicit PD로, 실물 C++과 같은 이산 식이다. 위치 모드는 implicit drive로, 펌웨어 임피던스이고 K3000을 100 Hz에서도 버틴다. implicit의 `applied_torque`는 Isaac Lab이 다시 계산한 추정값이라 위치 모드 sim의 토크 벌점·지표는 근사다(움직일 때 K·q̇·Δt 정도). 자세한 것은 dual_fr3_lab `docs/dual_fr3_joint_dynamics.md` 1.3절.
- **실로봇에서 할 것.**
  - 토크 모드: 정책 5개 비교([dual_fr3_box_torque_eval_experi_step.md](dual_fr3_box_torque_eval_experi_step.md))
  - 위치 모드: K 넣기(K-0) → 손으로 밀어 K 추정(K-1) → 누르기(K-2) → K 낮추기 sweep(K-3) ([8절](#8-실로봇에서-할-것))

## 1. 질문

1. 정책은 비전 때문에 20 Hz로 돈다. 이 목표가 1 kHz 추종기를 거쳐 Franka로 갈 때, 추종기가 잘 짜여 있는가?
2. Franka 위치 모드는 내부 K가 커서 너무 잘 따라간다. 추종기가 같은 q_d를 계속 넣을 때 오히려 진동하는 것 아닌가?
3. 11-17 실물에서 접촉 없이 떨린 것은 추종기 문제였나, K가 커서였나?
4. 다른 위치 제어 로봇(UR, RB)과 논문은 K를 어떻게 두는가?

## 2. 11-17 자유 공간 떨림: 추종기인가 K인가

**데이터.** 오른팔 한 팔, 박스와 접촉 없음.
- 토크 모드 sweep: `data/fr3_command_response_right_20261117/probe_runs/261117_184649_right_torque_default`
- 위치 모드, 첫 추종기(11-17 오후): `data/fr3_command_response_right_20261117/probe_runs/261117_190712_right_position_default`
- 위치 모드, 수정 추종기(11-17 밤, 017c298·6033a40): `data/fr3_command_response_right_20261117_night/probe_runs/261117_223648_right_position_default`
- hold: 같은 폴더들의 `*_hold*`

**방법.**
- j2 1 Hz 사인 구간의 관절 가속도에서 20·40·60 Hz 대역(±2 Hz)만 남기고 RMS를 낸다. 50 ms 정책 주기의 고조파이고, 11-17 오후 README에 적힌 "툭툭 끊기고 덜덜" 소리의 성분이다.
- **실측:** probe CSV의 관절 속도를 1 kHz로 다시 뽑아 미분한다.
- **추종기 출력:** 같은 20 Hz 목표를 같은 tick에 torch 추종기(dual_fr3_lab `fr3_position_tracker.py`, C++과 최대 2e-9 rad 차이)에 넣어 1 kHz 명령을 다시 만들고, 두 번 미분한다.
  - 첫 추종기는 지금 코드에서 wp 50, 보간 없음으로 근사했다.
  - 수정 추종기는 실물과 같은 코드다.
- 재현: dual_fr3_lab에서 `python scripts/tools/analyze_position_jitter_bands.py`

**결과 (j2 1 Hz 사인, 20·40·60 Hz 대역 가속도 RMS, rad/s²)**

| | 추종기 출력 | 실측 q |
|---|---|---|
| 토크 모드 (PD Kp 80, Kd 4) | — | 0.84 |
| 위치 모드, 첫 추종기 (목표마다 가서 멈춤, wp 50) | 5.00 | 4.11 |
| 위치 모드, 수정 추종기 (50 ms 직선 + 속도 FF, wp 20) | 1.38 | 1.74 |

**hold (목표가 일정할 때)**

| | 길이 | 목표 변화 | q 변동 최대 (peak-to-peak) | 관절 속도 RMS 최대 |
|---|---|---|---|---|
| 토크 모드 H1 | 3 s | 0 | 0.343 mrad (j3) | 0.0009 rad/s |
| 위치 모드, 첫 추종기 | 10 s | 0 | 0.046 mrad (j3) | 0.0008 rad/s |
| 위치 모드, 수정 추종기 | 10 s | 0 | 0.038 mrad (j3) | 0.0008 rad/s |

**해석**
- **떨림은 명령에 이미 들어 있었다.** 첫 추종기는 목표마다 가서 멈췄기 때문에 50 ms마다 섰다 갔다 했다. 추종기 출력의 20 Hz 대역(5.00)이 실측(4.11)과 거의 같다.
- **K는 원인이 아니라 걸러 주지 않는 쪽이다.** 위치 모드에서 로봇은 q_d를 2~3 ms 늦게, 이득 1.00으로 따라간다(11-17 밤 README). 그래서 명령의 계단을 그대로 재현한다. 토크 모드는 Kp 80과 팔 관성이 저역 필터가 되어, 같은 20 Hz 계단 목표를 받아도 0.84로 작다.
- **수정 추종기가 줄였지만 토크 모드의 2배가 남는다.** 선형 보간은 목표가 들어올 때마다(50 ms) 속도가 계단처럼 바뀐다. 그 순간 가속도가 튀고, 가속도 한계(8 rad/s²)와 저크 한계가 그것을 자른다. 실측(1.74)이 출력(1.38)보다 조금 큰 것은 로봇 쪽 응답이 더한 몫이다(원인 미확인).
- **같은 q_d를 계속 넣어도 떨지 않는다.** 위치 모드 hold는 토크 모드보다 조용하다. 남은 성분은 ~200 Hz 센서 잡음 수준이다. "K가 커서 같은 값을 넣으면 오히려 진동한다"는 자유 공간 실측에서는 보이지 않았다.

## 3. 접촉 중 10 Hz 떨림 (sim 위치 정책)은 다른 현상

dual_fr3_lab `docs/box_delay_ablation_results.md` 4.6~4.7절, `docs/todo_1116.md` §6, `docs/dual_fr3_joint_dynamics.md` 5절의 기록이다.

- **10 Hz는 20 Hz 정책의 Nyquist 주파수다.** 정책 행동이 step마다 번갈아 바뀐다. 위치 v2는 잡고 있는 동안 행동 변화가 토크 모드의 6배였고, 떨림의 99 %가 10 Hz였다. 목표가 일정한 상태가 아니다.
- **원인은 접촉 중의 고리 이득이다.** 판이 박스에 막혀 있으면 Δτ ≈ K·Δq_target이다. K가 2000~3000이면 토크 모드 Kp 80보다 약 30배 세다. 50 ms 주기와 추종기 지연(~29 ms)이 겹쳐 정책이 한계 순환에 빠진다. 판 힘도 중앙 74 N으로 토크 모드(17 N)의 4배다.
- **출력 쪽만 바꾼 시도는 진동을 다른 주파수로 옮기기만 했다.**

  | sim 시도 | 결과 |
  |---|---|
  | 출력 이동평균(post 50) | 10 Hz는 사라지고 2~8 Hz로 옮겨 감, 성공 66/59 % |
  | TauRate 벌점 | 2.5 Hz의 큰 진동으로 바뀜 |
  | Smooth 보상 | 떨림 15~50 % 더 커짐 |
  | 행동 크기 0.03 | 진폭만 절반, 10 Hz 99 % 그대로 |
  | 행동 크기 0.01 | 부드럽지만 들지 못함 |

| 현상 | 어디서 | 원인 | 고칠 곳 |
|---|---|---|---|
| 자유 공간 20 Hz 떨림 | 실물 11-17 | 추종기 명령 모양 | 추종기 |
| 접촉 중 10 Hz 떨림 | sim 위치 정책 | 정책과 K 사이 고리 이득 | K, 정책 주기 |

## 4. 추종기 구조 확인

코드: `fr3_husky_controller/include/fr3_husky_controller/utils/joint_command_tracker.hpp`, `src/servers/fr3/policy_control_action_server.cpp`의 `writeTrackedPositionCommand`.

- **측정 q를 보지 않는다.** 추종기는 자기 상태(q_c, v, a)로만 돈다.
- **다시 맞추기(rebase)는 측정 q가 아니라 로봇이 실행한 명령 q_d에 한다.** `command_lag_ticks`(한팔 1, 듀얼 2) 전에 보낸 명령과 q_d가 1e-6 rad 넘게 다를 때만 한다. 접촉으로 팔이 밀려도 q_d는 명령과 같으므로 rebase가 일어나지 않는다. 그래서 추종기와 로봇 사이에 진동하는 고리가 생기지 않는다.
- **목표가 같으면 출력이 멈춘다.** 기준 직선의 시작과 끝이 같아져 feed-forward가 0이 되고, 추종기는 (s+40)² 임계 감쇠라 q_c는 그 값에서 멈춘다.
- **남은 약점은 명령 모양이다.** 50 ms마다 속도 계단, 2~3 Hz부터 가속도 클램프(11-17 밤: 2 Hz 40 %, 3 Hz 85 %), 작은 계단 overshoot 5~11 %가 있다. sim에도 같은 코드가 들어 있어 sim2real 차이의 원인은 아니다.
- **고칠 후보.** 목표 사이를 속도까지 이어지게 잇는 방법이다(3차 스플라인, 또는 FF 속도에 저역 필터). UR의 `lookahead_time`과 같은 성격이고, 지연이 늘어난다. 바꾸면 sim에 같은 코드를 넣고 위치 정책을 다시 학습해야 한다.

## 5. 다른 로봇의 위치 제어

| 로봇 | 사용자가 바꾸는 것 | 내부 관절 강성 |
|---|---|---|
| **UR** (`servoj(q, a, v, t, lookahead_time, gain)`) | `gain` 100~2000(기본 300, 목표 추종의 P항), `lookahead_time` 0.03~0.2 s(SW5.26 매뉴얼은 0.01~0.2, 기본 0.1). 제어 주기마다(e-series `t` = 2 ms) 새 목표를 넣으라고 권한다. UR 예제 스크립트는 lookahead 0.06, gain 1000(실험으로 정했다고 함) | 공개·조정 안 됨 |
| **RB** (`move_servo_j(joint, t1, t2, gain, alpha)`) | 공식 문서(rbpodo)에 각 인자의 뜻이 없다. 커뮤니티 드라이버(viam-labs)는 Rainbow ROS 2 드라이버 값이라며 gain 0.5, alpha 0.5, t2 0.03 s를 쓰고, 50~100 Hz로 스트리밍한다(100 Hz 넘으면 고속 외부 스크립트 모드 필요) | 공개 안 됨 |
| **Franka** | `setJointImpedance`로 관절 강성 K 직접 설정(0~14250 Nm/rad). D는 설정할 수 없다 | 공식 libfranka 예제는 3000 균일. 3000/3000/3000/2500/2500/2000/2000은 다른 예제 값이고, 우리 sim이 가정한 값이다. 설정하지 않았을 때의 값은 문서에 없다 |

- **UR 매뉴얼 경고가 우리 상황 그대로다:** "A high gain or a short lookahead time may cause instability and vibrations. Especially if the target positions are noisy or updated at a low frequency."
- UR 글은 목표를 제어 주기보다 느리게 보내면 "slower and jerky motion due to the robot slowing down close to the target positions before next waypoint"라고 한다. 11-17 첫 추종기가 이 모양이었다.
- UR·RB는 내부 강성을 사용자에게 열지 않고 궤적 층에서 매끄럽게 만든다. Franka는 1 kHz 명령을 사용자가 직접 매끄럽게 만들어야 하고, 대신 K를 하나 더 바꿀 수 있다.

## 6. 논문

| 논문 | 로봇·제어 | 정책 주기 | 이득 | 결과 |
|---|---|---|---|---|
| **Tune to Learn** (RSS 2026, arXiv 2604.02523) | FR3, 관절 PD + 중력 보상, 절대 관절 위치 목표 | 50 Hz (10/20/50/100 Hz 비교), 실물 토크 1 kHz | Kp·Kd 7×7 = 49조합. 요약 기준 범위 1~1024(원문 표 미확인, 단위 표기 없음) | 아래 |
| Aljalbout 외 (arXiv 2312.03673) | Panda, 관절 임피던스 | 60 Hz, 실물 저수준 1 kHz | 값 없음 | 관절 위치: 실물 도달 66 %, 밀기 4 %(sim 87 %). 관절 속도: 도달 100 %, 밀기 90 %. 실물 행동에 5 Hz 저역 필터 + rate limit. sim에 넣으면 학습이 크게 나빠져 뺐다 |
| Azimi 외 (arXiv 2606.18594) | Panda, 관절 임피던스(Franka ROS Interface) | 25 Hz (40 ms) | 값 없음 | Δq로 실물 집기 100 %(12회). 단 "stable real-world deployment required careful impedance tuning", "we reduced stiffness to reduce vibrations and prevent erratic motion" |
| Alles·Aljalbout (arXiv 2110.04003) | **양팔** Panda 2대, peg-in-hole | 60 Hz | 값 없음 | 관절 위치는 sim에서 가장 좋았지만 실물에서 "not able to keep up in reality at all". Cartesian 임피던스가 실물에서 가장 좋았다 |

**Tune to Learn (원문 문장 확인한 것)**
- "Sim2Real transferability, however, is lower with stiff and overdamped gain setpoints", 주된 실패는 "high frequency oscillation"이다.
- "The dominant failure mode is high-frequency oscillation, which persists even with domain randomization."
- "Stiff and overdamped gain settings exhibit the largest sim-to-real trajectory error."
- SysID 오차가 가장 작은 이득을 고르는 것이 오히려 transfer를 나쁘게 할 수 있다("Naively choosing the gains that minimize modeling error can therefore paradoxically increase ..."). 그래서 "gain settings should be evaluated in the context of the full policy loop, not in isolation."
- 정책 주기: "the fraction of jitter failures across the full gain grid drops from 21.8% at 100 Hz to 5.0% at 10 Hz", "with the sharpest reduction occurring between 50 Hz and 20 Hz". 낮은 정책 주기를 간단한 대책으로 제안한다.
- RL은 이득 설정에 무관하게 학습되고(하이퍼파라미터를 다시 맞추면), BC는 compliant + overdamped에서 가장 좋다.
- 한계: sim2real 실험은 도달(reach) 작업뿐이고 접촉은 없다. 실물 성공률 대신 궤적 오차(30회)로 비교했다.

**공통점**
- K 숫자를 밝힌 논문이 거의 없다. Tune to Learn의 범위 상한(1024)도 우리 위치 모드 가정값(2000~3000)보다 작다.
- 정책은 25~60 Hz, 실물 저수준은 1 kHz다.
- 강한 관절 위치 제어는 transfer가 나쁘다. 해결책은 강성 낮추기, 정책 주기 낮추기, 필터, 속도·임피던스 행동 공간이었다.

## 7. 우리에게 주는 시사점

- **우리도 Tune to Learn과 같은 모양이다.** 위치 모드 자유 공간 SysID는 오차 RMS 0.17 mrad로 잘 맞았는데(dual_fr3_lab `docs/dual_fr3_joint_dynamics.md` 5.3절), 정책은 접촉 중 10 Hz로 떨었다. 이득은 SysID 오차가 아니라 정책 고리에서 평가해야 한다.
- **정책 주기는 이미 20 Hz라 더 낮출 여지가 작다.** 비전(30 Hz)보다 느리게 둬서 매 step 새 관측을 받는다.
- **접촉 10 Hz의 주된 레버는 K다.** K를 낮추면 행동 → 힘 이득과 판 힘(K·Δq)이 같이 줄어든다. sim K와 실물 K를 같은 값으로 맞추고 재학습해야 한다.
- **자유 공간 20 Hz 잔여분은 추종기 레버다.** 명령을 더 매끄럽게 하면 줄지만 지연이 는다. 지금 크기(토크 모드의 2배)가 실제로 문제인지는 K를 정한 뒤 본다.
- **실물 K를 아직 모른다.** 실물에서 K를 넣은 적도 잰 적도 없다(dual_fr3_lab `docs/todo_1116.md` §2 B-K). 자유 공간 응답은 K ±30 %에 거의 변하지 않아(오차 RMS 0.14~0.18 mrad), 지금 데이터로는 정할 수 없다. 8-2절에서 잰다.

## 8. 실로봇에서 할 것

### 8-1. 토크 모드 추론: 정책 5개 비교

절차는 [dual_fr3_box_torque_eval_experi_step.md](dual_fr3_box_torque_eval_experi_step.md)(updated : 261130)에 있다.

| 순서 | 정책 `<P>` | 비교 |
|---|---|---|
| ① | `realdrop_sysid` (SysID 100 Hz) | 기준 |
| ② | `realdrop_sysid_1khz_s43` (1 kHz, 지연 DR off) | ② vs ③: 1 kHz에서 관절 지연 DR 유무 |
| ③ | `realdrop_sysid_1khz_delay` (1 kHz, 지연 DR on) | ① vs ③: 학습 물리 주기 |
| ④ | `realdrop` (SysID 없음) | ① vs ④: 팔 SysID 유무 |
| ⑤ | `realdrop_sysid2_s43` (11-26 양팔 SysID, c(q)) | ① vs ⑤: 11-26 SysID 효과 |
| ⑥ | ① 다시 3회 | 그날 로봇·비전 상태 확인 |

- 모두 토크 모드(`command_interface` 기본 effort), hover 시작, 정책마다 같은 10회(목표 z 0.20 / 0.30)다.
- 충돌 임계값(100/80 Nm, 100 N)을 T1을 띄울 때마다 넣는다.
- 회차마다 bag(`boxeval_<별칭>_<회차>`)을 남기고, 기록지에 미끄럼·기울기·박스 회전·reflex를 적는다.
- 판정: 6 s 시점 박스-목표 3D 거리 < 10 cm이고 기울기 < 15°. 집계는 `scripts/tools/summarize_boxlift_real.py`다.
- 박스 정책 비교라 위치 모드는 이 세션에서 하지 않는다. `position_realdrop`은 K를 확인하고 재학습하기 전에는 실물 후보가 아니다(판 힘 중앙 74 N, 최대 151 N, 손목이 토크 한계에 붙음).

### 8-2. 위치 모드 K 추정

단계별 명령: [fr3_position_stiffness_K_experi_step.md](fr3_position_stiffness_K_experi_step.md)(오른팔 한 팔, Husky 장착, K는 컨트롤러를 잠깐 끄고 넣는다).

**목적.** 실물 K가 얼마인지, `set_joint_stiffness`로 넣은 값이 그대로 쓰이는지, 내부 제어기가 τ = K·e 모양인지 확인한다. 그 결과로 sim 위치 모드 K·D를 정하고 낮은 K 재학습을 할지 정한다.

**준비.**
- 터미널, source 순서, `rec`·`probe`·`pstart` 함수, 위치 모드 T1(3-1)은 [fr3_command_response_probe_experi_step.md](fr3_command_response_probe_experi_step.md)를 따른다. 오른팔 한 팔(`robot_side:=right`) 기준이다.
- 듀얼 장착 상태에서 오른팔만 띄워도 되는지는 아직 확인하지 않았다. 처음에 B0 dry run으로 확인한다.
- 위치 모드에서는 자세를 옮길 수 없다. ready는 토크 모드에서 먼저 간다(probe 문서 2-1~2-3).
- 충돌 임계값(probe 문서 2-2)을 T1을 띄울 때마다 넣는다. 비상정지를 손에 둔다.

**K-0. K를 직접 넣기** (위치 모드 세션마다, 컨트롤러가 명령을 보내기 전)

```bash
ros2 service list | grep -i stiffness        # 이름 먼저 확인 (충돌 임계값과 같은 /service_server로 추정)
ros2 service call /service_server/set_joint_stiffness franka_msgs/srv/SetJointStiffness \
  "{joint_stiffness: [3000.0, 3000.0, 3000.0, 2500.0, 2500.0, 2000.0, 2000.0]}"
```

- 응답이 `success: True`인지 보고 시각을 NOTES에 적는다.
- 제어 루프 중에는 거부될 수 있다. T1을 띄운 직후, probe를 시작하기 전에 넣는다.
- 듀얼 하드웨어에서는 두 팔이 같은 이름을 쓰는지, 응답이 둘 오는지 본다.
- 이 상태로 B1(유지)·B2(0.005 rad 계단)를 돌려 11-17 밤 결과와 겹쳐 본다. 다르면 지금까지 실물 K가 이 값과 달랐다는 뜻이다. 같아도 같은 K라는 증거는 약하다(자유 공간 응답은 K에 둔감).

**K-1. 손으로 밀어 K 추정** (새로 추가, 기구 없이 7관절 한 번에)

- 원리: 목표가 일정한 hold에서는 q_d = q0로 고정이고 rebase도 없다(4절). 판을 손으로 천천히 밀면, 관절마다 측정 토크 변화 Δτ_J와 위치 오차 e = q0 − q가 같이 생긴다. 내부가 τ = K·e + (중력 등)이면, 관절마다 Δτ_J와 e를 직선으로 맞춘 기울기가 K다.
- 명령(T3 `rec`, T4, T2 `pstart` 순서는 probe 문서와 같음):
  ```bash
  # T3
  rec position_push_K3000
  # T4
  probe command_interface:=position dry_run:=false label:=position_push_K3000 tests:="[hold]" hold_duration_s:=30.0 "$NOTES"
  # T2
  pstart
  ```
- 30 s 동안 판을 손으로 ±x, ±y, ±z 방향으로 5~15 N 정도, 방향마다 2~3 s씩 천천히 밀었다 놓는다. 손목(j5~j7)을 위해 판을 비트는 방향으로도 민다. 방향 사이에는 손을 떼고 1 s 쉰다.
- 정적으로 민다. 빠르게 밀면 감쇠 D 항이 섞인다.
- 예상 크기: K 3000에서 5 Nm이면 e ≈ 1.7 mrad다. hold 잡음이 0.04 mrad라 충분히 보인다.
- 분석(lab, 데이터 가져온 뒤): probe CSV의 `q`, `tau`(joint_states effort = τ_J), `q_cmd`(hold에서는 q0)로 관절마다 Δτ_J 대 e의 기울기를 낸다. 스크립트는 데이터를 받은 뒤 만든다.
- 볼 것:
  - 기울기가 K-0에서 넣은 값과 맞는가 → 넣은 K가 그대로 쓰인다는 확인
  - 직선인가, 정지마찰 같은 문턱이 있는가 → 내부 마찰 보상 여부
  - 손을 뗀 뒤 e가 0으로 돌아오는가 → 적분 항 여부

**K-2. 누르기 (AB-c, 접촉 강성)**

- 판을 고정된 물체에 닿기 직전에 두고 `tests:="[press]" joints:="[<관절 하나>]" press_direction:=1.0`(반대는 −1.0). 수준은 0.002 → 0.005 → 0.01 rad이고, 시작 대비 10 Nm 넘으면 q0로 물러난다(probe 문서 4절).
- K 3000이면 0.002 rad에서 6 Nm, 0.005 rad에서 15 Nm라 가드에 걸린다. 0.002 rad 수준만 끝까지 간다. 가드는 올리지 않는다.
- K-1과 다른 점: 관절 K와 판·패드·고정물의 접촉 강성이 직렬로 들어간다. 박스를 조일 때 실제로 걸리는 강성이 이것이다. K-1 값보다 작게 나오면 그 차이가 접촉 쪽 강성이다.

**K-3. K 낮추기 sweep** (dual_fr3_lab `docs/todo_1116.md` §2 B-K)

- 모든 관절을 같은 값으로 1000 → 300 → 80 순서로 내린다. 80은 토크 모드 Kp와 같다. 바꿀 때마다 T1을 다시 띄우고 K-0 명령의 값만 바꾼다.
- 각 K에서 한다:
  - B1 유지 10 s → B2 0.005 rad 계단
  - K-1 손으로 밀기 (넣은 K 확인)
  - 계단 ±0.02 / 0.05 rad, 관절 7개
  - 사인 0.5 / 1 / 2 Hz
- 볼 것:
  - 계단 정상상태 오차: F_s/K만큼 남으면 내부 제어기가 마찰을 보상하지 않는 것이다. K 80이면 7~14 mrad다.
  - K 80 결과를 토크 모드 A(같은 profile, Kp 80 / Kd 4)와 겹쳐 본다. 거의 같으면 내부가 PD 모양이라는 근거다.
  - Isaac 재생(`replay_position_probe_isaac.py`)으로 K는 넣은 값으로 고정하고 D만 맞춘다. 여러 K의 D로 D(K) 관계를 본다.
  - 20 Hz 대역 가속도(`analyze_position_jitter_bands.py`와 같은 방법): K를 낮추면 추종기 잔여 떨림도 걸러지는지 본다.
- 끝나면 K를 K-0 값으로 되돌리고 B2를 한 번 확인한다.

**주의**
- K가 낮으면 q가 q_d에서 멀리 떨어진다. 이때 걸리는 reflex나 한계는 문서로 확인하지 못했다. 작은 계단부터 한다.
- 중력은 Franka가 보상하므로 K가 낮아도 팔이 처지지 않아야 한다. 처지면 바로 멈추고 기록한다.
- Desk의 EE 질량·무게중심을 지금 달린 것과 맞춘다. 틀리면 hold에서 정적 오차 e가 생겨 K-1 기울기의 기준점이 흔들린다.
- 위치 모드에서는 `robot_state`의 `tau_J_d`가 0으로 나온다(11-17 밤). 토크는 joint_states effort(τ_J)나 `tau_ext_hat_filtered`로 본다.

**결과로 정할 것**
- sim 위치 모드 K는 실물에 넣은 값과 같게, D는 K-3 fit으로 둔다.
- 낮은 K 위치 모드를 정책 후보로 할지 정한다. 하기로 하면 sim에서 K sweep(기존 위치 RealDrop 정책을 K만 바꿔 평가)을 먼저 하고, 고른 K로 재학습한 뒤 실물에 간다.

### 8-3. 순서

1. 토크 모드 5개 비교(8-1). 약 53회라 한 세션을 쓴다.
2. 다른 세션에 위치 모드 K: K-0 → B1·B2 → K-1 → K-2 → K-3. K 한 단계에 30분 안팎으로 잡는다.
3. 위치 모드 박스 정책은 K를 확인하고 sim에서 재학습한 뒤에 한다.

## 출처

- UR `servoj` 스크립트 매뉴얼: https://www.universal-robots.com/manuals/EN/HTML/SW5_26/Content/prod-scriptmanual/all_scripts/servoj_qavt0-008lookahead_time.htm
- UR servoj command 글: https://www.universal-robots.com/articles/ur/programming/servoj-command/
- UR trajectory improvements for servoj: https://universal-robots.com/articles/ur/programming/trajectory-improvements-for-servoj
- rbpodo (Rainbow RB 클라이언트): https://github.com/RainbowRobotics/rbpodo
- viam-labs/rainbow-robotics: https://github.com/viam-labs/rainbow-robotics
- libfranka 문서: https://support.franka.de/docs/libfranka.html
- Tune to Learn (arXiv 2604.02523): https://arxiv.org/html/2604.02523
- On the Role of the Action Space in Robot Manipulation Learning and Sim-to-Real Transfer (arXiv 2312.03673): https://arxiv.org/html/2312.03673v1
- Benchmarking Action Spaces in RL for Vision-based Robotic Manipulation (arXiv 2606.18594): https://arxiv.org/abs/2606.18594
- Learning to Centralize Dual-Arm Assembly (arXiv 2110.04003): https://arxiv.org/abs/2110.04003
- 내부 기록: 이 저장소 `data/fr3_command_response_right_20261117*/README.md`, [fr3_command_response_probe_experi_step.md](fr3_command_response_probe_experi_step.md); dual_fr3_lab `docs/dual_fr3_joint_dynamics.md` 5절, `docs/box_delay_ablation_results.md` 4.6~4.7절, `docs/todo_1116.md` §2 B-K·§6
