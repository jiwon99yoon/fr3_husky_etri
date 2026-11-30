# FR3 토크 모드 SysID 정리: 실물에서 무엇을 쟀고, sim에 어떻게 넣었나 (11-17 – 11-30)

토크 모드(PD Kp 80, Kd 4) box lift에 쓰는 관절 동역학 값을 어떻게 정했는지 한곳에 모은다. 실물 쪽(실험, 신호, 측정값)과 sim 쪽(식, 재생, fit, 학습 task)을 나눠서 쓴다.

- 자세한 절차와 표: [fr3_dual_sysid_261126_experi_step.md](fr3_dual_sysid_261126_experi_step.md), [fr3_dual_sysid_261126_results.md](fr3_dual_sysid_261126_results.md), [control.md](control.md)
- 식과 11-17 값: lab `docs/dual_fr3_joint_dynamics.md`
- c(q) 모델과 정책 평가: `data/fr3_dual_sysid_20261126/analysis/load_model/README.md`

## 한눈에 보기

| 날짜 | 실물 데이터 | sim에서 한 것 | 결과 |
|---|---|---|---|
| 11-17 | 오른팔 한 팔, P 시험(계단·사인·chirp) | 100 Hz 폐루프 재생으로 관절별 A, F_s, F_d, c_v, c fit | θ17. 재생 오차 8.0 → 2.7 mrad(c 넣으면 1.8) |
| 11-20 | (없음) | 학습 task `-RealDrop-SysID`: θ17 고정, **c = 0** | SysID 5999 |
| 11-26 | 양팔, 4자세, S·P·C·T 시험 | PD 없는 재생으로 조건별 fit, 폐루프 재생으로 검증 | 값이 자세·팔·움직임 종류에 따라 다름. 가장 큰 차이는 j2의 c |
| 11-29 | 11-26 데이터 | c를 자세 함수 c(q) = b + G(q)·δg로 fit, 마찰은 하중 의존 | 한 세트가 네 자세 모두에서 각 자세 자체 fit만큼 맞음 |
| 11-29, 11-30 | (없음) | 학습 task `-RealDrop-SysID2`: θ17 ↔ θ26 DR, **c(q) DR** | s43 5999가 A/B용 2순위 후보 |

---

## 0. 공통 식: 토크를 넣으면 q가 나온다

### 0-1. 고리 구조

```
정책 / 시험 노드 ── q_d (정책·P 시험 20 Hz, S·C·T 시험 100 Hz)
        │
   ① 제어기 (우리 코드, 실물 1 kHz / sim 100 Hz)
        │   τ_cmd = clip( Kp (q_d − q) − Kd q̇ ),  Kp 80, Kd 4, 87/12 Nm, 1000 Nm/s
        │
   ② plant (실물: Franka 내부 보상 + 기구 / sim: PhysX)
        │   τ_cmd → q, q̇
        └──────────── q, q̇ 다시 ①로
```

- ①은 sim과 실물이 같은 식이다. 실물 기록(q_d, q, q̇)으로 다시 계산한 토크가 Franka 기록 τ_J,d와 RMS 0.014 Nm로 맞는다(11-17).
- SysID는 ②의 값을 정하는 일이다.
- Franka가 τ_J,d를 1 kHz로 기록해 주므로, 고리를 τ_J,d에서 끊어 ②만 따로 볼 수 있다.

### 0-2. plant 식

실물 기구의 식(교과서 식, 토크 센서는 감속기 출력과 링크 사이에 있다):

$$
M(q)\,\ddot q + C(q,\dot q)\,\dot q + g(q) = \tau_J + J^\top f_e
$$

Franka 내부 토크 루프는 τ_J가 "우리 명령 + 중력 보상 + 마찰 보상"을 따라가게 한다. 다 못 따라간 몫을 등가 armature와 남은 마찰로 쓰면 다음과 같다.

$$
\tau_J \approx \tau_{J,d} + \hat g(q) + \tau_f - A\,\ddot q
$$

이것을 위 식에 넣으면 우리가 쓰는 plant 식이 된다.

$$
\big(M(q) + \mathrm{diag}(A)\big)\,\ddot q + C(q,\dot q)\,\dot q + c = \tau_{\text{cmd}} + \tau_f + J^\top f_e,
\qquad c = g(q) - \hat g(q)
$$

| 기호 | 뜻 | 정하는 곳 |
|---|---|---|
| M, C | 링크 질량 행렬, 코리올리 | URDF (판 EE 0.132 kg) |
| A | armature: 회전자 관성 등가값 | SysID |
| τ_f | 남은 관절 마찰 (아래 식) | SysID: F_s, F_d, c_v |
| c | 하중 토크: 중력 보상이 남긴 오차 g − ĝ + 상수 오프셋 | SysID |
| τ_cmd | 우리 PD 토크 (Franka 이름 τ_J,d) | ① 제어기 |

**마찰 τ_f (관절 j마다)**

$$
\tau_{f,j} =
\begin{cases}
-F_{d,j}\,\mathrm{sgn}(\dot q_j) - c_{v,j}\,\dot q_j & \text{움직일 때} \\[4pt]
\text{나머지 토크를 상쇄 (최대 } F_{s,j}\text{)} & \text{멈춰 있을 때}
\end{cases}
$$

**c의 부호.** c는 중력처럼 좌변에 둔다. c_j > 0이면 PD가 그만큼 더 내야 하고, 마찰을 빼고 보면 멈춰 있을 때 목표보다 c/Kp만큼 처진다(Kp 80에서 1 Nm = 12.5 mrad).

**모든 값은 등가값이다.** 실제 마찰은 감속기(모터) 쪽에 있고 Franka 루프가 τ_J로 피드백을 닫는다. 그래서 위 값은 "τ_cmd에서 q까지"를 이 식 모양으로 가장 잘 맞춘 값이다. 토크 루프 대역폭, Stribeck, 지연 같은 효과도 섞여 있다.

---

## 1. 실물 (real robot)

### 1-1. 신호 흐름

```
[시험 노드]  q_d 파형 (계단·사인·chirp, 등속 왕복)
   │  /policy_joint_command  (P 시험 20 Hz = 정책과 같은 경로, S·C·T 시험 100 Hz)
   ▼
[우리 제어기 C++, 1 kHz]  τ_cmd = clip(80 (q_d − q) − 4 q̇), 87/12 Nm, 1000 Nm/s
   │  libfranka 토크 명령          ← 발행 → τ_J,d 반영 2.5 ms (11-26 중앙값, 최대 3.2 ms)
   ▼
[Franka 내부]  τ_J,d + ĝ(q) + 마찰 보상 → 토크 센서 루프 → 모터 전류
   ▼
[기구]  감속기(실제 마찰, 회전자 관성) → 링크 (M, C, g, 접촉)
   ▼
q, q̇ (엔코더), τ_J (토크 센서)  →  robot_state 1 kHz → bag
```

### 1-2. 측정한 값 (11-26 기준)

양팔 `/{left,right}_franka_robot_state_broadcaster/robot_state`(`franka_msgs/FrankaRobotState`, 1 kHz)를 bag으로 남겼다.

| 값 | 필드 | 뜻 | 쓴 곳 |
|---|---|---|---|
| **τ_J,d** | `desired_joint_state.effort` | 우리 τ_cmd. **중력 제외** | **sim 재생 입력** |
| **q, q̇** | `measured_joint_state.position / velocity` | 링크 쪽 관절 위치·속도 | **fit 비교 대상**, 재생 시작 상태 |
| τ_J | `measured_joint_state.effort` | 관절 토크 센서. **중력 포함**(j2 작업 자세 약 30 Nm) | 확인용. fit에는 안 씀 |
| θ, θ̇ | `measured_joint_motor_state` | 모터 쪽 위치(링크 단위) | 관절 비틀림 확인 |
| τ_ext | `tau_ext_hat_filtered` | τ_J − Franka 모델 예상값 | 접촉 구간 거르기 |
| EE 질량 | `inertia_ee` | Desk 설정 | 판 0.1324 kg 확인 |

- 시험 노드 CSV(sysid 노드 10 ms, probe 노드)에도 q_d, q, τ가 남는다. 1 kHz 재생은 bag으로 한다.
- 접촉하면 τ_J,d만으로는 재생이 틀린다. 그래서 박스를 치우고, 판과 손이 아무것에도 닿지 않게 했다.
- **sim과의 대응**
  - τ_J,d는 sim의 `applied_torque + c`, 즉 rate_limit(clip(τ_PD))와 같은 양이다.
  - τ_J는 sim에 같은 값이 없다. 중력을 끈 식이라서다. 비교하려면 실물에서 ĝ(q)를 빼야 한다.
  - 접촉 없이 멈춰 있을 때 τ_ext는 이론상 c(= g − ĝ)와 같아야 한다. 아직 확인하지 않았다(4절).

### 1-3. 11-17 실험 (오른팔 한 팔)

| 항목 | 값 |
|---|---|
| 팔, 장착 | 오른팔 한 팔, Husky가 아닌 다른 base, Franka Hand |
| 자세 | ready에서 j1만 0: `0 −0.7854 0 −2.3562 0 1.5708 0.7854` |
| 시험 (P sweep) | 관절 하나씩. 계단 ±0.02 / 0.05 / 0.10 rad, 사인 0.5 / 1 / 2 / 3 Hz, chirp 0.2 → 5 Hz. trial 21개 |
| 명령 | q_d 20 Hz, 정책과 같은 경로 |
| 확인한 것 | τ_J,d 재현 0.014 Nm, 명령 지연 1.9 ms |

### 1-4. 11-26 실험 (양팔, Husky, 판 EE)

**자세**: R0(ready) → M(중간) → H(hover, 박스 정책 시작 자세) → G(pregrasp, 11-05 실물 정책 시작 자세) → 다시 R0

**시험**

| 기호 | 노드 | q_d 파형 | 명령 주기 | 나오는 것 |
|---|---|---|---|---|
| S | `fr3_sysid_node` | 관절 하나씩 등속 왕복 ±0.15 rad(손목 절반), 0.05 / 0.10 / 0.15 rad/s, 가감속 0.3 s, 정지 0.4 s. 그다음 Hann 창 사인 0.5 / 1 Hz | 100 Hz | c, F_d, c_v, 방향별 출발 문턱, A |
| P | `fr3_command_response_probe` | 11-17과 같은 계단·사인·chirp | 20 Hz | 응답·지연, 빠른 움직임 |
| C | `fr3_sysid_node` | j1, j2, j4만 짧은 등속 왕복 ±0.05 rad | 100 Hz | 그 자세의 c |
| T | `fr3_sysid_node` | H에서 j2, j4를 C와 같은 설정으로 | 100 Hz | 왕복 길이에 따른 마찰 차이 |

- 한 번에 관절 하나만 움직이고, 나머지 13관절은 시작 자세에 붙잡아 둔다.
- 실행 순서: r0_S1 → r0_S2(반복) → r0_P(좌·우) → m_C → h_S → h_P(좌·우) → h_T → g_C. 자세 하나당 수 분–12분, 전체 약 2시간.
- 데이터: 200 ms 구간 24,110개, 폐루프 시행 142개(최대 41.6 s). 9/29 양팔 S 데이터(CSV만)도 같이 썼다.

### 1-5. 실물 데이터만으로 본 것 (등속 구간 분석)

S·C·T의 등속 구간에서는 q̈ ≈ 0이다. 그래서 0-2의 식이 τ_cmd = c + F(v)·sgn(v)로 줄어든다. + 방향과 − 방향 토크를 나누면 c와 마찰이 바로 갈린다.

$$
c = \tfrac{1}{2}\big(\tau_{\text{cmd}}^{+} + \tau_{\text{cmd}}^{-}\big),\qquad
F(v) = F_d + c_v v = \tfrac{1}{2}\big(\tau_{\text{cmd}}^{+} - \tau_{\text{cmd}}^{-}\big)
$$

(관성 M·q̈ 보정 포함, `scripts/tools/sysid/sysid_csv_friction.py`)

| 무엇 | 결과 |
|---|---|
| 반복 하한 (같은 자세 2회) | 0.01–0.07 Nm |
| **c, 자세에 따라** | j2: R0 −0.49 / −0.15 → G +0.61 / +0.76 Nm(왼팔 / 오른팔). j2 각도를 따라 매끄럽게 오른다 |
| **마찰, 하중에 따라** | j2 F(0.05): R0 → H에서 0.84 → 1.18(L), 0.69 → 1.19(R) |
| 팔 차이 (L − R) | 0.1–0.3 Nm (j2–j5) |
| 2달 차이 (9/29 대 11-26) | 반복 하한 수준 |
| 출발 문턱 | 직전에 움직인 방향으로는 식별값만큼 버티고, 반대 방향은 그 18–75 %에서 출발 |

---

## 2. sim

### 2-1. sim 설정

| 항목 | 값 |
|---|---|
| 로봇 | Isaac Lab 3.0 / Sim 6.0.1, 양팔 FR3 + 판 EE |
| 중력 | 팔은 끈다(실물은 Franka가 보상). 남는 몫이 c다 |
| plant 값 | PhysX 관절 armature A, 정지마찰 F_s, 동마찰 F_d, 점성 c_v. 관절별·팔별로 쓸 수 있다 |
| c | effort target 칸에 −c를 넣는다. actuator가 PD 토크에 더한 뒤 PhysX에 넘긴다 |
| 적분 | 물리 step h = 0.01 s(학습, 100 Hz 재생) 또는 0.001 s(1 kHz 재생). PhysX TGS, semi-implicit Euler |
| PD | explicit actuator, step 시작 때 계산해서 step 동안 고정 |

**한 물리 step에서 일어나는 일**

```
τ_k     = rate_limit( clip( Kp (q_d − q_k) − Kd q̇_k  −  c ) )        (재생 "PD 없이"는 τ_k = τ_J,d(실물) − c)
q̈_k    : (M + diag(A)) q̈_k = τ_k − C q̇_k + τ_f + Jᵀ f_e            (마찰·접촉은 구속 조건으로 같이 풂)
q̇_{k+1} = q̇_k + h q̈_k,   q_{k+1} = q_k + h q̇_{k+1}
```

c를 제한(clip, rate) 안쪽에 넣는 것은 실물과 순서가 다르다. 실물에서 c는 명령 제한과 무관한 물리 오차다. 다만 박스 task에서는 87/12 Nm 제한에도, step당 10 Nm 변화율 제한에도 닿지 않아 영향이 없다.

### 2-2. 재생 두 가지

| | PD 없이 (open loop) | 폐루프 |
|---|---|---|
| 입력 | 실물 τ_J,d − c를 관절에 그대로 (Kp = Kd = 0) | 실물 q_d + 같은 PD 식(80, 4, 87/12 Nm, 1000 Nm/s), 명령 지연 2 ms |
| 길이 | 200 ms 구간. 구간마다 실물 (q, q̇)로 다시 시작 | 시행 전체를 끊지 않고 |
| 보는 것 | plant만 (적분 몫) | 학습 sim과 같은 조건의 위치 오차 |
| 쓴 곳 | 11-26 fit의 비용 | 11-17 fit 비용, 11-26·11-29 검증 |
| 도구 | `isaac_sysid_window_replay.py` | `isaac_sysid_pd_replay.py` |

- 두 재생 모두 비교 대상은 실물 q다. 지표는 움직인 관절의 q RMS [mrad]이고, 어깨(j1–j4)와 손목(j5–j7)을 따로 본다.
- 초기 조건은 실물에서 가져온다. 재생 시작 시점의 실물 (q, q̇)를 양팔 14관절에 그대로 쓴다.

### 2-3. fit

| | 11-17 | 11-26 | 11-29 |
|---|---|---|---|
| 데이터 | 오른팔 P(계단+사인, chirp은 검증용) | 양팔, 조건(자세·시험)별 | 11-26 CSV 등속 구간 c 58개 |
| 맞춘 값 | 관절별 A, F_s, F_d, c_v, c (7관절, 양팔 같게) | 조건·팔·관절별 A, F_d, F_s − F_d, c_v, c | c(q) = b + G(q)·δg의 b(14), δg(팔당 3) |
| 비용 | 100 Hz 폐루프 재생의 q 오차 | PD 없는 재생의 q 오차 (1 kHz, 100 Hz 각각) | 등속 c의 최소제곱 |
| 방법 | 관절별 CMA-ES | 관절별 CMA-ES 40세대 × 12, 시작점 11-17 값 | 선형 최소제곱 |
| c 취급 | 관절별 상수. **sim에는 안 넣음** | 조건별 상수 → 자세마다 다름을 확인 | **자세 함수** |

**11-29 c(q) 모델.** 중력 토크는 중력 벡터에 대해 선형이다. Franka가 쓰는 중력이 실제와 δg만큼 어긋나 있으면, 남는 토크는 G(q)·δg다.

$$
g(q) = G(q)\,g_{\text{실제}},\quad \hat g(q) = G(q)\,g_{\text{모델}}
\;\Rightarrow\;
c(q) = b + G(q)\,\delta g,\qquad \delta g = g_{\text{실제}} - g_{\text{모델}}
$$

- G(q): 팔 link0 기준 7×3, URDF와 판 질량으로 계산(`robots/fr3_gravity.py`).
- fit 결과 δg는 두 팔 모두 base가 앞으로 0.67–0.84° 기울고, 중력을 0.7–0.8 % 과보상하는 것에 해당한다. IMU가 없어 확인은 못 했다.
- b(상수)는 j4 L +0.53, R +0.44, R2 +0.23 Nm다.

**11-29 하중 의존 마찰.** 마찰이 중력 하중을 따라 커진다.

$$
F_s, F_d = F_0 + \mu\,\lvert \tau_{\text{hold}}(q) \rvert,\qquad \mu \approx 0.011 \ (\text{1 kHz fit}),\ 0.0104 \ (\text{100 Hz fit})
$$

### 2-4. 학습 task: 11-20 대 11-29

| 항 | 11-20 `-RealDrop-SysID` | 11-29 `-RealDrop-SysID2` |
|---|---|---|
| 식 | (M + A) q̈ + C q̇ = τ_cmd + τ_f (c = 0) | (M + A) q̈ + C q̇ **+ c(q)** = τ_cmd + τ_f |
| 중력 보상 가정 | ĝ = g (완전 상쇄) | 남는 오차 g − ĝ를 넣음 |
| A, F_d, c_v | θ17 고정, 양팔 같음 | 에피소드·팔·관절마다 θ = θ17 + α(θ26 − θ17), α ~ U(−0.25, 1.25) |
| F_s | θ17 고정 | 같은 α로 상한, 거기에 방향 비율 U(ρ_j, 1)을 곱함 (ρ_j 0.18–0.62) |
| c | 0 | c(q) = b + G(q)·δg. 정책 step(0.05 s)마다 지금 q로 다시 계산 |
| c DR | 없음 | b ±0.2 Nm, 기울기 ±1°, 중력 배율 ±1 % (에피소드마다) |
| 나머지 | 보상, 관측(actor 56D, critic 70D), 커리큘럼, 지연 DR 같음 | 같음 |

- θ17: 11-17 오른팔 fit 값(관절 7개, 양팔에 같은 값).
- θ26: 11-26 양팔 값(팔별 14개). A·c_v는 R0·H 두 자세 100 Hz P fit의 평균이다. F_s·F_d는 F0 + 0.0104·|하중|을 박스 작업 평균 하중(j2 약 30, j4 약 14 Nm)에서 계산한 상수다. 하중 의존을 step마다 계산하지는 않는다.
- 값 비교 예 (j2, 11-17 → 11-26 왼팔 / 오른팔): A 0.132 → 0.193 / 0.159, F_s 0.561 → 1.054 / 0.904, F_d 0.551 → 0.923 / 0.826.
- 정책은 c를 보지 못한다. 관측에도, 행동에도 없다. 실물에서 c는 원래 있는 것이라 배포 노드는 바꿀 것이 없다.

---

## 3. 무엇이 얼마나 줄었나

### 3-1. 11-17 fit (오른팔 11-17 데이터, 100 Hz 폐루프 재생, q RMS mrad)

| 값 | 계단 | 사인 | chirp (fit에 안 씀) |
|---|---|---|---|
| 그 전 학습 값 (MuJoCo 정합, 모든 관절 A 0.1, F 0.2, c_v 0.003) | 8.00 | 7.54 | 6.69 |
| θ17 (c 없이) = 11-20 학습 값 | 2.66 | 2.60 | 2.56 |
| θ17 + 상수 c | 1.76 | 1.61 | 1.44 |

사인 등가지연 오차도 22 ms에서 약 5 ms로 줄었다.

### 3-2. 11-26 데이터로 다시 본 것 (1 kHz 폐루프, 움직인 관절 어깨 / 손목 평균, mrad)

| 값 | R0 P 계단 | H P 계단 | G C | H T |
|---|---|---|---|---|
| 그 전 학습 값 (v2) | 7.43 / 9.20 | 9.67 / 9.05 | 10.39 | 10.31 |
| θ17 (11-20 학습 값) | 4.96 / 2.56 | 5.11 / 2.76 | 5.65 | 5.33 |
| R0 P fit | **2.33 / 1.71** | 6.18 / 2.20 | 7.60 | 8.00 |
| H P fit | 5.97 / 1.77 | **2.64 / 1.59** | 3.74 | 2.93 |

- 자기 자세에서 맞춘 값이 가장 작다. 다른 자세 값을 쓰면 어깨 오차가 2배 넘게 커지고, 대부분 j2 때문이다.
- H 계단의 j2 오차는 R0 값 11–13 mrad, H 값 2.5–3.7 mrad다. c 차이 약 0.9 Nm ÷ Kp 80 ≈ 11 mrad와 맞는다.
- 같은 값을 100 Hz와 1 kHz로 재생하면 차이가 ±0.3 mrad다. 그래서 학습은 100 Hz로 한다.

### 3-3. 11-29 c(q)와 F(q)

**c fit (CSV 등속 c 58개, RMS Nm)**

| 모델 | in-sample | 자세 하나 빼고 예측 |
|---|---|---|
| 상수 b (11-26 방식) | 0.193 | 0.10–0.38 |
| b + 팔별 중력 배율 | 0.127 | 0.16–0.28 |
| **b + G(q)·δg** | **0.059** | 0.08–0.15 |

**폐루프 재생 (1 kHz, 지연 2 ms, 142 trial, 어깨 오차를 θ17 대비 비로)**

| 집합 | R0 | M | H | G | 전체 |
|---|---|---|---|---|---|
| θ17 (11-20 학습 값, c = 0) | 1.00 | 1.00 | 1.00 | 1.00 | 1.00 |
| θ17 + c(q) | 0.57 | 0.87 | 0.92 | 0.88 | 0.82 |
| P fit 평균 + c(q) | 0.61 | 0.78 | 0.71 | 0.88 | 0.69 |
| **P fit 평균 + c(q) + F(q)** | 0.54 | 0.72 | 0.59 | 0.92 | **0.60** |

- c(q)만 넣어도 R0 오차는 R0 자체 fit 수준이 된다. H에 남는 몫은 마찰이고, F(q)까지 넣으면 없어진다.
- 마지막 줄 한 세트가 네 자세 모두에서 그 자세 자체 fit과 같은 오차다(×0.83–1.03).

### 3-4. 정책 수준 (box task sim, 1024 env, 성공률 %)

| 평가 조건 | SysID 5999 (11-20) | SysID2 s42 | SysID2 s43 |
|---|---|---|---|
| θ17, c = 0 | 99.5 | 98.9 | 99.5 |
| 11-26 평균 + F(q) + c(q) (가장 실물에 가까운 조건) | 99.2 | 98.7 | 99.4 |
| 위 + 마찰 ×1.5 | 97.8 | 98.0 | **98.6** |
| 위 + c 바이어스 ±0.4 Nm | 98.7 | 98.5 | **99.1** |
| SysID2 학습 분포 | 99.1 | 98.4 | 99.2 |

- plant 오차는 많이 줄었지만, 정책 성공률 차이는 1 %p 안이다. SysID 5999가 이미 새 값과 c(q)에서도 버틴다.
- SysID2 s42는 판 높이를 3 cm 어긋나게 잡는 해로 갔다(seed 운). s43은 기본 조건에서 SysID 5999와 같고, 마찰을 키운 조건에서 0.4–0.8 %p 높다.
- 실물 후보: 1순위 SysID 5999, A/B 비교용 2순위 SysID2 s43 5999.

---

## 4. 남은 것

- **c 직접 확인:** 실물에서 접촉 없이 몇 자세로 멈춰 세우고 `tau_ext_hat_filtered`를 기록한다. 이론상 c(= g − ĝ)와 같아야 한다(부호는 libfranka 정의로 확인). base 기울기 0.7°는 수평계로도 본다(1 m당 12 mm).
- **r0_S3(같은 날 시간·온도 영향):** 아직 안 했다.
- **MuJoCo fit(11-26 분석 6단계):** 아직 안 했다.
- **c를 제한 바깥에 넣기:** 실물과 순서를 맞추려면 actuator `compute()`에서 clip·rate 뒤에 −c를 더한다. 영향은 작을 것으로 본다.
- **실물 A/B:** SysID 5999 대 SysID2 s43 5999.

## 파일

| 무엇 | 위치 |
|---|---|
| 11-17 probe 데이터 | etri `data/fr3_command_response_right_20261117/` |
| 11-26 bag·CSV·분석 | etri `data/fr3_dual_sysid_20261126/` (`analysis/friction_csv`, `isaac_replay`, `response`, `load_model`) |
| 재생·fit 도구 | lab `scripts/tools/sysid/` (README 있음) |
| 값 상수 | lab `source/dual_fr3_lab/dual_fr3_lab/robots/dual_fr3.py`: `FR3_ARM_SYSID_1117_PASSIVE_DYNAMICS`, `FR3_ARM_SYSID_1126_BOX_PASSIVE_DYNAMICS`, `FR3_ARM_LOAD_TORQUE_1126` |
| 중력 기저 | lab `source/dual_fr3_lab/dual_fr3_lab/robots/fr3_gravity.py` |
| 학습 task | lab `tasks/manager_based/lift_plate/joint_pos_env_cfg.py`: 플래그 `sysid_passive`, `sysid_1126` |
| 정책 평가 | etri `data/fr3_dual_sysid_20261126/analysis/load_model/README.md` §3, §5, §6 |
