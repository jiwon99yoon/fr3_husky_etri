# FR3 관절 마찰 실험 (2026-11-25): 같은 명령, 같은 토크에 실물 응답이 얼마나 흔들리나

## 한눈에 보기

**무엇을 하나:** 토크 모드(PD Kp 80, Kd 4, 정책과 같은 경로)에서 양팔 관절을 하나씩 움직여 본다. 두 가지를 잰다.
- **A. 같은 명령(q_d)** 을 줬을 때 실물 응답 q가 반복, 방향, 자세, 팔, 시간에 따라 얼마나 달라지는가
- **B. 같은 토크** 를 줬을 때 관절이 언제 움직이기 시작하고(정지마찰 문턱) 얼마나 가는가

**왜 하나:** 11-17 SysID로 sim의 관절 마찰 값을 실물에 맞췄지만 오차가 조금 남았다(1장). "SysID를 잘못한 것 아니냐"에 답하려면 실물 자체가 얼마나 흔들리는지(고정 값 하나로 맞출 수 있는 바닥)를 재야 한다.

**세션 구성**

| 세션 | 시험 | 코드 수정 | 시간 |
|---|---|---|---|
| 1 (오늘) | A sweep + B1 press 계단 토크. ready → hover, 양팔 | **없음**. 지금 probe 그대로 | 약 2시간 |
| 2 (C++ 빌드 뒤) | B2 토크 직접 넣기 (문턱 + 잠깐 유지) | **etri C++ 새 action 서버** (4장) | 약 30분 |

- 11-25에 11-17 데이터를 Isaac에 토크 그대로 넣어 재생했다(1-5). 오늘 데이터를 같은 방법으로 재생해서 자세·팔·시간별로 비교한다(2-7).
- 세션 1을 하는 동안 로봇 PC에서 4장 코드를 편집해도 된다. **다만 bag을 기록하는 동안 colcon 빌드는 하지 않는다**(3-0).
- 개념(제어기와 plant 나누기, 지연 공식, SysID 단계)은 [control.md](control.md)에 있다.
- probe 사용법(터미널, source, 빌드 옵션)은 [fr3_command_response_probe_experi_step.md](fr3_command_response_probe_experi_step.md) 0절을 따른다.

---

## 1. 왜 하나

### 1-1. 지금까지 확인한 것 (11-17, 오른팔, 다른 base, Franka Hand)

정책 한 step은 이렇게 흐른다([control.md](control.md) 0절과 같은 그림).

![정책 → 제어기 → plant 루프](figures/control_loop.svg)

| 블록 | 확인한 것 | 결과 |
|---|---|---|
| ① 제어기 | 실물 로그의 q_d, q, q̇로 τ_J,d를 다시 계산 | RMS 0.014 Nm, 지연 1.9 ms. **sim과 같은 식** |
| ② plant | 같은 명령을 sim에 넣고 q 비교 | 옛 sim 값(A 0.1, Fs = Fd 0.2, cv 0.003)으로는 크게 다름. 저속 지연의 절반이 쿨롱 마찰인데 옛 sim에는 거의 없었음 |
| ② SysID 뒤 | 관절별로 A, Fs, Fd, cv, c 식별 (아래 표) | 식별 전후 sim 차이 8~10 mrad, 식별 뒤 실물과 남은 오차 약 1.8 mrad |

11-17 식별값(오른팔, ready에서 j1 = 0):

| | j1 | j2 | j3 | j4 | j5 | j6 | j7 |
|---|---|---|---|---|---|---|---|
| 정지마찰 Fs [Nm] | 0.62 | 0.56 | 0.67 | 0.76 | 1.12 | 0.78 | 0.64 |
| 동마찰 Fd [Nm] | 0.61 | 0.55 | 0.66 | 0.75 | 1.09 | 0.66 | 0.64 |
| 점성 cv [Nm·s/rad] | 1.23 | 0.90 | 1.27 | 1.14 | 0.00 | 0.00 | 0.03 |
| 중력 보상 오차 c [Nm] | 0.06 | 0.20 | 0.41 | 0.15 | −0.14 | 0.10 | −0.03 |
| armature A [kg·m²] | 0.143 | 0.132 | 0.082 | 0.114 | 0.073 | 0.081 | 0.061 |

- 식은 dual_fr3_lab `docs/dual_fr3_joint_dynamics.md`에 있다.
- Kp 80에서 정지마찰은 7~14 mrad의 목표 오차와 같다(Fs/Kp). 정책의 작은 행동(|a| < 0.07~0.14)은 관절을 아예 못 움직일 수 있다.

### 1-2. 남은 질문

- "SysID를 했는데 왜 오차가 남나? SysID를 잘못한 것 아닌가?"
- "sim에 지연과 랜덤화를 넣는 건 제어기를 잘못 짜서 그런 것 아닌가?"

①은 같다는 것을 확인했다. 그래서 남은 차이는 ②에 있다. ②를 숫자 하나씩(Fs, Fd, cv, c)으로 고정한 sim이 실물을 얼마나 맞출 수 있는지는, **실물이 같은 조건에서 얼마나 흔들리는지** 에 달려 있다. 이것을 재는 것이 이번 실험이다.

### 1-3. 내고 싶은 결론 (데이터를 보고 문장을 정한다)

1. **같은 명령(q0 기준 같은 궤적)을 줘도 실물 응답은 반복, 방향, 자세(ready/hover), 팔, 시간에 따라 X mrad 달라진다.** 같은 움직임에 필요한 토크(마찰)로는 Y Nm다. 이것이 고정 파라미터 sim이 도달할 수 있는 하한이다.
   - 엔코더 탓이 아니다. 위치 모드 정지 시험의 흔들림이 0.04 mrad였다.
   - 변동의 원인은 감속기 마찰(하중, 온도)과 Franka 내부 보상(블랙박스)이다.
2. **1 kHz Isaac에서 자세별, 팔별로 식별한 A, Fs, Fd, cv, c는 ~이고, 식별 뒤 sim-실물 오차 Z mrad는 하한 X에 가깝다.** 학습용 100 Hz fit 값과의 차이는 이산화 몫이다. 자세 간, 팔 간 차이는 DR 범위의 근거로 쓴다.
3. (추후) 위치 모드는 자유 공간에서 0.17 mrad로 따라간다. 다만 접촉 힘을 정하는 K는 따로 확인해야 한다.
4. (선택) SysID 정책과 기존 정책의 실물 비교.

데이터가 "마찰이 꽤 안정적"으로 나오면 결론 1은 "하한이 작으니 남은 오차는 모델 형태(3-파라미터) 탓"으로 바뀐다. 그것도 의미 있는 결과다.

### 1-4. 다른 연구는 어떻게 재나

| 연구 | 방법 | 우리 대응 |
|---|---|---|
| 일정 속도 실험(constant-velocity experiment) | 관절 하나를 여러 일정 속도로 ± 왕복. 가속도 0인 구간의 토크가 곧 마찰 + 중력. 강한 위치 제어로 "같은 움직임"을 만들고 토크를 비교 | (선택) probe ramp 모드(5장). 지금은 A, B로 대신 |
| Bittencourt & Gunnarsson 2012 (ASME JDSMC), ABB 관절 2 | 관절 각도, 하중 토크, 온도를 바꿔 가며 정지마찰 측정. 하중과 온도를 넣은 모델이 크게 나음 | ready / hover(하중), 처음 / 2시간 뒤(온도) |
| Simoni et al. 2015 (IROS), 2018 (Robotica) | 켰을 때와 열이 오른 뒤 마찰이 크게 다름 | 처음 / 2시간 뒤 |
| Swevers et al. 1997 (IEEE T-RA) | 주기 들뜸 궤적 + 최소제곱. 주기 반복으로 측정 잡음을 추정 | 같은 sweep 2번 = 실물끼리의 하한 |
| Gaz et al. 2019 (RA-L), Franka Panda | 들뜸 궤적 + 최소제곱으로 동역학과 관절 마찰 식별 | 11-17 1단계 LS fit |

### 1-5. 11-17 토크 재생 (11-25, Isaac): 다른 자세와 비교할 기준값

PD를 빼고 plant(②)만 본다. 11-17 sweep(오른팔 ready, step·sine·chirp 21개)을 200 ms 구간 2744개로 자르고, 구간마다 이렇게 했다.
- sim 상태를 그 구간 시작의 실물 q, q̇로 맞춘다.
- 실물 τ_J,d를 200 ms 동안 그대로 넣는다. Kp = Kd = 0, 변화율 제한 없음, 중력 끔(Franka가 더하므로). 식별한 c는 빼서 넣는다.
- 1 kHz와 100 Hz(실물 1 kHz 토크 10개 평균)로 각각 돌린다. Franka Hand EE.

움직인 관절의 q 오차. 실물이 2 mrad 넘게 움직인 구간 1782개, RMS [mrad]:

| | 10 ms 뒤 | 50 ms 뒤 | 200 ms 뒤 |
|---|---|---|---|
| 모델 없이: 그 자리에 멈춤 | 1.49 | 7.66 | 25.7 |
| 모델 없이: 시작 속도 그대로 | 0.15 | 3.18 | 25.8 |
| 옛 sim 값 (A 0.1, Fs = Fd 0.2, cv 0.003), 1 kHz | 0.23 | 3.79 | 53.1 |
| **식별값, 1 kHz** | **0.14** | **1.16** | **9.05** |
| 식별값, 100 Hz | 0.33 | 1.39 | 9.27 |
| 식별값에서 마찰만 0 | 0.38 | 6.97 | 97.6 |
| 식별값에서 c만 0 | 0.14 | 1.33 | 11.9 |

관절별 200 ms 오차와 토크로 바꾼 값(같은 구간):

| | j1 | j2 | j3 | j4 | j5 | j6 | j7 |
|---|---|---|---|---|---|---|---|
| 식별값 1 kHz [mrad] | 3.0 | 1.8 | 2.4 | 2.3 | 11.1 | 10.1 | 19.0 |
| 옛 값 1 kHz [mrad] | 26 | 7.5 | 18 | 17 | 104 | 55 | 80 |
| 식별값 오차를 토크로 [Nm] | 0.11 | 0.16 | 0.13 | 0.13 | 0.06 | 0.07 | 0.06 |

토크 환산: 일정한 토크 오차 Δτ가 t 동안 만드는 위치 오차는 e = Δτ·t²/(2I)이므로 Δτ = 2·I·e/t²이다. I = M_jj + A(ready, Hand).

읽는 법:
- 식별값은 200 ms 오차를 옛 값의 약 1/6로 줄인다(53 → 9 mrad). 마찰만 빼면 98 mrad라, 오차의 대부분은 마찰 몫이다.
- **1 kHz와 100 Hz는 거의 같다(9.05 대 9.27 mrad).** plant만 보면 100 Hz로도 충분하다. 100 Hz 학습에 이산화 차이가 있다면 plant가 아니라 PD 고리 쪽이다.
- 토크를 0~3 ms 늦춰 넣어도 200 ms 오차는 9.05 → 8.71 mrad로 거의 같다. 남은 오차는 시점이 아니라 모델 탓이다.
- 손목(j5~j7)은 mrad로는 크지만 관성이 작아서(0.06~0.13 kg·m²) 토크로는 0.06~0.07 Nm이다. 어깨(j1~j4)는 0.11~0.16 Nm이다.
- **실물이 멈춰 있던 구간 중 j7은 26 %, j5는 10 %에서 넣은 토크가 모델의 정지마찰 범위(c ± Fs)를 넘었다.** 실물은 안 움직였는데 sim은 움직였다. 같은 관절, 같은 자세에서도 고정된 Fs, c 하나로는 정지 구간을 다 설명하지 못한다(결론 1의 근거 후보).
- 주의: **식별에 쓴 데이터로 잰 값이다.** 식별은 PD를 넣은 100 Hz 재생으로 했으므로 지표는 다르지만, 데이터는 같다. 다른 자세·팔·날에서는 오차가 이보다 커지는 것이 보통이다. 얼마나 커지는지가 2-7에서 볼 것이다.
- 스크립트(5070 scratch, 아직 저장소에 안 넣음): `prep_windows.py`(구간 자르기), `isaac_torque_replay.py`(재생), `analyze.py`(오차 표).

---

## 2. 실험 구상

### 2-1. 왜 "같은 q_d"와 "같은 토크"를 따로 보나

- 같은 순간에 q, q̇, q_d, Kp, Kd가 같으면 그 순간의 τ는 sim과 실물이 같다(①은 같은 식).
- 하지만 τ → q(②)가 다르면 다음 step의 q가 달라진다. 그러면 τ도 달라지고, 고리를 따라 계속 벌어진다.
- 그래서 **같은 q_d를 줘도 궤적 전체에서 τ가 같다는 보장은 없다.** 차이가 처음 생기는 곳은 ②다.

| 시험 | 입력을 고정하는 곳 | 보이는 것 | 오차가 쌓이나 |
|---|---|---|---|
| A. 같은 q_d | 제어기 앞 (q_d) | 정책이 실제로 쓰는 방식에서 q가 얼마나 달라지나 | 예 (고리를 돎) |
| B. 같은 τ | plant 앞 (τ) | 같은 토크에 관절이 언제, 얼마나 움직이나. ②만 본다 | 아니요 |

이렇게 이으면 결론이 닫힌다: **①은 같다(끝남) → 같은 τ에도 ②의 응답이 다르고 조건마다 흩어진다(B) → 그래서 같은 q_d에도 q가 달라진다(A).**

### 2-2. A: 같은 q_d (sweep)

- 11-17과 같은 probe 기본 sweep이다. step ±0.02/0.05/0.10 rad, sine 0.5/1/2/3 Hz, chirp 0.2→5 Hz.
- 관절 하나씩 움직인다. 같은 팔의 나머지 관절과 다른 팔은 q0에 붙잡혀 있다.
- 모든 trial이 q0 기준이라, 자세가 달라도 q0에서 본 명령 r(t)는 같다.
- 다만 τ는 응답 q에 따라 달라지는 결과다. q0에 설 때도 정지마찰 영역(±7~14 mrad) 안 어딘가에 서므로, 시작 토크가 시행마다 0~1 Nm쯤 다르다. 이것도 마찰 효과의 하나다.
- **자세끼리 q를 바로 비교하지 않는다.** 팔을 뻗으면 관성 M(q)이 바뀌어 마찰이 같아도 응답이 다르다. 자세끼리는 "자세마다 실물과 sim(같은 자세)의 잔차"나 "자세별로 식별한 값"으로 비교한다. M(q)는 sim이 URDF로 안다.

### 2-3. B1: press 계단 토크 (정지마찰 문턱, 코드 수정 없음)

probe의 `press` 시험(`command_response_profiles.py: press_segments`)을 쓴다.
- 레벨마다 q_d = q0 + level을 2 s 유지하고, q0로 돌아와 1.5 s 쉰다. 레벨은 작은 것부터 올라간다.
- 관절이 멈춰 있는 동안 q̇ = 0이므로 τ_J,d = Kp(q_d − q)가 그대로 걸린다. 레벨을 촘촘히 주면 **계단식 토크 ramp** 가 된다.
- 1.5 mrad 간격이면 0.12 Nm씩 올라간다.
- **문턱은 레벨이 아니라 τ_J,d에서 읽는다.** 쉰 뒤 관절이 q0에 정확히 돌아오지 않아도 실제 토크는 기록에 남는다.
- 움직이기 시작하면 PD가 자동으로 잡는다. 0.0225 rad는 1.8 Nm로 11-17에 이미 한 0.02 rad step과 같은 크기라 안전하다.

11-17 값으로 본 예상 문턱(움직이려면 τ > c + Fs 또는 τ < c − Fs):

| | j1 | j2 | j3 | j4 | j5 | j6 | j7 |
|---|---|---|---|---|---|---|---|
| + 방향 τ₊ [Nm] | 0.68 | 0.76 | 1.08 | 0.90 | 0.98 | 0.88 | 0.61 |
| − 방향 τ₋ [Nm] | −0.56 | −0.37 | −0.25 | −0.61 | −1.27 | −0.68 | −0.67 |
| 필요한 level [mrad] | 8.5 / 7 | 9.5 / 4.6 | 13.5 / 3.1 | 11 / 7.6 | 12 / 16 | 11 / 8.5 | 7.6 / 8.4 |

- ± 두 방향을 재면 **Fs = (τ₊ − τ₋)/2, c = (τ₊ + τ₋)/2** 로 나뉜다. 11-17 step·sine fit에서는 c와 Fs가 둘 다 오프셋처럼 보여 잘 갈리지 않았다.
- 장착과 EE가 11-17과 다르므로 오늘 값은 이 표와 다를 수 있다. 표는 레벨 범위를 정하는 데만 쓴다.

### 2-4. B2: 토크 직접 넣기 (C++ 필요, 세션 2)

- 시험 관절 하나에만 τ(t)를 직접 넣고, 나머지 관절은 지금 PD(Kp 80)로 붙잡는다.
- τ를 천천히 올린다(0.05 Nm/s). 움직이기 시작하면 문턱 + 0.1~0.2 Nm로 **최대 0.5 s 유지** 한 뒤, 이동량이나 속도 한계에서 PD로 잡는다.
- 되먹임이 없으니 "같은 τ(t) → q(t)"를 실물과 sim에 똑같이 넣어 비교할 수 있다. 오차가 제어기를 타고 쌓이지 않는다.
- 유지 구간의 가속도와 속도에서 I, Fd, cv도 직접 나온다.
- **천천히 올리면 안전하다.** 움직이기 시작하는 순간 넣은 토크가 정지마찰과 거의 같아서, 관절에 남는 힘이 0에 가깝다(정지−동마찰 차 0~0.12 Nm).
  - 가장 큰 j6(차 0.12 Nm, 관성 0.13)도 100 ms 뒤 약 0.09 rad/s, 4.5 mrad이다.
  - 다만 실물 마찰이 출발 순간 모델보다 많이 떨어지면(Stribeck) 더 빨라질 수 있다. 그래서 멈추는 조건을 둔다(4-4).
- **"토크를 직접 넣으면 관절에 무리가 간다"는 아니다.** 지금 정책도 C++이 계산한 토크를 그대로 넣는다(`writeIsaacEffortCommand` → `writeCommand`). 위험한 것은 토크가 아니라 위치를 잡아 주는 되먹임이 없다는 점이다. 그래서 멈추는 조건과 나머지 관절 PD가 필요하다.

### 2-5. 조건을 이렇게 고른 이유

| 조건 | 고른 값 | 이유 |
|---|---|---|
| 자세 | ready (j1 = 0), hover, (선택) H2 | ready: 11-17 식별 자세라 값 비교 기준. hover: 정책이 실제로 쓰는 자세. 팔을 앞으로 뻗어 j2·j4 중력 하중이 다르다. H2: j2가 둘 사이(2-7) |
| 팔 | 양팔 | 왼팔은 아직 식별 안 함. 팔 차이도 변동의 하나 |
| 반복 | 같은 sweep 2번 연달아 | 실물끼리의 하한 (Swevers식 반복) |
| 시간 | 켠 직후, 약 2시간 뒤 | 온도(Simoni). FCI 상태에 관절 온도가 없어서 켠 뒤 경과 시간으로 대신한다 |
| 방향 | press ±, B2 ± | 방향 비대칭, Fs와 c 분리 |
| gain | Kp 80, Kd 4 고정 | 정책과 같은 경로. 바꾸지 않는다 |

### 2-6. 하지 않는 것, 주의

- **박스 자세(pregrasp, 판이 박스를 잡는 자세)는 하지 않는다.** 판이 책상이나 박스에 닿는 범위라 시험 범위 확인이 따로 필요하다. 자세 의존이 크게 나오면 그때 정한다.
- 위치 모드는 이번에 하지 않는다(결론 3, 추후).
- Kp, Kd, 충돌 임계값, Desk EE 설정을 세션 중에 바꾸지 않는다.

### 2-7. 다른 자세: 같은 토크 재생으로 비교

**무엇을 보나:** ready에서 식별한 값 하나로 다른 자세의 실물 q를 얼마나 맞추나. 1-5와 같은 재생(실물 τ_J,d를 그대로 넣고 200 ms 구간마다 실물 상태로 다시 맞춤)을 오늘 데이터 전부에 한다.
- 자세끼리 q를 바로 비교하지 않는다(2-2). **같은 값으로 재생했을 때 자세마다 오차가 얼마나 다른가** 를 비교한다.
- 자세마다 관성 M(q)이 다르지만 sim이 URDF로 계산하므로 재생에 이미 들어 있다.
- 되먹임이 없어서 오차가 쌓이지 않는다. 그래서 A(같은 q_d)보다 plant 차이를 더 직접 본다.

**실물에서 지킬 것 (재생에 쓰려면)**

| 항목 | 이유 |
|---|---|
| 토크 모드 (`command_interface:=effort`) | 위치 모드 bag의 τ_J,d는 우리가 보낸 토크가 아니다(Franka 내부 임피던스가 만든 값). 재생 입력으로 못 쓴다 |
| 양팔 `robot_state`를 bag으로 (3-3 `rec`) | 1 kHz q, q̇, τ_J,d가 여기에만 있다. 끊긴 구간(간격 > 2 ms)은 버리므로 기록 중 무거운 작업을 하지 않는다 |
| 판·손이 아무것에도 닿지 않음 | 접촉력은 τ_J,d에 없다. 닿은 구간은 재생이 틀린다 |
| EE 구성과 질량을 NOTES에 | sim asset을 같은 것으로 맞춘다. 11-17은 Franka Hand였다 |
| 같은 sweep을 자세마다, ready는 2번 | ready 1회차 대 2회차가 "같은 자세, 다른 시행" 기준이다 |
| press도 같은 bag에 | press 구간도 그대로 재생된다. 정지마찰 문턱을 sim이 맞추는지 바로 본다 |

시험 관절이 아닌 관절은 실물에서 PD로 붙잡혀 있다. 재생에서는 그 관절에도 실물 τ_J,d를 그대로 넣는다(11-17에서 200 ms 뒤 0.45 mrad로 잘 맞았다).

**자세**

| 자세 | 관절값 (양팔) | 할지 | 이유 |
|---|---|---|---|
| ready | 3-2 `ready2` (j2 −0.79, j4 −2.36) | 필수 | 기준. 11-17과 같은 관절값 |
| hover | 3-2 `hover2` (j2 +0.90, j4 −1.96) | 필수 | 정책이 쓰는 자세. j2가 ready와 반대쪽 |
| H2 | `0 -0.3 0 -2.0 0 1.7 0.7854` (j2 −0.3) | 시간 남으면 | j2가 둘 사이. 자세에 따라 값이 바뀌면 j2 하중을 따라 이어지는지 본다. 11-17에서 오른팔이 서 본 자세(다른 base) |

박스 pregrasp 자세는 여전히 하지 않는다(위).

**분석 (5070, 1-5와 같은 방법)**

1. 자세·팔·회차마다 200 ms 구간으로 자르고, 11-17 식별값(오른팔 ready)으로 재생한다. 관절별 10 / 50 / 200 ms 오차와 토크 환산 표를 만든다(1-5 표와 같은 꼴).
2. 아래처럼 비교한다. 기준은 **같은 자세 반복 차이**(ready 1회차 대 2회차)이다.

| 비교 | 반복 차이와 비슷하면 | 반복 차이보다 크면 |
|---|---|---|
| ready 대 hover (대 H2) | 자세와 상관없이 값 하나로 된다 | 자세 의존. 관절별로 몇 Nm인지 |
| 오른팔 대 왼팔 (같은 자세) | 양팔 같은 값 | 팔별 값이 필요 |
| 켠 직후 대 약 2시간 뒤 | 온도 영향 작음 | 시간·온도 의존 |

3. 반복 차이보다 크면 조건마다 다시 맞춘다. 재생 오차를 비용으로 A, Fs, Fd, cv, c를 CMA-ES로 찾는다(1 kHz, 100 Hz 둘 다). 그리고 "조건 i 값으로 조건 j를 재생한 오차" 표를 만든다. 대각선(자기 값)과 대각선 밖의 차이가 조건 의존의 크기이고, DR 범위의 근거가 된다.
4. 1-5의 j7·j5 정지 구간 현상(모델로는 움직여야 하는데 실물은 멈춤)이 자세·팔마다 몇 %인지도 같은 방식으로 센다.

---

## 3. 세션 1 순서 (A + B1, 코드 수정 없음)

### 3-0. 준비

- **source 순서와 빌드 옵션은 probe 문서 0절을 따른다.** jh_ws 먼저, jw_ws 나중.
- **bag을 기록하는 동안 로봇 PC에서 colcon 빌드를 하지 않는다.**
  - 컴파일이 CPU를 잡아먹으면 1 kHz 제어 루프가 늦어진다. 그러면 데이터가 오염되거나 Franka가 통신 제약 reflex로 멈춘다.
  - 코드 편집은 괜찮다. 빌드는 run 사이 로봇이 쉬는 때나 세션이 끝난 뒤에 한다.
  - 컨트롤러가 떠 있는 동안 같은 패키지를 빌드했으면 T1을 다시 띄운다.
- **Desk EE 설정을 지금 달린 것(판, 볼트, 패드 등)과 맞춘다.** 컨트롤러의 중력 보상은 Desk 값을 쓴다.
- **전원 켠 시각을 적는다.** 시간·온도 비교의 기준이다.
- 비상정지를 손에 둔다. hover 시험 전에는 **박스를 치운다**.

`NOTES` (T4에 한 번 붙여 넣고, 시험마다 그대로 넘긴다):
```bash
NOTES="notes:=dual on Husky, EE <판/hand 구성> <질량> kg (Desk 값), collision 100/80 Nm 100 N set <시각>, power on <시각>, pose <ready|hover>"
```

### 3-1. T1: 양팔 토크 모드 컨트롤러

```bash
ros2 launch fr3_husky_controller fr3_action_controller.launch.py \
  robot_side:=dual load_gripper:=false command_interface:=effort
```
- 로그에 `dual_fr3_action_controller`와 양팔 `*_franka_robot_state_broadcaster`가 activated로 나와야 한다.
- 박스 정책 launch가 아니라 컨트롤러만 띄운다. probe가 정책 대신 `/policy_joint_command`를 보낸다.

### 3-2. T2: 충돌 임계값과 자세

충돌 임계값(T1을 띄울 때마다, 11-17·박스 실험과 같은 값):
```bash
ros2 service call /service_server/set_force_torque_collision_behavior franka_msgs/srv/SetForceTorqueCollisionBehavior \
  "{lower_torque_thresholds_nominal: [100.0, 100.0, 100.0, 100.0, 100.0, 80.0, 80.0], upper_torque_thresholds_nominal: [100.0, 100.0, 100.0, 100.0, 100.0, 80.0, 80.0], \
    lower_force_thresholds_nominal: [100.0, 100.0, 100.0, 100.0, 100.0, 100.0], upper_force_thresholds_nominal: [100.0, 100.0, 100.0, 100.0, 100.0, 100.0]}"
```

자세 이동:
```bash
# ready (양팔, j1 = 0. 11-17과 같은 관절값)
ready2() { ros2 run fr3_husky_task_manager move_to_joint \
  --left-target-positions  0.0 -0.7854 0.0 -2.3562 0.0 1.5708 0.7854 \
  --right-target-positions 0.0 -0.7854 0.0 -2.3562 0.0 1.5708 0.7854; }

# hover (박스 정책 시작 자세, dual_fr3_box_torque_eval_experi_step.md 4-1과 같음)
hover2() { ros2 run fr3_husky_task_manager move_to_joint \
  --left-target-positions  0.1170 0.9006 -0.1363 -1.9593 -1.0052 1.5076 0.4869 \
  --right-target-positions -0.1170 0.9006 0.1363 -1.9593 1.0052 1.5076 1.0839; }

# (선택) H2 (2-7. j2가 ready와 hover 사이)
h2pose() { ros2 run fr3_husky_task_manager move_to_joint \
  --left-target-positions  0.0 -0.3 0.0 -2.0 0.0 1.7 0.7854 \
  --right-target-positions 0.0 -0.3 0.0 -2.0 0.0 1.7 0.7854; }
```
- **Husky에서 양팔 ready는 처음이다.** move_to_joint는 MoveIt으로 충돌 없는 경로를 계획하지만, 첫 이동은 팔이 Husky 위 카메라나 서로에게 가까이 가지 않는지 눈으로 본다.
- ready가 Husky에서 불편하면 H2(`0 -0.3 0 -2.0 0 1.7 0.7854`)를 ready 대신 쓰고 NOTES에 적는다. 11-17과는 base와 EE가 달라 어차피 오늘 값이 새 기준이다.
- probe는 시작 전에 모든 trial이 관절 한계에서 0.02 rad 안쪽인지, 이동 0.12 rad와 속도 0.8 rad/s를 넘지 않는지 검사한다. 걸리면 시작하지 않는다.

### 3-3. T3: bag

```bash
rec() { mkdir -p ~/jw_ws/bags && ros2 bag record -o ~/jw_ws/bags/fric1125_$1_$(date +%m%d_%H%M%S) \
  /dual_fr3/joint_states /policy_joint_command /rosout \
  /left_franka_robot_state_broadcaster/robot_state /right_franka_robot_state_broadcaster/robot_state; }
```
- `robot_state`에 1 kHz q, q̇, τ_J, **τ_J,d**, q_d가 들어 있다. 분석은 이것으로 한다.
- 시작 전에 `ros2 topic list`로 토픽 이름이 맞는지 본다.

### 3-4. T4: probe

```bash
probe() { ros2 launch fr3_husky_nn_policy fr3_command_response_probe.launch.py \
  robot:=dual launch_controller:=false command_interface:=effort dry_run:=false "$@"; }

PRESS='press_levels_rad:=[0.003, 0.0045, 0.006, 0.0075, 0.009, 0.0105, 0.012, 0.0135, 0.015, 0.0165, 0.018, 0.0195, 0.021, 0.0225]'
```

| 시험 | T4 명령 (오른팔 예. 왼팔은 `excite_arm:=left`, label의 R → L) | 시간 |
|---|---|---|
| sweep | `probe excite_arm:=right label:=ready_R_sweep1 "$NOTES"` | 약 10분 (trial 21개) |
| press + | `probe excite_arm:=right label:=ready_R_press_pos tests:="[press]" press_direction:=1.0 "$PRESS" "$NOTES"` | 약 6분 |
| press − | `probe excite_arm:=right label:=ready_R_press_neg tests:="[press]" press_direction:=-1.0 "$PRESS" "$NOTES"` | 약 6분 |

- 처음 한 번은 `dry_run:=true`로 `q0 latched`와 `[1/N]`이 찍히는지만 본다. probe 함수의 `dry_run:=false`보다 뒤에 넣으면 덮어쓴다.
- press의 hold 2 s, rest 1.5 s는 launch 인자가 없어 기본값 그대로다. 관절 하나, 방향 하나에 약 50 s다.
- 시험 하나를 돌리는 방법은 probe 문서와 같다: `rec <label>` → `probe ...` → `pstart` → 끝나면 T4, T3 Ctrl+C.
- 결과는 `data/command_response/real/` 아래 `<날짜_시각>_..._<label>/`에 metadata와 trial별 CSV로 쌓인다.

### 3-5. 순서

| 순서 | 자세 | 팔 | 시험 (label) | 시간 | 보는 것 |
|---|---|---|---|---|---|
| 1 | ready (전원 켠 직후) | R | sweep 2번 연달아 (`ready_R_sweep1`, `ready_R_sweep2`) | 20분 | 반복 하한, 식었을 때 |
| 2 | ready | R | press +, − | 12분 | 문턱, Fs/c 분리 |
| 3 | ready | L | sweep 2번 (`ready_L_sweep1`, `ready_L_sweep2`) | 20분 | 팔 차이, 반복 |
| 4 | ready | L | press +, − | 12분 | |
| 5 | hover (**박스 치움**) | R | sweep 1번, press +, − | 22분 | 자세 차이 |
| 6 | hover | L | sweep 1번, press +, − | 22분 | |
| 7 | ready (켠 지 약 2시간) | R, L | sweep 1번씩 (`ready_R_sweep_warm`, `ready_L_sweep_warm`) | 20분 | 시간·온도 (1, 3과 비교) |
| 8 (선택) | H2 | R, L | sweep 1번씩 (`h2_R_sweep1`, `h2_L_sweep1`) | 20분 | 자세 차이가 j2를 따라 이어지나 (2-7) |

- 다 하면 약 2시간 10분(8번까지 2시간 30분)에 자세 이동 시간이 더해진다.
- 줄여야 하면 3번의 두 번째 sweep, 5·6번의 press −부터 뺀다. 1, 2, 5, 7(R)은 꼭 한다.
- 각 시험의 시작·끝 시각과 특이사항(소리, reflex, 끊김)을 기록지에 적는다.

### 3-6. 문제 생길 때

| 증상 | 할 일 |
|---|---|
| `q0 latched` 전에 한계 검사로 거부 | hover에서 j2·j4 범위가 걸린 것. 해당 관절을 `joints:=`에서 빼고 NOTES에 적는다 |
| probe가 q0로 못 돌아와 타임아웃 (`home_timeout_s` 30 s) | 정지마찰 영역(손목 최대 14 mrad)이 허용 오차 10 mrad보다 넓어 생길 수 있다. 다시 `pstart`. 반복되면 그 관절만 따로 |
| reflex로 멈춤 | T1을 다시 띄우고 충돌 임계값을 다시 넣는다. 시각을 적는다 |
| 빌드 중이었다 | 그 run은 버리고 빌드가 끝난 뒤 다시 한다 |

---

## 4. B2 구현 명세 (로봇 PC, C++)

정책 경로(`PolicyControl`)는 건드리지 않는다. **새 action 서버 하나** 를 `GravityCompensation`처럼 따로 만든다. 서버는 등록 매크로(`REGISTER_FR3_ACTION_SERVER`)로 컨트롤러에 붙고, goal을 보낼 때만 돈다.

### 4-1. 파일

| 파일 | 할 일 |
|---|---|
| `fr3_husky_msgs/action/JointTorqueProbe.action` | 새로. 4-2 |
| `fr3_husky_msgs/CMakeLists.txt` | `rosidl_generate_interfaces`에 위 파일 추가 |
| `fr3_husky_controller/include/fr3_husky_controller/servers/fr3/joint_torque_probe_action_server.hpp` | 새로. `gravity_compensation_action_server.hpp`를 본떠 만든다 |
| `fr3_husky_controller/src/servers/fr3/joint_torque_probe_action_server.cpp` | 새로. 4-3. 끝에 `REGISTER_FR3_ACTION_SERVER(JointTorqueProbe, "fr3_joint_torque_probe")` |
| `fr3_husky_controller/CMakeLists.txt` | 소스 목록(`src/servers/fr3/gravity_compensation_action_server.cpp` 옆)에 추가 |
| (선택) `fr3_husky_nn_policy/fr3_husky_nn_policy/joint_torque_probe_runner.py` + `setup.py` entry point | 관절 × 방향 × 반복을 goal로 차례로 보내고 결과를 CSV와 metadata로 남김. 없으면 `ros2 action send_goal`로 하나씩 |

가져다 쓸 코드:

| 필요한 것 | 어디서 |
|---|---|
| Isaac PD 식, ±87/12 Nm, 1000 Nm/s 변화율 제한 | `policy_control_action_server.cpp` `writeIsaacEffortCommand` (상수는 `.hpp`의 `kIsaacStiffness` 등). **복사해서 쓰고 정책 쪽 코드는 그대로 둔다** |
| 로봇 상태 감시 (reflex, mode, 로봇 시각 멈춤) | `PolicyControl::robotControlInterrupted` |
| 로봇 상태 포인터 | `PolicyControl::onStart`의 `model_updater_.getFrankaRobotState(r)` |
| 양팔 인덱스 (`arm × 7 + joint`) | `PolicyControl`의 `controlled_robot_index_ * FR3_DOF` |
| 1 kHz debug 발행 | `PolicyControl` 생성자의 `policy_position_debug` publisher |
| 명령 쓰기 | `fr3_model_updater_.writeCommand(torque)`. 중력은 Franka가 더한다 |
| 끝낼 때 | `GravityCompensation::onStop`처럼 `model_updater_.haltCommands()` |

### 4-2. action 정의 (`JointTorqueProbe.action`)

```
# Goal
string excite_arm              # left | right (single-arm controller: must match robot_side)
uint8  joint                   # 1..7
float64 direction              # +1 or -1
float64 start_torque_nm        # ramp start (default 0). |value| <= 0.5
float64 ramp_rate_nm_s         # default 0.05. (0, 0.2]
float64 max_torque_nm          # ramp cap. j1-j4 <= 2.0, j5-j7 <= 1.5
float64 hold_extra_nm          # after breakaway hold tau_break + direction*extra. 0 = stop at breakaway. <= 0.3 (wrist <= 0.15)
float64 hold_max_s             # <= 0.5
float64 settle_s               # PD hold before the ramp (same dwell every trial). default 1.0
float64 post_hold_s            # PD hold after stop. default 1.0
float64 move_detect_rad        # breakaway: |q - q_start| > this. default 0.001
float64 stop_excursion_rad     # default 0.03 (j1-j4), 0.02 (j5-j7). <= 0.05
float64 stop_speed_rad_s       # default 0.3. <= 0.5
bool    dry_run                # compute the test torque but write PD hold only
---
# Result
bool    success
string  message
string  stop_reason            # max_torque | hold_time | excursion | speed | robot_error | other_joint_drift | timeout | canceled
float64 breakaway_torque_nm    # tau command at detection (NaN if none)
float64 breakaway_time_s       # from ramp start
float64 max_excursion_rad
float64 max_speed_rad_s
---
# Feedback
string  phase                  # settle | ramp | hold | stop | post
float64 tau_test_nm
float64 excursion_rad
```

### 4-3. 서버 동작 (1 kHz `compute`)

```
acceptGoal:
  effort 인터페이스가 아니면 거부 (GravityCompensation과 같음)
  joint 1..7, direction ±1, 위 범위를 넘는 값은 거부
  dual 컨트롤러면 excite_arm으로 팔 인덱스, 한팔이면 robot_side와 같아야 함

onStart:
  q_hold = 측정 q (모든 팔, 모든 관절)        # 모든 관절의 PD 목표
  prev_effort = 0 (변화율 제한기 상태)
  로봇 상태 포인터 확보, 감시 상태 초기화
  t = 0, phase = settle

compute (매 1 ms):
  1) 로봇 상태 감시 (robotControlInterrupted와 같은 조건) → 걸리면 ABORTED(robot_error)
  2) 모든 관절 i: tau_pd[i] = 80 (q_hold[i] - q[i]) + 4 (0 - qdot[i])
  3) 시험 관절 j의 토크:
       settle: tau_j = tau_pd[j]                        (settle_s 동안)
       ramp:   tau_j = start + direction * rate * t_ramp
               |tau_j| >= max_torque → stop (max_torque)
               |q[j] - q_start_j| > move_detect → tau_break = tau_j, t_break 기록 → hold (또는 hold_extra 0이면 stop)
       hold:   tau_j = tau_break + direction * hold_extra  (상수)
               t_hold > hold_max_s → stop (hold_time)
       모든 단계: |q[j] - q_start_j| > stop_excursion → stop (excursion)
                  |qdot[j]| > stop_speed → stop (speed)
       stop:   q_hold[j] = 그 순간의 q[j]로 바꾸고 tau_j = tau_pd[j] (PD로 잡음) → post
       post:   tau_j = tau_pd[j], post_hold_s 지나면 SUCCEEDED
     dry_run이면 tau_j를 계산·기록만 하고 실제로는 tau_pd[j]를 쓴다
  4) 다른 관절이 q_hold에서 0.01 rad 넘게 벗어나면 ABORTED(other_joint_drift)
  5) 모든 관절에 ±87/12 Nm 자르기 → 1000 Nm/s 변화율 제한 (정책 경로와 같은 식, 같은 순서)
  6) writeCommand(tau), debug 발행 (4-5), feedback (10 Hz 정도면 충분)
  7) 전체 시간 > settle + max_torque/rate + hold_max + post + 5 s → ABORTED(timeout)

onStop: haltCommands(), 결과 채우기 (stop_reason, breakaway, max excursion/speed)
```

- q_start_j는 ramp에 들어가는 순간의 q[j]다(settle 끝).
- stop에서 토크는 tau_hold(최대 약 1.5 Nm)에서 PD 값으로 바뀐다. 1000 Nm/s 제한기를 거치므로 1~2 ms에 걸쳐 바뀐다. 11-17 step 1.6 Nm도 같은 제한기로 문제없었다.
- 우선순위와 선점은 `GravityCompensation`과 같게 둔다(`priority 10`, 선점 안 함).
- 시험 관절의 토크 명령은 debug에 남긴다. 실제로 걸린 τ_J,d는 robot_state로 따로 남는다.

### 4-4. 안전 기본값

| 항목 | j1~j4 | j5~j7 | 이유 |
|---|---|---|---|
| ramp_rate | 0.05 Nm/s | 0.05 Nm/s | 문턱 1 Nm까지 20 s. 조건마다 같게 (정지마찰은 올리는 속도와 대기 시간에 따라 달라질 수 있음) |
| max_torque | 1.5 Nm | 1.5 Nm | 예상 문턱 최대 1.27 Nm(j5 −) + 여유 |
| hold_extra | 0.2 Nm | 0.1 Nm | j7(관성 0.063)에 0.1 Nm면 1.6 rad/s². 0.1 s에 0.16 rad/s |
| hold_max | 0.5 s | 0.3 s | |
| stop_excursion | 0.03 rad | 0.02 rad | 판 끝 이동 2~3 cm |
| stop_speed | 0.3 rad/s | 0.3 rad/s | |
| 다른 관절 이탈 | 0.01 rad | 0.01 rad | PD로 잡혀 있어야 함 |

- 움직이기 시작한 뒤 예상 이동량은 j2(관성 1.76)에 0.2 Nm를 0.5 s 걸어도 약 14 mrad, 0.06 rad/s다.
- 손목은 출발 순간 마찰이 크게 떨어지면 빨라질 수 있다. stop_speed가 먼저 걸린다.

### 4-5. debug 토픽

`~/joint_torque_probe_debug` (`std_msgs/Float64MultiArray`, 1 kHz). bag에 같이 기록한다.

```
[ros_time_s, phase(0 settle,1 ramp,2 hold,3 stop,4 post), arm(0 left,1 right), joint(1-7),
 tau_test_cmd, tau_test_applied(after limits), q_test, q_start_test, qdot_test, tau_break(NaN until detected)]
```

### 4-6. 빌드

- 빌드 옵션(pinocchio 링크 옵션 포함)은 probe 문서 0절 그대로 한다. msgs가 바뀌므로 `fr3_husky_msgs`부터 빌드한다.
  ```bash
  cd ~/jw_ws && colcon build --symlink-install --packages-select fr3_husky_msgs fr3_husky_controller
  ```
- **세션 1을 기록하는 동안에는 빌드하지 않는다**(3-0).

### 4-7. 확인 순서

| 단계 | 어디서 | 내용 | 통과 조건 |
|---|---|---|---|
| 1 | MuJoCo (`use_mujoco:=true`) | j4 +, 기본값 | settle → ramp → MuJoCo 마찰 값 근처에서 출발 감지 → hold → stop → post, SUCCEEDED. debug 순서가 맞음 |
| 2 | MuJoCo | stop_excursion 0.002로 일부러 작게 | stop_reason excursion, 팔이 PD로 멈춤 |
| 3 | MuJoCo | goal 도중 cancel | 바로 PD로 잡고 끝남 |
| 4 | 실물 | j4 +, `dry_run: true` | 팔이 안 움직이고 max_torque로 끝남. debug의 tau_test_cmd만 올라감 |
| 5 | 실물 | j4 +, `hold_extra_nm: 0` | 문턱에서 바로 멈춤. breakaway_torque가 B1(press) 문턱과 비슷한지 |
| 6 | 실물 | j4 +, hold 0.2 Nm | 이동 < 0.03 rad, 소리·reflex 없음 |
| 7 | 실물 | j1~j3 → j5~j7 차례로 | 손목은 hold_extra 0.1 |

### 4-8. 세션 2 실험 (B2)

```bash
ros2 action send_goal /fr3_joint_torque_probe fr3_husky_msgs/action/JointTorqueProbe \
  "{excite_arm: right, joint: 4, direction: 1.0, start_torque_nm: 0.0, ramp_rate_nm_s: 0.05, max_torque_nm: 1.5,
    hold_extra_nm: 0.2, hold_max_s: 0.5, settle_s: 1.0, post_hold_s: 1.0, move_detect_rad: 0.001,
    stop_excursion_rad: 0.03, stop_speed_rad_s: 0.3, dry_run: false}" --feedback
```
- 자세 ready, 오른팔부터. j2, j4, j6 우선, 가능하면 7개 모두.
- ±방향, 각 2번 반복. hold_extra는 0.1과 0.2 두 가지(가속도 두 개 → I, Fd 분리).
- 한 goal이 30 s 안팎이라 관절 3개 × 2 방향 × 2 반복 × 2 hold ≈ 12분이다.
- bag은 3-3 토픽에 `/dual_fr3_action_controller/joint_torque_probe_debug`를 더한다(이름은 `ros2 topic list`로 확인).
- 시간을 줄이려면 `start_torque_nm`을 B1 문턱보다 0.3 Nm 낮게 준다. 단 모든 조건에서 같은 값을 쓴다.

---

## 5. (선택) probe에 연속 ramp 모드 추가 (Python)

press 계단(0.12 Nm 간격)보다 매끄러운 문턱이 필요하면 probe에 시험 하나를 더한다. C++ 수정은 없다.

- `command_response_profiles.py`: `ramp_segments(rate_rad_s, max_rad, direction, hold_s, rest_s, pre_s)`
  - q_d = q0 + direction × rate × t로 max까지 올리고, 잠깐 유지했다가 q0로 돌아온다.
  - 0.05 Nm/s면 rate = 0.05/80 = 0.625 mrad/s. 20 Hz step당 0.03 mrad라 사실상 연속이다.
- `PER_JOINT_TESTS`에 `"ramp"`를 추가하고, launch `PROBE_ARGS`에 ramp 인자를 추가한다.
- 관절이 멈춰 있는 동안 τ_J,d가 곧 토크 ramp다. 움직이면 PD가 잡으므로 안전하다.
- 같은 모드로 속도를 여러 개 주면 일정 속도 실험(마찰-속도 곡선, Stribeck 확인)도 된다. 일정 속도 구간에서는 Kp·e − Kd·v = F(v) − c이다.

---

## 6. 분석 (dual_fr3_lab, 5070)

| 분석 | 입력 | 출력 |
|---|---|---|
| bag 추출 | 양팔 robot_state 1 kHz, `/policy_joint_command` | trial별 q, q̇, τ_J,d, τ_J, q_d |
| 반복 하한 | 같은 조건 sweep 1회차 대 2회차 | 관절별 RMSE [mrad]. 결론 1의 X |
| press 문턱 | press ± trial의 τ_J,d와 q | 관절·조건별 τ₊, τ₋ → Fs, c와 그 흩어짐 |
| 조건별 식 오차 | 실물 q, q̇, q̈와 τ_J,d (식 오차: 실물 움직임을 식에 넣어 필요한 토크 비교) | 반복·방향·자세·시간·팔별 마찰 차이 [Nm]. 결론 1의 Y |
| 조건별 fit | A sweep, Isaac 1 kHz와 100 Hz | 자세·팔별 A, Fs, Fd, cv, c. 교차 검증 RMSE 표(자세 i 값으로 자세 j 재생). 결론 2 |
| 토크 재생 (2-7) | 실물 τ_J,d(t)를 Isaac(Kp = Kd = 0)에 그대로 넣고 200 ms마다 실물 상태로 다시 맞춤 | 10 / 50 / 200 ms 뒤 q 오차. 자세·팔·시간별. 기준은 1-5(11-17 ready 200 ms 9.05 mrad)와 ready 반복 차이 |
| B2 재생 | B2의 τ(t)를 sim에 그대로 | 출발 시각, 유지 구간 q(t) 실물 대 sim |

- 불확실성은 반복 실험의 흩어짐과 bootstrap(시행을 다시 뽑아 fit)으로 낸다. **CMA-ES 공분산은 탐색 분포의 폭이라 신뢰구간이 아니다.**
- sim은 오늘 장착된 EE와 같은 asset으로 맞춘다.

## 7. 결과 기록 (실험하면서 채움)

| 순서 | label | 시작 시각 | 켠 뒤 [분] | 결과 (completed / aborted) | 메모 |
|---|---|---|---|---|---|
| 1 | ready_R_sweep1 | | | | |
| 1 | ready_R_sweep2 | | | | |
| 2 | ready_R_press_pos | | | | |
| 2 | ready_R_press_neg | | | | |
| 3 | ready_L_sweep1 | | | | |
| 3 | ready_L_sweep2 | | | | |
| 4 | ready_L_press_pos | | | | |
| 4 | ready_L_press_neg | | | | |
| 5 | hover_R_sweep1 | | | | |
| 5 | hover_R_press_pos | | | | |
| 5 | hover_R_press_neg | | | | |
| 6 | hover_L_sweep1 | | | | |
| 6 | hover_L_press_pos | | | | |
| 6 | hover_L_press_neg | | | | |
| 7 | ready_R_sweep_warm | | | | |
| 7 | ready_L_sweep_warm | | | | |
| 8 | h2_R_sweep1 (선택) | | | | |
| 8 | h2_L_sweep1 (선택) | | | | |

장착·EE·Desk 값·충돌 임계값·전원 켠 시각:

## 참고

- [control.md](control.md): 제어기와 plant 나누기, 지연 공식, SysID 개념
- [fr3_command_response_probe_experi_step.md](fr3_command_response_probe_experi_step.md): probe 사용법, source, 빌드 옵션, 11-17 순서
- `data/fr3_command_response_right_20261117/README.md`: 11-17 데이터
- [dual_fr3_box_torque_eval_experi_step.md](dual_fr3_box_torque_eval_experi_step.md): 양팔 hover 자세, 충돌 임계값
- dual_fr3_lab `docs/dual_fr3_joint_dynamics.md`: 11-17 SysID 수식과 결과, Isaac 반영
- Bittencourt & Gunnarsson, "Static Friction in a Robot Joint: Modeling and Identification of Load and Temperature Effects", ASME JDSMC 2012
- Simoni et al., "Friction Modeling with Temperature Effects for Industrial Robot Manipulators", IROS 2015; "Modelling the temperature in joint friction of industrial manipulators", Robotica 2018
- Swevers et al., "Optimal Robot Excitation and Identification", IEEE T-RA 1997
- Gaz et al., "Dynamic Identification of the Franka Emika Panda Robot With Retrieval of Feasible Parameters Using Penalty-Based Optimization", RA-L 2019
