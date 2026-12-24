# Husky 베이스: 바퀴 명령 배율 수정과 직진 SysID (12-23·12-24)

실물 Husky에서 Twist 명령과 실제 이동을 비교했다. 그 결과 실제 이동이 명령의 절반이었고, 원인은 컨트롤러 코드에 있었다. 이 문서는 실험한 것, 관측한 사실, 바꾼 것을 정리한다. 회차별 진행과 기록은 진행표 `experi_261221_husky`(12-23 세션)와 `experi_261223_husky`(12-24 세션)에 있다.

## 요약

- 고치기 전(12-23): **Husky가 모든 속도에서 Twist 명령의 0.48–0.52배로 움직였다.** odom은 줄자와 맞았다(0.97–1.01).
- 원인: yaml의 `wheel_encoder_multiplier` 0.5271이 엔코더 읽기(odom)에만 곱해지고, 바퀴 명령에는 안 들어갔다.
- **바꾼 것: `fr3_husky_model_updater.cpp`의 바퀴 명령을 ÷ `wheel_encoder_multiplier`로 바꿨다(a8a4b55). yaml 값은 그대로다.**
- 고친 뒤(12-24): 실제/명령 0.96–1.01, odom은 그대로 맞다. P 제어 정지 오차는 −5.4 mm에서 −2.3 mm로 줄었다.
- **같은 Twist에 고치기 전보다 약 2배 빨리 움직인다.** 예전 동작에 맞춰 둔 속도·게인이 있으면 다시 확인해야 한다.
- 아직 직진만 쟀다. 회전(`wheel_separation_multiplier` 1.90339가 맞는지), 긴 직진, 곡선은 `experi_261224_husky`에서 잰다.

## 1. 실험

| 세션 | 시각 | 컨트롤러 | 한 것 | 진행표 | 데이터 (5070) |
|---|---|---|---|---|---|
| 12-23 | 22:11–22:26, 22:38– | 고치기 전 | 직진 계단 26회(0.05 / 0.15 / 0.20 / 0.30 m/s, 앞·뒤), P 제어 정지 6회(안전장치로 중단) + 다시 6회 | `experi_261221_husky` | `~/bags/robot_261221/husky_sysid_261221` |
| 12-24 | 00:19–00:29 | 고친 뒤 (a8a4b55) | 직진 확인 2회, 직진 계단 14회(0.02–0.30 m/s), P 제어 정지 4회(30 / 50 cm) | `experi_261223_husky` | `~/bags/robot_261223/husky_sysid_261223` |

두 세션 모두 팔은 HuskyMove가 지금 자세로 잡았고, 물체는 없었다. 진행표 이름과 세션 날짜가 하루씩 다르다. 진행표를 쓴 날짜가 이름이다.

**측정 방법**
- **명령**: 스크립트 `fr3_husky_controller/scripts/husky_sysid_cmd.py`가 `/cmd_vel`로 0 1 s → 계단 → 0을 보낸다. 회차마다 bag을 남긴다.
- **실제 이동**: 차체 옆에 붙인 지시점과 바닥 줄자로 잰다. 시작·끝 눈금을 손으로 읽어 스크립트에 친다.
- **함께 기록하는 것**:
  - `/odom` (바퀴 odom, 50 Hz)
  - `/dual_fr3_husky/joint_states`의 바퀴 4개 (100 Hz)
  - `/imu/data` (자이로)
- **분석**: 5070에서 `dual_fr3_lab/scripts/tools/mobile_base/husky_sysid_fit.py`로 한다. bag의 명령으로 컨트롤러 필터·가속 제한을 다시 계산해 기준 속도를 만들고, 바퀴 속도와 줄자에 맞춘다. P 제어는 `husky_pgoal_check.py`로 분석한다.
  - 두 도구 모두 값을 아는 가짜 Husky로 먼저 검증했다.

## 2. 관측한 사실

### 2.1 고치기 전 (12-23)

| 무엇 | 값 |
|---|---|
| 실제 이동 / 명령 | 0.48 (0.05 m/s), 0.50 (0.15), 0.52 (0.20), 0.51 (0.30) |
| 줄자 / odom | 0.97–1.01 → **odom은 맞다** |
| 바퀴 엔코더 값 × 0.1651 m / 명령 | 0.99–1.05 → 엔코더 단위로는 명령만큼 돌았다고 나온다 |
| 명령 → 바퀴 지연 | d 35–50 ms, 1차 지연 τ 0–25 ms (속도·방향과 무관) |
| 저속 | Twist 약 0.010 m/s 아래에서 바퀴가 0이 된다 |
| P 제어 정지 (30 / 40 / 50 cm) | 6회 모두 덜 가서 섰다. odom 오차 −5.3 ~ −5.5 mm, 1 cm 안 도착 4.6 / 5.4 / 6.2 s |
| 직진 중 odom 옆·yaw | 모든 회차 0.000 (좌우 바퀴 값이 같다) |

- 처음 P 제어 6회는 스크립트 안전장치가 멈췄다. 명령 적분이 목표의 1.3배 + 5 cm를 넘으면 멈추는데, 배율 0.5 때문에 그 선을 넘었다.
- 그래서 안전장치를 2.5로 늘려 6회를 다시 했다.

### 2.2 원인 (코드)

yaml(`fr3_husky_controller/config/fr3_husky_ros_controllers.yaml`) 값이 읽기와 명령에 다르게 쓰였다.

| yaml 값 | 읽기 (엔코더 → odom) | 명령 (Twist → 바퀴), 고치기 전 |
|---|---|---|
| `wheel_radius` 0.1651 × `wheel_radius_multiplier` 0.9455 | 쓴다 | 쓴다 |
| `wheel_separation` 0.55 × `wheel_separation_multiplier` 1.90339 | 쓴다 | 쓴다 |
| `wheel_encoder_multiplier` 0.5271 | 쓴다 (`fr3_husky_model_updater.cpp` 211–212행: 엔코더 값 × 0.5271 = 실제 바퀴 속도) | **안 쓴다** |

- 컨트롤러 안의 바퀴 속도는 실제 바퀴 rad/s 단위다. 하드웨어 인터페이스는 엔코더 단위로 주고받는다.
- 그런데 읽을 때만 엔코더 → 실제(× 0.5271)로 바꾸고, 명령은 실제 단위 그대로 하드웨어에 보냈다. 그래서 실제 이동이 명령의 0.5271배가 된다. 실측 0.48–0.52와 맞는다.
- 이 비대칭은 676804d(2026-05-20, "add wheel_encoder_multiplier param and calibrate wheel odometry for real robot")에서 생겼다.
  - 그 전에는 0.5271이 `wheel_radius_multiplier`(반지름 0.147)였다. 반지름은 읽기·명령 둘 다에 곱해진다.
  - 그 커밋에서 반지름을 0.1651 × 0.9455로 바꾸고, 0.5271은 새 파라미터 `wheel_encoder_multiplier`로 옮겼다. 이 파라미터는 읽기에만 곱해진다.
  - odom 보정이 목적이었던 것으로 보인다. 명령이 절반이 된 것은 부작용으로 보인다. 의도였는지는 원저자에게 확인이 필요하다.

### 2.3 고친 뒤 (12-24)

| 무엇 | 12-23 (고치기 전) | 12-24 (고친 뒤) |
|---|---|---|
| 실제 이동 / 명령 | 0.48–0.52 | **0.957–1.011** (16회, 0.02–0.30 m/s) |
| 줄자 / odom | 0.97–1.01 | 0.97–1.04 (읽기 쪽을 안 바꿨으므로 같다) |
| 바퀴 엔코더 값 × 0.1651 m / 명령 | 0.99–1.05 | 1.95–1.99 (계산값 1 / (0.5271 × 0.9455) ≈ 2.0과 같다. 엔코더 단위 때문이고 정상이다) |
| 명령 → 바퀴 지연 | d 35–50 ms, τ 0–25 ms | d 30–40 ms, τ 5–20 ms (d + τ 45–50 ms, 같다) |
| 저속 | Twist 0.010 m/s 아래에서 0 | 0.02 m/s도 계획만큼(10 cm) 간다. 바퀴가 서는 실제 속도 문턱은 약 0.004 m/s로 같다 |
| P 제어 정지 (30 / 50 cm) | odom −5.3 ~ −5.5 mm, 1 cm 안 4.6 / 6.2 s | odom −2.2 ~ −2.5 mm(줄자 −0.5 ~ −1.0 cm), 1 cm 안 2.05 / 2.85 s, 4회 모두 끝까지 |
| 직진 중 odom 옆·yaw | 0.000 | 0.000 |

- **자이로로 본 직진 휘어짐**: odom으로는 안 보인다. 자이로 z를 적분하면 약 0.4°/m다(앞으로 +, 뒤로 −). 0.6 m에서 옆 이동은 0.3 cm 미만으로 추정된다. 한쪽 바퀴가 약 0.7 % 빠른 것과 맞는 모양이다. 부호는 회전 시험 전이라 아직 확인하지 못했다.
- **정지 상태 자이로 잡음**: 0.0004–0.0005 rad/s다.
- **P 제어 궤적과 모델**:
  - 배율 0.98–0.99 · 지연 40–50 ms · 데드밴드 모델의 닫힌 고리 궤적은 실물과 RMS 0.8–1.1 mm로 맞았다.
  - 운반 sim의 중심 모델(배율 1.0, 데드밴드 없음)은 실물과 RMS 3.0–3.4 mm였다. 고치기 전에는 40–84 mm였다.

### 2.4 아직 모르는 것

- **회전**: 직진에서는 좌우 바퀴가 같아서 `wheel_separation_multiplier` 1.90339가 맞는지 알 수 없다. 이 값은 읽기와 명령에 똑같이 쓰인다. 그래서 틀려도 odom yaw와 명령이 같이 틀리고, odom만으로는 안 보인다. 바닥 측정이 필요하다.
- **yaw 응답**: 회전 방향의 지연·τ·배율.
- **긴 직진**: 1.2 m에서 옆으로 벗어나는 양을 손으로 잰 값.
- **곡선**: 전진과 회전을 같이 할 때.

## 3. 바꾼 것

### 3.1 컨트롤러 (etri a8a4b55, 브랜치 `sysid-plate-model`)

`fr3_husky_controller/src/model/fr3_husky_model_updater.cpp` `writeCommand`:
```cpp
// 고치기 전
left_wheels[i].command.get().set_value(command_mobi(0));
// 고친 뒤
const double enc = (wheel_encoder_multiplier_ > 0.0) ? wheel_encoder_multiplier_ : 1.0;
left_wheels[i].command.get().set_value(command_mobi(0) / enc);   // 오른쪽도 같게
```
- **yaml은 안 바꿨다.** 세 파일(`fr3_husky_ros_controllers.yaml`, `_mujoco.yaml`, `fr3_ros_controllers.yaml`) 모두 그대로다. yaml에 이미 있던 `wheel_encoder_multiplier`를 명령 쪽에도 적용했을 뿐이다.
- yaml로 고치지 않은 이유:
  - `wheel_encoder_multiplier`를 1.0으로 바꾸면 명령은 맞는다. 하지만 odom이 약 1.9배로 틀어진다.
  - `wheel_radius_multiplier`를 바꾸면 읽기와 명령이 같이 바뀐다. 그래서 둘 사이의 차이가 그대로 남는다.
- **영향**:
  - 실물에서 같은 Twist에 약 2배 빨리 움직인다. 키보드 스크립트(0.5 m/s 고정)는 예전에 실제 약 0.26 m/s였고, 이제 0.5 m/s로 나간다.
  - odom, `/odometry/filtered`(EKF)는 바뀌지 않는다.
  - MuJoCo는 이 값이 1.0이라 바뀌지 않는다.
  - 로봇 PC에서는 `~/jw_ws`(jh_ws 위에 overlay)에만 빌드했다. `jw_ws`를 source하는 실행은 모두 고친 컨트롤러를 쓴다. 확인 명령은 `ros2 pkg prefix fr3_husky_controller`이고, 결과가 `.../jw_ws/install/...`이면 jw_ws 판(12-24에 a8a4b55로 빌드)이다.
- `/dual_fr3_husky/joint_states`의 바퀴 값은 여전히 엔코더 단위다. 실제 바퀴 속도로 바꾸려면 × 0.5271을 한다.

### 3.2 측정·분석 도구

| 도구 | 저장소 | 하는 일 |
|---|---|---|
| `fr3_husky_controller/scripts/husky_sysid_cmd.py` | etri | `check`(토픽·자이로·HuskyMove 상태), `step`(직진 `--v`, 회전 `--w`, 곡선, 지그재그 `--period`), `pgoal`(운반 task의 베이스 P 제어), `summary`. 회차마다 bag·`meta.json`, 손 측정은 `tape.csv`·`meas.csv`. 안전장치: 속도·시간·이동 상한, odom 이동·yaw가 계획의 1.6배 + 10 cm / 10°를 넘으면 정지, odom 끊김 0.3 s, `--dry`. 빌드 없음 |
| `scripts/tools/mobile_base/husky_sysid_fit.py` | dual_fr3_lab | bag → 지연·τ·배율 fit(직진, yaw, 지그재그), 줄자/odom, 제안 `wheel_separation_multiplier`, sim 범위 제안. `--tape_fix`로 줄자 오기 보정 |
| `scripts/tools/mobile_base/husky_pgoal_check.py` | dual_fr3_lab | P 제어 정지 오차·도착 시각, 체인 모델 fit, 모델·sim 중심 모델로 같은 P 제어를 돌린 궤적 대 실물 |

### 3.3 sim (dual_fr3_lab 운반 task)

- 운반 task 베이스 범위(`carry_box/carry_env_cfg.py`)는 다음과 같다:
  - `CARRY_BASE_DELAY_STEPS` 0–10
  - `CARRY_BASE_LAG_TAU` 0–0.2 s
  - `CARRY_BASE_LIN_SCALE` 0.9–1.1
- 12-24 fit 제안은 지연 3–4 step, τ 0.005–0.02 s, 배율 0.957–1.011이다. **모두 지금 범위 안**이다. 그래서 sim은 바꾸지 않았다.
- 고치기 전의 배율 0.5는 sim 범위 밖이었다. 컨트롤러를 고치지 않았다면 sim 쪽을 바꿔야 했다.
- 범위를 측정값에 맞춰 좁혀 다시 학습할지, 회전 task용 yaw 모델을 넣을지는 회전 측정 뒤에 정한다.

## 4. 남은 일

- `experi_261224_husky` 실행:
  - 제자리 회전 26회: 앞·뒤 범퍼 지시점과 가로 줄자 2개로 바닥 yaw를 잰다. odom yaw와 비교해 `wheel_separation_multiplier`를 확인한다.
  - 1.2 m 직진 4회
  - 곡선 8회, 지그재그 12회
- 0.5271을 명령에 넣지 않은 것이 의도였는지 676804d 원저자에게 확인한다.
- 회전 결과를 보고 sim 범위·yaw 모델을 정한다.

## 5. 파일 위치

| 무엇 | 위치 |
|---|---|
| 진행표·결과 | etri `docs/experi_261221_husky.md`(12-23 세션 결과 9절), `docs/experi_261223_husky.md`(12-24 세션 결과 12절), `docs/experi_261224_husky.md`(다음 세션) |
| HuskyMove 사용법·설정값 | etri `docs/husky_mobile_move.md` |
| bag (5070) | `/home/dyros/bags/robot_261221/husky_sysid_261221`, `/home/dyros/bags/robot_261223/husky_sysid_261223` |
| fit 출력 (5070) | etri `data/robot_261221/husky_sysid/fit`·`fit_pgoal2`, `data/robot_261223/husky_sysid/fit` |
