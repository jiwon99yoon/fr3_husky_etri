# Husky 이동 (HuskyMove action + cmd_vel)

양팔 FR3를 현재 자세로 잡은 채 Husky 차체만 속도 명령으로 움직이는 방법이다. 실제 로봇과 MuJoCo가 같은 절차를 쓰고, T1의 `use_mujoco`만 다르다.

모든 터미널은 먼저 아래 순서로 source한다. 순서가 바뀌면 jh_ws의 예전 fr3_husky 패키지가 실행된다.

```bash
source ~/jh_ws/ros2_ws/install/setup.bash && source ~/jw_ws/install/setup.bash
```

## 1. 실행 순서

### T1: 컨트롤러

```bash
# 실제 로봇
ros2 launch fr3_husky_controller fr3_husky_action_controller.launch.py robot_side:=dual use_mujoco:=false
# MuJoCo
ros2 launch fr3_husky_controller fr3_husky_action_controller.launch.py robot_side:=dual use_mujoco:=true
```

- `use_estop: true`(실제 설정 기본값)라서 `/joy`를 publish하는 노드가 없으면 컨트롤러가 활성화되지 않는다.
- 조이스틱 버튼 5를 누르고 있는 동안 바퀴 명령이 0으로 강제된다(e-stop). 손을 떼면 풀린다.

### T2: HuskyMove action 시작

```bash
ros2 action send_goal /fr3_husky_husky_move fr3_husky_msgs/action/MobileMove "{}"
```

- 팔은 시작 순간의 관절값(`q_hold_`)으로 고정된다. 토크 모드에서는 관절 PD 토크에서 중력을 뺀 값을 보낸다(중력 보상은 Franka 쪽이 한다).
- 취소할 때까지 끝나지 않는다. T2에서 Ctrl+C를 누르면 취소되고 halt로 넘어간다.

### T3: 속도 명령

HuskyMove는 아래 세 토픽(`geometry_msgs/msg/Twist`)을 모두 같은 콜백으로 받는다.

| 토픽 | 주로 보내는 쪽 |
|---|---|
| `/cmd_vel` | `ros2 topic pub` 수동 명령 |
| `/joy_teleop/cmd_vel` | Husky 조이스틱 teleop |
| `/fr3_husky/cmd_vel` | 키보드 스크립트 |

**① 키보드**

```bash
python3 ~/jw_ws/src/fr3_husky/fr3_husky_controller/scripts/keyborad_husky_cmd.py
```

| 키 | 명령 |
|---|---|
| w / s | 직진 +0.5 / −0.5 m/s |
| a / d | 회전 +1.0 / −1.0 rad/s (좌 / 우) |
| esc | 종료 |

- 50 Hz로 계속 publish하고, 키를 떼면 0이 나가서 바로 멈춘다.
- pynput 전역 입력이라 다른 창에서 누르는 키도 명령으로 들어간다.
- 시작 메시지의 "a/d -> vy, q/e -> w"는 틀린 안내다. 실제로 a/d가 회전이고 q/e는 동작하지 않는다.
- CMake에 설치되지 않은 스크립트라 `ros2 run`이 아니라 `python3`로 실행한다.

**② 정해진 거리만큼 (토픽)**

```bash
# 0.2 m/s 2 s → 약 40 cm 앞으로, 이어서 0을 10번 보내 정지
ros2 topic pub -r 10 --times 20 /cmd_vel geometry_msgs/msg/Twist "{linear: {x: 0.2}}" && \
ros2 topic pub -r 10 --times 10 /cmd_vel geometry_msgs/msg/Twist "{}"
```

- 정지는 0을 여러 번 보낸다(이유는 2절 필터). `--once`로 0을 한 번만 보내면 속도의 2/3가 남은 채 계속 간다.

## 2. 명령이 바퀴까지 가는 경로

1. **토픽 콜백 필터** (`husky_move_action_server.cpp`, `subCMDVelCallback`)
   - `cmd = lowPassFilter(msg, cmd, ts=0.001, tau=0.002)` → 메시지 1개마다 새 값 1/3, 이전 값 2/3.
   - 메시지가 들어올 때만 갱신되고 시간 초과(timeout)가 없다. 마지막 명령이 그대로 유지된다.
2. **가속 / 속도 제한** (`dyros_robot_controller`, `Mobile::RobotController::VelocityCommand`, 1 kHz)
   - 축별 가속 제한 → 직진 속도 크기 제한 → 회전 속도 제한.
3. **differential IK**: `(v, ω)` → 좌우 바퀴 각속도. `wheel = (v ∓ ω·B/2) / r`, `B = wheel_separation × wheel_separation_multiplier`, `r = wheel_radius × wheel_radius_multiplier`.

## 3. 설정값

`fr3_husky_controller/config/fr3_husky_ros_controllers.yaml`의 `dual_fr3_husky_action_controller`. `use_mujoco:=true`이면 `fr3_husky_ros_controllers_mujoco.yaml`이 바퀴 값만 덮어쓴다.

| 항목 | 실제 로봇 | MuJoCo |
|---|---|---|
| `linear.x.max_velocity` | 1.0 m/s | 같음 |
| `linear.x.max_acceleration` | 1.0 m/s² | 같음 |
| `angular.z.max_velocity` | 1.0 rad/s | 같음 |
| `angular.z.max_acceleration` | 1.0 rad/s² | 같음 |
| jerk 제한 | 0 (코드에서 주석 처리, 미사용) | 같음 |
| `wheel_separation` | 0.55 m | 0.512 m |
| `wheel_separation_multiplier` | 1.90339 | **5.7** |
| `wheel_radius` × multiplier | 0.1651 × 0.9455 | 0.1651 × 1.0 |
| `wheel_encoder_multiplier` | 0.5271 | 1.0 |

- **`wheel_encoder_multiplier`는 a8a4b55(12-23)부터 바퀴 명령에도 적용된다**(명령 ÷ 0.5271, yaml 값은 그대로). 그 전에는 읽기(odom)에만 곱해져서 실물이 Twist의 약 0.5배로 움직였다. 지금은 같은 Twist에 약 2배 빨리 움직인다. 측정과 근거는 `husky_base_sysid_summary.md`.
- multiplier는 skid-steer 보정이다. 4륜이 회전할 때 바퀴가 옆으로 미끄러져야 해서 실제 회전이 계산보다 느리고, 바퀴 간격을 넓게 잡아 바퀴 속도 차이를 키운다.
- MuJoCo 바퀴 actuator는 `velocity` 타입, ctrlrange ±10 rad/s(약 1.65 m/s)다. 배율 5.7에서 ω 1.0 rad/s와 v 0.5 m/s를 같이 주면 바깥 바퀴가 11.9 rad/s로 잘린다(키보드 w+a 동시 입력).

## 4. MuJoCo 확인 결과 (2026-12-11)

### 중력

- `dual_fr3_husky.xml.xacro`에 `gravity_z` 인자를 추가했다(기본 −9.81).
  - 이전에는 Isaac Reach sim2sim에 맞추려고 월드 중력을 0으로 두었다(4177082).
  - Isaac은 월드 중력이 있고 로봇 asset만 `disable_gravity`다.
  - MuJoCo FR3 body는 `gravcomp="1"`이라 중력을 켜도 팔은 중력 없이 동작하고, Husky와 물체에만 중력이 걸린다.
- 중력 0에서는 바퀴가 바닥을 누르지 못해 팔 반작용만으로 뒷바퀴가 들리고 차체가 떠올랐다.
- Reach sim2sim을 재현할 때는 `gravity_z:=0`을 쓴다. 지금은 launch 인자가 없어서 launch의 `xacro_args`에 직접 넣어야 한다.

### 회전 배율 측정

scratchpad 스크립트로 측정했다. 팔은 home에서 PD로 고정하고 0.5 rad/s 회전 명령을 5 s 주어, 뒤쪽 2.5 s의 평균 yaw rate를 쟀다.

| multiplier | 중력 −9.81 | 중력 0 |
|---|---|---|
| 1.0 | 0.053 rad/s (11 %) | 0.032 (6 %) |
| 1.90339 (실제 값) | 0.092 (18 %) | 0.061 (12 %) |
| 5.7 (현재 MuJoCo) | 0.427 (85 %) | 0.146 (29 %) |

- 직진 0.5 m/s 명령: 중력 −9.81에서 0.500 m/s, 중력 0에서 0.078 m/s.
- 5.7은 2026-05 (4856b7c)에 들어갔다. 중력 0은 2026-09에 들어갔으므로, 5.7은 중력이 있는 조건에서 맞춘 값이다. 근거는 커밋에 남아 있지 않다.
- 회전 비율이 명령 크기에 대해 선형이 아니다(1.9 → 18 %, 5.7 → 85 %). 정지 마찰이 미끄러짐을 막는 구간이 있어서다. 배율 하나로는 모든 ω에서 맞지 않는다.

## 5. 남은 일

- **sysid**: 실제 Husky에서 직진 / 제자리 회전 / 곡선 명령을 주고 실제 속도를 측정해, MuJoCo multiplier(또는 바퀴 마찰)를 맞춘다.
  - 실제 속도는 외부 측정(카메라, 바닥 표시)으로 잰다. 휠 odom은 같은 multiplier로 계산되어 검증에 쓸 수 없다.
  - **직진은 끝났다(12-23·12-24, `husky_base_sysid_summary.md`)**: 0.5271이 명령에 빠져 있던 것을 고쳤고, 고친 뒤 실제/명령 0.96–1.01, odom ±3 % 안이다.
  - 회전·곡선은 `experi_261224_husky`에서 잰다(1.90339 확인).
  - 1.90339, 0.9455, 0.5271이 언제 어떻게 정해졌는지는 676804d(2026-05-20)까지 확인했다. 0.5271을 명령에 넣지 않은 것이 의도였는지는 원저자 확인이 필요하다.
- `gravity_z`를 launch 인자로 노출할지 결정한다(5070 Reach sim2sim 재현용).
- 1 kHz 루프에서 cmd_vel 필터가 메시지 단위로 동작하는 문제. 정지 명령 1개로 멈추지 않고 timeout도 없다. 코드는 바꾸지 않았다.
