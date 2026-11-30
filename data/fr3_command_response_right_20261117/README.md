# FR3 명령 응답 probe 실물 실험 (오른팔 한 팔, 2026-11-17)

실험 순서: `docs/fr3_command_response_probe_experi_step.md`

## 조건

| 항목 | 값 |
|---|---|
| 팔 | 오른팔(right, 172.16.6.6) 한 팔 |
| 장착 | Husky가 아닌 다른 base |
| EE | Franka Hand. 그리퍼 노드는 안 띄움(`load_gripper:=false`). Desk EE 값(=중력 보상)은 Hand 기본 0.73 kg, com (-0.01, 0, 0.03) m (bag `robot_state` inertia_ee로 확인). metadata `notes`의 EE·시각 칸은 placeholder 그대로 남음 |
| 시작 자세 | ready에서 j1만 0: `0.0 -0.7854 0.0 -2.3562 0.0 1.5708 0.7854` |
| 충돌 임계값 | 토크 100/100/100/100/100/80/80 Nm, 힘 100 N |
| 명령 | 20 Hz 절대 관절 목표(probe) → PolicyControl |
| 토크 모드 | PD Kp 80, Kd 4 (Isaac 값) |
| 위치 모드 | 1 kHz 저크 제한 추종기(wp 50/s, limit_fraction 0.8) → Franka joint impedance |

## probe_runs/

| 폴더 | 내용 | 결과 |
|---|---|---|
| `261117_184455_right_torque_dry` | 토크 dry run | 검사용, `[1/21]`에서 중단 |
| `261117_184602_right_torque_step_j4` | A1 j4 step | completed |
| `261117_184649_right_torque_default` | A2 전체 sweep (step, sine, chirp × j1~j7) | completed, 21/21 ok |
| `261117_185714_right_torque_hold_H1` | A3 정지 H1 (ready) | completed |
| `261117_185748_right_torque_hold_H3` | A3 정지 H3 `0 0 0 -1.9 0 1.9 0.7854` | completed. **실험 때 label을 H2로 잘못 넣어 실험 후 H3로 바꿈**(metadata `relabeled` 참고) |
| `261117_185827_right_torque_hold_H2` | A3 정지 H2 `0 -0.3 0 -2.0 0 1.7 0.7854` | completed |
| `261117_190451_right_position_dry` | 위치 dry run | 검사용, `[1/21]`에서 중단 |
| `261117_190527_right_position_hold` | B1 10 s 유지 | completed, 튐 0.04 mrad |
| `261117_190619_right_position_step_small` | B2 j4 ±0.005 rad | completed |
| `261117_190712_right_position_default` | B3 전체 sweep | **aborted**: trial 0~14 ok(step 7, sine 7, chirp j1). trial 15(chirp j2) 도중 Franka reflex |

A3 정지 순서는 H1 → H3 → H2였다. 위치 모드 정지(B4)는 하지 않았다.

## bag/

`cmdresp_1117_184418/`: 세션 전체 한 파일(18:44~19:14).
- 토픽: `/right_fr3/joint_states`, `/right_franka_robot_state_broadcaster/robot_state`, `/policy_joint_command`, `/rosout`
- 토크 모드에서 위치 모드로 바꿀 때 컨트롤러를 재시작한 구간도 들어 있다.

## ros_logs/

18:38~19:20의 `~/.ros/log`. reflex 두 건은 아래 파일에 있다.
- `ros2_control_node_2557748_1794909597656.log`: 위치 모드에서 move_to_joint를 시작하자마자 reflex가 났다(`joint_motion_generator_velocity/acceleration_discontinuity` → `start_pose_invalid` 반복). MoveToJoint가 위치 모드에서 측정 위치를 명령으로 바로 넣어서 생긴다. 이 run 뒤로는 자세 이동을 토크 모드에서만 했다.
- `ros2_control_node_2575715_1794909843453.log`: B3 chirp j2 도중(1794910430.915) 같은 discontinuity reflex가 났다. 원인 분석 전이다.

## 메모

- 위치 모드에서는 20 Hz 목표가 계단처럼 전달되어 움직임이 툭툭 끊기고 덜덜 소리가 났다. j2 1 Hz sine에서 관절 가속도의 20·40·60 Hz 성분은 토크 모드 16%, 위치 모드 62%였다.
- 이번 장착에서는 박스 재생(A4, B4)을 하지 않았다. 원래 회차 시작 자세는 판이 장착면 아래로 내려가고, ready 기준으로 재생하면 j2와 j4가 관절 한계를 넘는다.
