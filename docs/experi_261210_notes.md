# 12-10 세션 메모 (5070 보고용, 진행 중 기록)

## 정책 명령 떨림 (2-1–2-4, trace.csv q_target, 20 Hz)
- 스텝마다 명령 방향이 뒤집힌 비율(본 실행 평균)
  - pos_rep 11회: 0.3–0.75. 양팔 j1·j3 0.73–0.80, 왼팔 j4 0.70, 오른팔 j5·j6 0.65–0.73
  - pos_sq 11회: 0.1–0.25 (최대 0.28)
- 뒤집힐 때 한 번에 1–2 mrad, 약 10 Hz 왕복이라 체감 떨림이 있다.
- K, 필터, 관측이 같으므로 정책 출력 차이다. sim의 pos_rep 뒤집힘 비율과 비교해 달라고 요청.

## reflex (ros2_control_node 로그, 20:15–20:48)
- 독립 reflex 20건
  - 13건: 정책 정지 직후 0.25 s 안 (halt 전환). 오른팔·왼팔 joint_motion_generator_acceleration/velocity_discontinuity
  - 4건: 대기 중 communication_constraints_violation
  - 3건: 정책 실행 중
- 복구 뒤 `[halt] <arm>: robot stands still at q_d ~0.063 rad away from the held pose`가 반복된다.
- 정책 실행 중이던 3건
  - 20:45:11, 20:45:17: 2-5 시작 무렵
  - 20:47:46: pos_noek 03, 아래 참고
- 회차가 reflex로 끝난 경우 (end_reason)
  - pos_sq 08 (203907): 왼팔 velocity+acceleration discontinuity. 박스 z 0.32, tilt 8.3°. 사용자가 OOD로 박스를 일부러 돌렸다가 위험해 보여 정지.
  - pos_sq 09 (204106): 왼팔 velocity+acceleration discontinuity. z 오차 −3.5 cm, tilt 3.1°.
  - pos_noek 03 (204744): 시작 2.2 s 뒤 왼팔 acceleration discontinuity (20:47:46–47). z 오차 −6.4 cm, tilt 3.8°.
    - 로그 `ros2_control_node_512358_1796903164299.log` 204–210행
- User Stop: 20:39:19, 20:41:35.
- pos_sq 11은 08을 대신한 추가 회차.

## 진행표 밖 추가 실험: 판 마찰 변경 + sysid3dr (토크 모드)
- 판 마찰을 바꾼 상태에서 한 시험. experi_261210 진행표에 없다. 5070에 함께 보낸다.
- 모델: `dual_fr3_boxlift_pregrasp_wide_rollalign_curriculum_realdrop_sysid3_dr_s43_model5999.npz` (12-09 4A 최고 성능)
- launch: goal_z 0.20, start_pose hover, launch_move_group true, log_task_name dual_fr3_boxlift_torque_eval
- bag: `~/jw_ws/bags/boxeval_sysid3dr_99_1210_212932` (78.5 s, 811 MB, 토픽 8개 정상)
- 세션: `data/dual_fr3_boxlift_torque_eval/20261210_212951_246289_KST` (trace 1125행 = bag policy_joint_command 1125)
- 결과: 운영자 정지, 최종 오차 1.1 cm, 기울기 0.85°. 이 T1(`ros2_control_node_584486_1796905750788.log`)에 reflex 없음.
- 같은 명령으로 한 첫 launch(21:28:21)는 ros2_control_node가 시작 2 s 만에 abort(exit −6). MoveIt 모델 로드 줄에서 끊김. 바로 재시도해서 정상으로 뜸.
- 판 마찰 변경 내용: 원래 마찰용으로 두 장 겹쳐 대던 판을 한 장으로 줄였다.

## 외란 회차가 섞여 있음 (사용자)
- 2–4절 중간중간 사용자가 일부러 외란을 줬다. 실제 박스를 손으로 내리기, 박스 위치나 자세 바꾸기, 관절 비틀기.
- 보고서 비교는 외란 없는 회차만으로 한다. 외란 회차는 따로 분석한다.
- 확실한 것: pos_sq 08(203907)은 박스를 일부러 돌린 OOD 회차다.
- pos_rep 01 bag이 두 개다. `poseval_pos_rep_01_1210_202609`는 잘못 시작한 회차라 분석에서 뺀다. 본 회차는 `poseval_pos_rep_01_1210_202629`다(사용자 확인).

## 기타
- 20:24:42 T1 종료: ros2_control_node가 SIGINT에 15 s 동안 안 내려가 SIGKILL (exit −9). 로봇 Stop 단계 없이 끊김. 나머지 T1 종료는 정상.
- 오른팔 NIC CRC: 12-09 끝 3760 → 12-10 오후(다른 사람 실험 뒤) 4432.
