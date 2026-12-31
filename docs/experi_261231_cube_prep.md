# 큐브 실험 시작 전에 할 것: 카메라 calibration부터 첫 shadow까지

updated : 261231 (2판. 4·5절 calibration은 12-31 16:08에 자동 스크립트로 끝남. 6절부터는 실물에서 아직 돌려 보지 않음)

이 문서를 끝내면 큐브 본 시험(`docs/experi_261223_gripper.md` **2절**, 그리퍼 지연 비교: C, A, 지연 없이 학습한 nodelay)을 바로 시작할 수 있다. 그 문서의 0절과 1절은 카메라를 새로 calibration하기 전에 쓴 것이라, **이 문서가 0절과 1절을 대신한다.**

- 명령 블록은 통째로 복사해 붙여 넣는다. 고쳐 쓸 빈칸은 없다.
- 터미널: 로봇 PC에 **T1**(launch), **T2**(짧은 명령), **T4**(bag, 본 시험 때만). 그리고 **비전 PC**(카메라가 꽂힌 PC).
- **3절에서 자리를 잡은 뒤로는 본 시험이 끝날 때까지 Husky와 카메라 삼각대를 움직이지 않는다.** calibration 값은 "Husky 몸체에서 카메라까지"라서, Husky가 1 cm 밀리면 큐브 위치가 1 cm, 1° 돌면 약 1.5 cm 틀린다. Husky 주행 시험은 큐브가 끝난 뒤에 한다.

## 4·5절은 끝났다 (12-31 16:08)

왼팔 판의 마커를 `aruco_realsense` 브랜치 `auto-calib`의 `99_auto_calibrate_base2cam.py teach`로 25장 찍었다. 결과는 로봇 저장소 커밋 `fc94a0c`에 들어 있다. **1-1에서 pull하면 새 값이 들어오므로 4절과 5절은 건너뛰고, 아래 확인만 한 뒤 6절로 간다.**

**로봇 PC T2 — 새 값이 launch에 쓰이는지**
```bash
cd ~/jw_ws/src/fr3_husky
F=$(ros2 pkg prefix fr3_husky_description)/share/fr3_husky_description/config/TF_base2cam.yaml
python3 -c "
import yaml, sys
t = yaml.safe_load(open(sys.argv[1]))['translation']
print('camera base x %.3f y %+.3f z %.3f' % (t[0] - 0.345, t[1], t[2] - 0.26), 'NEW_CALIB' if abs(t[0] - 1.6294) < 1e-3 else 'OLD_CALIB')" "$F"
```
→ `camera base x 1.284 y +0.003 z 0.763 NEW_CALIB`. `OLD_CALIB`이면 5절의 `colcon build` 블록을 하고 다시 본다. T1이 떠 있었으면 껐다 켠다.

- 저장된 25장을 5070에서 다시 풀어 보니 같은 값이 나왔다. 표본을 바꿔 가며 풀어도 큐브 자리에서 약 3 mm 안으로 같다.
- 지금 카메라 자리는 3절 ③의 목표와 다르다. 책상 윗면에서 42 cm 위, 책상 뒤에서 28 cm, 아래로 30.6°다(목표는 28 cm, 17 cm, 18°). 마커로 큐브를 보는 이번 시험은 이 자리로도 된다. R1–R5의 시작 자리와 놓을 곳이 모두 화면 안이다.
- **16:08 뒤에 Husky나 카메라를 옮겼으면 이 값은 쓸 수 없다.** 아래처럼 다시 찍는다. 왼팔 판에 마커를 붙이고, T1은 4-1로 띄우고, 다른 비전 프로그램은 끈다. 팔 힘 빼기는 스크립트가 알아서 하므로 비상정지를 쥔 사람과 왼팔 손목을 받칠 사람이 있어야 한다.

**비전 PC — 다시 찍을 때만**
```bash
cd "$(ls -d ~/jw_ws/src/aruco_realsense ~/etri_ws/src/aruco_realsense 2>/dev/null | head -1)" && git fetch origin && git checkout auto-calib && git pull --ff-only origin auto-calib
source ~/jw_ws/install/setup.bash
python3 99_auto_calibrate_base2cam.py teach
```
왼팔을 옮기고 0.8초 멈추면 저절로 한 장 찍힌다. 기울기는 4-4의 표처럼 바꾼다. 20장 넘게 찍고 `q`를 누르면 계산한다. `reprojection RMS`가 1 px 아래이고 `wrote .../TF_base2cam.yaml`이 나오면 `cp TF_base2cam.yaml ~/TF_base2cam_cube.yaml`을 하고 5절을 한다.
- 저장된 자세로 로봇이 혼자 도는 `run`은 **책상을 치우고** 쓴다. 16번째 자세에서 판이 책상 윗면보다 2.9 cm 아래로 내려가고, MoveIt은 책상을 모른다. 실물에서 `run`을 돌린 기록도 아직 없다.

## 한눈에 보기

| | 절 | 할 일 | 끝났다는 기준 | 시간(어림) |
|---|---|---|---|---|
| ☐ | 1 | 코드와 모델 받기 | 모델 `OK` 세 줄, 카메라 코드 `True` | 20분 |
| ☐ | 2 | 손 바꾸기(왼팔 판, 오른팔 그리퍼), 마커 붙이기 | Desk 손 설정까지 바꿈 | 20분 |
| ☐ | 3 | Husky, 책상, 카메라 자리 잡기 | 줄자 값 표가 다 맞음 | 20분 |
| ☑ | 4 | calibration 찍기 (12-31 16:08에 끝남) | `REPEAT OK` | 40분 |
| ☑ | 5 | 새 값을 로봇 PC에 넣기 (1-1 pull로 들어옴) | 위의 `NEW_CALIB` | 1분 |
| ☐ | 6 | 팔로 R1–R5 자리를 표시하고 카메라와 비교 | `RESULT ALL OK` 또는 `CONSTANT OFFSET` | 40분 |
| ☐ | 7 | C 정책 shadow 한 번 (팔은 안 움직임) | `cube [0.50, -0.05, 0.395]`에서 1.5 cm 안 | 5분 |
| ☐ | 7-1 | 깊이 녹화 1분 (팔은 안 움직임) | `depth raw (NFOV_UNBINNED)`, 약 30 fps | 10분 |
| ☐ | 8 | 본 시험으로 넘어가기 | — | — |

---

## 1. 코드와 모델 받기

### 1-1. 로봇 PC

```bash
cd ~/jw_ws/src/fr3_husky
git fetch origin
git pull --ff-only origin sysid-plate-model
git log -1 --oneline
```
→ `Fast-forward` 또는 `Already up to date.`
- `untracked working tree files would be overwritten`이 나오면 거기 적힌 파일을 `mkdir -p ~/etri_model_backup`으로 만든 폴더에 `mv`로 옮기고 pull을 다시 한다. 5070에서도 같은 일이 있었고, 그때 네 파일은 받을 파일과 내용이 같았다.

```bash
cd ~/jw_ws && colcon build --symlink-install --packages-select fr3_husky_nn_policy && source install/setup.bash
ros2 pkg executables fr3_husky_nn_policy | grep -E "cube_run_summary|cube_pose_check"
cd ~/jw_ws/src/fr3_husky/fr3_husky_nn_policy
for m in prevact_sysid3dr_gripwide_s43 prevact_s43 settledr_nogripdelay_s42; do
python3 -c "
from fr3_husky_nn_policy.numpy_actor import NumpyMLPActor
a = NumpyMLPActor('models/dual_fr3_pick_place_cube_${m}_model5999.npz')
print('OK', '${m}', a.input_dim, '->', a.output_dim, a.output_activation, a.source_sha256[:12])
" 2>&1 | tail -1
done
cd ~/jw_ws/src/fr3_husky
```
→ `cube_pose_check`, `cube_run_summary` 두 줄과
```
OK prevact_sysid3dr_gripwide_s43 37 -> 8 tanh 152e95e47b51
OK prevact_s43 37 -> 8 tanh e70e56ad2514
OK settledr_nogripdelay_s42 38 -> 8 tanh d476a5db9e8b
```

**비전 지연 시험(본 시험 3절)까지 할 때만**: 정책 두 개를 더 받는다. 이 둘은 git에 없다. 5070 비밀번호를 한 번 친다.
```bash
rsync -av -e "ssh -p 50020" \
  "dyros@147.46.148.135:/home/dyros/etri_ws/src/fr3_husky_etri/fr3_husky_nn_policy/models/dual_fr3_pick_place_cube_settledr_*s43_model5999.*" \
  ~/jw_ws/src/fr3_husky/fr3_husky_nn_policy/models/
ls ~/jw_ws/src/fr3_husky/fr3_husky_nn_policy/models/dual_fr3_pick_place_cube_settledr_*s43*
```
→ `settledr_s43`과 `settledr_novisionmodel_s43`의 `npz`, `yaml` 네 개.

### 1-2. 터미널을 열 때마다 (로봇 PC T1, T2, T4)

```bash
source ~/jh_ws/ros2_ws/install/setup.bash
source ~/jw_ws/install/setup.bash
cd ~/jw_ws/src/fr3_husky
echo "ROS_DOMAIN_ID=$ROS_DOMAIN_ID"
```

### 1-3. 비전 PC

평소 비전 노드를 띄우는 터미널에서:
```bash
cd "$(ls -d ~/jw_ws/src/aruco_realsense ~/etri_ws/src/aruco_realsense 2>/dev/null | head -1)" && pwd
git pull --ff-only origin rgbd-record
git log -1 --oneline
echo "ROS_DOMAIN_ID=$ROS_DOMAIN_ID"
python3 -c "import cv2, pyk4a; print(cv2.__version__, hasattr(cv2.aruco, 'DetectorParameters_create'))"
```
→ 마지막 줄 끝이 `True`, `ROS_DOMAIN_ID`가 로봇 PC와 같은 값.
- `No module named 'pyk4a'`면 평소 비전 노드를 띄우는 환경이 아니다.
- `False`면 OpenCV가 너무 새 버전이라 calibration 코드가 돌지 않는다. 버전을 적고 5070에 알린다.

---

## 2. 손 바꾸기와 마커

- [ ] **왼팔: 판**(14 × 14 cm). 이번에는 마커를 다는 용도로만 쓴다. 본 시험 때도 그대로 두면 된다.
- [ ] **오른팔: Franka Hand + UMI 팁**
- [ ] **Desk에서 두 팔의 손 설정을 실제와 맞춘다.** 왼팔 판 0.1324 kg, 오른팔 Franka Hand 0.73 kg. 4절에서 팔을 힘을 빼고 손으로 움직이므로, 이 값이 틀리면 팔이 처지거나 떠오른다.
- [ ] **마커**: 12-08에 쓴 8 cm 마커(6X6_250 종류). 판 바깥 면 가운데에 평평하게 붙인다. 정확한 위치와 방향은 상관없지만 **찍는 동안 움직이면 안 된다.**
- [ ] 자로 검은 테두리 바깥 길이를 잰다. 8.0 cm가 아니면 4-2 명령의 `0.08`을 잰 값(m)으로 바꾼다. 길이가 1 % 틀리면 거리도 1 %(약 0.7 cm) 틀린다.

![왼팔 판과 마커](figures/cube_prep_marker.png)

---

## 3. Husky, 책상, 카메라 자리

**① Husky를 세우고** 바퀴 네 개 앞뒤 바닥에 테이프로 표시한다. 본 시험 도중 밀렸는지 이 표시로 본다.

**② 책상을 놓는다.** 수납장은 치운다.

| 잴 것 | 맞출 값 | 잰 값 |
|---|---|---|
| 앞 범퍼 끝 → 책상 앞 모서리 | **25 cm** | |
| 두 팔 밑동 중심 → 책상 앞 모서리 (위 값과 안 맞으면 이쪽을 따른다) | **40 cm** | |
| 책상 좌우 가운데 | 로봇 가운데 | |
| 팔 받침판 윗면 → 책상 윗면 | **34.5 cm** (33.5–35.5) | |

- 높이는 바닥이 아니라 **받침판에서** 잰다. 11월에 잰 받침판 높이가 바닥에서 약 38 cm였으므로, 책상 윗면은 바닥에서 약 72.5 cm가 된다.
- 높이가 33.5–35.5 cm를 벗어나면 책상 높이를 다시 맞춘다. 학습 때 높이는 ±1 cm만 바꿨다.

![책상과 카메라 자리](figures/cube_prep_table.png)

**③ 카메라 삼각대를 놓는다.** 책상을 놓은 채로 자리를 잡아야 다리가 걸리는지 알 수 있다.

| 잴 것 | 맞출 값 | 허용 | 잰 값 |
|---|---|---|---|
| 책상 뒤 모서리 → 렌즈 (로봇 반대쪽으로) | **17 cm** | ±5 cm | |
| 책상 윗면 → 렌즈 높이 | **28 cm** (바닥에서 약 1.0 m) | ±5 cm | |
| 좌우 | 책상 가운데 | ±5 cm | |
| 아래로 숙인 각도 (휴대폰 수평계를 카메라 윗면에) | **18°** | ±4° | |
| 옆으로 기운 각도 | 0° | ±4° | |

- 이 자리는 큐브 깊이 정책을 학습한 카메라 자리다. 지금 할 C·A 시험은 마커로 큐브를 보므로 조금 달라도 된다. 나중에 깊이 정책도 같은 자리에서 시험하려고 맞춰 두는 것이다.
- [ ] 삼각대 다리 끝에도 바닥 테이프로 표시한다.
- [ ] 큐브, 큰 박스, 다른 마커를 카메라 시야 밖으로 치운다. calibration 코드는 처음 찾은 마커를 쓰므로 화면에 마커가 하나만 있어야 한다.

책상은 치우지 않는다. 왼팔을 손으로 움직이므로 책상을 보면서 피할 수 있고, 책상을 뺐다 넣다가 삼각대를 건드리는 일을 막는다.

---

## 4. calibration 찍기

### 4-1. T1 — 로봇 켜기

```bash
ros2 launch fr3_husky_controller fr3_action_controller.launch.py robot_side:=dual load_gripper:=true command_interface:=effort
```
→ `Configured and activated dual_fr3_action_controller`. 왼팔은 판이라 `left_franka_gripper` 쪽 오류가 나올 수 있다. calibration에는 상관없다.

**T2 — 손 무게 확인**
```bash
ros2 topic echo --once /left_franka_robot_state_broadcaster/robot_state --field inertia_ee.inertia.m
ros2 topic echo --once /right_franka_robot_state_broadcaster/robot_state --field inertia_ee.inertia.m
```
→ 왼팔 `0.1324`, 오른팔 `0.73`. 다르면 Desk에서 고치고 T1을 다시 띄운다. **맞기 전에는 4-3을 하지 않는다.**

### 4-2. 비전 PC — calibration 프로그램

```bash
cd "$(ls -d ~/jw_ws/src/aruco_realsense ~/etri_ws/src/aruco_realsense 2>/dev/null | head -1)" && pwd
rm -f ~/TF_base2cam_cube.yaml ~/TF_base2cam_cube_20.yaml
python3 3_calculate_tf_base2cam.py --base-frame mobile_base --ee-frame left_fr3_link8 --marker-length 0.08 --output ~/TF_base2cam_cube.yaml
```
→ 창 두 개가 뜬다. `Live View`는 카메라 화면이고, `TF Info`에는 `Base->EE`와 `Cam->QR` 숫자가 나온다.
- `Base->EE`가 `None`이면 T1이 안 떴거나 두 PC의 `ROS_DOMAIN_ID`가 다르다.
- `Cam->QR`이 `None`이면 마커가 안 보인다.
- 이 창은 4절이 끝날 때까지 닫지 않는다. **닫으면 찍은 것이 모두 없어진다.**

### 4-3. 왼팔을 손으로 움직이게 하기

12-08에 왼팔을 움직인 방법이 따로 있으면 그것을 써도 된다. 아래 방법은 제어 코드로만 확인했고 실물에서 쓴 기록이 없으니, 처음 한 번은 조심해서 한다.

**비상정지를 한 사람이 쥔다. 다른 사람이 왼팔 손목을 받친다.**

**T2 — 팔 힘 빼기**
```bash
ros2 action send_goal /fr3_gravity_compensation fr3_husky_msgs/action/GravityCompensation "{use_qp: false}"
```
→ `Goal accepted`. **두 팔이 모두** 손으로 밀면 움직이는 상태가 된다. 오른팔은 건드리지 않는다.
- 5초 동안 손을 살짝 떼고 본다. 어느 팔이든 처지거나 떠오르면 T2에서 Ctrl+C를 누른다. 그 자리에서 멈춰 버틴다. Desk 손 설정부터 다시 본다.
- **멈출 때도 T2에서 Ctrl+C**를 누른다. 다시 움직이려면 위 명령을 다시 보낸다.
- 천천히 민다. 빨리 밀거나 책상에 부딪히면 로봇이 보호 정지에 걸린다. 그러면 Desk에서 풀고 T1을 다시 띄운다. 비전 PC 창은 그대로 두면 이어서 찍을 수 있다.

### 4-4. 30장 찍기

카메라 화면을 가로 3칸, 세로 2칸으로 나눈다고 생각한다. **칸마다 다섯 장**을 찍는다.

| 장 | 판의 기울기 |
|---|---|
| 1 | 카메라를 정면으로 |
| 2 | 위쪽으로 30–40° |
| 3 | 아래쪽으로 30–40° |
| 4 | 왼쪽으로 30–40°, 손목도 조금 돌려서 |
| 5 | 오른쪽으로 30–40°, 손목도 반대로 돌려서 |

한 장 찍는 순서: 왼팔을 옮긴다 → **손을 떼고 완전히 멈출 때까지 기다린다** → 화면에 마커 테두리와 축이 그려져 있는지 본다 → 비전 PC 창에서 `s` → `Sample #n recorded.`
- **기울기가 가장 중요하다.** 가짜 데이터로 시험하니, 30장을 ±20°로 찍으면 카메라 자리 오차가 2.7–13 cm, ±40°로 찍으면 0.7–3 cm였다. 바로 앞 장과 기울기가 많이 달라야 한다.
- 칸마다 카메라와의 거리도 10–20 cm쯤 바꾼다.
- `s`를 눌렀는데 팔이 움직이고 있었다면, 그 장만 지울 수는 없다. 두세 장이면 그대로 가고, 많으면 4-2부터 다시 한다.

**20장째(네 칸을 마쳤을 때)** 창에서 `c`를 누른다 → `Saved calibration to ...`. 비전 PC의 **다른 터미널**에서:
```bash
cp ~/TF_base2cam_cube.yaml ~/TF_base2cam_cube_20.yaml && ls -la ~/TF_base2cam_cube*.yaml
```
나머지 열 장을 더 찍고 **30장째**에 다시 `c`를 누른다.

### 4-5. 믿을 만한지 확인 (비전 PC, 다른 터미널)

calibration 프로그램은 오차를 알려 주지 않는다. 그래서 20장으로 구한 값과 30장으로 구한 값을 비교한다.
```bash
python3 - ~/TF_base2cam_cube_20.yaml ~/TF_base2cam_cube.yaml <<'EOF'
import sys, numpy as np, yaml
def load(p):
    d = yaml.safe_load(open(p)); X = np.eye(4)
    X[:3, :3], X[:3, 3] = np.array(d['rotation_matrix'], float), np.array(d['translation'], float)
    return X
def show(name, X):
    R = X[:3, :3]; b = X[:3, 3] + [-0.345, 0, -0.26]
    pitch = np.degrees(np.arcsin(-R[2, 2])); head = np.degrees(np.arctan2(-R[1, 2], -R[0, 2]))
    roll = -np.degrees(np.arcsin(R[2, 0] / np.cos(np.radians(pitch))))
    print(f'{name}: camera x {b[0]:.3f} y {b[1]:+.3f} z {b[2]:.3f} m, down {pitch:.1f}, heading {head:+.1f}, roll {roll:+.1f} deg')
    return b, pitch, head, roll
A, B = load(sys.argv[1]), load(sys.argv[2])
show('first ', A); b, p, h, r = show('last  ', B)
cube = np.array([0.50 + 0.345, -0.05, 0.395 + 0.26, 1.0])
d = np.linalg.norm((A @ np.linalg.inv(B) @ cube - cube)[:3]) * 100
print(f'first vs last at the cube (R1): {d:.1f} cm ->', 'REPEAT OK' if d < 1.0 else 'MORE SAMPLES')
t = np.array([1.171, 0.014, 0.623])
ok = np.all(np.abs(b - t) < 0.05) and abs(p - 17.7) < 4 and abs(h - 2.0) < 4 and abs(r + 0.1) < 4
print('cube camera place (1.171 0.014 0.623, down 17.7, heading +2.0):', 'PLACE OK' if ok else 'PLACE OFF')
EOF
```
→ 예:
```
first : camera x 1.168 y +0.020 z 0.627 m, down 17.9, heading +2.3, roll -0.2 deg
last  : camera x 1.171 y +0.014 z 0.623 m, down 17.7, heading +2.0, roll -0.1 deg
first vs last at the cube (R1): 0.4 cm -> REPEAT OK
cube camera place (1.171 0.014 0.623, down 17.7, heading +2.0): PLACE OK
```

| 나온 말 | 할 일 |
|---|---|
| `REPEAT OK` | 창에서 `q`로 끝낸다. 5절로 |
| `MORE SAMPLES` | 창을 닫지 않는다. 위의 `cp` 줄을 다시 하고, 기울기를 더 크게 해서 10장을 더 찍은 뒤 `c` → 이 확인을 다시 |
| `MORE SAMPLES`가 50장까지 계속 | 지금 계산 방식의 한계일 수 있다. 숫자를 적고 5070에 알린다. 모서리 위치로 계산하는 방식으로 바꾸면 줄어든다(가짜 데이터에서 0.3 cm) |
| `PLACE OFF` | 숫자가 줄자로 잰 자리와 비슷한지 본다. 비슷하면 카메라가 목표에서 벗어난 것이고, C·A 시험은 그대로 해도 된다. 줄자와 5 cm 넘게 다르면 calibration이 틀린 것이다 |

**끝나면 T2에서 Ctrl+C(팔이 멈춰 버팀) → 왼팔 판의 마커를 뗀다.** 큐브를 볼 때 헷갈리지 않게 하려는 것이다.

---

## 5. 새 값을 로봇 PC에 넣기

**비전 PC — 내용 보기**
```bash
cat ~/TF_base2cam_cube.yaml
```
나온 내용(`euler_zyx:`부터 끝까지)을 복사한다.

**로봇 PC T2** — 첫 줄을 붙여 넣고, 이어서 복사한 내용을 붙여 넣고, 마지막에 `EOF`를 치고 Enter.
```bash
cat > ~/TF_base2cam_cube.yaml <<'EOF'
```

**로봇 PC T2 — 확인하고 넣기** (전에 쓰던 값은 따로 보관된다)
```bash
cd ~/jw_ws/src/fr3_husky
C=fr3_husky_description/config
python3 -c "
import yaml, numpy as np, os
d = yaml.safe_load(open(os.path.expanduser('~/TF_base2cam_cube.yaml')))
R = np.array(d['rotation_matrix'], float); t = d['translation']
assert R.shape == (3, 3) and abs(np.linalg.det(R) - 1) < 1e-3 and len(t) == 3
print('YAML OK: camera base x %.3f y %+.3f z %.3f' % (t[0] - 0.345, t[1], t[2] - 0.26))" && \
cp $C/TF_base2cam.yaml ~/TF_base2cam_before_$(date +%y%m%d_%H%M).yaml && \
cp ~/TF_base2cam_cube.yaml $C/TF_base2cam.yaml && \
diff -q $C/TF_base2cam.yaml $(ros2 pkg prefix fr3_husky_description)/share/fr3_husky_description/config/TF_base2cam.yaml && echo INSTALLED_SAME
```
→ `YAML OK: ...`의 숫자가 4-5의 `last` 줄과 같고, `INSTALLED_SAME`.
- `differ`가 나오면 아래를 한 번 하고 `diff` 줄을 다시 본다.
```bash
cd ~/jw_ws && colcon build --symlink-install --packages-select fr3_husky_description && source install/setup.bash && cd ~/jw_ws/src/fr3_husky
```

**T1을 Ctrl+C로 끈다.** 새 값은 launch를 다시 띄워야 들어간다. 6절에서 다른 launch로 띄운다.

---

## 6. 팔로 자리를 표시하고 카메라와 비교

큐브를 **팔 손끝으로** R1–R5에 놓고, 카메라가 읽은 자리와 비교한다. 이 비교가 calibration의 최종 확인이다. 다섯 자리에서 똑같이 어긋나면 그 값을 정책에 넣어 고칠 수 있다.

### 6-1. T1 — C 정책 shadow launch (팔 명령은 나가지 않는다)

```bash
ros2 launch fr3_husky_nn_policy dual_fr3_pick_place_cube_policy.launch.py shadow_mode:=true launch_move_group:=true \
  goal_xy_m:="[0.50, -0.34]" \
  model_path:=$HOME/jw_ws/src/fr3_husky/fr3_husky_nn_policy/models/dual_fr3_pick_place_cube_prevact_sysid3dr_gripwide_s43_model5999.npz
```
→ `Loaded ... (37->8 tanh, real region, source 152e95e47b51...)`, `mode=SHADOW`, `[right_franka_gripper]: Connected to gripper`.
- RViz 책상 위에서 **파란 칸(START)이 큐브 시작 범위, 초록 칸(GOAL)이 놓을 범위**다. 주황 상자는 카메라가 본 큐브, 초록 상자는 이번 목표다(범위 밖이면 빨강).
- `full region`이 나오면 1-1의 pull과 빌드가 안 된 것이다.

### 6-2. 비전 PC — 큐브 비전 노드

```bash
cd "$(ls -d ~/jw_ws/src/aruco_realsense ~/etri_ws/src/aruco_realsense 2>/dev/null | head -1)" && pwd
python3 7_publish_cube_tf.py
```
→ `marker centers (box frame, mm): ID0=(25,0,-25), ...`와 1초마다 `fps=30.0 | meas_ok=... | published=...`. 큐브가 책상에 없으면 `published=0`이 정상이다.
- `no TF base -> top_azure_rgb_link`가 계속 나오면 T1이 아직 안 떴거나 `ROS_DOMAIN_ID`가 다르다.
- 이 터미널은 본 시험이 끝날 때까지 그대로 둔다.

### 6-3. T2 — 기록 준비, 팔 올리기, 그리퍼 열기

```bash
cd ~/jw_ws/src/fr3_husky
mkdir -p data/cube_pose_check
rm -f data/cube_pose_check/object_position_offset_m.txt
cp fr3_husky_description/config/TF_base2cam.yaml data/cube_pose_check/TF_base2cam_used_$(date +%Y%m%d).yaml
ros2 run fr3_husky_task_manager move_to_joint
ros2 run fr3_husky_task_manager move_to_joint \
  --left-target-positions -0.5236 -0.7854 0.0 -2.3562 0.0 1.5708 0.7854 \
  --right-target-positions 0.5236 -0.7021 0.0 -2.0737 0.0 1.3716 0.7854
ros2 action send_goal /right_franka_gripper/move franka_msgs/action/Move "{width: 0.08, speed: 0.1}"
```
→ 끝에 `Goal finished with status: SUCCEEDED`

- `move_to_joint`는 책상이 있는지 모른다. 자세마다 블록을 따로 보내고, 손이 책상으로 내려가면 비상정지한다.
- [ ] 휴대폰 사진 두 장: 로봇 뒤에서 책상 쪽, 옆에서 카메라 높이와 각도.

![큐브 자리](figures/cube_prep_zones.png)

### 6-4. R1–R5 (자리마다 약 6분)

줄자로 미리 볼 때 쓰는 값이다. 정확한 자리는 팔이 잡아 준다. "앞"은 책상 앞 모서리에서 안쪽으로, 좌우는 책상 가운데 선에서 로봇이 볼 때의 방향이다.

| | 큐브 시작 | 놓을 곳 |
|---|---|---|
| R1 | 앞 10 cm, 오른쪽 5 cm | 앞 10 cm, 오른쪽 34 cm |
| R2 | 앞 7 cm, 가운데 | 앞 10 cm, 오른쪽 30 cm |
| R3 | 앞 10 cm, 오른쪽 10 cm | 앞 7 cm, 오른쪽 42 cm |
| R4 | 앞 13 cm, **왼쪽** 4 cm | 앞 13 cm, 오른쪽 25 cm |
| R5 | 앞 6 cm, 오른쪽 6 cm | 앞 6 cm, 오른쪽 45 cm |

- 팔이 잡은 자리와 줄자 값이 1 cm 넘게 다르면 책상이 밀린 것이다. 3절 ②의 거리를 다시 잰다.

비전 블록(⑥)의 기대 출력은 다섯 자리 모두 같다.
```
== R1: 2xx poses
  TF base <- (비전 프레임): xyz [...], quat xyzw [...]
  x    mean +0.5xxx ...
OK   noise: xy std x.x mm (<= 5), xy range xx mm (<= 30), max jump x.x cm
OK   tilt: mean x.x, max x.x deg (<= 10 ...)
OK   dropouts: 0 gaps > 0.2 s, longest xx ms, rate xx.x Hz
OK   vs expected: dx +x.x, dy +x.x, dz +x.x cm (|dxy| x.x <= 1.5, |dz| <= 1.5)
OK   yaw vs expected: +x.x deg (<= 5, folded to +-45)
saved ...
```
- `FAIL`이 있어도 다음 자리로 넘어간다. 판정은 6-5에서 한 번에 한다.
- `FAIL NO POSES`면 비전 노드와 마커를 본다.
- `poses skipped: no TF base <- ...`면 새 터미널에서 `ros2 run tf2_ros static_transform_publisher --frame-id mobile_base --child-frame-id base_link`를 띄워 두고 그 자리의 비전 블록만 다시 한다.

#### R1 (0.50, -0.05)

**① 큐브를 책상에서 치운다(손에 든다) → T2 — R1 위**
```bash
ros2 run fr3_husky_task_manager move_to_joint \
  --left-target-positions -0.5236 -0.7854 0.0 -2.3562 0.0 1.5708 0.7854 \
  --right-target-positions 0.8423 -0.0495 0.0 -1.5035 0.0 1.4540 1.1041
```

**② T2 — R1 아래** (손끝이 책상에 닿지 않고 떠 있어야 한다)
```bash
ros2 run fr3_husky_task_manager move_to_joint \
  --left-target-positions -0.5236 -0.7854 0.0 -2.3562 0.0 1.5708 0.7854 \
  --right-target-positions 0.8423 -0.1127 0.0 -1.8362 0.0 1.7235 1.1041
```

**③ 큐브를 세워 열린 손가락 사이로 x 방향(로봇 쪽 또는 먼 쪽)에서 밀어 넣는다.** 큐브 면을 손가락 패드와 평행하게, x로는 패드 가운데에 맞춘다. 넣은 뒤 손을 뗀다.

**④ T2 — 쥐었다 놓기** (손가락이 닫히며 큐브를 y로 가운데에 맞추고 다시 연다)
```bash
ros2 action send_goal /right_franka_gripper/grasp franka_msgs/action/Grasp "{width: 0.0, speed: 0.1, force: 30.0, epsilon: {inner: 0.08, outer: 0.08}}"
ros2 action send_goal /right_franka_gripper/move franka_msgs/action/Move "{width: 0.08, speed: 0.1}"
```
→ `Goal finished with status: SUCCEEDED` 두 번

**⑤ T2 — R1 위 → W1** (큐브는 그 자리에 서 있어야 한다. 쓰러졌으면 ②부터)
```bash
ros2 run fr3_husky_task_manager move_to_joint \
  --left-target-positions -0.5236 -0.7854 0.0 -2.3562 0.0 1.5708 0.7854 \
  --right-target-positions 0.8423 -0.0495 0.0 -1.5035 0.0 1.4540 1.1041
ros2 run fr3_husky_task_manager move_to_joint \
  --left-target-positions -0.5236 -0.7854 0.0 -2.3562 0.0 1.5708 0.7854 \
  --right-target-positions 0.5236 -0.7021 0.0 -2.0737 0.0 1.3716 0.7854
```

**⑥ T2 — R1 비전** (10 s, 큐브를 건드리지 않는다)
```bash
ros2 run fr3_husky_nn_policy cube_pose_check --seconds 10 --expect 0.50 -0.05 0.395 --expect-yaw 0 --label R1
```

**⑦ 큐브 밑면 모서리 두 곳(대각선)에 ㄱ자로 테이프를 붙이고 `R1`이라 쓴다.** 본 시험에서 이 테이프에 맞춰 큐브를 놓는다.

#### R2 (0.47, 0.00)

**① 큐브를 책상에서 치운다(손에 든다) → T2 — R2 위**
```bash
ros2 run fr3_husky_task_manager move_to_joint \
  --left-target-positions -0.5236 -0.7854 0.0 -2.3562 0.0 1.5708 0.7854 \
  --right-target-positions 0.9526 -0.0818 0.0 -1.5411 0.0 1.4593 1.2144
```

**② T2 — R2 아래** (손끝이 책상에 닿지 않고 떠 있어야 한다)
```bash
ros2 run fr3_husky_task_manager move_to_joint \
  --left-target-positions -0.5236 -0.7854 0.0 -2.3562 0.0 1.5708 0.7854 \
  --right-target-positions 0.9526 -0.1428 0.0 -1.8695 0.0 1.7267 1.2144
```

**③ 큐브를 세워 열린 손가락 사이로 x 방향(로봇 쪽 또는 먼 쪽)에서 밀어 넣는다.** 큐브 면을 손가락 패드와 평행하게, x로는 패드 가운데에 맞춘다. 넣은 뒤 손을 뗀다.

**④ T2 — 쥐었다 놓기** (손가락이 닫히며 큐브를 y로 가운데에 맞추고 다시 연다)
```bash
ros2 action send_goal /right_franka_gripper/grasp franka_msgs/action/Grasp "{width: 0.0, speed: 0.1, force: 30.0, epsilon: {inner: 0.08, outer: 0.08}}"
ros2 action send_goal /right_franka_gripper/move franka_msgs/action/Move "{width: 0.08, speed: 0.1}"
```
→ `Goal finished with status: SUCCEEDED` 두 번

**⑤ T2 — R2 위 → W1** (큐브는 그 자리에 서 있어야 한다. 쓰러졌으면 ②부터)
```bash
ros2 run fr3_husky_task_manager move_to_joint \
  --left-target-positions -0.5236 -0.7854 0.0 -2.3562 0.0 1.5708 0.7854 \
  --right-target-positions 0.9526 -0.0818 0.0 -1.5411 0.0 1.4593 1.2144
ros2 run fr3_husky_task_manager move_to_joint \
  --left-target-positions -0.5236 -0.7854 0.0 -2.3562 0.0 1.5708 0.7854 \
  --right-target-positions 0.5236 -0.7021 0.0 -2.0737 0.0 1.3716 0.7854
```

**⑥ T2 — R2 비전** (10 s, 큐브를 건드리지 않는다)
```bash
ros2 run fr3_husky_nn_policy cube_pose_check --seconds 10 --expect 0.47 0.00 0.395 --expect-yaw 0 --label R2
```

**⑦ 큐브 밑면 모서리 두 곳(대각선)에 ㄱ자로 테이프를 붙이고 `R2`라 쓴다.** 본 시험에서 이 테이프에 맞춰 큐브를 놓는다.

#### R3 (0.50, -0.10)

**① 큐브를 책상에서 치운다(손에 든다) → T2 — R3 위**
```bash
ros2 run fr3_husky_task_manager move_to_joint \
  --left-target-positions -0.5236 -0.7854 0.0 -2.3562 0.0 1.5708 0.7854 \
  --right-target-positions 0.7497 -0.0943 0.0 -1.5554 0.0 1.4611 1.0115
```

**② T2 — R3 아래** (손끝이 책상에 닿지 않고 떠 있어야 한다)
```bash
ros2 run fr3_husky_task_manager move_to_joint \
  --left-target-positions -0.5236 -0.7854 0.0 -2.3562 0.0 1.5708 0.7854 \
  --right-target-positions 0.7497 -0.1545 0.0 -1.8823 0.0 1.7277 1.0115
```

**③ 큐브를 세워 열린 손가락 사이로 x 방향(로봇 쪽 또는 먼 쪽)에서 밀어 넣는다.** 큐브 면을 손가락 패드와 평행하게, x로는 패드 가운데에 맞춘다. 넣은 뒤 손을 뗀다.

**④ T2 — 쥐었다 놓기** (손가락이 닫히며 큐브를 y로 가운데에 맞추고 다시 연다)
```bash
ros2 action send_goal /right_franka_gripper/grasp franka_msgs/action/Grasp "{width: 0.0, speed: 0.1, force: 30.0, epsilon: {inner: 0.08, outer: 0.08}}"
ros2 action send_goal /right_franka_gripper/move franka_msgs/action/Move "{width: 0.08, speed: 0.1}"
```
→ `Goal finished with status: SUCCEEDED` 두 번

**⑤ T2 — R3 위 → W1** (큐브는 그 자리에 서 있어야 한다. 쓰러졌으면 ②부터)
```bash
ros2 run fr3_husky_task_manager move_to_joint \
  --left-target-positions -0.5236 -0.7854 0.0 -2.3562 0.0 1.5708 0.7854 \
  --right-target-positions 0.7497 -0.0943 0.0 -1.5554 0.0 1.4611 1.0115
ros2 run fr3_husky_task_manager move_to_joint \
  --left-target-positions -0.5236 -0.7854 0.0 -2.3562 0.0 1.5708 0.7854 \
  --right-target-positions 0.5236 -0.7021 0.0 -2.0737 0.0 1.3716 0.7854
```

**⑥ T2 — R3 비전** (10 s, 큐브를 건드리지 않는다)
```bash
ros2 run fr3_husky_nn_policy cube_pose_check --seconds 10 --expect 0.50 -0.10 0.395 --expect-yaw 0 --label R3
```

**⑦ 큐브 밑면 모서리 두 곳(대각선)에 ㄱ자로 테이프를 붙이고 `R3`이라 쓴다.** 본 시험에서 이 테이프에 맞춰 큐브를 놓는다.

#### R4 (0.53, 0.04) — 12-08에 비전이 튄 자리

**① 큐브를 책상에서 치운다(손에 든다) → T2 — R4 위**
```bash
ros2 run fr3_husky_task_manager move_to_joint \
  --left-target-positions -0.5236 -0.7854 0.0 -2.3562 0.0 1.5708 0.7854 \
  --right-target-positions 0.9720 0.1781 0.0 -1.2125 0.0 1.3905 1.2338
```

**② T2 — R4 아래** (손끝이 책상에 닿지 않고 떠 있어야 한다)
```bash
ros2 run fr3_husky_task_manager move_to_joint \
  --left-target-positions -0.5236 -0.7854 0.0 -2.3562 0.0 1.5708 0.7854 \
  --right-target-positions 0.9720 0.0859 0.0 -1.5980 0.0 1.6839 1.2338
```

**③ 큐브를 세워 열린 손가락 사이로 x 방향(로봇 쪽 또는 먼 쪽)에서 밀어 넣는다.** 큐브 면을 손가락 패드와 평행하게, x로는 패드 가운데에 맞춘다. 넣은 뒤 손을 뗀다.

**④ T2 — 쥐었다 놓기** (손가락이 닫히며 큐브를 y로 가운데에 맞추고 다시 연다)
```bash
ros2 action send_goal /right_franka_gripper/grasp franka_msgs/action/Grasp "{width: 0.0, speed: 0.1, force: 30.0, epsilon: {inner: 0.08, outer: 0.08}}"
ros2 action send_goal /right_franka_gripper/move franka_msgs/action/Move "{width: 0.08, speed: 0.1}"
```
→ `Goal finished with status: SUCCEEDED` 두 번

**⑤ T2 — R4 위 → W1** (큐브는 그 자리에 서 있어야 한다. 쓰러졌으면 ②부터)
```bash
ros2 run fr3_husky_task_manager move_to_joint \
  --left-target-positions -0.5236 -0.7854 0.0 -2.3562 0.0 1.5708 0.7854 \
  --right-target-positions 0.9720 0.1781 0.0 -1.2125 0.0 1.3905 1.2338
ros2 run fr3_husky_task_manager move_to_joint \
  --left-target-positions -0.5236 -0.7854 0.0 -2.3562 0.0 1.5708 0.7854 \
  --right-target-positions 0.5236 -0.7021 0.0 -2.0737 0.0 1.3716 0.7854
```

**⑥ T2 — R4 비전** (10 s, 큐브를 건드리지 않는다)
```bash
ros2 run fr3_husky_nn_policy cube_pose_check --seconds 10 --expect 0.53 0.04 0.395 --expect-yaw 0 --label R4
```

**⑦ 큐브 밑면 모서리 두 곳(대각선)에 ㄱ자로 테이프를 붙이고 `R4`라 쓴다.** 본 시험에서 이 테이프에 맞춰 큐브를 놓는다.

#### R5 (0.46, -0.06)

**① 큐브를 책상에서 치운다(손에 든다) → T2 — R5 위**
```bash
ros2 run fr3_husky_task_manager move_to_joint \
  --left-target-positions -0.5236 -0.7854 0.0 -2.3562 0.0 1.5708 0.7854 \
  --right-target-positions 0.8486 -0.1829 0.0 -1.6531 0.0 1.4702 1.1104
```

**② T2 — R5 아래** (손끝이 책상에 닿지 않고 떠 있어야 한다)
```bash
ros2 run fr3_husky_task_manager move_to_joint \
  --left-target-positions -0.5236 -0.7854 0.0 -2.3562 0.0 1.5708 0.7854 \
  --right-target-positions 0.8486 -0.2396 0.0 -1.9715 0.0 1.7319 1.1104
```

**③ 큐브를 세워 열린 손가락 사이로 x 방향(로봇 쪽 또는 먼 쪽)에서 밀어 넣는다.** 큐브 면을 손가락 패드와 평행하게, x로는 패드 가운데에 맞춘다. 넣은 뒤 손을 뗀다.

**④ T2 — 쥐었다 놓기** (손가락이 닫히며 큐브를 y로 가운데에 맞추고 다시 연다)
```bash
ros2 action send_goal /right_franka_gripper/grasp franka_msgs/action/Grasp "{width: 0.0, speed: 0.1, force: 30.0, epsilon: {inner: 0.08, outer: 0.08}}"
ros2 action send_goal /right_franka_gripper/move franka_msgs/action/Move "{width: 0.08, speed: 0.1}"
```
→ `Goal finished with status: SUCCEEDED` 두 번

**⑤ T2 — R5 위 → W1** (큐브는 그 자리에 서 있어야 한다. 쓰러졌으면 ②부터)
```bash
ros2 run fr3_husky_task_manager move_to_joint \
  --left-target-positions -0.5236 -0.7854 0.0 -2.3562 0.0 1.5708 0.7854 \
  --right-target-positions 0.8486 -0.1829 0.0 -1.6531 0.0 1.4702 1.1104
ros2 run fr3_husky_task_manager move_to_joint \
  --left-target-positions -0.5236 -0.7854 0.0 -2.3562 0.0 1.5708 0.7854 \
  --right-target-positions 0.5236 -0.7021 0.0 -2.0737 0.0 1.3716 0.7854
```

**⑥ T2 — R5 비전** (10 s, 큐브를 건드리지 않는다)
```bash
ros2 run fr3_husky_nn_policy cube_pose_check --seconds 10 --expect 0.46 -0.06 0.395 --expect-yaw 0 --label R5
```

**⑦ 큐브 밑면 모서리 두 곳(대각선)에 ㄱ자로 테이프를 붙이고 `R5`라 쓴다.** 본 시험에서 이 테이프에 맞춰 큐브를 놓는다.

### 6-5. 판정

**T2**
```bash
ros2 run fr3_husky_nn_policy cube_pose_check --report
```

| 마지막 줄 | 뜻 | 할 일 |
|---|---|---|
| `RESULT ALL OK` | 다섯 자리 모두 1.5 cm 안 | 7절 |
| `RESULT CONSTANT OFFSET`, `mean offset`이 3 cm 안 | 똑같이 조금 어긋남. 정책이 이 값을 빼고 쓴다 | 7절 |
| `RESULT CONSTANT OFFSET`, `mean offset`이 3 cm 넘음 | C·A 시험은 할 수 있지만 카메라 각도도 몇 도 틀렸을 수 있다 | 자리마다 `tilt`, `yaw`가 `OK`면 7절. `FAIL`이면 4절을 다시 |
| `RESULT POSITION-DEPENDENT OFFSET` | 자리마다 다르게 어긋남 | **정책을 돌리지 않는다.** 4절을 기울기를 더 크게 해서 다시 |
| `VISION UNSTABLE at R4` 같은 줄 | 그 자리에서 비전이 흔들림 | 조명과 마커를 고쳐 그 자리만 다시 재고 이 블록을 다시 |

- `ALL OK`나 `CONSTANT OFFSET`이면 `wrote [...] to .../object_position_offset_m.txt`가 나온다. 이 파일을 7절과 본 시험 launch가 읽는다.

**T2 — 팔을 시작 자세로**
```bash
ros2 run fr3_husky_task_manager move_to_joint
```

---

## 7. C 정책 shadow 한 번

6-1의 launch가 떠 있는 채로 한다. 추론과 기록만 하고 팔과 그리퍼는 움직이지 않는다.

**① T2 — 보정값 넣기, 그리퍼 열기**
```bash
OFS=$(cat ~/jw_ws/src/fr3_husky/data/cube_pose_check/object_position_offset_m.txt) && echo "offset $OFS" && \
  ros2 param set /ppo_pickplace_cube_policy_node object_position_offset_m "$OFS"
ros2 action send_goal /right_franka_gripper/move franka_msgs/action/Move "{width: 0.08, speed: 0.1}"
```
→ `offset [...]`, `Set parameter successful`, `SUCCEEDED`

**② 큐브를 R1 테이프에 세운다.**

**③ T2 — 시작**
```bash
ros2 param set /ppo_pickplace_cube_policy_node goal_xy_m "[0.50, -0.34]"
ros2 service call /ppo_pickplace_cube_policy_node/start_policy std_srvs/srv/Trigger {}
```
→ `success=True, message='shadow session started ...'`. T1에 `FK vs TF right link7: x.xx mm`, 14초 뒤 `Session result appended to ...`

**④ T2 — 정책이 본 큐브 자리**
```bash
cd ~/jw_ws/src/fr3_husky/data/dual_fr3_pick_place_cube && D=$(ls -td 2*/ | head -n 1) && echo $D
python3 -c "import csv; r=next(csv.DictReader(open('$D/trace.csv'))); print('cube', [round(float(r[f'obs_{i}']), 3) for i in (15, 16, 17)])"
cd ~/jw_ws/src/fr3_husky
ros2 run fr3_husky_nn_policy cube_run_summary
```
→ `cube [0.50, -0.05, 0.395]`에서 각각 1.5 cm 안이고, 요약에 `real gaps > 0.2 s: none`.

통과하면 7-1로 간다.

### 7-1. 깊이 녹화 1분

마커 없이 깊이 영상으로 움직이는 정책을 지금 카메라 자리로 새로 학습하려고 찍는다. 여기서 얻는 것은 깊이 카메라의 공장 보정값(`calibration.json`)과 실물 깊이 영상이다. **정책은 돌리지 않는다.** 본 시험을 먼저 하고 나서 찍어도 되지만, Husky와 카메라를 옮기기 전에 찍는다.

이 녹화 기능은 실물 카메라에서 처음 쓴다. 오류가 나면 그 줄을 적고 건너뛰어 8절로 간다. 본 시험에는 상관없다.

**① T1 — 꺼져 있을 때만 다시 띄운다** (카메라 자리 TF가 있어야 한다)
```bash
ros2 launch fr3_husky_nn_policy dual_fr3_pick_place_cube_policy.launch.py shadow_mode:=true launch_move_group:=true \
  goal_xy_m:="[0.50, -0.34]" \
  model_path:=$HOME/jw_ws/src/fr3_husky/fr3_husky_nn_policy/models/dual_fr3_pick_place_cube_prevact_sysid3dr_gripwide_s43_model5999.npz
```

**② T2 — 두 팔을 시작 자세로** (왼팔은 판을 단 채로 둔다)
```bash
ros2 run fr3_husky_task_manager move_to_joint
```

**③ 비전 PC — 돌고 있는 큐브 비전 노드를 Ctrl+C로 끄고** 녹화를 켠 노드로 다시 띄운다. 1분에 약 0.6 GB다.
```bash
cd "$(ls -d ~/jw_ws/src/aruco_realsense ~/etri_ws/src/aruco_realsense 2>/dev/null | head -1)" && pwd && df -h ~ | tail -1
python3 7_publish_cube_tf.py --record ~/cube_rec --depth-mode NFOV_UNBINNED --no-depth-fusion
```
→ `recording to .../cube_rec/2612xx_xxxxxx (every 2, depth raw, color jpg, disk free ... GB)`와 1초마다 `fps=...` 줄

**④ 큐브를 R1 → R2 → R3 → R4 → R5 테이프에 차례로 세운다.** 자리마다 손을 화면 밖으로 빼고 5초 기다린다. 다 했으면 비전 PC에서 Ctrl+C.

**⑤ 비전 PC — 확인하고 5070으로 보내기** (5070 비밀번호를 한 번 친다)
```bash
D=$(ls -td ~/cube_rec/*/ | head -1)
python3 rgbd_recorder.py "$D"
ls "$D"; ls "$D/depth" | wc -l; du -sh "$D"
rsync -av -e "ssh -p 50020" ~/cube_rec dyros@147.46.148.135:/home/dyros/etri_ws/src/fr3_husky_etri/data/
```
→ `... frames over ... s (약 30 fps), saved ...`, `depth raw (NFOV_UNBINNED), every 2, cam_to_map set`, 목록에 `calibration.json  color  depth  frames.csv  meta.json`, 깊이 영상 수백 장
- `calibration.json`이 없거나 깊이 영상이 0장이면 그대로 5070에 알린다.
- `cam_to_map missing`이면 T1이 안 떠 있었던 것이다. ①부터 다시 한다.

**⑥ 로봇 PC T2 — 6절 결과 보내기**
```bash
cd ~/jw_ws/src/fr3_husky
rsync -av -e "ssh -p 50020" data/cube_pose_check dyros@147.46.148.135:/home/dyros/etri_ws/src/fr3_husky_etri/data/
```

**⑦ 비전 PC — 비전 노드를 평소대로 다시 띄운다.** 본 시험에서는 녹화를 켜지 않는다. 깊이를 켜면 큐브 위치가 늦게 올 수 있어 정책 비교가 흐려진다.
```bash
python3 7_publish_cube_tf.py
```

**T1을 Ctrl+C로 끈다.** 준비가 끝났다. 다음 깊이 정책 시험까지 Husky와 카메라 삼각대를 옮기지 않는다.

---

## 8. 본 시험으로

`docs/experi_261223_gripper.md`를 열고 **2절(C → A → nodelay, 5회씩)부터** 한다. 0절과 1절은 건너뛴다.

**T4 — bag 함수** (그 문서 0-4에 있던 것. T4를 새로 열 때마다)
```bash
cubebag() { mkdir -p ~/jw_ws/bags/pickplace_cube && ros2 bag record --include-hidden-topics -o ~/jw_ws/bags/pickplace_cube/cube_pp_$1_$2_$(date +%m%d_%H%M%S) \
  /dual_fr3/joint_states /right_franka_robot_state_broadcaster/robot_state \
  /right_franka_gripper/joint_states /right_franka_gripper/grasp/_action/status /right_franka_gripper/move/_action/status \
  /policy_joint_command /cube_tf /rosout; }
type cubebag | grep "is a function"
```

그 문서가 말하는 절 번호는 이렇게 읽는다.

| 그 문서 | 이 문서 |
|---|---|
| 0-1 받기·빌드 | 1-1 |
| 1-3 카메라 배치 | 3절 ③의 잰 값, 6-3 사진 |
| 1-5 `wrote` 줄(보정값) | 6-5 |

**다른 날 이어서 할 때**: Husky 바퀴와 삼각대 다리가 바닥 표시 그대로인지 보고, 6-1·6-2를 띄운 뒤 R1과 R4의 ①–⑥만 다시 한다. 앞에서 잰 값과 0.5 cm 안으로 같으면 본 시험으로 간다. 다르면 R1–R5를 모두 다시 재고 6-5를 한다.

**무엇을 보여 주려는 시험인가**

| 비교 | 묻는 것 | sim (128개 중 성공, 실측 그리퍼 지연) |
|---|---|---|
| C, A 대 nodelay | 학습에 그리퍼 지연을 넣어야 하나 | C 127, A 128, nodelay **0** |
| C 대 A | 지연을 실측보다 넓혀 넣으면(오른팔 실측 마찰 포함) 더 나은가 | 거의 같음 |
| vis 대 novis (3절) | 학습에 카메라 지연을 넣어야 하나 | 카메라 0.4초 지연에서 124 대 24 |

---

## 9. 기록 표

| 항목 | 값 |
|---|---|
| 날짜, 시작 시각 | |
| Desk 손 무게 왼 / 오른 (kg) | |
| 마커 검은 테두리 길이 (cm) | |
| 책상: 범퍼에서 / 팔 밑동에서 / 받침판에서 높이 (cm) | |
| 카메라 줄자: 책상 뒤에서 / 윗면에서 / 좌우 / 숙임 | |
| 왼팔을 움직인 방법, 문제 | |
| 찍은 장수 | |
| 4-5 `last` 줄 | |
| 4-5 `first vs last` (cm) | |
| 6-5 `mean offset`, `RESULT` | |
| 6-5 보정값 | |
| 7절 `cube [...]` | |

## 문제 생길 때

| 증상 | 할 일 |
|---|---|
| `Cannot sample - missing TF.` | `TF Info` 창에서 `None`인 쪽을 본다. `Base->EE`면 T1, `Cam->QR`이면 마커 |
| `Error: Cannot invert M matrix` | 표본이 거의 같은 기울기다. 기울기를 바꿔 더 찍고 `c` |
| 팔 힘 빼기가 거부됨: `effort command interface is required` | T1을 `command_interface:=effort`로 다시 띄운다 |
| `/fr3_gravity_compensation`을 못 찾음 | `ros2 action list \| grep gravity`로 이름을 본다. 없으면 T1이 다 안 뜬 것이다 |
| 팔이 보호 정지로 멈춤 | Desk에서 에러를 풀고 T1을 다시 띄운다. 비전 PC 창을 닫지 않았으면 찍은 장은 남아 있다 |
| 6절에서 큐브가 30 cm쯤 어긋나 보임 | 옛 calibration 값이 쓰이고 있다. 5절 `INSTALLED_SAME`과 T1을 다시 띄웠는지 본다 |
| 카메라를 못 엶 | 다른 비전 프로그램이 떠 있다. 카메라는 한 프로그램만 쓸 수 있다 |
