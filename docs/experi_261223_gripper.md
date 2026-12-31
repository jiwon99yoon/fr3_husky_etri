# 실물 세션 (12-23) 진행표: 그리퍼 큐브 pick-place, C·A·nodelay 비교와 비전 지연·가림 시험

updated : 261231 (카메라를 다시 calibration하므로 0·1절 대신 준비 문서를 쓴다)

**12-31부터: 0절과 1절은 하지 않는다. [experi_261231_cube_prep.md](experi_261231_cube_prep.md)를 끝낸 뒤 이 문서의 2절부터 한다.** 0·1절은 12-08 calibration 값을 전제로 쓴 것이다. 아래에서 "1-5 `wrote` 줄"은 준비 문서 6-5, "0-1 빌드"는 1-1이다.

**이 문서만 보고 위에서 아래로 한다.** 명령은 모두 그대로 복사해 붙여 넣는다. `<...>` 같은 빈칸은 없다.
- 블록 하나를 통째로 붙여 넣는다. 시작(`start_policy`)과 정지(`stop_policy`)는 **따로** 붙여 넣는다.
- 터미널: **T1** launch, **T2** 짧은 명령(자세 이동, 그리퍼, 비전 확인, 조건, 목표, **시작·정지**, 회차 요약), **T3** (필요할 때만) static TF, **T4** bag. 터미널을 새로 열면 0-4 블록부터.
- 세션 날짜는 명령 안에서 `date`로 잡는다. 옮기기(6절)는 자정을 넘겨도 된다.
- 비전 노드(`/cube_tf`)는 비전 PC에서 `aruco_realsense`(브랜치 `rgbd-record`)의 `7_publish_cube_tf.py`로 띄운다. 코드 확인은 0-5, 실행은 1-2.
- 12-11 진행표(`experi_261211`)는 하지 않았다. 그 절차를 그대로 옮기고 세 가지를 더했다: 비전 PC 코드 확인(0-5), Husky 시험 뒤 자리 되돌리기(0-6), 세션 뒤 결과 표(7절).
- **Husky 진행표(`experi_261221_husky`)를 오늘 먼저 하면, Husky를 움직이기 전에 0-6의 "Husky 시험 전에"(바닥 표시)를 먼저 한다.**

## 한눈에 보기

| 절 | 무엇 | 시간 | 채우는 빈칸 |
|---|---|---|---|
| 0 | 노드 받기·빌드(비전 주입, 회차 요약), 모델 받기·확인, 터미널 준비, 비전 PC 코드 확인, (Husky 시험 뒤) 자리 되돌리기 | 35분 | — |
| 1 | EE 바꾸기, **카메라 배치 기록**, 팔로 자리 표시 + 비전 확인, (선택) 쥔 큐브가 보이나, C shadow | 1시간 | 비전 보정, 2-5 "카메라 배치와 가림" |
| 2 | 큐브 C s43 대 A s43, **블록 1** (정책당 5회), 이어서 **그리퍼 지연 없이 학습한 `nodelay` 5회**(2-3) | 1시간 | 요약 문서 나. 그리퍼 "실로봇 검증", 4-8 |
| 3 | **비전 시험**: `vis`(비전 지연·끊김 모델로 학습) 대 `novis`(모델 없이), 같은 seed 38D 짝. 정책당 자연 3 + 지연 +0.3 s 3 + 운반 중 가림 2 s 5 = 11회 | 1시간 20분 | 요약 문서 4-8 비전, task 선택 문서 2-5 비전 줄, 실물 비전 지연 비교(박스 다음 단계) |
| 3-4 | (선택) C에 지연 2회·가림 2회 | 15분 | 배포 후보의 비전 강건성 |
| 4 | 큐브 C 대 A, **블록 2** (정책당 5회) | 40분 | 2와 같음 |
| 5 | 기록 표 | — | — |
| 6 | 5070으로 옮기기 | 15분 | — |
| 7 | 결과 확인 (5070, 세션 뒤): 회차 표, 정책 × 조건 성공 수, 비전 보정·끊김 | 20분 | 위 빈칸 전부 |

**순서: 0 → 1 → 2 → 3 → 4 → 6 → 7.** 3-4는 3이 끝나고 시간이 남을 때만 한다.
- **오늘 꼭 할 것은 2와 3이다.** 4(C·A 블록 2)는 시간이 모자라면 건너뛴다. 그러면 기록 표에 "블록 1만"이라고 적는다.
- 다 하면 약 5시간이다(Husky 시험은 빼고).
- 큐브 회차 하나는 약 2–3분이다(놓기, 14 s 정책, 요약).

**시험 쌍** (큐브 → 목표, 2·3·4절 공통)

| 쌍 | 큐브 중심 x, y (base) | 목표 `goal_xy_m` | 거리 |
|---|---|---|---|
| R1 | 0.50, -0.05 | [0.50, -0.34] | 29 cm |
| R2 | 0.47, 0.00 | [0.50, -0.30] | 30 cm |
| R3 | 0.50, -0.10 | [0.47, -0.42] | 32 cm |
| R4 | 0.53, 0.04 | [0.53, -0.25] | 29 cm |
| R5 | 0.46, -0.06 | [0.46, -0.45] | 39 cm |

- base 원점은 두 팔 받침 사이 가운데다. +x는 책상 쪽(앞), **+y는 왼팔 쪽**이다. 책상 건너편에서 로봇을 마주 보면 +y가 내 오른쪽이다.
- 큐브는 세워서(50 × 50 mm 면이 바닥) 놓는다. 면이 base x축과 평행(yaw 0°)이다.
- 책상: 캐비닛 75 cm 책상, 수납장 치움, 앞 모서리 base x 0.40, 윗면 base z 0.345.
- 다섯 쌍 모두 학습 배치(큐브 x 0.44–0.56, y −0.14–0.06, 목표 y −0.47 – −0.21) 안이다.

**정책 다섯 개**

| 별칭 | 정책 | 관측 | 모델 파일 (`fr3_husky_nn_policy/models/`) | T1 `Loaded` 줄 source |
|---|---|---|---|---|
| `C` (배포 1순위) | 이전 행동 + 오른팔 SysID3-DR(손 + UMI 하중) + 그리퍼 지연 DR 넓힘 | 37D | `dual_fr3_pick_place_cube_prevact_sysid3dr_gripwide_s43_model5999.npz` | `152e95e47b51` |
| `A` (C의 비교) | 이전 행동, 팔 기본 값, 그리퍼 지연 DR 12-08 범위 | 37D | `dual_fr3_pick_place_cube_prevact_s43_model5999.npz` | `e70e56ad2514` |
| `nodelay` (2-3) | `vis`와 같은 task에서 **그리퍼 지연 모델만 뺐다**(명령 다음 step에 손가락이 움직이고, 멈추면 바로 결과가 온다). seed 42 | 38D | `dual_fr3_pick_place_cube_settledr_nogripdelay_s42_model5999.npz` | `d476a5db9e8b` |
| `vis` (3절) | SettleDR 기준(진행 중 명령 관측) s43. 비전 지연 1–3 step + 운반 중 끊김 모델로 학습 | 38D | `dual_fr3_pick_place_cube_settledr_s43_model5999.npz` | `6c86f578cdbe` |
| `novis` (3절) | `vis`와 같은 task·seed에서 비전 지연·끊김 모델만 뺐다(env 설정 차이는 `cube_vision_real` 하나) | 38D | `dual_fr3_pick_place_cube_settledr_novisionmodel_s43_model5999.npz` | `0b2a0aef4abf` |

| 터미널 | 하는 일 |
|---|---|
| T1 | pick-place launch (컨트롤러 + 그리퍼 + MoveIt + 정책 노드) |
| T2 | 짧은 명령: 자세 이동, 그리퍼, 비전 확인, 비전 조건, 목표, **시작·정지**, 회차 요약 |
| T3 | (필요할 때만) `mobile_base → base_link` static TF |
| T4 | bag (`cubebag`, 시도마다) |
| 비전 PC | 큐브 비전 노드(`/cube_tf`), 12-08과 같은 방법 |

---

## 0. 준비 (세션 전에, 35분)

### 0-1. 노드 받기와 빌드 (로봇 PC)

12-11에 만든 노드 변경(Python만, C++ 없음):
- 큐브 노드에 비전 시험 파라미터 두 개(`vision_extra_delay_s`, `vision_carry_blackout_s`)를 넣었다. **기본값 0이면 12-10까지와 똑같이 돈다**(5070 mock에서 정책이 본 pose 나이와 받은 pose 나이가 0.000 ms 차이).
- 시작 검사, 성공 정지, 최종 결과는 주입 전 원래 pose를 쓴다. 정책 관측만 늦추거나 끊는다.
- trace.csv에 열 넷(`object_raw_age_ms`, `object_raw_stamp_age_ms`, `vision_extra_delay_ms`, `vision_blackout`)이 붙는다.
- 회차 요약 명령 `cube_run_summary`를 새로 넣었다(새 실행 파일이라 빌드가 필요하다).

**로봇 PC (받기):**
```bash
cd ~/jw_ws/src/fr3_husky
git status --short
git fetch origin
git pull --ff-only origin sysid-plate-model
grep -c vision_extra_delay_s fr3_husky_nn_policy/fr3_husky_nn_policy/ppo_pickplace_cube_policy_node.py
grep -c "class CubeVisionInjector" fr3_husky_nn_policy/fr3_husky_nn_policy/pickplace_cube_core.py
```
→ pull 끝이 `Fast-forward`(바뀐 파일 목록)이고, grep이 `7`, `1`. 오늘 Husky 진행표 0-1에서 이미 받았으면 pull은 `Already up to date.`이고 grep은 같다.
- grep이 `0`이면 5070에서 노드 변경이 아직 push되지 않은 것이다. 5070에 알린다(이 상태로는 3절을 할 수 없다).
- pull이 `error: Your local changes to the following files would be overwritten by merge` 또는 `Not possible to fast-forward`로 멈추면, 로컬 변경은 건드리지 않고 이 다섯 파일만 git에서 받는다:
```bash
cd ~/jw_ws/src/fr3_husky
git checkout origin/sysid-plate-model -- fr3_husky_nn_policy/fr3_husky_nn_policy/ppo_pickplace_cube_policy_node.py fr3_husky_nn_policy/fr3_husky_nn_policy/pickplace_cube_core.py fr3_husky_nn_policy/fr3_husky_nn_policy/liftcube_logger.py fr3_husky_nn_policy/fr3_husky_nn_policy/cube_run_summary.py fr3_husky_nn_policy/setup.py
grep -c vision_extra_delay_s fr3_husky_nn_policy/fr3_husky_nn_policy/ppo_pickplace_cube_policy_node.py
```
  → `7`. 이렇게 받았으면 나중에 전체 pull 전에 `git checkout HEAD -- <위 다섯 파일>`로 되돌린다.

**빌드 (로봇 PC):**
```bash
cd ~/jw_ws && colcon build --symlink-install --packages-select fr3_husky_nn_policy && source install/setup.bash
cd ~/jw_ws/src/fr3_husky
ros2 pkg executables fr3_husky_nn_policy | grep -E "cube_run_summary|cube_pose_check"
```
→ `Summary: 1 package finished`, 그리고 `fr3_husky_nn_policy cube_pose_check`, `fr3_husky_nn_policy cube_run_summary` 두 줄. 이미 열린 다른 터미널도 `source ~/jw_ws/install/setup.bash`를 한 번 한다.
- 받지 못하면 2·4절(C·A)은 그대로 한다(회차 요약 ⑥만 건너뛴다). 3절 비전 시험은 하지 않는다.

### 0-2. 모델 받기 (로봇 PC, 같은 터미널)

5070 비밀번호는 첫 `echo ok`에서 한 번 친다. C·A는 12-10에 받았다(이미 있으면 건너뛴다).
```bash
D=dyros@147.46.148.135
SSH="ssh -p 50020 -o ControlMaster=auto -o ControlPath=$HOME/.ssh/cm-%r@%h:%p -o ControlPersist=30m"
M5=/home/dyros/etri_ws/src/fr3_husky_etri/fr3_husky_nn_policy/models
$SSH $D echo ok
rsync -av -e "$SSH" \
  $D:$M5/dual_fr3_pick_place_cube_prevact_{sysid3dr_gripwide_s43,s43}_model5999.{npz,yaml} \
  $D:$M5/dual_fr3_pick_place_cube_settledr_{s43,novisionmodel_s43}_model5999.{npz,yaml} \
  ~/jw_ws/src/fr3_husky/fr3_husky_nn_policy/models/
```
→ `sent ... received ...`로 끝난다. 이미 받은 파일은 건너뛴다. 처음이면 `settledr` 네 파일(npz 2, yaml 2)을 받는다.

### 0-3. 모델 확인 (같은 터미널)

```bash
cd ~/jw_ws/src/fr3_husky/fr3_husky_nn_policy
for m in prevact_sysid3dr_gripwide_s43 prevact_s43 settledr_s43 settledr_novisionmodel_s43; do
python3 -c "
from fr3_husky_nn_policy.numpy_actor import NumpyMLPActor
a = NumpyMLPActor('models/dual_fr3_pick_place_cube_${m}_model5999.npz')
print('OK', '${m}', a.input_dim, '->', a.output_dim, a.output_activation, a.source_sha256[:12])
" 2>&1 | tail -1
done
cd ~/jw_ws/src/fr3_husky
df -h ~
```
→ 네 줄, 그리고 남은 공간:
```
OK prevact_sysid3dr_gripwide_s43 37 -> 8 tanh 152e95e47b51
OK prevact_s43 37 -> 8 tanh e70e56ad2514
OK settledr_s43 38 -> 8 tanh 6c86f578cdbe
OK settledr_novisionmodel_s43 38 -> 8 tanh 0b2a0aef4abf
```
- [ ] 남은 공간 5 GB 이상 (큐브 bag 수십 MB × 약 45)
- [ ] 비상정지를 쥔 사람
- [ ] 휴대폰(1-3 카메라 배치 사진, 3절 `novis` 지연·가림 회차 영상)

### 0-4. 터미널 준비 (T1–T4 각각, 열 때마다)

```bash
source ~/jh_ws/ros2_ws/install/setup.bash
source ~/jw_ws/install/setup.bash
cd ~/jw_ws/src/fr3_husky
```

**T4만 추가로: bag 함수** (쓰는 법: `cubebag 별칭 회차`)
```bash
cubebag() { mkdir -p ~/jw_ws/bags/pickplace_cube && ros2 bag record --include-hidden-topics -o ~/jw_ws/bags/pickplace_cube/cube_pp_$1_$2_$(date +%m%d_%H%M%S) \
  /dual_fr3/joint_states /right_franka_robot_state_broadcaster/robot_state \
  /right_franka_gripper/joint_states /right_franka_gripper/grasp/_action/status /right_franka_gripper/move/_action/status \
  /policy_joint_command /cube_tf /rosout; }
type cubebag | grep "is a function"
```
→ `cubebag is a function`

### 0-5. 비전 PC: 큐브 비전 코드 확인 (5분)

**비전 PC** (평소 비전 노드를 띄우는 터미널):
```bash
cd ~/etri_ws/src/aruco_realsense
git fetch origin
git status -sb
git log -1 --oneline
ls 6_publish_box_tf.py 7_publish_cube_tf.py azure_kinect_camera.py
python3 7_publish_cube_tf.py --help | grep -c "usage: 7_publish_cube_tf.py"
```
→ 예상:
```
## rgbd-record...origin/rgbd-record
71dfaa7 Recording for the cube node too (7 inherits --record): meta records the script actually run, topic and object size/marker length
6_publish_box_tf.py  7_publish_cube_tf.py  azure_kinect_camera.py
1
```
- 첫 줄 끝에 `[behind 1]`처럼 뒤처졌다고 나오면 `git pull --ff-only origin rgbd-record` 후 다시 본다. `[ahead ...]`이거나 `M`·`??` 줄이 있으면 그대로 두고 기록 표에 적는다.
- 마지막 숫자가 `1`이 아니고 `ModuleNotFoundError: No module named 'pyk4a'`가 보이면 비전 노드를 띄우는 환경(conda·venv)이 아니다. 평소 그 환경을 켜고 다시 한다.
- `7_publish_cube_tf.py`는 같은 폴더의 `6_publish_box_tf.py`를 불러 쓴다. 두 파일은 같은 폴더에 있어야 한다.
- 카메라 보정값은 비전 PC가 아니라 **로봇 PC**의 `fr3_husky_description/config/TF_base2cam.yaml`에 있다(로봇 launch가 TF `mobile_base → top_azure_rgb_link`로 낸다). 확인은 1-1, 판정은 1-5에서 한다.

### 0-6. (Husky 진행표를 오늘 먼저 할 때만) Husky·책상 자리 되돌리기 (10분)

**왜 하나.** 카메라는 책상 건너편에서 로봇 쪽을 본다(보정값으로 보면 Husky 몸체 원점에서 앞으로 약 1.5–1.8 m, 위로 약 0.9 m). 카메라 보정값은 "Husky 몸체 → 카메라"로 들어 있어서, Husky가 움직이면 카메라가 본 큐브 자리가 그만큼 틀어진다(Husky가 1 cm 밀리면 큐브도 1 cm, Husky가 1° 돌면 큐브 자리에서 약 1.5 cm). 남은 어긋남은 1-4·1-5에서 팔로 놓은 큐브로 재서 보정값으로 넣는다. 이 절은 그 어긋남을 작게 만들어 둔다.

**Husky 시험 전에** (Husky를 움직이기 전, Husky 진행표 0-3을 하면서)
- [ ] Husky 바퀴 네 개의 바닥 닿는 자리 앞뒤 모서리에 ㄱ자 테이프를 붙인다(바퀴마다 2개).
- [ ] 책상 다리 네 개에 ㄱ자 테이프를 붙이고 책상을 치운다(Husky 앞 1.0 m를 비워야 한다).
- [ ] 카메라(삼각대)는 되도록 건드리지 않는다. Husky 앞 1.0 m 안에 있어서 옮겨야 하면, 다리 자리에 테이프를 붙이고 옮긴다. 기록 표 "0-6"에 "카메라 옮김"이라고 적는다.

**Husky 시험 끝에** (Husky 진행표 5절 끝내기 **전**. T1 컨트롤러, T2 HuskyMove가 떠 있고, T3는 Husky 진행표 0-4로 `HS`가 잡힌 터미널)

① 바퀴 표시와의 앞뒤 차이를 잰다. Husky가 앞으로 가야 표시에 맞으면 +, 뒤로 가야 하면 −, cm. 1 cm 안이면 ③으로.

② **T3** — 첫 줄의 숫자만 ①에서 잰 값으로 바꿔 붙여 넣는다(예: 뒤로 3 cm면 `DX_CM=-3`).
```bash
DX_CM=0
if python3 -c "import sys; sys.exit(0 if abs($DX_CM) >= 1 else 1)"; then
  V=$(python3 -c "print(0.05 if $DX_CM > 0 else -0.05)"); T=$(python3 -c "print(round(abs($DX_CM) / 5.0, 2))")
  echo "back to mark: v $V m/s for $T s (about $DX_CM cm)"
  python3 $HS step --v $V --dur $T --name back_to_mark --bag
else
  echo "skip: DX_CM=$DX_CM is within 1 cm"
fi
```
→ `step v ... -> about ...` → `tape START`에서 Enter(값 없이. 이때 움직이기 시작한다) → `stopped (completed)` → `tape END`에서 Enter. 다시 ①부터. 두 번 해도 1 cm 안에 안 들어오면 그대로 두고 차이를 기록 표에 적는다.
- 옆(좌우)으로 밀렸거나 돌아간 것은 고칠 수 없다(오늘 스크립트는 전진·후진만). 바퀴 표시와의 좌우 차이(cm)만 적는다.

③ Husky 진행표 5절(끝내기: HuskyMove 취소, T1 끄기)과 6절(옮기기)을 한다.

④ 책상을 다리 표시에 맞춰 놓는다. 카메라를 옮겼으면 삼각대 다리도 표시에 맞춘다.

---

## 1. EE, 카메라 배치, 자리 표시 + 비전 확인 (약 1시간)

### 1-1. EE 바꾸기와 준비 (15분)

- [ ] 오른팔: **Franka Hand + UMI 팁**. 판이 달려 있으면 떼고 단다
- [ ] 왼팔: 지금 단 EE 그대로 둔다(판이든 Hand든). ready 자세에 멈춰 있다
- [ ] **Desk에서 오른팔 EE를 Franka Hand로 고른다**(Desk 기본 0.73 kg). 왼팔 Desk EE는 실제로 단 것과 같게 둔다(판 0.1324 kg, Hand면 Franka Hand)
- [ ] UMI 팁이 휘었거나 헐거우면 사진을 찍어 둔다(12-08에 쥔 폭이 11-09보다 5 mm 좁았다)
- [ ] 책상이 pick-place 배치 그대로다(앞 모서리 base x 0.40, 윗면 base z 0.345). 0-6을 했으면 다리가 표시 위에 있다
- [ ] 큐브(50 × 50 × 100 mm, 90 g)와 비전 마커, 마스킹 테이프와 펜
- [ ] 비상정지

**T2 — 카메라 보정 파일 기록**
```bash
cd ~/jw_ws/src/fr3_husky
mkdir -p data/cube_pose_check
rm -f data/cube_pose_check/object_position_offset_m.txt
cp fr3_husky_description/config/TF_base2cam.yaml data/cube_pose_check/TF_base2cam_used_$(date +%Y%m%d).yaml
git diff fr3_husky_description/config/TF_base2cam.yaml > data/cube_pose_check/TF_base2cam_local_$(date +%Y%m%d).diff
git diff --quiet fr3_husky_description/config/TF_base2cam.yaml && echo "TF: repo version" || echo "TF: LOCAL CHANGE"
ros2 pkg executables fr3_husky_nn_policy | grep cube_pose_check
```
→ `TF: LOCAL CHANGE`(12-08과 같은 로컬 값), `fr3_husky_nn_policy cube_pose_check`
- `TF: repo version`이 나오면 12-08의 로컬 수정이 없어진 것이다. 큐브가 로봇 쪽으로 약 30 cm 당겨져 보인다. 1-4 R1 비전까지만 하고 5070에 알린다.

### 1-2. C shadow launch, EE 질량, 비전

**T1 — C shadow launch**
```bash
ros2 launch fr3_husky_nn_policy dual_fr3_pick_place_cube_policy.launch.py shadow_mode:=true launch_move_group:=true \
  goal_xy_m:="[0.50, -0.34]" \
  model_path:=$HOME/jw_ws/src/fr3_husky/fr3_husky_nn_policy/models/dual_fr3_pick_place_cube_prevact_sysid3dr_gripwide_s43_model5999.npz
```
→ `Loaded .../dual_fr3_pick_place_cube_prevact_sysid3dr_gripwide_s43_model5999.npz (37->8 tanh, real region, source 152e95e47b51...)`, `mode=SHADOW`, launch 로그에 `[right_franka_gripper]: Connected to gripper`.

**T2 — 오른팔·왼팔 EE 질량**
```bash
ros2 topic echo --once /right_franka_robot_state_broadcaster/robot_state --field inertia_ee.inertia.m
ros2 topic echo --once /left_franka_robot_state_broadcaster/robot_state --field inertia_ee.inertia.m
```
→ 오른팔은 Desk에서 고른 Franka Hand 값(기본 `0.73`), 왼팔은 판이면 `0.1324`, Hand면 Desk에서 고른 Hand 값. 오른팔이 `0.1324`면 Desk EE가 아직 판이다. Desk에서 바꾸고 T1을 다시 띄운다. 나온 값을 기록 표에 적는다.
- 충돌 임계값은 큐브에서는 12-08과 같이 기본값을 쓴다. 보내지 않는다.

**비전 PC — 큐브 비전 노드** (T1이 다 뜬 뒤. 카메라 TF `base → top_azure_rgb_link`는 T1 launch가 낸다)
- 박스 노드(`6_publish_box_tf.py`)가 떠 있으면 먼저 Ctrl+C로 끈다. 카메라는 한 프로세스만 연다.
- 큰 박스는 카메라 시야 밖으로 치운다. 박스도 마커 ID 0–3을 쓴다.
```bash
cd ~/etri_ws/src/aruco_realsense
echo "ROS_DOMAIN_ID=$ROS_DOMAIN_ID"
python3 7_publish_cube_tf.py
```
→ `ROS_DOMAIN_ID=`가 로봇 PC(`echo $ROS_DOMAIN_ID`)와 같은 값. 로그에 `marker centers (box frame, mm): ID0=(25,0,-25), ID1=(0,25,25), ID2=(-25,0,-25), ID3=(0,-25,25)`, 카메라 창(`box_tf`), 1 s마다 `fps=30.0 | meas_ok=... | published=...` 줄.
- 큐브가 아직 책상에 없으면 `meas_ok=0`, `published=0`이 정상이다. 큐브를 올리면 `published`가 30 가까이 된다.
- `no TF base -> top_azure_rgb_link`가 계속 나오면 T1이 아직 안 떴거나 두 PC의 `ROS_DOMAIN_ID`가 다르다.
- 이 터미널은 6절까지 그대로 둔다.

**T3 — (12-08처럼 `mobile_base → base_link` static TF가 필요할 때만)**
```bash
ros2 run tf2_ros static_transform_publisher --frame-id mobile_base --child-frame-id base_link
```

**T2 — 비전**
```bash
ros2 topic hz /cube_tf
```
→ 꾸준히 나오면 Ctrl+C. 나온 평균 Hz를 기록 표에 적는다.

### 1-3. 카메라 배치 기록 (5분)

**왜 하나.** 비전 강건성이 필요한지는 제어 주기보다 카메라 배치와 가림에 달렸다는 것이 12-11 논의의 예상이다(lab `docs/fr3_sysid_task_selection_1210.md` 2-5). 박스(12-10)는 지연 52–58 ms에 끊김이 없어서 비전 지연 모델 없는 정책도 10/10이었다. 큐브(11-09)는 쥐고 옮길 때 손이 마커를 가려 명령 12회 중 5회에서 쥔 채 0.3–1.8 s 끊겼다. 어느 배치에서 잰 값인지 남겨야 다른 배치와 비교할 수 있다.

- [ ] 휴대폰 사진 두 장: (가) 로봇 뒤에서 책상 쪽으로, 카메라·오른손·R1–R5 자리가 함께 보이게, (나) 옆에서, 카메라 높이와 내려다보는 각도가 보이게
- [ ] 큐브에서 마커가 붙은 면(윗면 / 옆면, 옆면이면 어느 쪽: +x 로봇 반대쪽 / −x 로봇 쪽 / ±y)
- [ ] 카메라 대략 위치(base 기준, 줄자로: 앞 x, 옆 y, 높이 z)와 향하는 쪽. 1-4 비전 블록의 `TF base <- (비전 프레임): xyz` 줄도 같이 적는다

### 1-4. 팔로 자리 표시 + 비전 확인 (30분)

12-08 shadow에서 큐브가 R1 (0.50, −0.05)이 아니라 (0.569, 0.046)으로 보였다. 놓은 자리가 틀렸는지 비전 보정이 틀렸는지 몰라서, **팔 손끝으로 자리를 잡고** 그 자리에서 비전 pose를 잰다. 자리마다 테이프로 표시한다.

| 자세 | 오른손 TCP (base x, y, z) | 뜻 |
|---|---|---|
| R0 | 0.307, −0.215, 0.413 | 학습 ready 자세. 책상 앞(앞 모서리 x 0.40 바깥) |
| W1 | 0.307, −0.215, 0.500 | R0에서 위로 9 cm. 비전 잴 때 팔을 여기 둔다 |
| Rn 위 | 큐브 자리 x, y, 0.495 | 큐브 자리 위, 손끝이 책상 윗면에서 15 cm |
| Rn 아래 | 큐브 자리 x, y, 0.395 | 손끝 = 선 큐브 중심 높이(책상에서 5 cm) |

- 손 방향(손이 아래, 손가락은 base y로 닫힘)은 R0과 같다. 왼팔은 R0 그대로다.
- `move_to_joint`는 MoveIt으로 경로를 계획한다(속도 0.1배). MoveIt은 책상을 모른다. 자세마다 블록을 따로 보내고, 손이 책상 쪽으로 내려가면 비상정지한다.

**T2 — R0 (ready) → W1 → 그리퍼 열기**
```bash
ros2 run fr3_husky_task_manager move_to_joint
ros2 run fr3_husky_task_manager move_to_joint \
  --left-target-positions -0.5236 -0.7854 0.0 -2.3562 0.0 1.5708 0.7854 \
  --right-target-positions 0.5236 -0.7021 0.0 -2.0737 0.0 1.3716 0.7854
ros2 action send_goal /right_franka_gripper/move franka_msgs/action/Move "{width: 0.08, speed: 0.1}"
```
→ 끝에 `Goal finished with status: SUCCEEDED`

**비전 블록의 기대 출력** (모든 자리 공통):
```
== R1: 2xx poses
  TF base <- (비전 프레임): xyz [...], quat xyzw [...]
  x    mean +0.5xxx ...
OK   noise: xy std x.x mm (<= 5), xy range xx mm (<= 30), max jump x.x cm
OK   tilt: mean x.x, max x.x deg (<= 10 ...)
OK   dropouts: 0 gaps > 0.2 s, longest xx ms, rate xx.x Hz
OK   vs expected: dx +x.x, dy +x.x, dz +x.x cm (|dxy| x.x <= 1.5, |dz| <= 1.5)
OK   yaw vs expected: +x.x deg (<= 5, folded to +-45)
saved .../data/cube_pose_check/2026xxxx/R1_xxxxxx.csv (+ a line in summary.csv)
```
- `FAIL`이 있어도 다음 자리로 넘어간다. 판정은 1-5에서 한 번에 한다.
- `FAIL NO POSES`면 비전 노드·마커를 본다. `poses skipped: no TF base <- ...`면 T3 static TF를 띄우고 그 자리의 비전 블록만 다시 한다.
- TF 줄의 프레임 이름과 xyz를 적어 둔다. 프레임이 `base_link`면 xyz가 약 [−0.345, 0.0, −0.26]이어야 한다.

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

**⑦ 큐브 밑면 모서리 두 곳(대각선)에 ㄱ자로 테이프를 붙이고 `R1`이라 쓴다.** 2절부터 이 테이프에 맞춰 큐브를 놓는다.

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

**⑦ 큐브 밑면 모서리 두 곳(대각선)에 ㄱ자로 테이프를 붙이고 `R2`이라 쓴다.** 2절부터 이 테이프에 맞춰 큐브를 놓는다.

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

**⑦ 큐브 밑면 모서리 두 곳(대각선)에 ㄱ자로 테이프를 붙이고 `R3`이라 쓴다.** 2절부터 이 테이프에 맞춰 큐브를 놓는다.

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

**⑦ 큐브 밑면 모서리 두 곳(대각선)에 ㄱ자로 테이프를 붙이고 `R4`이라 쓴다.** 2절부터 이 테이프에 맞춰 큐브를 놓는다.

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

**⑦ 큐브 밑면 모서리 두 곳(대각선)에 ㄱ자로 테이프를 붙이고 `R5`이라 쓴다.** 2절부터 이 테이프에 맞춰 큐브를 놓는다.

### 1-5. 판정

**T2**
```bash
ros2 run fr3_husky_nn_policy cube_pose_check --report
```
기대 출력:
```
label   dx    dy    dz cm | noise tilt gaps yaw | offset applied
R1      +x.x  +x.x  +x.x | ok ok ok ok | 0.0000 0.0000 0.0000
...
mean offset dx ..., dy ..., dz ... cm; largest |dxy| x.x cm; spread around the mean x.x cm
RESULT ...
wrote [..., ..., ...] to .../data/cube_pose_check/object_position_offset_m.txt
```

| `--report` 마지막 줄 | 할 것 |
|---|---|
| `RESULT ALL OK` | 1-6 |
| `RESULT CONSTANT OFFSET` (모든 자리에서 같은 방향·크기로 어긋남) | 1-6. 노드가 보정값을 쓴다 |
| `RESULT POSITION-DEPENDENT OFFSET` (자리마다 다르게 어긋남) | 카메라 보정(회전)이 틀렸다. **큐브 정책을 돌리지 않는다.** 팔을 R0로(아래 블록) 보내고 6절로 데이터만 옮긴다 |
| 위 줄 앞에 `VISION UNSTABLE at R4` 같은 줄 | 그 자리는 비전이 흔들린다. 마커·조명을 고쳐 그 자리만 다시 재거나, 그 쌍의 회차를 건너뛴다 |

- `ALL OK`, `CONSTANT OFFSET`이면 노드가 쓸 보정값이 `object_position_offset_m.txt`에 적힌다(ALL OK면 `[0.000, 0.000, 0.000]`).
- 같은 자리를 다시 재면(같은 `--label`) 마지막 것만 쓴다. 다시 잰 뒤 이 블록을 다시 붙여 넣는다.

**T2 — 팔을 ready로**
```bash
ros2 run fr3_husky_task_manager move_to_joint
```

### 1-6. (선택, 10분) 쥔 큐브가 카메라에 보이나

정책 없이, 손이 큐브를 쥐고 든 자세에서 비전이 끊기는지 본다. 11-09의 운반 중 끊김이 이 카메라 배치에서 "쥐면 늘 가려지는지"를 가른다. 판정(1-5)과 섞이지 않게 `--expect` 없이, 다른 폴더(`held`)에 남긴다.

**① 큐브를 책상에서 치운다(손에 든다) → T2 — W1 → R1 위 → R1 아래** (그리퍼는 열려 있다. 손끝이 책상에 닿지 않고 떠 있어야 한다)
```bash
ros2 run fr3_husky_task_manager move_to_joint \
  --left-target-positions -0.5236 -0.7854 0.0 -2.3562 0.0 1.5708 0.7854 \
  --right-target-positions 0.5236 -0.7021 0.0 -2.0737 0.0 1.3716 0.7854
ros2 run fr3_husky_task_manager move_to_joint \
  --left-target-positions -0.5236 -0.7854 0.0 -2.3562 0.0 1.5708 0.7854 \
  --right-target-positions 0.8423 -0.0495 0.0 -1.5035 0.0 1.4540 1.1041
ros2 run fr3_husky_task_manager move_to_joint \
  --left-target-positions -0.5236 -0.7854 0.0 -2.3562 0.0 1.5708 0.7854 \
  --right-target-positions 0.8423 -0.1127 0.0 -1.8362 0.0 1.7235 1.1041
```

**② 큐브를 세워 열린 손가락 사이로 x 방향에서 밀어 넣는다**(1-4 ③과 같이). 넣은 뒤 손을 뗀다.

**③ T2 — 쥐기 → 쥔 채 5 s 비전**
```bash
ros2 action send_goal /right_franka_gripper/grasp franka_msgs/action/Grasp "{width: 0.0, speed: 0.1, force: 30.0, epsilon: {inner: 0.08, outer: 0.08}}"
ros2 run fr3_husky_nn_policy cube_pose_check --seconds 5 --label held_R1_low --out ~/jw_ws/src/fr3_husky/data/cube_pose_check/held
```
→ grasp `SUCCEEDED`, 비전 블록의 `dropouts:` 줄과 poses 수를 기록 표에 적는다(`FAIL NO POSES`도 결과다).

**④ T2 — 쥔 채 R1 위(10 cm 들기) → 5 s 비전**
```bash
ros2 run fr3_husky_task_manager move_to_joint \
  --left-target-positions -0.5236 -0.7854 0.0 -2.3562 0.0 1.5708 0.7854 \
  --right-target-positions 0.8423 -0.0495 0.0 -1.5035 0.0 1.4540 1.1041
ros2 run fr3_husky_nn_policy cube_pose_check --seconds 5 --label held_R1_up --out ~/jw_ws/src/fr3_husky/data/cube_pose_check/held
```

**⑤ T2 — R1 아래로 내려 놓기 → 열기 → R1 위 → W1** (큐브는 R1 테이프 위에 다시 선다)
```bash
ros2 run fr3_husky_task_manager move_to_joint \
  --left-target-positions -0.5236 -0.7854 0.0 -2.3562 0.0 1.5708 0.7854 \
  --right-target-positions 0.8423 -0.1127 0.0 -1.8362 0.0 1.7235 1.1041
ros2 action send_goal /right_franka_gripper/move franka_msgs/action/Move "{width: 0.08, speed: 0.1}"
ros2 run fr3_husky_task_manager move_to_joint \
  --left-target-positions -0.5236 -0.7854 0.0 -2.3562 0.0 1.5708 0.7854 \
  --right-target-positions 0.8423 -0.0495 0.0 -1.5035 0.0 1.4540 1.1041
ros2 run fr3_husky_task_manager move_to_joint \
  --left-target-positions -0.5236 -0.7854 0.0 -2.3562 0.0 1.5708 0.7854 \
  --right-target-positions 0.5236 -0.7021 0.0 -2.0737 0.0 1.3716 0.7854
```

**T2 — 팔을 ready로**
```bash
ros2 run fr3_husky_task_manager move_to_joint
```

### 1-7. C shadow R1 (5분, 팔·그리퍼 명령 안 나감)

1-2의 C shadow launch가 떠 있는 채로 한다.

**T2 — 보정값을 노드에 넣기**
```bash
OFS=$(cat ~/jw_ws/src/fr3_husky/data/cube_pose_check/object_position_offset_m.txt) && echo "offset $OFS" && \
  ros2 param set /ppo_pickplace_cube_policy_node object_position_offset_m "$OFS"
```
→ `offset [...]`(1-5 `wrote` 줄과 같은 값), `Set parameter successful`

**① T2 — ready, 그리퍼 열기**
```bash
ros2 run fr3_husky_task_manager move_to_joint
ros2 action send_goal /right_franka_gripper/move franka_msgs/action/Move "{width: 0.08, speed: 0.1}"
```
→ `Goal finished with status: SUCCEEDED`

**② 큐브를 R1 테이프에 세우기** (50 × 50 mm 면이 바닥, 면이 base x축과 나란히)

**③ T2 — R1 shadow 시작**
```bash
ros2 param set /ppo_pickplace_cube_policy_node goal_xy_m "[0.50, -0.34]"
ros2 service call /ppo_pickplace_cube_policy_node/start_policy std_srvs/srv/Trigger {}
```
→ `Set parameter successful`, `success=True, message='shadow session started ... (inference and logging only, no commands)'`. T1에 `FK vs TF right link7: x.xx mm`(3 mm 넘으면 거부), 14 s 뒤 `Session result appended to ...`

**④ T2 — 확인**
```bash
cd ~/jw_ws/src/fr3_husky/data/dual_fr3_pick_place_cube && D=$(ls -td 2*/ | head -n 1) && echo $D
python3 -c "import csv; r=next(csv.DictReader(open('$D/trace.csv'))); print('cube', [round(float(r[f'obs_{i}']), 3) for i in (15, 16, 17)], 'obs35-36', [round(float(r[f'obs_{i}']), 3) for i in (35, 36)])"
cd ~/jw_ws/src/fr3_husky
```
→ `cube [0.50, -0.05, 0.395]`에서 각 1.5 cm 안, `obs35-36 [0.0, 0.0]`(첫 step: 이전 행동 그리퍼 0, 진행 중 0).
- shadow에서는 팔이 다가가지 않으므로 그리퍼 이벤트가 없는 것이 정상이다.

**⑤ T2 — 회차 요약 (명령이 맞게 깔렸는지)**
```bash
ros2 run fr3_husky_nn_policy cube_run_summary
```
→ `injected none`, `vision   real gaps > 0.2 s: none`(큐브가 서 있으니 끊김이 없어야 한다). 명령이 없으면 0-1 빌드를 다시 본다.

→ 통과하면 **T1 Ctrl+C** → 2절.

## 2. 큐브 C 대 A 블록 1, 그리고 nodelay (정책당 5회, 1시간)

**왜 하나.** 요약 문서 나. 그리퍼 "실로봇 검증(팔 식별 + 그리퍼 지연 랜덤화 확대 재학습 정책)"이 빈칸이다. 4090에서 처음부터 학습한 37D(이전 행동 관측) 정책 가운데 sim 평가로 C s43을 골랐다. A s43(팔 식별·그리퍼 DR 확대 없음)은 같은 관측의 비교 대상이다.

**비교 두 개가 답하는 것**

| 비교 | 묻는 것 | sim 예상 |
|---|---|---|
| C, A 대 `nodelay` | 학습에 **그리퍼 지연을 넣는 것이 꼭 필요한가** | 실제 지연에서 C 127, A 128, `nodelay` 0 (128개 중). 차이가 커서 5회씩으로도 보일 것이다 |
| C 대 A | 지연을 넣었다면, 실측을 바탕으로 **더 넓혀 학습하는 것**이 나은가 | 거의 같다. 5–10회로는 차이가 안 보일 수 있다 |

- C와 A는 두 가지가 함께 다르다(그리퍼 지연 범위, 오른팔 실측 마찰). 차이가 나와도 어느 쪽 덕분인지는 이 시험으로 가를 수 없다.
- `nodelay`와 C·A는 지연 말고 관측도 다르다(38D 대 37D). 지연 모델 **하나만** 다른 짝은 3절의 `vis`다(같은 task, 같은 38D, seed만 42 대 43). 그래서 3절의 `vis` 자연 3회(R1–R3)는 `nodelay` R1–R3와도 비교한다.

**sim (5070, 128 env, 실물 배치 범위, 성공 수)**

| | 팔 SysID3 4조건 평균 | 12-08 실측 그리퍼 | 실물 범위 시작 지연 0.3–1.2 s 최소 | 시작 지연 2.5 s | 시작 지연 0–0.2 s 평균 | 비전 지연 400 ms |
|---|---|---|---|---|---|---|
| C s43 | 126.2 | 127 | 122 | 123 | 93 | 117 |
| A s43 | 125.2 | 128 | 114 | 127 | 112 | 119 |

- 두 정책 모두 11-09 model_4000과 같은 37D 관측이다(28–35 이전 행동 8, 36 그리퍼 진행 중). 노드가 actor 입력 크기로 고른다.
- 노드가 모델 yaml을 보고 시작 검사 범위를 `real`(학습 배치: 큐브 x 0.44–0.56, y −0.14–0.06 → 목표 x 0.44–0.56, y −0.47–−0.21)로 잡는다. RViz에는 시작 범위가 파란 칸, 놓을 범위가 초록 칸으로 보인다. **R1–R5 쌍만 쓴다**(모두 범위 안).
- 예상: 둘 다 R1–R5 대부분 성공. C는 그리퍼가 느릴 때(시작 지연 1.2 s 근처) 더 버틴다. A는 그리퍼가 아주 빠를 때(0.2 s 아래) 더 낫지만 12-08 실측 최소 시작 지연이 0.3 s 이상이라 실물에서는 나오지 않을 것이다.
- 회차 요약의 실제 끊김(쥔 채)은 3절 비전 시험과 1-3 카메라 배치의 자료다. C·A 회차에서도 꼭 적는다.

| 블록 | 정책 순서 | 쌍 |
|---|---|---|
| 1 (2절) | C → A → `nodelay` (A와 `nodelay`는 shadow 먼저) | R1–R5 |
| 2 (4절) | A → C | R1–R5 |

**볼 것 (모든 시도)**
- **쥐기:** 손이 큐브 쪽으로 내려가는 동안 grasp가 나간다(그리퍼 시작 지연이 0.5–1 s라 미리 보낸다). 손가락이 큐브에 닿기 전에 닫혀 큐브를 밀거나 놓치면 "먼저 닫힘".
- **옮기기:** grasp 결과(보낸 뒤 약 2.7 s)를 받기 전에 들기 시작하는 것이 정상이다.
- **놓기:** 내려놓은 뒤 쥔 채 약 2 s 기다렸다가 연다. 그 동안 팔이 떠는지 본다(없음 / 조금 / 큼). 크면(큐브가 쓰러질 정도) 비상정지.
- **낮게 쥐기:** 손가락과 책상 사이를 본다.
- **끝:** 성공이 0.5 s 이어지면 노드가 팔을 세운다. 성공한 순간 공중에서 그리퍼를 다시 닫는 경우가 있다. 다음 시도 ①에서 연다.
- 그 밖에는 14 s, `stop_policy`, joint state 끊김, 그리퍼 goal 거부에서 멈춘다.
- 중간에 멈출 때 (T2):
```bash
ros2 service call /ppo_pickplace_cube_policy_node/stop_policy std_srvs/srv/Trigger {}
```

---

**▶ 블록 1 (C → A)**

### 2-1. 블록 1 · C (명령)

**비상정지를 손에 둔다.**

**T1 — C 명령 launch**
```bash
ros2 launch fr3_husky_nn_policy dual_fr3_pick_place_cube_policy.launch.py shadow_mode:=false launch_move_group:=true \
  goal_xy_m:="[0.50, -0.34]" \
  object_position_offset_m:="$(cat ~/jw_ws/src/fr3_husky/data/cube_pose_check/object_position_offset_m.txt)" \
  model_path:=$HOME/jw_ws/src/fr3_husky/fr3_husky_nn_policy/models/dual_fr3_pick_place_cube_prevact_sysid3dr_gripwide_s43_model5999.npz
```
→ `Loaded .../dual_fr3_pick_place_cube_prevact_sysid3dr_gripwide_s43_model5999.npz (37->8 tanh, real region, source 152e95e47b51...)`, `mode=COMMAND`, launch 로그에 `[right_franka_gripper]: Connected to gripper`.
- `cat: ... No such file or directory`로 launch가 실패하면 1-5 판정이 `POSITION-DEPENDENT`였거나 1-5를 하지 않은 것이다. 명령 모드를 하지 않는다.

**T2 (T1이 다 뜬 뒤): 보정값 확인**
```bash
ros2 param get /ppo_pickplace_cube_policy_node object_position_offset_m
```
→ 1-5 `wrote` 줄과 같은 값.

**T4 — 토픽 확인 (오늘 첫 명령 launch에서만)**
```bash
ros2 topic list --include-hidden-topics | grep -E '^/(dual_fr3/joint_states|right_franka_robot_state_broadcaster/robot_state|right_franka_gripper/(joint_states|grasp/_action/status|move/_action/status)|policy_joint_command|cube_tf|rosout)$'
```
→ 토픽 7줄. 빠진 것이 있으면 그 노드(제어기, 그리퍼, 비전)를 확인한다.

#### C 01 — R1: 큐브 (0.50, -0.05) → 목표 [0.50, -0.34]

**① T2 — ready, 그리퍼 열기**
```bash
ros2 run fr3_husky_task_manager move_to_joint
ros2 action send_goal /right_franka_gripper/move franka_msgs/action/Move "{width: 0.08, speed: 0.1}"
```
→ 끝에 `Goal finished with status: SUCCEEDED`

**② 큐브를 R1 테이프에 세우기** (50 × 50 mm 면이 바닥, 면이 base x축과 나란히)

**③ T4 — bag 켜기**
```bash
cubebag C 01
```

**④ 비상정지에 손 → T2 — 목표 R1 → 시작**
```bash
ros2 param set /ppo_pickplace_cube_policy_node goal_xy_m "[0.50, -0.34]"
ros2 service call /ppo_pickplace_cube_policy_node/start_policy std_srvs/srv/Trigger {}
```
→ `Set parameter successful`, `success=True`. 관절이 sim처럼 최대 약 2 rad/s로 움직인다.

**⑤ 끝날 때까지 (최대 14 s)** → T1에 `Success at x.xx s`(성공 때), `Final cube vs goal: ...`, `Session result appended to ...` → **T4 Ctrl+C**
→ 기록: 성공 / 끝난 이유 / 놓기 전 떨림 / 먼저 닫힘

**⑥ T2 — 회차 요약**
```bash
ros2 run fr3_husky_nn_policy cube_run_summary
```
→ 마지막 줄 `for the table: success . | xy . cm | tilt . | longest real gap . s | blackout from .`을 기록 표에 옮긴다. `vision   real gaps` 줄의 `while holding`은 쥔 채 비전이 끊긴 것(손 가림)이다.

#### C 02 — R2: 큐브 (0.47, 0.00) → 목표 [0.50, -0.30]

**① T2 — ready, 그리퍼 열기**
```bash
ros2 run fr3_husky_task_manager move_to_joint
ros2 action send_goal /right_franka_gripper/move franka_msgs/action/Move "{width: 0.08, speed: 0.1}"
```
→ 끝에 `Goal finished with status: SUCCEEDED`

**② 큐브를 R2 테이프에 세우기** (50 × 50 mm 면이 바닥, 면이 base x축과 나란히)

**③ T4 — bag 켜기**
```bash
cubebag C 02
```

**④ 비상정지에 손 → T2 — 목표 R2 → 시작**
```bash
ros2 param set /ppo_pickplace_cube_policy_node goal_xy_m "[0.50, -0.30]"
ros2 service call /ppo_pickplace_cube_policy_node/start_policy std_srvs/srv/Trigger {}
```
→ `Set parameter successful`, `success=True`. 관절이 sim처럼 최대 약 2 rad/s로 움직인다.

**⑤ 끝날 때까지 (최대 14 s)** → T1에 `Success at x.xx s`(성공 때), `Final cube vs goal: ...`, `Session result appended to ...` → **T4 Ctrl+C**
→ 기록: 성공 / 끝난 이유 / 놓기 전 떨림 / 먼저 닫힘

**⑥ T2 — 회차 요약**
```bash
ros2 run fr3_husky_nn_policy cube_run_summary
```
→ 마지막 줄 `for the table: success . | xy . cm | tilt . | longest real gap . s | blackout from .`을 기록 표에 옮긴다. `vision   real gaps` 줄의 `while holding`은 쥔 채 비전이 끊긴 것(손 가림)이다.

#### C 03 — R3: 큐브 (0.50, -0.10) → 목표 [0.47, -0.42]

**① T2 — ready, 그리퍼 열기**
```bash
ros2 run fr3_husky_task_manager move_to_joint
ros2 action send_goal /right_franka_gripper/move franka_msgs/action/Move "{width: 0.08, speed: 0.1}"
```
→ 끝에 `Goal finished with status: SUCCEEDED`

**② 큐브를 R3 테이프에 세우기** (50 × 50 mm 면이 바닥, 면이 base x축과 나란히)

**③ T4 — bag 켜기**
```bash
cubebag C 03
```

**④ 비상정지에 손 → T2 — 목표 R3 → 시작**
```bash
ros2 param set /ppo_pickplace_cube_policy_node goal_xy_m "[0.47, -0.42]"
ros2 service call /ppo_pickplace_cube_policy_node/start_policy std_srvs/srv/Trigger {}
```
→ `Set parameter successful`, `success=True`. 관절이 sim처럼 최대 약 2 rad/s로 움직인다.

**⑤ 끝날 때까지 (최대 14 s)** → T1에 `Success at x.xx s`(성공 때), `Final cube vs goal: ...`, `Session result appended to ...` → **T4 Ctrl+C**
→ 기록: 성공 / 끝난 이유 / 놓기 전 떨림 / 먼저 닫힘

**⑥ T2 — 회차 요약**
```bash
ros2 run fr3_husky_nn_policy cube_run_summary
```
→ 마지막 줄 `for the table: success . | xy . cm | tilt . | longest real gap . s | blackout from .`을 기록 표에 옮긴다. `vision   real gaps` 줄의 `while holding`은 쥔 채 비전이 끊긴 것(손 가림)이다.

#### C 04 — R4: 큐브 (0.53, 0.04) → 목표 [0.53, -0.25]

**① T2 — ready, 그리퍼 열기**
```bash
ros2 run fr3_husky_task_manager move_to_joint
ros2 action send_goal /right_franka_gripper/move franka_msgs/action/Move "{width: 0.08, speed: 0.1}"
```
→ 끝에 `Goal finished with status: SUCCEEDED`

**② 큐브를 R4 테이프에 세우기** (50 × 50 mm 면이 바닥, 면이 base x축과 나란히)

**③ T4 — bag 켜기**
```bash
cubebag C 04
```

**④ 비상정지에 손 → T2 — 목표 R4 → 시작**
```bash
ros2 param set /ppo_pickplace_cube_policy_node goal_xy_m "[0.53, -0.25]"
ros2 service call /ppo_pickplace_cube_policy_node/start_policy std_srvs/srv/Trigger {}
```
→ `Set parameter successful`, `success=True`. 관절이 sim처럼 최대 약 2 rad/s로 움직인다.

**⑤ 끝날 때까지 (최대 14 s)** → T1에 `Success at x.xx s`(성공 때), `Final cube vs goal: ...`, `Session result appended to ...` → **T4 Ctrl+C**
→ 기록: 성공 / 끝난 이유 / 놓기 전 떨림 / 먼저 닫힘

**⑥ T2 — 회차 요약**
```bash
ros2 run fr3_husky_nn_policy cube_run_summary
```
→ 마지막 줄 `for the table: success . | xy . cm | tilt . | longest real gap . s | blackout from .`을 기록 표에 옮긴다. `vision   real gaps` 줄의 `while holding`은 쥔 채 비전이 끊긴 것(손 가림)이다.

#### C 05 — R5: 큐브 (0.46, -0.06) → 목표 [0.46, -0.45]

**① T2 — ready, 그리퍼 열기**
```bash
ros2 run fr3_husky_task_manager move_to_joint
ros2 action send_goal /right_franka_gripper/move franka_msgs/action/Move "{width: 0.08, speed: 0.1}"
```
→ 끝에 `Goal finished with status: SUCCEEDED`

**② 큐브를 R5 테이프에 세우기** (50 × 50 mm 면이 바닥, 면이 base x축과 나란히)

**③ T4 — bag 켜기**
```bash
cubebag C 05
```

**④ 비상정지에 손 → T2 — 목표 R5 → 시작**
```bash
ros2 param set /ppo_pickplace_cube_policy_node goal_xy_m "[0.46, -0.45]"
ros2 service call /ppo_pickplace_cube_policy_node/start_policy std_srvs/srv/Trigger {}
```
→ `Set parameter successful`, `success=True`. 관절이 sim처럼 최대 약 2 rad/s로 움직인다.

**⑤ 끝날 때까지 (최대 14 s)** → T1에 `Success at x.xx s`(성공 때), `Final cube vs goal: ...`, `Session result appended to ...` → **T4 Ctrl+C**
→ 기록: 성공 / 끝난 이유 / 놓기 전 떨림 / 먼저 닫힘

**⑥ T2 — 회차 요약**
```bash
ros2 run fr3_husky_nn_policy cube_run_summary
```
→ 마지막 줄 `for the table: success . | xy . cm | tilt . | longest real gap . s | blackout from .`을 기록 표에 옮긴다. `vision   real gaps` 줄의 `while holding`은 쥔 채 비전이 끊긴 것(손 가림)이다.

**정책 바꾸기:** T1 Ctrl+C

### 2-2. 블록 1 · A

#### shadow R1 (bag 없음)

**T1 — A shadow launch**
```bash
ros2 launch fr3_husky_nn_policy dual_fr3_pick_place_cube_policy.launch.py shadow_mode:=true launch_move_group:=true \
  goal_xy_m:="[0.50, -0.34]" \
  object_position_offset_m:="$(cat ~/jw_ws/src/fr3_husky/data/cube_pose_check/object_position_offset_m.txt)" \
  model_path:=$HOME/jw_ws/src/fr3_husky/fr3_husky_nn_policy/models/dual_fr3_pick_place_cube_prevact_s43_model5999.npz
```
→ `Loaded .../dual_fr3_pick_place_cube_prevact_s43_model5999.npz (37->8 tanh, real region, source e70e56ad2514...)`, `mode=SHADOW`, launch 로그에 `[right_franka_gripper]: Connected to gripper`.
- `cat: ... No such file or directory`로 launch가 실패하면 1-5 판정이 `POSITION-DEPENDENT`였거나 1-5를 하지 않은 것이다. 명령 모드를 하지 않는다.

**T2 (T1이 다 뜬 뒤): 보정값 확인**
```bash
ros2 param get /ppo_pickplace_cube_policy_node object_position_offset_m
```
→ 1-5 `wrote` 줄과 같은 값.

**① T2 — ready, 그리퍼 열기**
```bash
ros2 run fr3_husky_task_manager move_to_joint
ros2 action send_goal /right_franka_gripper/move franka_msgs/action/Move "{width: 0.08, speed: 0.1}"
```
→ `Goal finished with status: SUCCEEDED`

**② 큐브를 R1 테이프에 세우기** (50 × 50 mm 면이 바닥, 면이 base x축과 나란히)

**③ T2 — R1 shadow 시작**
```bash
ros2 param set /ppo_pickplace_cube_policy_node goal_xy_m "[0.50, -0.34]"
ros2 service call /ppo_pickplace_cube_policy_node/start_policy std_srvs/srv/Trigger {}
```
→ `Set parameter successful`, `success=True, message='shadow session started ... (inference and logging only, no commands)'`. T1에 `FK vs TF right link7: x.xx mm`(3 mm 넘으면 거부), 14 s 뒤 `Session result appended to ...`

**④ T2 — 확인**
```bash
cd ~/jw_ws/src/fr3_husky/data/dual_fr3_pick_place_cube && D=$(ls -td 2*/ | head -n 1) && echo $D
python3 -c "import csv; r=next(csv.DictReader(open('$D/trace.csv'))); print('cube', [round(float(r[f'obs_{i}']), 3) for i in (15, 16, 17)], 'obs35-36', [round(float(r[f'obs_{i}']), 3) for i in (35, 36)])"
cd ~/jw_ws/src/fr3_husky
```
→ `cube [0.50, -0.05, 0.395]`에서 각 1.5 cm 안, `obs35-36 [0.0, 0.0]`(첫 step: 이전 행동 그리퍼 0, 진행 중 0).
- shadow에서는 팔이 다가가지 않으므로 그리퍼 이벤트가 없는 것이 정상이다.

→ 통과하면 **T1 Ctrl+C** → 아래 본 launch.

#### 본 실행

**T1 — A 명령 launch**
```bash
ros2 launch fr3_husky_nn_policy dual_fr3_pick_place_cube_policy.launch.py shadow_mode:=false launch_move_group:=true \
  goal_xy_m:="[0.50, -0.34]" \
  object_position_offset_m:="$(cat ~/jw_ws/src/fr3_husky/data/cube_pose_check/object_position_offset_m.txt)" \
  model_path:=$HOME/jw_ws/src/fr3_husky/fr3_husky_nn_policy/models/dual_fr3_pick_place_cube_prevact_s43_model5999.npz
```
→ `Loaded .../dual_fr3_pick_place_cube_prevact_s43_model5999.npz (37->8 tanh, real region, source e70e56ad2514...)`, `mode=COMMAND`, launch 로그에 `[right_franka_gripper]: Connected to gripper`.
- `cat: ... No such file or directory`로 launch가 실패하면 1-5 판정이 `POSITION-DEPENDENT`였거나 1-5를 하지 않은 것이다. 명령 모드를 하지 않는다.

**T2 (T1이 다 뜬 뒤): 보정값 확인**
```bash
ros2 param get /ppo_pickplace_cube_policy_node object_position_offset_m
```
→ 1-5 `wrote` 줄과 같은 값.

#### A 01 — R1: 큐브 (0.50, -0.05) → 목표 [0.50, -0.34]

**① T2 — ready, 그리퍼 열기**
```bash
ros2 run fr3_husky_task_manager move_to_joint
ros2 action send_goal /right_franka_gripper/move franka_msgs/action/Move "{width: 0.08, speed: 0.1}"
```
→ 끝에 `Goal finished with status: SUCCEEDED`

**② 큐브를 R1 테이프에 세우기** (50 × 50 mm 면이 바닥, 면이 base x축과 나란히)

**③ T4 — bag 켜기**
```bash
cubebag A 01
```

**④ 비상정지에 손 → T2 — 목표 R1 → 시작**
```bash
ros2 param set /ppo_pickplace_cube_policy_node goal_xy_m "[0.50, -0.34]"
ros2 service call /ppo_pickplace_cube_policy_node/start_policy std_srvs/srv/Trigger {}
```
→ `Set parameter successful`, `success=True`. 관절이 sim처럼 최대 약 2 rad/s로 움직인다.

**⑤ 끝날 때까지 (최대 14 s)** → T1에 `Success at x.xx s`(성공 때), `Final cube vs goal: ...`, `Session result appended to ...` → **T4 Ctrl+C**
→ 기록: 성공 / 끝난 이유 / 놓기 전 떨림 / 먼저 닫힘

**⑥ T2 — 회차 요약**
```bash
ros2 run fr3_husky_nn_policy cube_run_summary
```
→ 마지막 줄 `for the table: success . | xy . cm | tilt . | longest real gap . s | blackout from .`을 기록 표에 옮긴다. `vision   real gaps` 줄의 `while holding`은 쥔 채 비전이 끊긴 것(손 가림)이다.

#### A 02 — R2: 큐브 (0.47, 0.00) → 목표 [0.50, -0.30]

**① T2 — ready, 그리퍼 열기**
```bash
ros2 run fr3_husky_task_manager move_to_joint
ros2 action send_goal /right_franka_gripper/move franka_msgs/action/Move "{width: 0.08, speed: 0.1}"
```
→ 끝에 `Goal finished with status: SUCCEEDED`

**② 큐브를 R2 테이프에 세우기** (50 × 50 mm 면이 바닥, 면이 base x축과 나란히)

**③ T4 — bag 켜기**
```bash
cubebag A 02
```

**④ 비상정지에 손 → T2 — 목표 R2 → 시작**
```bash
ros2 param set /ppo_pickplace_cube_policy_node goal_xy_m "[0.50, -0.30]"
ros2 service call /ppo_pickplace_cube_policy_node/start_policy std_srvs/srv/Trigger {}
```
→ `Set parameter successful`, `success=True`. 관절이 sim처럼 최대 약 2 rad/s로 움직인다.

**⑤ 끝날 때까지 (최대 14 s)** → T1에 `Success at x.xx s`(성공 때), `Final cube vs goal: ...`, `Session result appended to ...` → **T4 Ctrl+C**
→ 기록: 성공 / 끝난 이유 / 놓기 전 떨림 / 먼저 닫힘

**⑥ T2 — 회차 요약**
```bash
ros2 run fr3_husky_nn_policy cube_run_summary
```
→ 마지막 줄 `for the table: success . | xy . cm | tilt . | longest real gap . s | blackout from .`을 기록 표에 옮긴다. `vision   real gaps` 줄의 `while holding`은 쥔 채 비전이 끊긴 것(손 가림)이다.

#### A 03 — R3: 큐브 (0.50, -0.10) → 목표 [0.47, -0.42]

**① T2 — ready, 그리퍼 열기**
```bash
ros2 run fr3_husky_task_manager move_to_joint
ros2 action send_goal /right_franka_gripper/move franka_msgs/action/Move "{width: 0.08, speed: 0.1}"
```
→ 끝에 `Goal finished with status: SUCCEEDED`

**② 큐브를 R3 테이프에 세우기** (50 × 50 mm 면이 바닥, 면이 base x축과 나란히)

**③ T4 — bag 켜기**
```bash
cubebag A 03
```

**④ 비상정지에 손 → T2 — 목표 R3 → 시작**
```bash
ros2 param set /ppo_pickplace_cube_policy_node goal_xy_m "[0.47, -0.42]"
ros2 service call /ppo_pickplace_cube_policy_node/start_policy std_srvs/srv/Trigger {}
```
→ `Set parameter successful`, `success=True`. 관절이 sim처럼 최대 약 2 rad/s로 움직인다.

**⑤ 끝날 때까지 (최대 14 s)** → T1에 `Success at x.xx s`(성공 때), `Final cube vs goal: ...`, `Session result appended to ...` → **T4 Ctrl+C**
→ 기록: 성공 / 끝난 이유 / 놓기 전 떨림 / 먼저 닫힘

**⑥ T2 — 회차 요약**
```bash
ros2 run fr3_husky_nn_policy cube_run_summary
```
→ 마지막 줄 `for the table: success . | xy . cm | tilt . | longest real gap . s | blackout from .`을 기록 표에 옮긴다. `vision   real gaps` 줄의 `while holding`은 쥔 채 비전이 끊긴 것(손 가림)이다.

#### A 04 — R4: 큐브 (0.53, 0.04) → 목표 [0.53, -0.25]

**① T2 — ready, 그리퍼 열기**
```bash
ros2 run fr3_husky_task_manager move_to_joint
ros2 action send_goal /right_franka_gripper/move franka_msgs/action/Move "{width: 0.08, speed: 0.1}"
```
→ 끝에 `Goal finished with status: SUCCEEDED`

**② 큐브를 R4 테이프에 세우기** (50 × 50 mm 면이 바닥, 면이 base x축과 나란히)

**③ T4 — bag 켜기**
```bash
cubebag A 04
```

**④ 비상정지에 손 → T2 — 목표 R4 → 시작**
```bash
ros2 param set /ppo_pickplace_cube_policy_node goal_xy_m "[0.53, -0.25]"
ros2 service call /ppo_pickplace_cube_policy_node/start_policy std_srvs/srv/Trigger {}
```
→ `Set parameter successful`, `success=True`. 관절이 sim처럼 최대 약 2 rad/s로 움직인다.

**⑤ 끝날 때까지 (최대 14 s)** → T1에 `Success at x.xx s`(성공 때), `Final cube vs goal: ...`, `Session result appended to ...` → **T4 Ctrl+C**
→ 기록: 성공 / 끝난 이유 / 놓기 전 떨림 / 먼저 닫힘

**⑥ T2 — 회차 요약**
```bash
ros2 run fr3_husky_nn_policy cube_run_summary
```
→ 마지막 줄 `for the table: success . | xy . cm | tilt . | longest real gap . s | blackout from .`을 기록 표에 옮긴다. `vision   real gaps` 줄의 `while holding`은 쥔 채 비전이 끊긴 것(손 가림)이다.

#### A 05 — R5: 큐브 (0.46, -0.06) → 목표 [0.46, -0.45]

**① T2 — ready, 그리퍼 열기**
```bash
ros2 run fr3_husky_task_manager move_to_joint
ros2 action send_goal /right_franka_gripper/move franka_msgs/action/Move "{width: 0.08, speed: 0.1}"
```
→ 끝에 `Goal finished with status: SUCCEEDED`

**② 큐브를 R5 테이프에 세우기** (50 × 50 mm 면이 바닥, 면이 base x축과 나란히)

**③ T4 — bag 켜기**
```bash
cubebag A 05
```

**④ 비상정지에 손 → T2 — 목표 R5 → 시작**
```bash
ros2 param set /ppo_pickplace_cube_policy_node goal_xy_m "[0.46, -0.45]"
ros2 service call /ppo_pickplace_cube_policy_node/start_policy std_srvs/srv/Trigger {}
```
→ `Set parameter successful`, `success=True`. 관절이 sim처럼 최대 약 2 rad/s로 움직인다.

**⑤ 끝날 때까지 (최대 14 s)** → T1에 `Success at x.xx s`(성공 때), `Final cube vs goal: ...`, `Session result appended to ...` → **T4 Ctrl+C**
→ 기록: 성공 / 끝난 이유 / 놓기 전 떨림 / 먼저 닫힘

**⑥ T2 — 회차 요약**
```bash
ros2 run fr3_husky_nn_policy cube_run_summary
```
→ 마지막 줄 `for the table: success . | xy . cm | tilt . | longest real gap . s | blackout from .`을 기록 표에 옮긴다. `vision   real gaps` 줄의 `while holding`은 쥔 채 비전이 끊긴 것(손 가림)이다.

**정책 바꾸기:** T1 Ctrl+C → 2-3.

### 2-3. 블록 1 · nodelay (그리퍼 지연 없이 학습)

**왜 하나.** C와 A는 둘 다 그리퍼 지연을 넣고 학습했다. 둘만으로는 "지연을 넣어 학습해야 하는가"를 보여 줄 수 없다. `nodelay`는 지연 없는 sim에서는 128개 중 126개 성공하는 멀쩡한 정책이다. 실제 지연을 만나면 어떻게 되는지를 본다.

- **예상: 0/5.** sim에 12-08 실측 지연을 넣으면 손끝이 큐브에서 **1.5–1.9 cm** 앞에 왔을 때에야 닫기를 보낸다. 손가락은 약 0.7 s 뒤에 움직이므로 그동안 열린 손이 큐브를 밀어 약 1 s에 넘어뜨린다(R1–R5 모두).
- 지연을 넣고 학습한 정책은 **15–21 cm** 떨어져 있을 때 미리 보낸다(sim의 C). 11-09 실물 `model_4000`도 12회 모두 18–30 cm 떨어져서 보냈고, 손가락은 0.6–0.9 s 뒤 1.5–4.8 cm 거리에서 움직이기 시작했다.
- 그래서 성공 수와 함께 **"닫기를 언제, 얼마나 떨어져서 보냈나"**가 결과다. 회차 파일에 저절로 남고 7-2에서 뽑는다.

**안전.**
- **노드는 큐브가 넘어져도 멈추지 않는다.** 14 s까지 계속 움직인다. 넘어지면 바로 ⑤의 정지 명령을 보낸다. 시작 전에 정지 명령을 T3(0-4의 source 세 줄을 한 터미널)에 미리 붙여 넣고 Enter만 남겨 둔다.
- sim에서 넘어진 뒤에도 14 s까지 그대로 두면 128개 중 55개에서 손끝이 책상을 눌렀다(최대 힘 중앙 31 N, 누른 시간 중앙 1.3 s, 가장 길게 10.9 s). 넘어질 때 끝내면 8개, 중앙 8 N이었다. C는 14 s 내내 12개, 중앙 3.5 N이다.
- 큐브가 책상 밖으로 떨어질 수 있다. 책상 오른쪽 바닥에 부드러운 것을 깐다.
- 세 번 연속 같은 모양으로 넘어뜨리고 큐브나 손끝이 상할 것 같으면 거기서 그만두고 `3/3 실패`로 적는다.

#### shadow R1 (bag 없음)

**T1 — nodelay shadow launch**
```bash
ros2 launch fr3_husky_nn_policy dual_fr3_pick_place_cube_policy.launch.py shadow_mode:=true launch_move_group:=true \
  goal_xy_m:="[0.50, -0.34]" \
  object_position_offset_m:="$(cat ~/jw_ws/src/fr3_husky/data/cube_pose_check/object_position_offset_m.txt)" \
  model_path:=$HOME/jw_ws/src/fr3_husky/fr3_husky_nn_policy/models/dual_fr3_pick_place_cube_settledr_nogripdelay_s42_model5999.npz
```
→ `Loaded .../dual_fr3_pick_place_cube_settledr_nogripdelay_s42_model5999.npz (38->8 tanh, in-flight obs, real region, source d476a5db9e8b...)`, `mode=SHADOW`, launch 로그에 `[right_franka_gripper]: Connected to gripper`.
- `cat: ... No such file or directory`로 launch가 실패하면 1-5 판정이 `POSITION-DEPENDENT`였거나 1-5를 하지 않은 것이다. 명령 모드를 하지 않는다.

**T2 (T1이 다 뜬 뒤): 보정값 확인**
```bash
ros2 param get /ppo_pickplace_cube_policy_node object_position_offset_m
```
→ 1-5 `wrote` 줄과 같은 값.

**① T2 — ready, 그리퍼 열기**
```bash
ros2 run fr3_husky_task_manager move_to_joint
ros2 action send_goal /right_franka_gripper/move franka_msgs/action/Move "{width: 0.08, speed: 0.1}"
```
→ `Goal finished with status: SUCCEEDED`

**② 큐브를 R1 테이프에 세우기** (50 × 50 mm 면이 바닥, 면이 base x축과 나란히)

**③ T2 — R1 shadow 시작**
```bash
ros2 param set /ppo_pickplace_cube_policy_node goal_xy_m "[0.50, -0.34]"
ros2 service call /ppo_pickplace_cube_policy_node/start_policy std_srvs/srv/Trigger {}
```
→ `Set parameter successful`, `success=True, message='shadow session started ... (inference and logging only, no commands)'`. T1에 `FK vs TF right link7: x.xx mm`(3 mm 넘으면 거부), 14 s 뒤 `Session result appended to ...`

**④ T2 — 확인**
```bash
cd ~/jw_ws/src/fr3_husky/data/dual_fr3_pick_place_cube && D=$(ls -td 2*/ | head -n 1) && echo $D
python3 -c "import csv; r=next(csv.DictReader(open('$D/trace.csv'))); print('cube', [round(float(r[f'obs_{i}']), 3) for i in (15, 16, 17)], 'obs35-37', [round(float(r[f'obs_{i}']), 3) for i in (35, 36, 37)])"
cd ~/jw_ws/src/fr3_husky
```
→ `cube [0.50, -0.05, 0.395]`에서 각 1.5 cm 안, `obs35-37 [1.0, 0.0, 0.0]`(38D: 마지막 그리퍼 명령 = 열기 +1, 진행 중 0, 경과 0).
- shadow에서는 팔이 다가가지 않으므로 그리퍼 이벤트가 없는 것이 정상이다.

→ 통과하면 **T1 Ctrl+C** → 아래 본 launch.

#### 본 실행

**T1 — nodelay 명령 launch**
```bash
ros2 launch fr3_husky_nn_policy dual_fr3_pick_place_cube_policy.launch.py shadow_mode:=false launch_move_group:=true \
  goal_xy_m:="[0.50, -0.34]" \
  object_position_offset_m:="$(cat ~/jw_ws/src/fr3_husky/data/cube_pose_check/object_position_offset_m.txt)" \
  model_path:=$HOME/jw_ws/src/fr3_husky/fr3_husky_nn_policy/models/dual_fr3_pick_place_cube_settledr_nogripdelay_s42_model5999.npz
```
→ `Loaded .../dual_fr3_pick_place_cube_settledr_nogripdelay_s42_model5999.npz (38->8 tanh, in-flight obs, real region, source d476a5db9e8b...)`, `mode=COMMAND`, launch 로그에 `[right_franka_gripper]: Connected to gripper`.
- `cat: ... No such file or directory`로 launch가 실패하면 1-5 판정이 `POSITION-DEPENDENT`였거나 1-5를 하지 않은 것이다. 명령 모드를 하지 않는다.

**T2 (T1이 다 뜬 뒤): 보정값 확인**
```bash
ros2 param get /ppo_pickplace_cube_policy_node object_position_offset_m
```
→ 1-5 `wrote` 줄과 같은 값.

#### nodelay 01 — R1: 큐브 (0.50, -0.05) → 목표 [0.50, -0.34]

**① T2 — ready, 그리퍼 열기**
```bash
ros2 run fr3_husky_task_manager move_to_joint
ros2 action send_goal /right_franka_gripper/move franka_msgs/action/Move "{width: 0.08, speed: 0.1}"
```
→ 끝에 `Goal finished with status: SUCCEEDED`

**② 큐브를 R1 테이프에 세우기** (50 × 50 mm 면이 바닥, 면이 base x축과 나란히)

**③ 휴대폰 영상 시작(옆에서, 손과 큐브가 함께 보이게) → T4 — bag 켜기**
```bash
cubebag nodelay 01
```

**④ 비상정지에 손 → T2 — 목표 R1 → 시작**
```bash
ros2 param set /ppo_pickplace_cube_policy_node goal_xy_m "[0.50, -0.34]"
ros2 service call /ppo_pickplace_cube_policy_node/start_policy std_srvs/srv/Trigger {}
```
→ `Set parameter successful`, `success=True`. 관절이 sim처럼 최대 약 2 rad/s로 움직인다.

**⑤ 큐브가 넘어지거나 밀려나면 바로 정지** (T3에 미리 붙여 둔 것을 Enter. 안 넘어지면 끝날 때까지, 최대 14 s)
```bash
ros2 service call /ppo_pickplace_cube_policy_node/stop_policy std_srvs/srv/Trigger {}
```
→ `success=True`. 이미 끝났으면 `success=False`가 나와도 된다. T1에 `Final cube vs goal: ...`, `Session result appended to ...` → **T4 Ctrl+C**
→ 기록: 성공 / 어떻게 실패했나(열린 손으로 밀어 넘어뜨림 / 닫다가 넘어뜨림 / 쥐었다 놓침) / 정지한 때 / 영상 파일

**⑥ T2 — 회차 요약**
```bash
ros2 run fr3_husky_nn_policy cube_run_summary
```
→ 마지막 줄 `for the table: success . | xy . cm | tilt . | longest real gap . s | blackout from .`을 기록 표에 옮긴다. `vision   real gaps` 줄의 `while holding`은 쥔 채 비전이 끊긴 것(손 가림)이다.

#### nodelay 02 — R2: 큐브 (0.47, 0.00) → 목표 [0.50, -0.30]

**① T2 — ready, 그리퍼 열기**
```bash
ros2 run fr3_husky_task_manager move_to_joint
ros2 action send_goal /right_franka_gripper/move franka_msgs/action/Move "{width: 0.08, speed: 0.1}"
```
→ 끝에 `Goal finished with status: SUCCEEDED`

**② 큐브를 R2 테이프에 세우기** (50 × 50 mm 면이 바닥, 면이 base x축과 나란히)

**③ 휴대폰 영상 시작(옆에서, 손과 큐브가 함께 보이게) → T4 — bag 켜기**
```bash
cubebag nodelay 02
```

**④ 비상정지에 손 → T2 — 목표 R2 → 시작**
```bash
ros2 param set /ppo_pickplace_cube_policy_node goal_xy_m "[0.50, -0.30]"
ros2 service call /ppo_pickplace_cube_policy_node/start_policy std_srvs/srv/Trigger {}
```
→ `Set parameter successful`, `success=True`. 관절이 sim처럼 최대 약 2 rad/s로 움직인다.

**⑤ 큐브가 넘어지거나 밀려나면 바로 정지** (T3에 미리 붙여 둔 것을 Enter. 안 넘어지면 끝날 때까지, 최대 14 s)
```bash
ros2 service call /ppo_pickplace_cube_policy_node/stop_policy std_srvs/srv/Trigger {}
```
→ `success=True`. 이미 끝났으면 `success=False`가 나와도 된다. T1에 `Final cube vs goal: ...`, `Session result appended to ...` → **T4 Ctrl+C**
→ 기록: 성공 / 어떻게 실패했나(열린 손으로 밀어 넘어뜨림 / 닫다가 넘어뜨림 / 쥐었다 놓침) / 정지한 때 / 영상 파일

**⑥ T2 — 회차 요약**
```bash
ros2 run fr3_husky_nn_policy cube_run_summary
```
→ 마지막 줄 `for the table: success . | xy . cm | tilt . | longest real gap . s | blackout from .`을 기록 표에 옮긴다. `vision   real gaps` 줄의 `while holding`은 쥔 채 비전이 끊긴 것(손 가림)이다.

#### nodelay 03 — R3: 큐브 (0.50, -0.10) → 목표 [0.47, -0.42]

**① T2 — ready, 그리퍼 열기**
```bash
ros2 run fr3_husky_task_manager move_to_joint
ros2 action send_goal /right_franka_gripper/move franka_msgs/action/Move "{width: 0.08, speed: 0.1}"
```
→ 끝에 `Goal finished with status: SUCCEEDED`

**② 큐브를 R3 테이프에 세우기** (50 × 50 mm 면이 바닥, 면이 base x축과 나란히)

**③ 휴대폰 영상 시작(옆에서, 손과 큐브가 함께 보이게) → T4 — bag 켜기**
```bash
cubebag nodelay 03
```

**④ 비상정지에 손 → T2 — 목표 R3 → 시작**
```bash
ros2 param set /ppo_pickplace_cube_policy_node goal_xy_m "[0.47, -0.42]"
ros2 service call /ppo_pickplace_cube_policy_node/start_policy std_srvs/srv/Trigger {}
```
→ `Set parameter successful`, `success=True`. 관절이 sim처럼 최대 약 2 rad/s로 움직인다.

**⑤ 큐브가 넘어지거나 밀려나면 바로 정지** (T3에 미리 붙여 둔 것을 Enter. 안 넘어지면 끝날 때까지, 최대 14 s)
```bash
ros2 service call /ppo_pickplace_cube_policy_node/stop_policy std_srvs/srv/Trigger {}
```
→ `success=True`. 이미 끝났으면 `success=False`가 나와도 된다. T1에 `Final cube vs goal: ...`, `Session result appended to ...` → **T4 Ctrl+C**
→ 기록: 성공 / 어떻게 실패했나(열린 손으로 밀어 넘어뜨림 / 닫다가 넘어뜨림 / 쥐었다 놓침) / 정지한 때 / 영상 파일

**⑥ T2 — 회차 요약**
```bash
ros2 run fr3_husky_nn_policy cube_run_summary
```
→ 마지막 줄 `for the table: success . | xy . cm | tilt . | longest real gap . s | blackout from .`을 기록 표에 옮긴다. `vision   real gaps` 줄의 `while holding`은 쥔 채 비전이 끊긴 것(손 가림)이다.

#### nodelay 04 — R4: 큐브 (0.53, 0.04) → 목표 [0.53, -0.25]

**① T2 — ready, 그리퍼 열기**
```bash
ros2 run fr3_husky_task_manager move_to_joint
ros2 action send_goal /right_franka_gripper/move franka_msgs/action/Move "{width: 0.08, speed: 0.1}"
```
→ 끝에 `Goal finished with status: SUCCEEDED`

**② 큐브를 R4 테이프에 세우기** (50 × 50 mm 면이 바닥, 면이 base x축과 나란히)

**③ 휴대폰 영상 시작(옆에서, 손과 큐브가 함께 보이게) → T4 — bag 켜기**
```bash
cubebag nodelay 04
```

**④ 비상정지에 손 → T2 — 목표 R4 → 시작**
```bash
ros2 param set /ppo_pickplace_cube_policy_node goal_xy_m "[0.53, -0.25]"
ros2 service call /ppo_pickplace_cube_policy_node/start_policy std_srvs/srv/Trigger {}
```
→ `Set parameter successful`, `success=True`. 관절이 sim처럼 최대 약 2 rad/s로 움직인다.

**⑤ 큐브가 넘어지거나 밀려나면 바로 정지** (T3에 미리 붙여 둔 것을 Enter. 안 넘어지면 끝날 때까지, 최대 14 s)
```bash
ros2 service call /ppo_pickplace_cube_policy_node/stop_policy std_srvs/srv/Trigger {}
```
→ `success=True`. 이미 끝났으면 `success=False`가 나와도 된다. T1에 `Final cube vs goal: ...`, `Session result appended to ...` → **T4 Ctrl+C**
→ 기록: 성공 / 어떻게 실패했나(열린 손으로 밀어 넘어뜨림 / 닫다가 넘어뜨림 / 쥐었다 놓침) / 정지한 때 / 영상 파일

**⑥ T2 — 회차 요약**
```bash
ros2 run fr3_husky_nn_policy cube_run_summary
```
→ 마지막 줄 `for the table: success . | xy . cm | tilt . | longest real gap . s | blackout from .`을 기록 표에 옮긴다. `vision   real gaps` 줄의 `while holding`은 쥔 채 비전이 끊긴 것(손 가림)이다.

#### nodelay 05 — R5: 큐브 (0.46, -0.06) → 목표 [0.46, -0.45]

**① T2 — ready, 그리퍼 열기**
```bash
ros2 run fr3_husky_task_manager move_to_joint
ros2 action send_goal /right_franka_gripper/move franka_msgs/action/Move "{width: 0.08, speed: 0.1}"
```
→ 끝에 `Goal finished with status: SUCCEEDED`

**② 큐브를 R5 테이프에 세우기** (50 × 50 mm 면이 바닥, 면이 base x축과 나란히)

**③ 휴대폰 영상 시작(옆에서, 손과 큐브가 함께 보이게) → T4 — bag 켜기**
```bash
cubebag nodelay 05
```

**④ 비상정지에 손 → T2 — 목표 R5 → 시작**
```bash
ros2 param set /ppo_pickplace_cube_policy_node goal_xy_m "[0.46, -0.45]"
ros2 service call /ppo_pickplace_cube_policy_node/start_policy std_srvs/srv/Trigger {}
```
→ `Set parameter successful`, `success=True`. 관절이 sim처럼 최대 약 2 rad/s로 움직인다.

**⑤ 큐브가 넘어지거나 밀려나면 바로 정지** (T3에 미리 붙여 둔 것을 Enter. 안 넘어지면 끝날 때까지, 최대 14 s)
```bash
ros2 service call /ppo_pickplace_cube_policy_node/stop_policy std_srvs/srv/Trigger {}
```
→ `success=True`. 이미 끝났으면 `success=False`가 나와도 된다. T1에 `Final cube vs goal: ...`, `Session result appended to ...` → **T4 Ctrl+C**
→ 기록: 성공 / 어떻게 실패했나(열린 손으로 밀어 넘어뜨림 / 닫다가 넘어뜨림 / 쥐었다 놓침) / 정지한 때 / 영상 파일

**⑥ T2 — 회차 요약**
```bash
ros2 run fr3_husky_nn_policy cube_run_summary
```
→ 마지막 줄 `for the table: success . | xy . cm | tilt . | longest real gap . s | blackout from .`을 기록 표에 옮긴다. `vision   real gaps` 줄의 `while holding`은 쥔 채 비전이 끊긴 것(손 가림)이다.

**정책 바꾸기:** T1 Ctrl+C → 3절.

---

## 3. 비전 지연·가림 시험: `vis` 대 `novis` (정책당 11회, 1시간 20분)

**왜 하나.**
- 박스 12-10 실물은 비전 지연 52–58 ms에 끊김이 없어서 비전 지연 모델 없이 학습한 정책도 10/10이었다(etri `docs/experi_261210_results.md` 4절). 실물에서 비전 모델이 필요하다는 근거가 아직 없다.
- 큐브는 쥐고 옮길 때 손이 마커를 가린다(11-09 명령 12회 중 5회에서 쥔 채 0.3–1.8 s 끊김). sim에서는 비전 모델 없이 학습하면 실측 조건부터 떨어지고, 지연 400 ms에서 거의 실패한다(요약 문서 4-8).
- Kataoka 외 2023(양팔 블록 조립)은 비전에 가우시안 잡음 1 cm만 넣고 지연·끊김은 모델링하지 않았다. 실패 원인으로 가림을 직접 적었다(task 선택 문서 2-5).
- 그래서 이 절은 실물에서 **(가) 자연 조건에서 둘이 같은지, (나) 지연을 늘리거나 운반 중 가림을 길게 만들면 비전 모델 없는 정책만 무너지는지**를 본다.

**정책 짝.** `vis`와 `novis`는 같은 task(SettleDR, 38D 진행 중 명령 관측), 같은 seed 43, 6000 iter, 처음부터 학습이다. env 설정의 차이는 비전 지연·끊김 모델(`cube_vision_real`) 하나다. 관측 잡음과 에피소드마다 고정인 pose 편향은 둘 다 있다.

**조건** (노드 파라미터, IDLE일 때 `ros2 param set`, 회차마다 둘 다 넣는다)

| 조건 | `vision_extra_delay_s` | `vision_carry_blackout_s` | 정책이 보는 것 | 가장 가까운 sim 조건 |
|---|---|---|---|---|
| 자연 | 0.0 | 0.0 | 실제 비전 그대로(지연 약 0.1 s, 손 가림 끊김) | 실측 모델(지연 1–3 step, 운반 중 끊김) |
| 지연 +0.3 s | 0.3 | 0.0 | 모든 큐브 pose가 0.3 s 늦게 보인다. 실제 지연과 합쳐 약 0.4 s | 비전 지연 8 step(0.4 s 고정) |
| 운반 중 가림 2 s | 0.0 | 2.0 | 처음 쥐고 든 때(손가락 30–60 mm가 0.5 s 이어지고 손끝이 큐브 중심보다 3 cm 위)부터 2 s 동안 새 pose가 없고, 정책은 마지막 pose를 본다. 실제 끊김은 그대로 더해진다 | 운반 중 끊김 36–48 step(1.8–2.4 s) |

**sim 예상 (128 env, 실물 배치, 성공 수, 12-08/09 sweep)**

| | 실측 모델 | 12-08 팁 그리퍼 | 비전 지연 400 ms | 운반 중 끊김 1.8 s / 2.4 s |
|---|---|---|---|---|
| `vis` s43 | 117 | 113 | 124 | 116 / 114 |
| `novis` s43 | 98 | 105 | 24 | 69 / 69 |

- sim과 실물 주입의 모양이 조금 다르다. sim 지연 8 step은 지연을 0.4 s로 **바꾸고**, 실물은 실제 지연에 0.3 s를 **더한다**. sim 끊김은 운반 중 무작위로 시작해 여러 번 올 수 있고, 실물은 처음 쥐고 든 때 한 번이다.
- 예상: 자연 3회는 둘 다 대부분 성공(차이를 가를 수 없는 회차 수다). 지연 +0.3 s는 `vis` 3/3, `novis` 0–1/3. 가림 2 s는 `vis` 4–5/5, `novis` 2–3/5.
- `novis`가 지연 조건에서 어떻게 실패하는지 영상으로 남긴다(손이 큐브 앞에서 흔들림, 늦게 닫힘, 큐브를 밂, 목표를 지나침).
- 38D 두 정책은 그리퍼 시작 지연이 1.2 s를 넘으면 sim에서 약해진다(`vis` 1.2 s 81, 1.5 s 30). 실측 시작 지연은 0.3–1.1 s다. 그리퍼가 유난히 늦은 회차는 메모에 적는다.
- 시작 검사 범위는 C·A와 같은 `real`(학습 배치)이다. R1–R5는 모두 안이다.

**회차 순서** (정책마다 같은 순서, 조건이 시간에 고루 퍼지게)

| 순서 | 1 | 2 | 3 | 4 | 5 | 6 | 7 | 8 | 9 | 10 | 11 |
|---|---|---|---|---|---|---|---|---|---|---|---|
| 쌍 | R1 | R1 | R1 | R2 | R2 | R2 | R3 | R3 | R3 | R4 | R5 |
| 조건 | 자연 | 지연 | 가림 | 자연 | 지연 | 가림 | 자연 | 지연 | 가림 | 가림 | 가림 |

**안전.** 지연 조건에서 `novis`는 큐브를 밀거나 손끝으로 책상을 누를 수 있다. 팔은 토크 80/4, 행동 한 번 0.1 rad라 힘은 작다. 큐브가 책상 밖으로 밀려 나가거나 손끝이 책상을 계속 누르면 T2 `stop_policy`, 그래도 안 되면 비상정지한다.

### 3-1. `vis`

#### shadow R1 (bag 없음)

**T1 — vis shadow launch**
```bash
ros2 launch fr3_husky_nn_policy dual_fr3_pick_place_cube_policy.launch.py shadow_mode:=true launch_move_group:=true \
  goal_xy_m:="[0.50, -0.34]" \
  object_position_offset_m:="$(cat ~/jw_ws/src/fr3_husky/data/cube_pose_check/object_position_offset_m.txt)" \
  model_path:=$HOME/jw_ws/src/fr3_husky/fr3_husky_nn_policy/models/dual_fr3_pick_place_cube_settledr_s43_model5999.npz
```
→ `Loaded .../dual_fr3_pick_place_cube_settledr_s43_model5999.npz (38->8 tanh, in-flight obs, real region, source 6c86f578cdbe...)`, `mode=SHADOW`, launch 로그에 `[right_franka_gripper]: Connected to gripper`.
- `cat: ... No such file or directory`로 launch가 실패하면 1-5 판정이 `POSITION-DEPENDENT`였거나 1-5를 하지 않은 것이다. 명령 모드를 하지 않는다.

**T2 (T1이 다 뜬 뒤): 보정값 확인**
```bash
ros2 param get /ppo_pickplace_cube_policy_node object_position_offset_m
```
→ 1-5 `wrote` 줄과 같은 값.

**T2 — 비전 조건 끄기 확인**
```bash
ros2 param get /ppo_pickplace_cube_policy_node vision_extra_delay_s
ros2 param get /ppo_pickplace_cube_policy_node vision_carry_blackout_s
```
→ `Double value is: 0.0` 두 번.

**① T2 — ready, 그리퍼 열기**
```bash
ros2 run fr3_husky_task_manager move_to_joint
ros2 action send_goal /right_franka_gripper/move franka_msgs/action/Move "{width: 0.08, speed: 0.1}"
```
→ `Goal finished with status: SUCCEEDED`

**② 큐브를 R1 테이프에 세우기** (50 × 50 mm 면이 바닥, 면이 base x축과 나란히)

**③ T2 — R1 shadow 시작**
```bash
ros2 param set /ppo_pickplace_cube_policy_node goal_xy_m "[0.50, -0.34]"
ros2 service call /ppo_pickplace_cube_policy_node/start_policy std_srvs/srv/Trigger {}
```
→ `Set parameter successful`, `success=True, message='shadow session started ... (inference and logging only, no commands)'`. T1에 `FK vs TF right link7: x.xx mm`(3 mm 넘으면 거부), 14 s 뒤 `Session result appended to ...`

**④ T2 — 확인**
```bash
cd ~/jw_ws/src/fr3_husky/data/dual_fr3_pick_place_cube && D=$(ls -td 2*/ | head -n 1) && echo $D
python3 -c "import csv; r=next(csv.DictReader(open('$D/trace.csv'))); print('cube', [round(float(r[f'obs_{i}']), 3) for i in (15, 16, 17)], 'obs35-37', [round(float(r[f'obs_{i}']), 3) for i in (35, 36, 37)])"
cd ~/jw_ws/src/fr3_husky
```
→ `cube [0.50, -0.05, 0.395]`에서 각 1.5 cm 안, `obs35-37 [1.0, 0.0, 0.0]`(38D: 마지막 그리퍼 명령 = 열기 +1, 진행 중 0, 경과 0).
- shadow에서는 팔이 다가가지 않으므로 그리퍼 이벤트가 없는 것이 정상이다.

→ 통과하면 **T1 Ctrl+C** → 아래 본 launch.

#### 본 실행

**비상정지를 손에 둔다.**

**T1 — vis 명령 launch**
```bash
ros2 launch fr3_husky_nn_policy dual_fr3_pick_place_cube_policy.launch.py shadow_mode:=false launch_move_group:=true \
  goal_xy_m:="[0.50, -0.34]" \
  object_position_offset_m:="$(cat ~/jw_ws/src/fr3_husky/data/cube_pose_check/object_position_offset_m.txt)" \
  model_path:=$HOME/jw_ws/src/fr3_husky/fr3_husky_nn_policy/models/dual_fr3_pick_place_cube_settledr_s43_model5999.npz
```
→ `Loaded .../dual_fr3_pick_place_cube_settledr_s43_model5999.npz (38->8 tanh, in-flight obs, real region, source 6c86f578cdbe...)`, `mode=COMMAND`, launch 로그에 `[right_franka_gripper]: Connected to gripper`.
- `cat: ... No such file or directory`로 launch가 실패하면 1-5 판정이 `POSITION-DEPENDENT`였거나 1-5를 하지 않은 것이다. 명령 모드를 하지 않는다.

**T2 (T1이 다 뜬 뒤): 보정값 확인**
```bash
ros2 param get /ppo_pickplace_cube_policy_node object_position_offset_m
```
→ 1-5 `wrote` 줄과 같은 값.

#### vis 자연 01 — R1: 큐브 (0.50, -0.05) → 목표 [0.50, -0.34]

**① T2 — ready, 그리퍼 열기**
```bash
ros2 run fr3_husky_task_manager move_to_joint
ros2 action send_goal /right_franka_gripper/move franka_msgs/action/Move "{width: 0.08, speed: 0.1}"
```
→ 끝에 `Goal finished with status: SUCCEEDED`

**② 큐브를 R1 테이프에 세우기** (50 × 50 mm 면이 바닥, 면이 base x축과 나란히)

**③ T2 — 조건: 자연** (지연 0.0 s, 가림 0.0 s)
```bash
ros2 param set /ppo_pickplace_cube_policy_node vision_extra_delay_s 0.0
ros2 param set /ppo_pickplace_cube_policy_node vision_carry_blackout_s 0.0
```
→ `Set parameter successful` 두 번. T1의 마지막 `vision test set:` 줄이 `extra delay 0.00 s, carry blackout 0.00 s`

**④ T4 — bag 켜기**
```bash
cubebag vis_nat 01
```

**⑤ 비상정지에 손 → T2 — 목표 R1 → 시작**
```bash
ros2 param set /ppo_pickplace_cube_policy_node goal_xy_m "[0.50, -0.34]"
ros2 service call /ppo_pickplace_cube_policy_node/start_policy std_srvs/srv/Trigger {}
```
→ `Set parameter successful`, `success=True`. 시작 메시지에 `VISION TEST`가 **없어야** 한다.

**⑥ 끝날 때까지 (최대 14 s)** → T1에 `Final cube vs goal: ...`, `Session result appended to ...` → **T4 Ctrl+C**
→ 기록: 성공 / 어디서 놓쳤나(쥐기·운반·놓기) / 먼저 닫힘

**⑦ T2 — 회차 요약**
```bash
ros2 run fr3_husky_nn_policy cube_run_summary
```
→ 마지막 줄 `for the table: success . | xy . cm | tilt . | longest real gap . s | blackout from .`을 기록 표에 옮긴다. `vision   real gaps` 줄의 `while holding`은 쥔 채 비전이 끊긴 것(손 가림)이다.

#### vis 지연 +0.3 s 01 — R1: 큐브 (0.50, -0.05) → 목표 [0.50, -0.34]

**① T2 — ready, 그리퍼 열기**
```bash
ros2 run fr3_husky_task_manager move_to_joint
ros2 action send_goal /right_franka_gripper/move franka_msgs/action/Move "{width: 0.08, speed: 0.1}"
```
→ 끝에 `Goal finished with status: SUCCEEDED`

**② 큐브를 R1 테이프에 세우기** (50 × 50 mm 면이 바닥, 면이 base x축과 나란히)

**③ T2 — 조건: 지연 +0.3 s** (지연 0.3 s, 가림 0.0 s)
```bash
ros2 param set /ppo_pickplace_cube_policy_node vision_extra_delay_s 0.3
ros2 param set /ppo_pickplace_cube_policy_node vision_carry_blackout_s 0.0
```
→ `Set parameter successful` 두 번. T1의 마지막 `vision test set:` 줄이 `extra delay 0.30 s, carry blackout 0.00 s`

**④ T4 — bag 켜기**
```bash
cubebag vis_dly 01
```

**⑤ 비상정지에 손 → T2 — 목표 R1 → 시작**
```bash
ros2 param set /ppo_pickplace_cube_policy_node goal_xy_m "[0.50, -0.34]"
ros2 service call /ppo_pickplace_cube_policy_node/start_policy std_srvs/srv/Trigger {}
```
→ `Set parameter successful`, `success=True`. 시작 메시지 끝에 `VISION TEST: extra delay 0.30 s, carry blackout 0.00 s`.

**⑥ 끝날 때까지 (최대 14 s)** → T1에 `Final cube vs goal: ...`, `Session result appended to ...` → **T4 Ctrl+C**
- 정책은 0.3 s 늦은 큐브 위치를 본다. 손이 큐브 앞에서 머뭇거리거나 지나치면 메모에 적는다.
→ 기록: 성공 / 어디서 놓쳤나(쥐기·운반·놓기) / 먼저 닫힘

**⑦ T2 — 회차 요약**
```bash
ros2 run fr3_husky_nn_policy cube_run_summary
```
→ 마지막 줄 `for the table: success . | xy . cm | tilt . | longest real gap . s | blackout from .`을 기록 표에 옮긴다. `vision   real gaps` 줄의 `while holding`은 쥔 채 비전이 끊긴 것(손 가림)이다.

#### vis 운반 중 가림 2 s 01 — R1: 큐브 (0.50, -0.05) → 목표 [0.50, -0.34]

**① T2 — ready, 그리퍼 열기**
```bash
ros2 run fr3_husky_task_manager move_to_joint
ros2 action send_goal /right_franka_gripper/move franka_msgs/action/Move "{width: 0.08, speed: 0.1}"
```
→ 끝에 `Goal finished with status: SUCCEEDED`

**② 큐브를 R1 테이프에 세우기** (50 × 50 mm 면이 바닥, 면이 base x축과 나란히)

**③ T2 — 조건: 운반 중 가림 2 s** (지연 0.0 s, 가림 2.0 s)
```bash
ros2 param set /ppo_pickplace_cube_policy_node vision_extra_delay_s 0.0
ros2 param set /ppo_pickplace_cube_policy_node vision_carry_blackout_s 2.0
```
→ `Set parameter successful` 두 번. T1의 마지막 `vision test set:` 줄이 `extra delay 0.00 s, carry blackout 2.00 s`

**④ T4 — bag 켜기**
```bash
cubebag vis_blk 01
```

**⑤ 비상정지에 손 → T2 — 목표 R1 → 시작**
```bash
ros2 param set /ppo_pickplace_cube_policy_node goal_xy_m "[0.50, -0.34]"
ros2 service call /ppo_pickplace_cube_policy_node/start_policy std_srvs/srv/Trigger {}
```
→ `Set parameter successful`, `success=True`. 시작 메시지 끝에 `VISION TEST: extra delay 0.00 s, carry blackout 2.00 s`.

**⑥ 끝날 때까지 (최대 14 s)** → T1에 `Final cube vs goal: ...`, `Session result appended to ...` → **T4 Ctrl+C**
- 운반 중 T1에 `VISION TEST: carry blackout 2.00 s from x.xx s (cube poses dropped, the policy keeps the last one)`가 한 번 나온다. **안 나오면** 쥐지 못했거나(손가락 30–60 mm가 0.5 s 이어지지 않음) 들지 않은 것이다. 기록 표 '가림 시작'에 `없음`.
→ 기록: 성공 / 어디서 놓쳤나(쥐기·운반·놓기) / 먼저 닫힘

**⑦ T2 — 회차 요약**
```bash
ros2 run fr3_husky_nn_policy cube_run_summary
```
→ 마지막 줄 `for the table: success . | xy . cm | tilt . | longest real gap . s | blackout from .`을 기록 표에 옮긴다. `vision   real gaps` 줄의 `while holding`은 쥔 채 비전이 끊긴 것(손 가림)이다.

#### vis 자연 02 — R2: 큐브 (0.47, 0.00) → 목표 [0.50, -0.30]

**① T2 — ready, 그리퍼 열기**
```bash
ros2 run fr3_husky_task_manager move_to_joint
ros2 action send_goal /right_franka_gripper/move franka_msgs/action/Move "{width: 0.08, speed: 0.1}"
```
→ 끝에 `Goal finished with status: SUCCEEDED`

**② 큐브를 R2 테이프에 세우기** (50 × 50 mm 면이 바닥, 면이 base x축과 나란히)

**③ T2 — 조건: 자연** (지연 0.0 s, 가림 0.0 s)
```bash
ros2 param set /ppo_pickplace_cube_policy_node vision_extra_delay_s 0.0
ros2 param set /ppo_pickplace_cube_policy_node vision_carry_blackout_s 0.0
```
→ `Set parameter successful` 두 번. T1의 마지막 `vision test set:` 줄이 `extra delay 0.00 s, carry blackout 0.00 s`

**④ T4 — bag 켜기**
```bash
cubebag vis_nat 02
```

**⑤ 비상정지에 손 → T2 — 목표 R2 → 시작**
```bash
ros2 param set /ppo_pickplace_cube_policy_node goal_xy_m "[0.50, -0.30]"
ros2 service call /ppo_pickplace_cube_policy_node/start_policy std_srvs/srv/Trigger {}
```
→ `Set parameter successful`, `success=True`. 시작 메시지에 `VISION TEST`가 **없어야** 한다.

**⑥ 끝날 때까지 (최대 14 s)** → T1에 `Final cube vs goal: ...`, `Session result appended to ...` → **T4 Ctrl+C**
→ 기록: 성공 / 어디서 놓쳤나(쥐기·운반·놓기) / 먼저 닫힘

**⑦ T2 — 회차 요약**
```bash
ros2 run fr3_husky_nn_policy cube_run_summary
```
→ 마지막 줄 `for the table: success . | xy . cm | tilt . | longest real gap . s | blackout from .`을 기록 표에 옮긴다. `vision   real gaps` 줄의 `while holding`은 쥔 채 비전이 끊긴 것(손 가림)이다.

#### vis 지연 +0.3 s 02 — R2: 큐브 (0.47, 0.00) → 목표 [0.50, -0.30]

**① T2 — ready, 그리퍼 열기**
```bash
ros2 run fr3_husky_task_manager move_to_joint
ros2 action send_goal /right_franka_gripper/move franka_msgs/action/Move "{width: 0.08, speed: 0.1}"
```
→ 끝에 `Goal finished with status: SUCCEEDED`

**② 큐브를 R2 테이프에 세우기** (50 × 50 mm 면이 바닥, 면이 base x축과 나란히)

**③ T2 — 조건: 지연 +0.3 s** (지연 0.3 s, 가림 0.0 s)
```bash
ros2 param set /ppo_pickplace_cube_policy_node vision_extra_delay_s 0.3
ros2 param set /ppo_pickplace_cube_policy_node vision_carry_blackout_s 0.0
```
→ `Set parameter successful` 두 번. T1의 마지막 `vision test set:` 줄이 `extra delay 0.30 s, carry blackout 0.00 s`

**④ T4 — bag 켜기**
```bash
cubebag vis_dly 02
```

**⑤ 비상정지에 손 → T2 — 목표 R2 → 시작**
```bash
ros2 param set /ppo_pickplace_cube_policy_node goal_xy_m "[0.50, -0.30]"
ros2 service call /ppo_pickplace_cube_policy_node/start_policy std_srvs/srv/Trigger {}
```
→ `Set parameter successful`, `success=True`. 시작 메시지 끝에 `VISION TEST: extra delay 0.30 s, carry blackout 0.00 s`.

**⑥ 끝날 때까지 (최대 14 s)** → T1에 `Final cube vs goal: ...`, `Session result appended to ...` → **T4 Ctrl+C**
- 정책은 0.3 s 늦은 큐브 위치를 본다. 손이 큐브 앞에서 머뭇거리거나 지나치면 메모에 적는다.
→ 기록: 성공 / 어디서 놓쳤나(쥐기·운반·놓기) / 먼저 닫힘

**⑦ T2 — 회차 요약**
```bash
ros2 run fr3_husky_nn_policy cube_run_summary
```
→ 마지막 줄 `for the table: success . | xy . cm | tilt . | longest real gap . s | blackout from .`을 기록 표에 옮긴다. `vision   real gaps` 줄의 `while holding`은 쥔 채 비전이 끊긴 것(손 가림)이다.

#### vis 운반 중 가림 2 s 02 — R2: 큐브 (0.47, 0.00) → 목표 [0.50, -0.30]

**① T2 — ready, 그리퍼 열기**
```bash
ros2 run fr3_husky_task_manager move_to_joint
ros2 action send_goal /right_franka_gripper/move franka_msgs/action/Move "{width: 0.08, speed: 0.1}"
```
→ 끝에 `Goal finished with status: SUCCEEDED`

**② 큐브를 R2 테이프에 세우기** (50 × 50 mm 면이 바닥, 면이 base x축과 나란히)

**③ T2 — 조건: 운반 중 가림 2 s** (지연 0.0 s, 가림 2.0 s)
```bash
ros2 param set /ppo_pickplace_cube_policy_node vision_extra_delay_s 0.0
ros2 param set /ppo_pickplace_cube_policy_node vision_carry_blackout_s 2.0
```
→ `Set parameter successful` 두 번. T1의 마지막 `vision test set:` 줄이 `extra delay 0.00 s, carry blackout 2.00 s`

**④ T4 — bag 켜기**
```bash
cubebag vis_blk 02
```

**⑤ 비상정지에 손 → T2 — 목표 R2 → 시작**
```bash
ros2 param set /ppo_pickplace_cube_policy_node goal_xy_m "[0.50, -0.30]"
ros2 service call /ppo_pickplace_cube_policy_node/start_policy std_srvs/srv/Trigger {}
```
→ `Set parameter successful`, `success=True`. 시작 메시지 끝에 `VISION TEST: extra delay 0.00 s, carry blackout 2.00 s`.

**⑥ 끝날 때까지 (최대 14 s)** → T1에 `Final cube vs goal: ...`, `Session result appended to ...` → **T4 Ctrl+C**
- 운반 중 T1에 `VISION TEST: carry blackout 2.00 s from x.xx s (cube poses dropped, the policy keeps the last one)`가 한 번 나온다. **안 나오면** 쥐지 못했거나(손가락 30–60 mm가 0.5 s 이어지지 않음) 들지 않은 것이다. 기록 표 '가림 시작'에 `없음`.
→ 기록: 성공 / 어디서 놓쳤나(쥐기·운반·놓기) / 먼저 닫힘

**⑦ T2 — 회차 요약**
```bash
ros2 run fr3_husky_nn_policy cube_run_summary
```
→ 마지막 줄 `for the table: success . | xy . cm | tilt . | longest real gap . s | blackout from .`을 기록 표에 옮긴다. `vision   real gaps` 줄의 `while holding`은 쥔 채 비전이 끊긴 것(손 가림)이다.

#### vis 자연 03 — R3: 큐브 (0.50, -0.10) → 목표 [0.47, -0.42]

**① T2 — ready, 그리퍼 열기**
```bash
ros2 run fr3_husky_task_manager move_to_joint
ros2 action send_goal /right_franka_gripper/move franka_msgs/action/Move "{width: 0.08, speed: 0.1}"
```
→ 끝에 `Goal finished with status: SUCCEEDED`

**② 큐브를 R3 테이프에 세우기** (50 × 50 mm 면이 바닥, 면이 base x축과 나란히)

**③ T2 — 조건: 자연** (지연 0.0 s, 가림 0.0 s)
```bash
ros2 param set /ppo_pickplace_cube_policy_node vision_extra_delay_s 0.0
ros2 param set /ppo_pickplace_cube_policy_node vision_carry_blackout_s 0.0
```
→ `Set parameter successful` 두 번. T1의 마지막 `vision test set:` 줄이 `extra delay 0.00 s, carry blackout 0.00 s`

**④ T4 — bag 켜기**
```bash
cubebag vis_nat 03
```

**⑤ 비상정지에 손 → T2 — 목표 R3 → 시작**
```bash
ros2 param set /ppo_pickplace_cube_policy_node goal_xy_m "[0.47, -0.42]"
ros2 service call /ppo_pickplace_cube_policy_node/start_policy std_srvs/srv/Trigger {}
```
→ `Set parameter successful`, `success=True`. 시작 메시지에 `VISION TEST`가 **없어야** 한다.

**⑥ 끝날 때까지 (최대 14 s)** → T1에 `Final cube vs goal: ...`, `Session result appended to ...` → **T4 Ctrl+C**
→ 기록: 성공 / 어디서 놓쳤나(쥐기·운반·놓기) / 먼저 닫힘

**⑦ T2 — 회차 요약**
```bash
ros2 run fr3_husky_nn_policy cube_run_summary
```
→ 마지막 줄 `for the table: success . | xy . cm | tilt . | longest real gap . s | blackout from .`을 기록 표에 옮긴다. `vision   real gaps` 줄의 `while holding`은 쥔 채 비전이 끊긴 것(손 가림)이다.

#### vis 지연 +0.3 s 03 — R3: 큐브 (0.50, -0.10) → 목표 [0.47, -0.42]

**① T2 — ready, 그리퍼 열기**
```bash
ros2 run fr3_husky_task_manager move_to_joint
ros2 action send_goal /right_franka_gripper/move franka_msgs/action/Move "{width: 0.08, speed: 0.1}"
```
→ 끝에 `Goal finished with status: SUCCEEDED`

**② 큐브를 R3 테이프에 세우기** (50 × 50 mm 면이 바닥, 면이 base x축과 나란히)

**③ T2 — 조건: 지연 +0.3 s** (지연 0.3 s, 가림 0.0 s)
```bash
ros2 param set /ppo_pickplace_cube_policy_node vision_extra_delay_s 0.3
ros2 param set /ppo_pickplace_cube_policy_node vision_carry_blackout_s 0.0
```
→ `Set parameter successful` 두 번. T1의 마지막 `vision test set:` 줄이 `extra delay 0.30 s, carry blackout 0.00 s`

**④ T4 — bag 켜기**
```bash
cubebag vis_dly 03
```

**⑤ 비상정지에 손 → T2 — 목표 R3 → 시작**
```bash
ros2 param set /ppo_pickplace_cube_policy_node goal_xy_m "[0.47, -0.42]"
ros2 service call /ppo_pickplace_cube_policy_node/start_policy std_srvs/srv/Trigger {}
```
→ `Set parameter successful`, `success=True`. 시작 메시지 끝에 `VISION TEST: extra delay 0.30 s, carry blackout 0.00 s`.

**⑥ 끝날 때까지 (최대 14 s)** → T1에 `Final cube vs goal: ...`, `Session result appended to ...` → **T4 Ctrl+C**
- 정책은 0.3 s 늦은 큐브 위치를 본다. 손이 큐브 앞에서 머뭇거리거나 지나치면 메모에 적는다.
→ 기록: 성공 / 어디서 놓쳤나(쥐기·운반·놓기) / 먼저 닫힘

**⑦ T2 — 회차 요약**
```bash
ros2 run fr3_husky_nn_policy cube_run_summary
```
→ 마지막 줄 `for the table: success . | xy . cm | tilt . | longest real gap . s | blackout from .`을 기록 표에 옮긴다. `vision   real gaps` 줄의 `while holding`은 쥔 채 비전이 끊긴 것(손 가림)이다.

#### vis 운반 중 가림 2 s 03 — R3: 큐브 (0.50, -0.10) → 목표 [0.47, -0.42]

**① T2 — ready, 그리퍼 열기**
```bash
ros2 run fr3_husky_task_manager move_to_joint
ros2 action send_goal /right_franka_gripper/move franka_msgs/action/Move "{width: 0.08, speed: 0.1}"
```
→ 끝에 `Goal finished with status: SUCCEEDED`

**② 큐브를 R3 테이프에 세우기** (50 × 50 mm 면이 바닥, 면이 base x축과 나란히)

**③ T2 — 조건: 운반 중 가림 2 s** (지연 0.0 s, 가림 2.0 s)
```bash
ros2 param set /ppo_pickplace_cube_policy_node vision_extra_delay_s 0.0
ros2 param set /ppo_pickplace_cube_policy_node vision_carry_blackout_s 2.0
```
→ `Set parameter successful` 두 번. T1의 마지막 `vision test set:` 줄이 `extra delay 0.00 s, carry blackout 2.00 s`

**④ T4 — bag 켜기**
```bash
cubebag vis_blk 03
```

**⑤ 비상정지에 손 → T2 — 목표 R3 → 시작**
```bash
ros2 param set /ppo_pickplace_cube_policy_node goal_xy_m "[0.47, -0.42]"
ros2 service call /ppo_pickplace_cube_policy_node/start_policy std_srvs/srv/Trigger {}
```
→ `Set parameter successful`, `success=True`. 시작 메시지 끝에 `VISION TEST: extra delay 0.00 s, carry blackout 2.00 s`.

**⑥ 끝날 때까지 (최대 14 s)** → T1에 `Final cube vs goal: ...`, `Session result appended to ...` → **T4 Ctrl+C**
- 운반 중 T1에 `VISION TEST: carry blackout 2.00 s from x.xx s (cube poses dropped, the policy keeps the last one)`가 한 번 나온다. **안 나오면** 쥐지 못했거나(손가락 30–60 mm가 0.5 s 이어지지 않음) 들지 않은 것이다. 기록 표 '가림 시작'에 `없음`.
→ 기록: 성공 / 어디서 놓쳤나(쥐기·운반·놓기) / 먼저 닫힘

**⑦ T2 — 회차 요약**
```bash
ros2 run fr3_husky_nn_policy cube_run_summary
```
→ 마지막 줄 `for the table: success . | xy . cm | tilt . | longest real gap . s | blackout from .`을 기록 표에 옮긴다. `vision   real gaps` 줄의 `while holding`은 쥔 채 비전이 끊긴 것(손 가림)이다.

#### vis 운반 중 가림 2 s 04 — R4: 큐브 (0.53, 0.04) → 목표 [0.53, -0.25]

**① T2 — ready, 그리퍼 열기**
```bash
ros2 run fr3_husky_task_manager move_to_joint
ros2 action send_goal /right_franka_gripper/move franka_msgs/action/Move "{width: 0.08, speed: 0.1}"
```
→ 끝에 `Goal finished with status: SUCCEEDED`

**② 큐브를 R4 테이프에 세우기** (50 × 50 mm 면이 바닥, 면이 base x축과 나란히)

**③ T2 — 조건: 운반 중 가림 2 s** (지연 0.0 s, 가림 2.0 s)
```bash
ros2 param set /ppo_pickplace_cube_policy_node vision_extra_delay_s 0.0
ros2 param set /ppo_pickplace_cube_policy_node vision_carry_blackout_s 2.0
```
→ `Set parameter successful` 두 번. T1의 마지막 `vision test set:` 줄이 `extra delay 0.00 s, carry blackout 2.00 s`

**④ T4 — bag 켜기**
```bash
cubebag vis_blk 04
```

**⑤ 비상정지에 손 → T2 — 목표 R4 → 시작**
```bash
ros2 param set /ppo_pickplace_cube_policy_node goal_xy_m "[0.53, -0.25]"
ros2 service call /ppo_pickplace_cube_policy_node/start_policy std_srvs/srv/Trigger {}
```
→ `Set parameter successful`, `success=True`. 시작 메시지 끝에 `VISION TEST: extra delay 0.00 s, carry blackout 2.00 s`.

**⑥ 끝날 때까지 (최대 14 s)** → T1에 `Final cube vs goal: ...`, `Session result appended to ...` → **T4 Ctrl+C**
- 운반 중 T1에 `VISION TEST: carry blackout 2.00 s from x.xx s (cube poses dropped, the policy keeps the last one)`가 한 번 나온다. **안 나오면** 쥐지 못했거나(손가락 30–60 mm가 0.5 s 이어지지 않음) 들지 않은 것이다. 기록 표 '가림 시작'에 `없음`.
→ 기록: 성공 / 어디서 놓쳤나(쥐기·운반·놓기) / 먼저 닫힘

**⑦ T2 — 회차 요약**
```bash
ros2 run fr3_husky_nn_policy cube_run_summary
```
→ 마지막 줄 `for the table: success . | xy . cm | tilt . | longest real gap . s | blackout from .`을 기록 표에 옮긴다. `vision   real gaps` 줄의 `while holding`은 쥔 채 비전이 끊긴 것(손 가림)이다.

#### vis 운반 중 가림 2 s 05 — R5: 큐브 (0.46, -0.06) → 목표 [0.46, -0.45]

**① T2 — ready, 그리퍼 열기**
```bash
ros2 run fr3_husky_task_manager move_to_joint
ros2 action send_goal /right_franka_gripper/move franka_msgs/action/Move "{width: 0.08, speed: 0.1}"
```
→ 끝에 `Goal finished with status: SUCCEEDED`

**② 큐브를 R5 테이프에 세우기** (50 × 50 mm 면이 바닥, 면이 base x축과 나란히)

**③ T2 — 조건: 운반 중 가림 2 s** (지연 0.0 s, 가림 2.0 s)
```bash
ros2 param set /ppo_pickplace_cube_policy_node vision_extra_delay_s 0.0
ros2 param set /ppo_pickplace_cube_policy_node vision_carry_blackout_s 2.0
```
→ `Set parameter successful` 두 번. T1의 마지막 `vision test set:` 줄이 `extra delay 0.00 s, carry blackout 2.00 s`

**④ T4 — bag 켜기**
```bash
cubebag vis_blk 05
```

**⑤ 비상정지에 손 → T2 — 목표 R5 → 시작**
```bash
ros2 param set /ppo_pickplace_cube_policy_node goal_xy_m "[0.46, -0.45]"
ros2 service call /ppo_pickplace_cube_policy_node/start_policy std_srvs/srv/Trigger {}
```
→ `Set parameter successful`, `success=True`. 시작 메시지 끝에 `VISION TEST: extra delay 0.00 s, carry blackout 2.00 s`.

**⑥ 끝날 때까지 (최대 14 s)** → T1에 `Final cube vs goal: ...`, `Session result appended to ...` → **T4 Ctrl+C**
- 운반 중 T1에 `VISION TEST: carry blackout 2.00 s from x.xx s (cube poses dropped, the policy keeps the last one)`가 한 번 나온다. **안 나오면** 쥐지 못했거나(손가락 30–60 mm가 0.5 s 이어지지 않음) 들지 않은 것이다. 기록 표 '가림 시작'에 `없음`.
→ 기록: 성공 / 어디서 놓쳤나(쥐기·운반·놓기) / 먼저 닫힘

**⑦ T2 — 회차 요약**
```bash
ros2 run fr3_husky_nn_policy cube_run_summary
```
→ 마지막 줄 `for the table: success . | xy . cm | tilt . | longest real gap . s | blackout from .`을 기록 표에 옮긴다. `vision   real gaps` 줄의 `while holding`은 쥔 채 비전이 끊긴 것(손 가림)이다.

**끝: T2 — 조건 끄기 → T1 Ctrl+C**
```bash
ros2 param set /ppo_pickplace_cube_policy_node vision_extra_delay_s 0.0
ros2 param set /ppo_pickplace_cube_policy_node vision_carry_blackout_s 0.0
```

### 3-2. `novis`

#### shadow R1 (bag 없음)

**T1 — novis shadow launch**
```bash
ros2 launch fr3_husky_nn_policy dual_fr3_pick_place_cube_policy.launch.py shadow_mode:=true launch_move_group:=true \
  goal_xy_m:="[0.50, -0.34]" \
  object_position_offset_m:="$(cat ~/jw_ws/src/fr3_husky/data/cube_pose_check/object_position_offset_m.txt)" \
  model_path:=$HOME/jw_ws/src/fr3_husky/fr3_husky_nn_policy/models/dual_fr3_pick_place_cube_settledr_novisionmodel_s43_model5999.npz
```
→ `Loaded .../dual_fr3_pick_place_cube_settledr_novisionmodel_s43_model5999.npz (38->8 tanh, in-flight obs, real region, source 0b2a0aef4abf...)`, `mode=SHADOW`, launch 로그에 `[right_franka_gripper]: Connected to gripper`.
- `cat: ... No such file or directory`로 launch가 실패하면 1-5 판정이 `POSITION-DEPENDENT`였거나 1-5를 하지 않은 것이다. 명령 모드를 하지 않는다.

**T2 (T1이 다 뜬 뒤): 보정값 확인**
```bash
ros2 param get /ppo_pickplace_cube_policy_node object_position_offset_m
```
→ 1-5 `wrote` 줄과 같은 값.

**T2 — 비전 조건 끄기 확인**
```bash
ros2 param get /ppo_pickplace_cube_policy_node vision_extra_delay_s
ros2 param get /ppo_pickplace_cube_policy_node vision_carry_blackout_s
```
→ `Double value is: 0.0` 두 번.

**① T2 — ready, 그리퍼 열기**
```bash
ros2 run fr3_husky_task_manager move_to_joint
ros2 action send_goal /right_franka_gripper/move franka_msgs/action/Move "{width: 0.08, speed: 0.1}"
```
→ `Goal finished with status: SUCCEEDED`

**② 큐브를 R1 테이프에 세우기** (50 × 50 mm 면이 바닥, 면이 base x축과 나란히)

**③ T2 — R1 shadow 시작**
```bash
ros2 param set /ppo_pickplace_cube_policy_node goal_xy_m "[0.50, -0.34]"
ros2 service call /ppo_pickplace_cube_policy_node/start_policy std_srvs/srv/Trigger {}
```
→ `Set parameter successful`, `success=True, message='shadow session started ... (inference and logging only, no commands)'`. T1에 `FK vs TF right link7: x.xx mm`(3 mm 넘으면 거부), 14 s 뒤 `Session result appended to ...`

**④ T2 — 확인**
```bash
cd ~/jw_ws/src/fr3_husky/data/dual_fr3_pick_place_cube && D=$(ls -td 2*/ | head -n 1) && echo $D
python3 -c "import csv; r=next(csv.DictReader(open('$D/trace.csv'))); print('cube', [round(float(r[f'obs_{i}']), 3) for i in (15, 16, 17)], 'obs35-37', [round(float(r[f'obs_{i}']), 3) for i in (35, 36, 37)])"
cd ~/jw_ws/src/fr3_husky
```
→ `cube [0.50, -0.05, 0.395]`에서 각 1.5 cm 안, `obs35-37 [1.0, 0.0, 0.0]`(38D: 마지막 그리퍼 명령 = 열기 +1, 진행 중 0, 경과 0).
- shadow에서는 팔이 다가가지 않으므로 그리퍼 이벤트가 없는 것이 정상이다.

→ 통과하면 **T1 Ctrl+C** → 아래 본 launch.

#### 본 실행

**비상정지를 손에 둔다.**

**T1 — novis 명령 launch**
```bash
ros2 launch fr3_husky_nn_policy dual_fr3_pick_place_cube_policy.launch.py shadow_mode:=false launch_move_group:=true \
  goal_xy_m:="[0.50, -0.34]" \
  object_position_offset_m:="$(cat ~/jw_ws/src/fr3_husky/data/cube_pose_check/object_position_offset_m.txt)" \
  model_path:=$HOME/jw_ws/src/fr3_husky/fr3_husky_nn_policy/models/dual_fr3_pick_place_cube_settledr_novisionmodel_s43_model5999.npz
```
→ `Loaded .../dual_fr3_pick_place_cube_settledr_novisionmodel_s43_model5999.npz (38->8 tanh, in-flight obs, real region, source 0b2a0aef4abf...)`, `mode=COMMAND`, launch 로그에 `[right_franka_gripper]: Connected to gripper`.
- `cat: ... No such file or directory`로 launch가 실패하면 1-5 판정이 `POSITION-DEPENDENT`였거나 1-5를 하지 않은 것이다. 명령 모드를 하지 않는다.

**T2 (T1이 다 뜬 뒤): 보정값 확인**
```bash
ros2 param get /ppo_pickplace_cube_policy_node object_position_offset_m
```
→ 1-5 `wrote` 줄과 같은 값.

#### novis 자연 01 — R1: 큐브 (0.50, -0.05) → 목표 [0.50, -0.34]

**① T2 — ready, 그리퍼 열기**
```bash
ros2 run fr3_husky_task_manager move_to_joint
ros2 action send_goal /right_franka_gripper/move franka_msgs/action/Move "{width: 0.08, speed: 0.1}"
```
→ 끝에 `Goal finished with status: SUCCEEDED`

**② 큐브를 R1 테이프에 세우기** (50 × 50 mm 면이 바닥, 면이 base x축과 나란히)

**③ T2 — 조건: 자연** (지연 0.0 s, 가림 0.0 s)
```bash
ros2 param set /ppo_pickplace_cube_policy_node vision_extra_delay_s 0.0
ros2 param set /ppo_pickplace_cube_policy_node vision_carry_blackout_s 0.0
```
→ `Set parameter successful` 두 번. T1의 마지막 `vision test set:` 줄이 `extra delay 0.00 s, carry blackout 0.00 s`

**④ T4 — bag 켜기**
```bash
cubebag novis_nat 01
```

**⑤ 비상정지에 손 → T2 — 목표 R1 → 시작**
```bash
ros2 param set /ppo_pickplace_cube_policy_node goal_xy_m "[0.50, -0.34]"
ros2 service call /ppo_pickplace_cube_policy_node/start_policy std_srvs/srv/Trigger {}
```
→ `Set parameter successful`, `success=True`. 시작 메시지에 `VISION TEST`가 **없어야** 한다.

**⑥ 끝날 때까지 (최대 14 s)** → T1에 `Final cube vs goal: ...`, `Session result appended to ...` → **T4 Ctrl+C**
→ 기록: 성공 / 어디서 놓쳤나(쥐기·운반·놓기) / 먼저 닫힘

**⑦ T2 — 회차 요약**
```bash
ros2 run fr3_husky_nn_policy cube_run_summary
```
→ 마지막 줄 `for the table: success . | xy . cm | tilt . | longest real gap . s | blackout from .`을 기록 표에 옮긴다. `vision   real gaps` 줄의 `while holding`은 쥔 채 비전이 끊긴 것(손 가림)이다.

#### novis 지연 +0.3 s 01 — R1: 큐브 (0.50, -0.05) → 목표 [0.50, -0.34]

**① T2 — ready, 그리퍼 열기**
```bash
ros2 run fr3_husky_task_manager move_to_joint
ros2 action send_goal /right_franka_gripper/move franka_msgs/action/Move "{width: 0.08, speed: 0.1}"
```
→ 끝에 `Goal finished with status: SUCCEEDED`

**② 큐브를 R1 테이프에 세우기** (50 × 50 mm 면이 바닥, 면이 base x축과 나란히)

**③ T2 — 조건: 지연 +0.3 s** (지연 0.3 s, 가림 0.0 s)
```bash
ros2 param set /ppo_pickplace_cube_policy_node vision_extra_delay_s 0.3
ros2 param set /ppo_pickplace_cube_policy_node vision_carry_blackout_s 0.0
```
→ `Set parameter successful` 두 번. T1의 마지막 `vision test set:` 줄이 `extra delay 0.30 s, carry blackout 0.00 s`

**④ T4 — bag 켜기**
```bash
cubebag novis_dly 01
```

**⑤ 비상정지에 손 → T2 — 목표 R1 → 시작**
```bash
ros2 param set /ppo_pickplace_cube_policy_node goal_xy_m "[0.50, -0.34]"
ros2 service call /ppo_pickplace_cube_policy_node/start_policy std_srvs/srv/Trigger {}
```
→ `Set parameter successful`, `success=True`. 시작 메시지 끝에 `VISION TEST: extra delay 0.30 s, carry blackout 0.00 s`.

**⑥ 끝날 때까지 (최대 14 s)** → T1에 `Final cube vs goal: ...`, `Session result appended to ...` → **T4 Ctrl+C**
- 정책은 0.3 s 늦은 큐브 위치를 본다. 손이 큐브 앞에서 머뭇거리거나 지나치면 메모에 적는다.
→ 기록: 성공 / 어디서 놓쳤나(쥐기·운반·놓기) / 먼저 닫힘

**⑦ T2 — 회차 요약**
```bash
ros2 run fr3_husky_nn_policy cube_run_summary
```
→ 마지막 줄 `for the table: success . | xy . cm | tilt . | longest real gap . s | blackout from .`을 기록 표에 옮긴다. `vision   real gaps` 줄의 `while holding`은 쥔 채 비전이 끊긴 것(손 가림)이다.

#### novis 운반 중 가림 2 s 01 — R1: 큐브 (0.50, -0.05) → 목표 [0.50, -0.34]

**① T2 — ready, 그리퍼 열기**
```bash
ros2 run fr3_husky_task_manager move_to_joint
ros2 action send_goal /right_franka_gripper/move franka_msgs/action/Move "{width: 0.08, speed: 0.1}"
```
→ 끝에 `Goal finished with status: SUCCEEDED`

**② 큐브를 R1 테이프에 세우기** (50 × 50 mm 면이 바닥, 면이 base x축과 나란히)

**③ T2 — 조건: 운반 중 가림 2 s** (지연 0.0 s, 가림 2.0 s)
```bash
ros2 param set /ppo_pickplace_cube_policy_node vision_extra_delay_s 0.0
ros2 param set /ppo_pickplace_cube_policy_node vision_carry_blackout_s 2.0
```
→ `Set parameter successful` 두 번. T1의 마지막 `vision test set:` 줄이 `extra delay 0.00 s, carry blackout 2.00 s`

**④ T4 — bag 켜기**
```bash
cubebag novis_blk 01
```

**⑤ 비상정지에 손 → T2 — 목표 R1 → 시작**
```bash
ros2 param set /ppo_pickplace_cube_policy_node goal_xy_m "[0.50, -0.34]"
ros2 service call /ppo_pickplace_cube_policy_node/start_policy std_srvs/srv/Trigger {}
```
→ `Set parameter successful`, `success=True`. 시작 메시지 끝에 `VISION TEST: extra delay 0.00 s, carry blackout 2.00 s`.

**⑥ 끝날 때까지 (최대 14 s)** → T1에 `Final cube vs goal: ...`, `Session result appended to ...` → **T4 Ctrl+C**
- 운반 중 T1에 `VISION TEST: carry blackout 2.00 s from x.xx s (cube poses dropped, the policy keeps the last one)`가 한 번 나온다. **안 나오면** 쥐지 못했거나(손가락 30–60 mm가 0.5 s 이어지지 않음) 들지 않은 것이다. 기록 표 '가림 시작'에 `없음`.
→ 기록: 성공 / 어디서 놓쳤나(쥐기·운반·놓기) / 먼저 닫힘

**⑦ T2 — 회차 요약**
```bash
ros2 run fr3_husky_nn_policy cube_run_summary
```
→ 마지막 줄 `for the table: success . | xy . cm | tilt . | longest real gap . s | blackout from .`을 기록 표에 옮긴다. `vision   real gaps` 줄의 `while holding`은 쥔 채 비전이 끊긴 것(손 가림)이다.

#### novis 자연 02 — R2: 큐브 (0.47, 0.00) → 목표 [0.50, -0.30]

**① T2 — ready, 그리퍼 열기**
```bash
ros2 run fr3_husky_task_manager move_to_joint
ros2 action send_goal /right_franka_gripper/move franka_msgs/action/Move "{width: 0.08, speed: 0.1}"
```
→ 끝에 `Goal finished with status: SUCCEEDED`

**② 큐브를 R2 테이프에 세우기** (50 × 50 mm 면이 바닥, 면이 base x축과 나란히)

**③ T2 — 조건: 자연** (지연 0.0 s, 가림 0.0 s)
```bash
ros2 param set /ppo_pickplace_cube_policy_node vision_extra_delay_s 0.0
ros2 param set /ppo_pickplace_cube_policy_node vision_carry_blackout_s 0.0
```
→ `Set parameter successful` 두 번. T1의 마지막 `vision test set:` 줄이 `extra delay 0.00 s, carry blackout 0.00 s`

**④ T4 — bag 켜기**
```bash
cubebag novis_nat 02
```

**⑤ 비상정지에 손 → T2 — 목표 R2 → 시작**
```bash
ros2 param set /ppo_pickplace_cube_policy_node goal_xy_m "[0.50, -0.30]"
ros2 service call /ppo_pickplace_cube_policy_node/start_policy std_srvs/srv/Trigger {}
```
→ `Set parameter successful`, `success=True`. 시작 메시지에 `VISION TEST`가 **없어야** 한다.

**⑥ 끝날 때까지 (최대 14 s)** → T1에 `Final cube vs goal: ...`, `Session result appended to ...` → **T4 Ctrl+C**
→ 기록: 성공 / 어디서 놓쳤나(쥐기·운반·놓기) / 먼저 닫힘

**⑦ T2 — 회차 요약**
```bash
ros2 run fr3_husky_nn_policy cube_run_summary
```
→ 마지막 줄 `for the table: success . | xy . cm | tilt . | longest real gap . s | blackout from .`을 기록 표에 옮긴다. `vision   real gaps` 줄의 `while holding`은 쥔 채 비전이 끊긴 것(손 가림)이다.

#### novis 지연 +0.3 s 02 — R2: 큐브 (0.47, 0.00) → 목표 [0.50, -0.30]

**① T2 — ready, 그리퍼 열기**
```bash
ros2 run fr3_husky_task_manager move_to_joint
ros2 action send_goal /right_franka_gripper/move franka_msgs/action/Move "{width: 0.08, speed: 0.1}"
```
→ 끝에 `Goal finished with status: SUCCEEDED`

**② 큐브를 R2 테이프에 세우기** (50 × 50 mm 면이 바닥, 면이 base x축과 나란히)

**③ T2 — 조건: 지연 +0.3 s** (지연 0.3 s, 가림 0.0 s)
```bash
ros2 param set /ppo_pickplace_cube_policy_node vision_extra_delay_s 0.3
ros2 param set /ppo_pickplace_cube_policy_node vision_carry_blackout_s 0.0
```
→ `Set parameter successful` 두 번. T1의 마지막 `vision test set:` 줄이 `extra delay 0.30 s, carry blackout 0.00 s`

**④ T4 — bag 켜기**
```bash
cubebag novis_dly 02
```

**⑤ 비상정지에 손 → T2 — 목표 R2 → 시작**
```bash
ros2 param set /ppo_pickplace_cube_policy_node goal_xy_m "[0.50, -0.30]"
ros2 service call /ppo_pickplace_cube_policy_node/start_policy std_srvs/srv/Trigger {}
```
→ `Set parameter successful`, `success=True`. 시작 메시지 끝에 `VISION TEST: extra delay 0.30 s, carry blackout 0.00 s`.

**⑥ 끝날 때까지 (최대 14 s)** → T1에 `Final cube vs goal: ...`, `Session result appended to ...` → **T4 Ctrl+C**
- 정책은 0.3 s 늦은 큐브 위치를 본다. 손이 큐브 앞에서 머뭇거리거나 지나치면 메모에 적는다.
→ 기록: 성공 / 어디서 놓쳤나(쥐기·운반·놓기) / 먼저 닫힘

**⑦ T2 — 회차 요약**
```bash
ros2 run fr3_husky_nn_policy cube_run_summary
```
→ 마지막 줄 `for the table: success . | xy . cm | tilt . | longest real gap . s | blackout from .`을 기록 표에 옮긴다. `vision   real gaps` 줄의 `while holding`은 쥔 채 비전이 끊긴 것(손 가림)이다.

#### novis 운반 중 가림 2 s 02 — R2: 큐브 (0.47, 0.00) → 목표 [0.50, -0.30]

**① T2 — ready, 그리퍼 열기**
```bash
ros2 run fr3_husky_task_manager move_to_joint
ros2 action send_goal /right_franka_gripper/move franka_msgs/action/Move "{width: 0.08, speed: 0.1}"
```
→ 끝에 `Goal finished with status: SUCCEEDED`

**② 큐브를 R2 테이프에 세우기** (50 × 50 mm 면이 바닥, 면이 base x축과 나란히)

**③ T2 — 조건: 운반 중 가림 2 s** (지연 0.0 s, 가림 2.0 s)
```bash
ros2 param set /ppo_pickplace_cube_policy_node vision_extra_delay_s 0.0
ros2 param set /ppo_pickplace_cube_policy_node vision_carry_blackout_s 2.0
```
→ `Set parameter successful` 두 번. T1의 마지막 `vision test set:` 줄이 `extra delay 0.00 s, carry blackout 2.00 s`

**④ T4 — bag 켜기**
```bash
cubebag novis_blk 02
```

**⑤ 비상정지에 손 → T2 — 목표 R2 → 시작**
```bash
ros2 param set /ppo_pickplace_cube_policy_node goal_xy_m "[0.50, -0.30]"
ros2 service call /ppo_pickplace_cube_policy_node/start_policy std_srvs/srv/Trigger {}
```
→ `Set parameter successful`, `success=True`. 시작 메시지 끝에 `VISION TEST: extra delay 0.00 s, carry blackout 2.00 s`.

**⑥ 끝날 때까지 (최대 14 s)** → T1에 `Final cube vs goal: ...`, `Session result appended to ...` → **T4 Ctrl+C**
- 운반 중 T1에 `VISION TEST: carry blackout 2.00 s from x.xx s (cube poses dropped, the policy keeps the last one)`가 한 번 나온다. **안 나오면** 쥐지 못했거나(손가락 30–60 mm가 0.5 s 이어지지 않음) 들지 않은 것이다. 기록 표 '가림 시작'에 `없음`.
→ 기록: 성공 / 어디서 놓쳤나(쥐기·운반·놓기) / 먼저 닫힘

**⑦ T2 — 회차 요약**
```bash
ros2 run fr3_husky_nn_policy cube_run_summary
```
→ 마지막 줄 `for the table: success . | xy . cm | tilt . | longest real gap . s | blackout from .`을 기록 표에 옮긴다. `vision   real gaps` 줄의 `while holding`은 쥔 채 비전이 끊긴 것(손 가림)이다.

#### novis 자연 03 — R3: 큐브 (0.50, -0.10) → 목표 [0.47, -0.42]

**① T2 — ready, 그리퍼 열기**
```bash
ros2 run fr3_husky_task_manager move_to_joint
ros2 action send_goal /right_franka_gripper/move franka_msgs/action/Move "{width: 0.08, speed: 0.1}"
```
→ 끝에 `Goal finished with status: SUCCEEDED`

**② 큐브를 R3 테이프에 세우기** (50 × 50 mm 면이 바닥, 면이 base x축과 나란히)

**③ T2 — 조건: 자연** (지연 0.0 s, 가림 0.0 s)
```bash
ros2 param set /ppo_pickplace_cube_policy_node vision_extra_delay_s 0.0
ros2 param set /ppo_pickplace_cube_policy_node vision_carry_blackout_s 0.0
```
→ `Set parameter successful` 두 번. T1의 마지막 `vision test set:` 줄이 `extra delay 0.00 s, carry blackout 0.00 s`

**④ T4 — bag 켜기**
```bash
cubebag novis_nat 03
```

**⑤ 비상정지에 손 → T2 — 목표 R3 → 시작**
```bash
ros2 param set /ppo_pickplace_cube_policy_node goal_xy_m "[0.47, -0.42]"
ros2 service call /ppo_pickplace_cube_policy_node/start_policy std_srvs/srv/Trigger {}
```
→ `Set parameter successful`, `success=True`. 시작 메시지에 `VISION TEST`가 **없어야** 한다.

**⑥ 끝날 때까지 (최대 14 s)** → T1에 `Final cube vs goal: ...`, `Session result appended to ...` → **T4 Ctrl+C**
→ 기록: 성공 / 어디서 놓쳤나(쥐기·운반·놓기) / 먼저 닫힘

**⑦ T2 — 회차 요약**
```bash
ros2 run fr3_husky_nn_policy cube_run_summary
```
→ 마지막 줄 `for the table: success . | xy . cm | tilt . | longest real gap . s | blackout from .`을 기록 표에 옮긴다. `vision   real gaps` 줄의 `while holding`은 쥔 채 비전이 끊긴 것(손 가림)이다.

#### novis 지연 +0.3 s 03 — R3: 큐브 (0.50, -0.10) → 목표 [0.47, -0.42]

**① T2 — ready, 그리퍼 열기**
```bash
ros2 run fr3_husky_task_manager move_to_joint
ros2 action send_goal /right_franka_gripper/move franka_msgs/action/Move "{width: 0.08, speed: 0.1}"
```
→ 끝에 `Goal finished with status: SUCCEEDED`

**② 큐브를 R3 테이프에 세우기** (50 × 50 mm 면이 바닥, 면이 base x축과 나란히)

**③ T2 — 조건: 지연 +0.3 s** (지연 0.3 s, 가림 0.0 s)
```bash
ros2 param set /ppo_pickplace_cube_policy_node vision_extra_delay_s 0.3
ros2 param set /ppo_pickplace_cube_policy_node vision_carry_blackout_s 0.0
```
→ `Set parameter successful` 두 번. T1의 마지막 `vision test set:` 줄이 `extra delay 0.30 s, carry blackout 0.00 s`

**④ T4 — bag 켜기**
```bash
cubebag novis_dly 03
```

**⑤ 비상정지에 손 → T2 — 목표 R3 → 시작**
```bash
ros2 param set /ppo_pickplace_cube_policy_node goal_xy_m "[0.47, -0.42]"
ros2 service call /ppo_pickplace_cube_policy_node/start_policy std_srvs/srv/Trigger {}
```
→ `Set parameter successful`, `success=True`. 시작 메시지 끝에 `VISION TEST: extra delay 0.30 s, carry blackout 0.00 s`.

**⑥ 끝날 때까지 (최대 14 s)** → T1에 `Final cube vs goal: ...`, `Session result appended to ...` → **T4 Ctrl+C**
- 정책은 0.3 s 늦은 큐브 위치를 본다. 손이 큐브 앞에서 머뭇거리거나 지나치면 메모에 적는다.
→ 기록: 성공 / 어디서 놓쳤나(쥐기·운반·놓기) / 먼저 닫힘

**⑦ T2 — 회차 요약**
```bash
ros2 run fr3_husky_nn_policy cube_run_summary
```
→ 마지막 줄 `for the table: success . | xy . cm | tilt . | longest real gap . s | blackout from .`을 기록 표에 옮긴다. `vision   real gaps` 줄의 `while holding`은 쥔 채 비전이 끊긴 것(손 가림)이다.

#### novis 운반 중 가림 2 s 03 — R3: 큐브 (0.50, -0.10) → 목표 [0.47, -0.42]

**① T2 — ready, 그리퍼 열기**
```bash
ros2 run fr3_husky_task_manager move_to_joint
ros2 action send_goal /right_franka_gripper/move franka_msgs/action/Move "{width: 0.08, speed: 0.1}"
```
→ 끝에 `Goal finished with status: SUCCEEDED`

**② 큐브를 R3 테이프에 세우기** (50 × 50 mm 면이 바닥, 면이 base x축과 나란히)

**③ T2 — 조건: 운반 중 가림 2 s** (지연 0.0 s, 가림 2.0 s)
```bash
ros2 param set /ppo_pickplace_cube_policy_node vision_extra_delay_s 0.0
ros2 param set /ppo_pickplace_cube_policy_node vision_carry_blackout_s 2.0
```
→ `Set parameter successful` 두 번. T1의 마지막 `vision test set:` 줄이 `extra delay 0.00 s, carry blackout 2.00 s`

**④ T4 — bag 켜기**
```bash
cubebag novis_blk 03
```

**⑤ 비상정지에 손 → T2 — 목표 R3 → 시작**
```bash
ros2 param set /ppo_pickplace_cube_policy_node goal_xy_m "[0.47, -0.42]"
ros2 service call /ppo_pickplace_cube_policy_node/start_policy std_srvs/srv/Trigger {}
```
→ `Set parameter successful`, `success=True`. 시작 메시지 끝에 `VISION TEST: extra delay 0.00 s, carry blackout 2.00 s`.

**⑥ 끝날 때까지 (최대 14 s)** → T1에 `Final cube vs goal: ...`, `Session result appended to ...` → **T4 Ctrl+C**
- 운반 중 T1에 `VISION TEST: carry blackout 2.00 s from x.xx s (cube poses dropped, the policy keeps the last one)`가 한 번 나온다. **안 나오면** 쥐지 못했거나(손가락 30–60 mm가 0.5 s 이어지지 않음) 들지 않은 것이다. 기록 표 '가림 시작'에 `없음`.
→ 기록: 성공 / 어디서 놓쳤나(쥐기·운반·놓기) / 먼저 닫힘

**⑦ T2 — 회차 요약**
```bash
ros2 run fr3_husky_nn_policy cube_run_summary
```
→ 마지막 줄 `for the table: success . | xy . cm | tilt . | longest real gap . s | blackout from .`을 기록 표에 옮긴다. `vision   real gaps` 줄의 `while holding`은 쥔 채 비전이 끊긴 것(손 가림)이다.

#### novis 운반 중 가림 2 s 04 — R4: 큐브 (0.53, 0.04) → 목표 [0.53, -0.25]

**① T2 — ready, 그리퍼 열기**
```bash
ros2 run fr3_husky_task_manager move_to_joint
ros2 action send_goal /right_franka_gripper/move franka_msgs/action/Move "{width: 0.08, speed: 0.1}"
```
→ 끝에 `Goal finished with status: SUCCEEDED`

**② 큐브를 R4 테이프에 세우기** (50 × 50 mm 면이 바닥, 면이 base x축과 나란히)

**③ T2 — 조건: 운반 중 가림 2 s** (지연 0.0 s, 가림 2.0 s)
```bash
ros2 param set /ppo_pickplace_cube_policy_node vision_extra_delay_s 0.0
ros2 param set /ppo_pickplace_cube_policy_node vision_carry_blackout_s 2.0
```
→ `Set parameter successful` 두 번. T1의 마지막 `vision test set:` 줄이 `extra delay 0.00 s, carry blackout 2.00 s`

**④ T4 — bag 켜기**
```bash
cubebag novis_blk 04
```

**⑤ 비상정지에 손 → T2 — 목표 R4 → 시작**
```bash
ros2 param set /ppo_pickplace_cube_policy_node goal_xy_m "[0.53, -0.25]"
ros2 service call /ppo_pickplace_cube_policy_node/start_policy std_srvs/srv/Trigger {}
```
→ `Set parameter successful`, `success=True`. 시작 메시지 끝에 `VISION TEST: extra delay 0.00 s, carry blackout 2.00 s`.

**⑥ 끝날 때까지 (최대 14 s)** → T1에 `Final cube vs goal: ...`, `Session result appended to ...` → **T4 Ctrl+C**
- 운반 중 T1에 `VISION TEST: carry blackout 2.00 s from x.xx s (cube poses dropped, the policy keeps the last one)`가 한 번 나온다. **안 나오면** 쥐지 못했거나(손가락 30–60 mm가 0.5 s 이어지지 않음) 들지 않은 것이다. 기록 표 '가림 시작'에 `없음`.
→ 기록: 성공 / 어디서 놓쳤나(쥐기·운반·놓기) / 먼저 닫힘

**⑦ T2 — 회차 요약**
```bash
ros2 run fr3_husky_nn_policy cube_run_summary
```
→ 마지막 줄 `for the table: success . | xy . cm | tilt . | longest real gap . s | blackout from .`을 기록 표에 옮긴다. `vision   real gaps` 줄의 `while holding`은 쥔 채 비전이 끊긴 것(손 가림)이다.

#### novis 운반 중 가림 2 s 05 — R5: 큐브 (0.46, -0.06) → 목표 [0.46, -0.45]

**① T2 — ready, 그리퍼 열기**
```bash
ros2 run fr3_husky_task_manager move_to_joint
ros2 action send_goal /right_franka_gripper/move franka_msgs/action/Move "{width: 0.08, speed: 0.1}"
```
→ 끝에 `Goal finished with status: SUCCEEDED`

**② 큐브를 R5 테이프에 세우기** (50 × 50 mm 면이 바닥, 면이 base x축과 나란히)

**③ T2 — 조건: 운반 중 가림 2 s** (지연 0.0 s, 가림 2.0 s)
```bash
ros2 param set /ppo_pickplace_cube_policy_node vision_extra_delay_s 0.0
ros2 param set /ppo_pickplace_cube_policy_node vision_carry_blackout_s 2.0
```
→ `Set parameter successful` 두 번. T1의 마지막 `vision test set:` 줄이 `extra delay 0.00 s, carry blackout 2.00 s`

**④ T4 — bag 켜기**
```bash
cubebag novis_blk 05
```

**⑤ 비상정지에 손 → T2 — 목표 R5 → 시작**
```bash
ros2 param set /ppo_pickplace_cube_policy_node goal_xy_m "[0.46, -0.45]"
ros2 service call /ppo_pickplace_cube_policy_node/start_policy std_srvs/srv/Trigger {}
```
→ `Set parameter successful`, `success=True`. 시작 메시지 끝에 `VISION TEST: extra delay 0.00 s, carry blackout 2.00 s`.

**⑥ 끝날 때까지 (최대 14 s)** → T1에 `Final cube vs goal: ...`, `Session result appended to ...` → **T4 Ctrl+C**
- 운반 중 T1에 `VISION TEST: carry blackout 2.00 s from x.xx s (cube poses dropped, the policy keeps the last one)`가 한 번 나온다. **안 나오면** 쥐지 못했거나(손가락 30–60 mm가 0.5 s 이어지지 않음) 들지 않은 것이다. 기록 표 '가림 시작'에 `없음`.
→ 기록: 성공 / 어디서 놓쳤나(쥐기·운반·놓기) / 먼저 닫힘

**⑦ T2 — 회차 요약**
```bash
ros2 run fr3_husky_nn_policy cube_run_summary
```
→ 마지막 줄 `for the table: success . | xy . cm | tilt . | longest real gap . s | blackout from .`을 기록 표에 옮긴다. `vision   real gaps` 줄의 `while holding`은 쥔 채 비전이 끊긴 것(손 가림)이다.

**끝: T2 — 조건 끄기 → T1 Ctrl+C**
```bash
ros2 param set /ppo_pickplace_cube_policy_node vision_extra_delay_s 0.0
ros2 param set /ppo_pickplace_cube_policy_node vision_carry_blackout_s 0.0
```

### 3-3. 판정 (5070에서, 세션 뒤)

- 조건별 성공 수를 sim 예상 표 옆에 둔다. 실물 회차가 적어서(3·5회) 성공률보다 **방향**(지연·가림에서 `novis`만 떨어지나)과 실패 모양을 본다.
- 회차 요약의 실제 끊김(`longest real gap`, `while holding`)을 조건과 따로 센다. 자연 조건에서 쥔 채 끊김이 있었는데도 `novis`가 성공했으면, 이 카메라 배치의 자연 가림은 sim 모델보다 짧거나 덜 해로운 것이다.
- 가림 회차에서 `blackout from`이 비면(가림이 안 걸림) 그 회차는 자연 조건으로 센다.

### 3-4. (선택, 15분) C에 지연 2회·가림 2회

3-1·3-2가 끝나고 시간이 남을 때만 한다. 배포 후보 C(37D)가 같은 주입에서 버티는지 본다. sim: C s43 비전 지연 400 ms 117/128.

**T1 — C 명령 launch**
```bash
ros2 launch fr3_husky_nn_policy dual_fr3_pick_place_cube_policy.launch.py shadow_mode:=false launch_move_group:=true \
  goal_xy_m:="[0.50, -0.34]" \
  object_position_offset_m:="$(cat ~/jw_ws/src/fr3_husky/data/cube_pose_check/object_position_offset_m.txt)" \
  model_path:=$HOME/jw_ws/src/fr3_husky/fr3_husky_nn_policy/models/dual_fr3_pick_place_cube_prevact_sysid3dr_gripwide_s43_model5999.npz
```
→ `Loaded .../dual_fr3_pick_place_cube_prevact_sysid3dr_gripwide_s43_model5999.npz (37->8 tanh, real region, source 152e95e47b51...)`, `mode=COMMAND`, launch 로그에 `[right_franka_gripper]: Connected to gripper`.
- `cat: ... No such file or directory`로 launch가 실패하면 1-5 판정이 `POSITION-DEPENDENT`였거나 1-5를 하지 않은 것이다. 명령 모드를 하지 않는다.

**T2 (T1이 다 뜬 뒤): 보정값 확인**
```bash
ros2 param get /ppo_pickplace_cube_policy_node object_position_offset_m
```
→ 1-5 `wrote` 줄과 같은 값.

#### C 지연 +0.3 s 01 — R1: 큐브 (0.50, -0.05) → 목표 [0.50, -0.34]

**① T2 — ready, 그리퍼 열기**
```bash
ros2 run fr3_husky_task_manager move_to_joint
ros2 action send_goal /right_franka_gripper/move franka_msgs/action/Move "{width: 0.08, speed: 0.1}"
```
→ 끝에 `Goal finished with status: SUCCEEDED`

**② 큐브를 R1 테이프에 세우기** (50 × 50 mm 면이 바닥, 면이 base x축과 나란히)

**③ T2 — 조건: 지연 +0.3 s** (지연 0.3 s, 가림 0.0 s)
```bash
ros2 param set /ppo_pickplace_cube_policy_node vision_extra_delay_s 0.3
ros2 param set /ppo_pickplace_cube_policy_node vision_carry_blackout_s 0.0
```
→ `Set parameter successful` 두 번. T1의 마지막 `vision test set:` 줄이 `extra delay 0.30 s, carry blackout 0.00 s`

**④ T4 — bag 켜기**
```bash
cubebag C_dly 01
```

**⑤ 비상정지에 손 → T2 — 목표 R1 → 시작**
```bash
ros2 param set /ppo_pickplace_cube_policy_node goal_xy_m "[0.50, -0.34]"
ros2 service call /ppo_pickplace_cube_policy_node/start_policy std_srvs/srv/Trigger {}
```
→ `Set parameter successful`, `success=True`. 시작 메시지 끝에 `VISION TEST: extra delay 0.30 s, carry blackout 0.00 s`.

**⑥ 끝날 때까지 (최대 14 s)** → T1에 `Final cube vs goal: ...`, `Session result appended to ...` → **T4 Ctrl+C**
- 정책은 0.3 s 늦은 큐브 위치를 본다. 손이 큐브 앞에서 머뭇거리거나 지나치면 메모에 적는다.
→ 기록: 성공 / 어디서 놓쳤나(쥐기·운반·놓기) / 먼저 닫힘

**⑦ T2 — 회차 요약**
```bash
ros2 run fr3_husky_nn_policy cube_run_summary
```
→ 마지막 줄 `for the table: success . | xy . cm | tilt . | longest real gap . s | blackout from .`을 기록 표에 옮긴다. `vision   real gaps` 줄의 `while holding`은 쥔 채 비전이 끊긴 것(손 가림)이다.

#### C 운반 중 가림 2 s 01 — R1: 큐브 (0.50, -0.05) → 목표 [0.50, -0.34]

**① T2 — ready, 그리퍼 열기**
```bash
ros2 run fr3_husky_task_manager move_to_joint
ros2 action send_goal /right_franka_gripper/move franka_msgs/action/Move "{width: 0.08, speed: 0.1}"
```
→ 끝에 `Goal finished with status: SUCCEEDED`

**② 큐브를 R1 테이프에 세우기** (50 × 50 mm 면이 바닥, 면이 base x축과 나란히)

**③ T2 — 조건: 운반 중 가림 2 s** (지연 0.0 s, 가림 2.0 s)
```bash
ros2 param set /ppo_pickplace_cube_policy_node vision_extra_delay_s 0.0
ros2 param set /ppo_pickplace_cube_policy_node vision_carry_blackout_s 2.0
```
→ `Set parameter successful` 두 번. T1의 마지막 `vision test set:` 줄이 `extra delay 0.00 s, carry blackout 2.00 s`

**④ T4 — bag 켜기**
```bash
cubebag C_blk 01
```

**⑤ 비상정지에 손 → T2 — 목표 R1 → 시작**
```bash
ros2 param set /ppo_pickplace_cube_policy_node goal_xy_m "[0.50, -0.34]"
ros2 service call /ppo_pickplace_cube_policy_node/start_policy std_srvs/srv/Trigger {}
```
→ `Set parameter successful`, `success=True`. 시작 메시지 끝에 `VISION TEST: extra delay 0.00 s, carry blackout 2.00 s`.

**⑥ 끝날 때까지 (최대 14 s)** → T1에 `Final cube vs goal: ...`, `Session result appended to ...` → **T4 Ctrl+C**
- 운반 중 T1에 `VISION TEST: carry blackout 2.00 s from x.xx s (cube poses dropped, the policy keeps the last one)`가 한 번 나온다. **안 나오면** 쥐지 못했거나(손가락 30–60 mm가 0.5 s 이어지지 않음) 들지 않은 것이다. 기록 표 '가림 시작'에 `없음`.
→ 기록: 성공 / 어디서 놓쳤나(쥐기·운반·놓기) / 먼저 닫힘

**⑦ T2 — 회차 요약**
```bash
ros2 run fr3_husky_nn_policy cube_run_summary
```
→ 마지막 줄 `for the table: success . | xy . cm | tilt . | longest real gap . s | blackout from .`을 기록 표에 옮긴다. `vision   real gaps` 줄의 `while holding`은 쥔 채 비전이 끊긴 것(손 가림)이다.

#### C 지연 +0.3 s 02 — R2: 큐브 (0.47, 0.00) → 목표 [0.50, -0.30]

**① T2 — ready, 그리퍼 열기**
```bash
ros2 run fr3_husky_task_manager move_to_joint
ros2 action send_goal /right_franka_gripper/move franka_msgs/action/Move "{width: 0.08, speed: 0.1}"
```
→ 끝에 `Goal finished with status: SUCCEEDED`

**② 큐브를 R2 테이프에 세우기** (50 × 50 mm 면이 바닥, 면이 base x축과 나란히)

**③ T2 — 조건: 지연 +0.3 s** (지연 0.3 s, 가림 0.0 s)
```bash
ros2 param set /ppo_pickplace_cube_policy_node vision_extra_delay_s 0.3
ros2 param set /ppo_pickplace_cube_policy_node vision_carry_blackout_s 0.0
```
→ `Set parameter successful` 두 번. T1의 마지막 `vision test set:` 줄이 `extra delay 0.30 s, carry blackout 0.00 s`

**④ T4 — bag 켜기**
```bash
cubebag C_dly 02
```

**⑤ 비상정지에 손 → T2 — 목표 R2 → 시작**
```bash
ros2 param set /ppo_pickplace_cube_policy_node goal_xy_m "[0.50, -0.30]"
ros2 service call /ppo_pickplace_cube_policy_node/start_policy std_srvs/srv/Trigger {}
```
→ `Set parameter successful`, `success=True`. 시작 메시지 끝에 `VISION TEST: extra delay 0.30 s, carry blackout 0.00 s`.

**⑥ 끝날 때까지 (최대 14 s)** → T1에 `Final cube vs goal: ...`, `Session result appended to ...` → **T4 Ctrl+C**
- 정책은 0.3 s 늦은 큐브 위치를 본다. 손이 큐브 앞에서 머뭇거리거나 지나치면 메모에 적는다.
→ 기록: 성공 / 어디서 놓쳤나(쥐기·운반·놓기) / 먼저 닫힘

**⑦ T2 — 회차 요약**
```bash
ros2 run fr3_husky_nn_policy cube_run_summary
```
→ 마지막 줄 `for the table: success . | xy . cm | tilt . | longest real gap . s | blackout from .`을 기록 표에 옮긴다. `vision   real gaps` 줄의 `while holding`은 쥔 채 비전이 끊긴 것(손 가림)이다.

#### C 운반 중 가림 2 s 02 — R2: 큐브 (0.47, 0.00) → 목표 [0.50, -0.30]

**① T2 — ready, 그리퍼 열기**
```bash
ros2 run fr3_husky_task_manager move_to_joint
ros2 action send_goal /right_franka_gripper/move franka_msgs/action/Move "{width: 0.08, speed: 0.1}"
```
→ 끝에 `Goal finished with status: SUCCEEDED`

**② 큐브를 R2 테이프에 세우기** (50 × 50 mm 면이 바닥, 면이 base x축과 나란히)

**③ T2 — 조건: 운반 중 가림 2 s** (지연 0.0 s, 가림 2.0 s)
```bash
ros2 param set /ppo_pickplace_cube_policy_node vision_extra_delay_s 0.0
ros2 param set /ppo_pickplace_cube_policy_node vision_carry_blackout_s 2.0
```
→ `Set parameter successful` 두 번. T1의 마지막 `vision test set:` 줄이 `extra delay 0.00 s, carry blackout 2.00 s`

**④ T4 — bag 켜기**
```bash
cubebag C_blk 02
```

**⑤ 비상정지에 손 → T2 — 목표 R2 → 시작**
```bash
ros2 param set /ppo_pickplace_cube_policy_node goal_xy_m "[0.50, -0.30]"
ros2 service call /ppo_pickplace_cube_policy_node/start_policy std_srvs/srv/Trigger {}
```
→ `Set parameter successful`, `success=True`. 시작 메시지 끝에 `VISION TEST: extra delay 0.00 s, carry blackout 2.00 s`.

**⑥ 끝날 때까지 (최대 14 s)** → T1에 `Final cube vs goal: ...`, `Session result appended to ...` → **T4 Ctrl+C**
- 운반 중 T1에 `VISION TEST: carry blackout 2.00 s from x.xx s (cube poses dropped, the policy keeps the last one)`가 한 번 나온다. **안 나오면** 쥐지 못했거나(손가락 30–60 mm가 0.5 s 이어지지 않음) 들지 않은 것이다. 기록 표 '가림 시작'에 `없음`.
→ 기록: 성공 / 어디서 놓쳤나(쥐기·운반·놓기) / 먼저 닫힘

**⑦ T2 — 회차 요약**
```bash
ros2 run fr3_husky_nn_policy cube_run_summary
```
→ 마지막 줄 `for the table: success . | xy . cm | tilt . | longest real gap . s | blackout from .`을 기록 표에 옮긴다. `vision   real gaps` 줄의 `while holding`은 쥔 채 비전이 끊긴 것(손 가림)이다.

**끝: T2 — 조건 끄기 → T1 Ctrl+C**
```bash
ros2 param set /ppo_pickplace_cube_policy_node vision_extra_delay_s 0.0
ros2 param set /ppo_pickplace_cube_policy_node vision_carry_blackout_s 0.0
```

---

## 4. 큐브 C 대 A, 블록 2 (정책당 5회, 40분)

시간이 모자라면 건너뛴다. 2절과 같은 절차, 순서만 A → C다. 비전 조건은 launch 기본값(0)이라 넣지 않는다.

---

**▶ 블록 2 (A → C)**

### 4-1. 블록 2 · A

**T1 — A 명령 launch**
```bash
ros2 launch fr3_husky_nn_policy dual_fr3_pick_place_cube_policy.launch.py shadow_mode:=false launch_move_group:=true \
  goal_xy_m:="[0.50, -0.34]" \
  object_position_offset_m:="$(cat ~/jw_ws/src/fr3_husky/data/cube_pose_check/object_position_offset_m.txt)" \
  model_path:=$HOME/jw_ws/src/fr3_husky/fr3_husky_nn_policy/models/dual_fr3_pick_place_cube_prevact_s43_model5999.npz
```
→ `Loaded .../dual_fr3_pick_place_cube_prevact_s43_model5999.npz (37->8 tanh, real region, source e70e56ad2514...)`, `mode=COMMAND`, launch 로그에 `[right_franka_gripper]: Connected to gripper`.
- `cat: ... No such file or directory`로 launch가 실패하면 1-5 판정이 `POSITION-DEPENDENT`였거나 1-5를 하지 않은 것이다. 명령 모드를 하지 않는다.

**T2 (T1이 다 뜬 뒤): 보정값 확인**
```bash
ros2 param get /ppo_pickplace_cube_policy_node object_position_offset_m
```
→ 1-5 `wrote` 줄과 같은 값.

#### A 06 — R1: 큐브 (0.50, -0.05) → 목표 [0.50, -0.34]

**① T2 — ready, 그리퍼 열기**
```bash
ros2 run fr3_husky_task_manager move_to_joint
ros2 action send_goal /right_franka_gripper/move franka_msgs/action/Move "{width: 0.08, speed: 0.1}"
```
→ 끝에 `Goal finished with status: SUCCEEDED`

**② 큐브를 R1 테이프에 세우기** (50 × 50 mm 면이 바닥, 면이 base x축과 나란히)

**③ T4 — bag 켜기**
```bash
cubebag A 06
```

**④ 비상정지에 손 → T2 — 목표 R1 → 시작**
```bash
ros2 param set /ppo_pickplace_cube_policy_node goal_xy_m "[0.50, -0.34]"
ros2 service call /ppo_pickplace_cube_policy_node/start_policy std_srvs/srv/Trigger {}
```
→ `Set parameter successful`, `success=True`. 관절이 sim처럼 최대 약 2 rad/s로 움직인다.

**⑤ 끝날 때까지 (최대 14 s)** → T1에 `Success at x.xx s`(성공 때), `Final cube vs goal: ...`, `Session result appended to ...` → **T4 Ctrl+C**
→ 기록: 성공 / 끝난 이유 / 놓기 전 떨림 / 먼저 닫힘

**⑥ T2 — 회차 요약**
```bash
ros2 run fr3_husky_nn_policy cube_run_summary
```
→ 마지막 줄 `for the table: success . | xy . cm | tilt . | longest real gap . s | blackout from .`을 기록 표에 옮긴다. `vision   real gaps` 줄의 `while holding`은 쥔 채 비전이 끊긴 것(손 가림)이다.

#### A 07 — R2: 큐브 (0.47, 0.00) → 목표 [0.50, -0.30]

**① T2 — ready, 그리퍼 열기**
```bash
ros2 run fr3_husky_task_manager move_to_joint
ros2 action send_goal /right_franka_gripper/move franka_msgs/action/Move "{width: 0.08, speed: 0.1}"
```
→ 끝에 `Goal finished with status: SUCCEEDED`

**② 큐브를 R2 테이프에 세우기** (50 × 50 mm 면이 바닥, 면이 base x축과 나란히)

**③ T4 — bag 켜기**
```bash
cubebag A 07
```

**④ 비상정지에 손 → T2 — 목표 R2 → 시작**
```bash
ros2 param set /ppo_pickplace_cube_policy_node goal_xy_m "[0.50, -0.30]"
ros2 service call /ppo_pickplace_cube_policy_node/start_policy std_srvs/srv/Trigger {}
```
→ `Set parameter successful`, `success=True`. 관절이 sim처럼 최대 약 2 rad/s로 움직인다.

**⑤ 끝날 때까지 (최대 14 s)** → T1에 `Success at x.xx s`(성공 때), `Final cube vs goal: ...`, `Session result appended to ...` → **T4 Ctrl+C**
→ 기록: 성공 / 끝난 이유 / 놓기 전 떨림 / 먼저 닫힘

**⑥ T2 — 회차 요약**
```bash
ros2 run fr3_husky_nn_policy cube_run_summary
```
→ 마지막 줄 `for the table: success . | xy . cm | tilt . | longest real gap . s | blackout from .`을 기록 표에 옮긴다. `vision   real gaps` 줄의 `while holding`은 쥔 채 비전이 끊긴 것(손 가림)이다.

#### A 08 — R3: 큐브 (0.50, -0.10) → 목표 [0.47, -0.42]

**① T2 — ready, 그리퍼 열기**
```bash
ros2 run fr3_husky_task_manager move_to_joint
ros2 action send_goal /right_franka_gripper/move franka_msgs/action/Move "{width: 0.08, speed: 0.1}"
```
→ 끝에 `Goal finished with status: SUCCEEDED`

**② 큐브를 R3 테이프에 세우기** (50 × 50 mm 면이 바닥, 면이 base x축과 나란히)

**③ T4 — bag 켜기**
```bash
cubebag A 08
```

**④ 비상정지에 손 → T2 — 목표 R3 → 시작**
```bash
ros2 param set /ppo_pickplace_cube_policy_node goal_xy_m "[0.47, -0.42]"
ros2 service call /ppo_pickplace_cube_policy_node/start_policy std_srvs/srv/Trigger {}
```
→ `Set parameter successful`, `success=True`. 관절이 sim처럼 최대 약 2 rad/s로 움직인다.

**⑤ 끝날 때까지 (최대 14 s)** → T1에 `Success at x.xx s`(성공 때), `Final cube vs goal: ...`, `Session result appended to ...` → **T4 Ctrl+C**
→ 기록: 성공 / 끝난 이유 / 놓기 전 떨림 / 먼저 닫힘

**⑥ T2 — 회차 요약**
```bash
ros2 run fr3_husky_nn_policy cube_run_summary
```
→ 마지막 줄 `for the table: success . | xy . cm | tilt . | longest real gap . s | blackout from .`을 기록 표에 옮긴다. `vision   real gaps` 줄의 `while holding`은 쥔 채 비전이 끊긴 것(손 가림)이다.

#### A 09 — R4: 큐브 (0.53, 0.04) → 목표 [0.53, -0.25]

**① T2 — ready, 그리퍼 열기**
```bash
ros2 run fr3_husky_task_manager move_to_joint
ros2 action send_goal /right_franka_gripper/move franka_msgs/action/Move "{width: 0.08, speed: 0.1}"
```
→ 끝에 `Goal finished with status: SUCCEEDED`

**② 큐브를 R4 테이프에 세우기** (50 × 50 mm 면이 바닥, 면이 base x축과 나란히)

**③ T4 — bag 켜기**
```bash
cubebag A 09
```

**④ 비상정지에 손 → T2 — 목표 R4 → 시작**
```bash
ros2 param set /ppo_pickplace_cube_policy_node goal_xy_m "[0.53, -0.25]"
ros2 service call /ppo_pickplace_cube_policy_node/start_policy std_srvs/srv/Trigger {}
```
→ `Set parameter successful`, `success=True`. 관절이 sim처럼 최대 약 2 rad/s로 움직인다.

**⑤ 끝날 때까지 (최대 14 s)** → T1에 `Success at x.xx s`(성공 때), `Final cube vs goal: ...`, `Session result appended to ...` → **T4 Ctrl+C**
→ 기록: 성공 / 끝난 이유 / 놓기 전 떨림 / 먼저 닫힘

**⑥ T2 — 회차 요약**
```bash
ros2 run fr3_husky_nn_policy cube_run_summary
```
→ 마지막 줄 `for the table: success . | xy . cm | tilt . | longest real gap . s | blackout from .`을 기록 표에 옮긴다. `vision   real gaps` 줄의 `while holding`은 쥔 채 비전이 끊긴 것(손 가림)이다.

#### A 10 — R5: 큐브 (0.46, -0.06) → 목표 [0.46, -0.45]

**① T2 — ready, 그리퍼 열기**
```bash
ros2 run fr3_husky_task_manager move_to_joint
ros2 action send_goal /right_franka_gripper/move franka_msgs/action/Move "{width: 0.08, speed: 0.1}"
```
→ 끝에 `Goal finished with status: SUCCEEDED`

**② 큐브를 R5 테이프에 세우기** (50 × 50 mm 면이 바닥, 면이 base x축과 나란히)

**③ T4 — bag 켜기**
```bash
cubebag A 10
```

**④ 비상정지에 손 → T2 — 목표 R5 → 시작**
```bash
ros2 param set /ppo_pickplace_cube_policy_node goal_xy_m "[0.46, -0.45]"
ros2 service call /ppo_pickplace_cube_policy_node/start_policy std_srvs/srv/Trigger {}
```
→ `Set parameter successful`, `success=True`. 관절이 sim처럼 최대 약 2 rad/s로 움직인다.

**⑤ 끝날 때까지 (최대 14 s)** → T1에 `Success at x.xx s`(성공 때), `Final cube vs goal: ...`, `Session result appended to ...` → **T4 Ctrl+C**
→ 기록: 성공 / 끝난 이유 / 놓기 전 떨림 / 먼저 닫힘

**⑥ T2 — 회차 요약**
```bash
ros2 run fr3_husky_nn_policy cube_run_summary
```
→ 마지막 줄 `for the table: success . | xy . cm | tilt . | longest real gap . s | blackout from .`을 기록 표에 옮긴다. `vision   real gaps` 줄의 `while holding`은 쥔 채 비전이 끊긴 것(손 가림)이다.

**정책 바꾸기:** T1 Ctrl+C

### 4-2. 블록 2 · C

**T1 — C 명령 launch**
```bash
ros2 launch fr3_husky_nn_policy dual_fr3_pick_place_cube_policy.launch.py shadow_mode:=false launch_move_group:=true \
  goal_xy_m:="[0.50, -0.34]" \
  object_position_offset_m:="$(cat ~/jw_ws/src/fr3_husky/data/cube_pose_check/object_position_offset_m.txt)" \
  model_path:=$HOME/jw_ws/src/fr3_husky/fr3_husky_nn_policy/models/dual_fr3_pick_place_cube_prevact_sysid3dr_gripwide_s43_model5999.npz
```
→ `Loaded .../dual_fr3_pick_place_cube_prevact_sysid3dr_gripwide_s43_model5999.npz (37->8 tanh, real region, source 152e95e47b51...)`, `mode=COMMAND`, launch 로그에 `[right_franka_gripper]: Connected to gripper`.
- `cat: ... No such file or directory`로 launch가 실패하면 1-5 판정이 `POSITION-DEPENDENT`였거나 1-5를 하지 않은 것이다. 명령 모드를 하지 않는다.

**T2 (T1이 다 뜬 뒤): 보정값 확인**
```bash
ros2 param get /ppo_pickplace_cube_policy_node object_position_offset_m
```
→ 1-5 `wrote` 줄과 같은 값.

#### C 06 — R1: 큐브 (0.50, -0.05) → 목표 [0.50, -0.34]

**① T2 — ready, 그리퍼 열기**
```bash
ros2 run fr3_husky_task_manager move_to_joint
ros2 action send_goal /right_franka_gripper/move franka_msgs/action/Move "{width: 0.08, speed: 0.1}"
```
→ 끝에 `Goal finished with status: SUCCEEDED`

**② 큐브를 R1 테이프에 세우기** (50 × 50 mm 면이 바닥, 면이 base x축과 나란히)

**③ T4 — bag 켜기**
```bash
cubebag C 06
```

**④ 비상정지에 손 → T2 — 목표 R1 → 시작**
```bash
ros2 param set /ppo_pickplace_cube_policy_node goal_xy_m "[0.50, -0.34]"
ros2 service call /ppo_pickplace_cube_policy_node/start_policy std_srvs/srv/Trigger {}
```
→ `Set parameter successful`, `success=True`. 관절이 sim처럼 최대 약 2 rad/s로 움직인다.

**⑤ 끝날 때까지 (최대 14 s)** → T1에 `Success at x.xx s`(성공 때), `Final cube vs goal: ...`, `Session result appended to ...` → **T4 Ctrl+C**
→ 기록: 성공 / 끝난 이유 / 놓기 전 떨림 / 먼저 닫힘

**⑥ T2 — 회차 요약**
```bash
ros2 run fr3_husky_nn_policy cube_run_summary
```
→ 마지막 줄 `for the table: success . | xy . cm | tilt . | longest real gap . s | blackout from .`을 기록 표에 옮긴다. `vision   real gaps` 줄의 `while holding`은 쥔 채 비전이 끊긴 것(손 가림)이다.

#### C 07 — R2: 큐브 (0.47, 0.00) → 목표 [0.50, -0.30]

**① T2 — ready, 그리퍼 열기**
```bash
ros2 run fr3_husky_task_manager move_to_joint
ros2 action send_goal /right_franka_gripper/move franka_msgs/action/Move "{width: 0.08, speed: 0.1}"
```
→ 끝에 `Goal finished with status: SUCCEEDED`

**② 큐브를 R2 테이프에 세우기** (50 × 50 mm 면이 바닥, 면이 base x축과 나란히)

**③ T4 — bag 켜기**
```bash
cubebag C 07
```

**④ 비상정지에 손 → T2 — 목표 R2 → 시작**
```bash
ros2 param set /ppo_pickplace_cube_policy_node goal_xy_m "[0.50, -0.30]"
ros2 service call /ppo_pickplace_cube_policy_node/start_policy std_srvs/srv/Trigger {}
```
→ `Set parameter successful`, `success=True`. 관절이 sim처럼 최대 약 2 rad/s로 움직인다.

**⑤ 끝날 때까지 (최대 14 s)** → T1에 `Success at x.xx s`(성공 때), `Final cube vs goal: ...`, `Session result appended to ...` → **T4 Ctrl+C**
→ 기록: 성공 / 끝난 이유 / 놓기 전 떨림 / 먼저 닫힘

**⑥ T2 — 회차 요약**
```bash
ros2 run fr3_husky_nn_policy cube_run_summary
```
→ 마지막 줄 `for the table: success . | xy . cm | tilt . | longest real gap . s | blackout from .`을 기록 표에 옮긴다. `vision   real gaps` 줄의 `while holding`은 쥔 채 비전이 끊긴 것(손 가림)이다.

#### C 08 — R3: 큐브 (0.50, -0.10) → 목표 [0.47, -0.42]

**① T2 — ready, 그리퍼 열기**
```bash
ros2 run fr3_husky_task_manager move_to_joint
ros2 action send_goal /right_franka_gripper/move franka_msgs/action/Move "{width: 0.08, speed: 0.1}"
```
→ 끝에 `Goal finished with status: SUCCEEDED`

**② 큐브를 R3 테이프에 세우기** (50 × 50 mm 면이 바닥, 면이 base x축과 나란히)

**③ T4 — bag 켜기**
```bash
cubebag C 08
```

**④ 비상정지에 손 → T2 — 목표 R3 → 시작**
```bash
ros2 param set /ppo_pickplace_cube_policy_node goal_xy_m "[0.47, -0.42]"
ros2 service call /ppo_pickplace_cube_policy_node/start_policy std_srvs/srv/Trigger {}
```
→ `Set parameter successful`, `success=True`. 관절이 sim처럼 최대 약 2 rad/s로 움직인다.

**⑤ 끝날 때까지 (최대 14 s)** → T1에 `Success at x.xx s`(성공 때), `Final cube vs goal: ...`, `Session result appended to ...` → **T4 Ctrl+C**
→ 기록: 성공 / 끝난 이유 / 놓기 전 떨림 / 먼저 닫힘

**⑥ T2 — 회차 요약**
```bash
ros2 run fr3_husky_nn_policy cube_run_summary
```
→ 마지막 줄 `for the table: success . | xy . cm | tilt . | longest real gap . s | blackout from .`을 기록 표에 옮긴다. `vision   real gaps` 줄의 `while holding`은 쥔 채 비전이 끊긴 것(손 가림)이다.

#### C 09 — R4: 큐브 (0.53, 0.04) → 목표 [0.53, -0.25]

**① T2 — ready, 그리퍼 열기**
```bash
ros2 run fr3_husky_task_manager move_to_joint
ros2 action send_goal /right_franka_gripper/move franka_msgs/action/Move "{width: 0.08, speed: 0.1}"
```
→ 끝에 `Goal finished with status: SUCCEEDED`

**② 큐브를 R4 테이프에 세우기** (50 × 50 mm 면이 바닥, 면이 base x축과 나란히)

**③ T4 — bag 켜기**
```bash
cubebag C 09
```

**④ 비상정지에 손 → T2 — 목표 R4 → 시작**
```bash
ros2 param set /ppo_pickplace_cube_policy_node goal_xy_m "[0.53, -0.25]"
ros2 service call /ppo_pickplace_cube_policy_node/start_policy std_srvs/srv/Trigger {}
```
→ `Set parameter successful`, `success=True`. 관절이 sim처럼 최대 약 2 rad/s로 움직인다.

**⑤ 끝날 때까지 (최대 14 s)** → T1에 `Success at x.xx s`(성공 때), `Final cube vs goal: ...`, `Session result appended to ...` → **T4 Ctrl+C**
→ 기록: 성공 / 끝난 이유 / 놓기 전 떨림 / 먼저 닫힘

**⑥ T2 — 회차 요약**
```bash
ros2 run fr3_husky_nn_policy cube_run_summary
```
→ 마지막 줄 `for the table: success . | xy . cm | tilt . | longest real gap . s | blackout from .`을 기록 표에 옮긴다. `vision   real gaps` 줄의 `while holding`은 쥔 채 비전이 끊긴 것(손 가림)이다.

#### C 10 — R5: 큐브 (0.46, -0.06) → 목표 [0.46, -0.45]

**① T2 — ready, 그리퍼 열기**
```bash
ros2 run fr3_husky_task_manager move_to_joint
ros2 action send_goal /right_franka_gripper/move franka_msgs/action/Move "{width: 0.08, speed: 0.1}"
```
→ 끝에 `Goal finished with status: SUCCEEDED`

**② 큐브를 R5 테이프에 세우기** (50 × 50 mm 면이 바닥, 면이 base x축과 나란히)

**③ T4 — bag 켜기**
```bash
cubebag C 10
```

**④ 비상정지에 손 → T2 — 목표 R5 → 시작**
```bash
ros2 param set /ppo_pickplace_cube_policy_node goal_xy_m "[0.46, -0.45]"
ros2 service call /ppo_pickplace_cube_policy_node/start_policy std_srvs/srv/Trigger {}
```
→ `Set parameter successful`, `success=True`. 관절이 sim처럼 최대 약 2 rad/s로 움직인다.

**⑤ 끝날 때까지 (최대 14 s)** → T1에 `Success at x.xx s`(성공 때), `Final cube vs goal: ...`, `Session result appended to ...` → **T4 Ctrl+C**
→ 기록: 성공 / 끝난 이유 / 놓기 전 떨림 / 먼저 닫힘

**⑥ T2 — 회차 요약**
```bash
ros2 run fr3_husky_nn_policy cube_run_summary
```
→ 마지막 줄 `for the table: success . | xy . cm | tilt . | longest real gap . s | blackout from .`을 기록 표에 옮긴다. `vision   real gaps` 줄의 `while holding`은 쥔 채 비전이 끊긴 것(손 가림)이다.

**끝:** T2 ready → T1 Ctrl+C
```bash
ros2 run fr3_husky_task_manager move_to_joint
```

---

## 5. 기록 표

세션: 날짜 ______, 시작 시각 ______, 오른팔 Desk EE 질량 ______ kg, `/cube_tf` ______ Hz, `TF:` 줄 ______, 1-5 `RESULT` ______, 보정값 ______

**비전 PC 코드 (0-5)**: `git status -sb` 첫 줄 ______, `git log -1` ______

**자리 되돌리기 (0-6, Husky 시험을 먼저 했을 때)**: 앞뒤 차이 ______ cm(되돌린 뒤), 좌우 차이 ______ cm, 책상 다리 표시 위 예 / 아니오, 카메라 옮김 예 / 아니오

**카메라 배치 (1-3)**: 마커 면 ______, 카메라 위치 x ______ y ______ z ______ m, 향하는 쪽 ______, TF 줄 xyz ______, 사진 파일 이름 ______

**쥔 큐브 비전 (1-6, 선택)**

| 자세 | poses 수 (5 s) | `dropouts:` 줄 | 메모 |
|---|---|---|---|
| 쥐고 책상 위 (`held_R1_low`) | | | |
| 쥐고 10 cm 들기 (`held_R1_up`) | | | |

**2·4절 C 대 A, nodelay** (요약의 `for the table:` 줄에서 옮긴다)

| 회 | 블록 | 정책 | 쌍 | 성공 | xy cm | 기울기 ° | 가장 긴 실제 끊김 s (쥔 채?) | 끝난 이유 | 놓기 전 떨림 | 먼저 닫힘 | 메모 |
|---|---|---|---|---|---|---|---|---|---|---|---|
| 01 | 1 | C | R1 | | | | | | | | |
| 02 | 1 | C | R2 | | | | | | | | |
| 03 | 1 | C | R3 | | | | | | | | |
| 04 | 1 | C | R4 | | | | | | | | |
| 05 | 1 | C | R5 | | | | | | | | |
| 01 | 1 | A | R1 | | | | | | | | |
| 02 | 1 | A | R2 | | | | | | | | |
| 03 | 1 | A | R3 | | | | | | | | |
| 04 | 1 | A | R4 | | | | | | | | |
| 05 | 1 | A | R5 | | | | | | | | |
| 01 | 1 | nodelay | R1 | | | | | | | | |
| 02 | 1 | nodelay | R2 | | | | | | | | |
| 03 | 1 | nodelay | R3 | | | | | | | | |
| 04 | 1 | nodelay | R4 | | | | | | | | |
| 05 | 1 | nodelay | R5 | | | | | | | | |
| 06 | 2 | A | R1 | | | | | | | | |
| 07 | 2 | A | R2 | | | | | | | | |
| 08 | 2 | A | R3 | | | | | | | | |
| 09 | 2 | A | R4 | | | | | | | | |
| 10 | 2 | A | R5 | | | | | | | | |
| 06 | 2 | C | R1 | | | | | | | | |
| 07 | 2 | C | R2 | | | | | | | | |
| 08 | 2 | C | R3 | | | | | | | | |
| 09 | 2 | C | R4 | | | | | | | | |
| 10 | 2 | C | R5 | | | | | | | | |

**3절 비전 시험**

| 정책 | 조건 | 회 | 쌍 | 성공 | xy cm | 기울기 ° | 가장 긴 실제 끊김 s (쥔 채?) | 가림 시작 s | 어디서 놓쳤나 | 메모 (영상 파일) |
|---|---|---|---|---|---|---|---|---|---|---|
| vis | 자연 | 01 | R1 | | | | | | | |
| vis | 지연 +0.3 s | 01 | R1 | | | | | | | |
| vis | 운반 중 가림 2 s | 01 | R1 | | | | | | | |
| vis | 자연 | 02 | R2 | | | | | | | |
| vis | 지연 +0.3 s | 02 | R2 | | | | | | | |
| vis | 운반 중 가림 2 s | 02 | R2 | | | | | | | |
| vis | 자연 | 03 | R3 | | | | | | | |
| vis | 지연 +0.3 s | 03 | R3 | | | | | | | |
| vis | 운반 중 가림 2 s | 03 | R3 | | | | | | | |
| vis | 운반 중 가림 2 s | 04 | R4 | | | | | | | |
| vis | 운반 중 가림 2 s | 05 | R5 | | | | | | | |
| novis | 자연 | 01 | R1 | | | | | | | |
| novis | 지연 +0.3 s | 01 | R1 | | | | | | | |
| novis | 운반 중 가림 2 s | 01 | R1 | | | | | | | |
| novis | 자연 | 02 | R2 | | | | | | | |
| novis | 지연 +0.3 s | 02 | R2 | | | | | | | |
| novis | 운반 중 가림 2 s | 02 | R2 | | | | | | | |
| novis | 자연 | 03 | R3 | | | | | | | |
| novis | 지연 +0.3 s | 03 | R3 | | | | | | | |
| novis | 운반 중 가림 2 s | 03 | R3 | | | | | | | |
| novis | 운반 중 가림 2 s | 04 | R4 | | | | | | | |
| novis | 운반 중 가림 2 s | 05 | R5 | | | | | | | |
| C (선택) | 지연 +0.3 s | 01 | R1 | | | | | | | |
| C (선택) | 운반 중 가림 2 s | 01 | R1 | | | | | | | |
| C (선택) | 지연 +0.3 s | 02 | R2 | | | | | | | |
| C (선택) | 운반 중 가림 2 s | 02 | R2 | | | | | | | |

---

## 6. 5070으로 옮기기 (세션 끝)

자정을 넘겨도 된다. 아래 블록은 "12시간 전 날짜"를 세션 날(`DAY`)로 잡고, 그날과 오늘 만든 bag·세션 폴더를 모두 옮긴다.

로봇 PC, tmux 안에서:
```bash
tmux new -s xfer23
```
```bash
source ~/jh_ws/ros2_ws/install/setup.bash
source ~/jw_ws/install/setup.bash
D=dyros@147.46.148.135
SSH="ssh -p 50020 -o ControlMaster=auto -o ControlPath=$HOME/.ssh/cm-%r@%h:%p -o ControlPersist=30m"
DAY=$(date -d '-12 hours' +%y%m%d)
DAYS=$(printf "%s\n" $(date -d '-12 hours' +%y%m%d) $(date +%y%m%d) | sort -u)
E=/home/dyros/etri_ws/src/fr3_husky_etri/data/robot_$DAY
B=/home/dyros/bags/robot_$DAY
$SSH $D echo ok
$SSH $D mkdir -p $B/pickplace_cube $E/dual_fr3_pick_place_cube $E/cube_pose_check $E/ros_logs
cd ~/jw_ws/src/fr3_husky
for d in $DAYS; do
  MD=${d:2:4}
  ls -d ~/jw_ws/bags/pickplace_cube/cube_pp_*_${MD}_* >/dev/null 2>&1 && rsync -av --partial -e "$SSH" ~/jw_ws/bags/pickplace_cube/cube_pp_*_${MD}_* $D:$B/pickplace_cube/
  ls -d data/dual_fr3_pick_place_cube/20${d}_* >/dev/null 2>&1 && rsync -av -e "$SSH" data/dual_fr3_pick_place_cube/20${d}_* $D:$E/dual_fr3_pick_place_cube/
done
[ -d experi_result/dual_fr3_pick_place_cube ] && rsync -av -e "$SSH" experi_result/dual_fr3_pick_place_cube/ $D:$E/dual_fr3_pick_place_cube/experi_result/
rsync -av -e "$SSH" data/cube_pose_check/ $D:$E/cube_pose_check/
find ~/.ros/log -mindepth 1 -maxdepth 1 -newermt "$(date -d '-12 hours' +%F) 00:00" -print0 | xargs -0 -I{} rsync -av -e "$SSH" {} $D:$E/ros_logs/
```
- 기록 표(5절), 카메라 배치 사진(1-3), 3절 영상은 5070으로 보낸다(영상 파일 이름을 기록 표 메모에 적은 것과 맞춘다).

확인 (두 숫자가 같으면 bag이 다 간 것이다):
```bash
for d in $DAYS; do MD=${d:2:4}; ls -d ~/jw_ws/bags/pickplace_cube/cube_pp_*_${MD}_* 2>/dev/null; done | wc -l
$SSH $D "ls -d $B/pickplace_cube/* 2>/dev/null | wc -l"
```

→ 다음은 7절(5070).

## 7. 결과 확인 (5070, 세션 뒤, 20분)

5070 터미널에서 한다. 6절에서 옮긴 폴더(`data/robot_261223`)를 읽기만 한다. 세션이 자정을 넘겨 12-24 낮 12시 뒤에 옮겼으면 아래 `R=` 줄의 `261223`을 `261224`로 바꾼다.

### 7-1. 회차 표

```bash
cd /home/dyros/etri_ws/src/fr3_husky_etri/fr3_husky_nn_policy
R=../data/robot_261223
ls -d $R/dual_fr3_pick_place_cube/2*/ | wc -l
PYTHONPATH=. python3 -m fr3_husky_nn_policy.cube_run_summary --all $R/dual_fr3_pick_place_cube > $R/cube_runs_1223.tsv
cut -f3 $R/cube_runs_1223.tsv | tail -n +2 | sort | uniq -c; grep -c ERROR $R/cube_runs_1223.tsv
column -t -s $'\t' $R/cube_runs_1223.tsv | cut -c1-230
```
→ 회차 폴더 수, `command`·`shadow` 줄별 회차 수, `ERROR` 줄 수 `0`(`0`이면 grep이 끝 코드 1을 내지만 괜찮다). 다 했으면 명령 47회(C·A 20 + nodelay 5 + vis·novis 22) + 3-4를 했으면 4, shadow 5회(1-7 C, 2-2 A, 2-3 nodelay, 3-1 vis, 3-2 novis).
- 열: `success`, `error_xy_cm`(큐브 대 목표 xy), `tilt_deg`, `delay_ms`·`blackout_s`(넣은 조건), `blacked_out`(가림이 실제로 걸렸나), `n_gaps_holding`(쥔 채 실제 끊김 수), `longest_gap_s`, `stamp_age_med_ms`(비전 지연), `end`(끝난 이유).
- 회차 순서는 시각순이다. 기록 표(5절)의 순서와 맞춰 본다.

### 7-2. 정책 × 조건 성공 수

```bash
python3 - $R/cube_runs_1223.tsv <<'EOF'
import csv, sys
from collections import defaultdict
alias = {"prevact_sysid3dr_gripwide_s43": "C", "prevact_s43": "A", "settledr_nogripdelay_s42": "nodelay",
         "settledr_novisionmodel_s43": "novis", "settledr_s43": "vis"}
def name(m):
    k = m.replace("dual_fr3_pick_place_cube_", "").replace("_model5999.npz", "")
    return alias.get(k, k)
def cond(r):
    if float(r["delay_ms"] or 0) > 0: return "지연"
    if float(r["blackout_s"] or 0) > 0: return "가림" if r["blacked_out"] in ("True", "1") else "가림(안 걸림)"
    return "자연"
g = defaultdict(list)
for r in csv.DictReader(open(sys.argv[1]), delimiter="\t"):
    if r.get("mode") == "command":
        g[(name(r["model"]), cond(r))].append(r)
print(f"{'정책':<8}{'조건':<14}{'성공':>8}{'xy cm 중앙':>12}{'쥔 채 끊김 회차':>16}")
for (p, c), rs in sorted(g.items()):
    ok = sum(r["success"] == "True" for r in rs)
    xy = sorted(float(r["error_xy_cm"]) for r in rs)
    hold = sum(int(r["n_gaps_holding"] or 0) > 0 for r in rs)
    print(f"{p:<8}{c:<14}{ok:>4}/{len(rs):<3}{xy[len(xy)//2]:>12.1f}{hold:>12}/{len(rs)}")
EOF
```
→ 예상 모양 (숫자는 세션 결과):
```
정책      조건                  성공    xy cm 중앙       쥔 채 끊김 회차
A       자연               x/10          x.x           x/10
C       자연               x/10          x.x           x/10
nodelay 자연               x/5           x.x           x/5
novis   가림               x/5           x.x           x/5
novis   자연               x/3           x.x           x/3
novis   지연               x/3           x.x           x/3
vis     가림               x/5   ...
```
- `가림(안 걸림)` 줄이 있으면 가림 조건인데 쥐지 못했거나 들지 않은 회차다. 3-3대로 자연 조건으로 센다.
- 지연 시간 `delay_ms`는 넣은 값(300)이다. 실제 비전 지연은 `stamp_age_med_ms`(7-1 표)로 따로 본다.

**닫기를 언제, 얼마나 떨어져서 보냈나** (첫 닫기 명령. 거리는 손끝 가운데에서 큐브 중심까지)
```bash
python3 - $R/dual_fr3_pick_place_cube <<'EOF'
import csv, json, sys
from pathlib import Path
alias = {"prevact_sysid3dr_gripwide_s43": "C", "prevact_s43": "A", "settledr_nogripdelay_s42": "nodelay",
         "settledr_novisionmodel_s43": "novis", "settledr_s43": "vis"}
num = lambda v: float(v) if v not in ("", None) else float("nan")
print(f"{'회차':<18}{'정책':<9}{'성공':>4}{'닫기 보냄 s':>10}{'그때 거리 cm':>11}{'손가락 움직임 s':>13}{'그때 거리 cm':>11}")
for d in sorted(Path(sys.argv[1]).glob("2*/")):
    meta = json.loads((d / "metadata.json").read_text())
    if meta.get("mode") != "command" or not (d / "gripper_events.csv").exists():
        continue
    k = Path(meta["model_path"]).name.replace("dual_fr3_pick_place_cube_", "").split("_model")[0]
    rows = list(csv.DictReader(open(d / "trace.csv")))
    t = [num(r["elapsed_s"]) for r in rows]
    dist = [100 * sum(num(r[f"obs_{i}"]) ** 2 for i in (22, 23, 24)) ** 0.5 for r in rows]
    width = [num(r["finger_width_m"]) for r in rows]
    send = next((num(e["elapsed_s"]) for e in csv.DictReader(open(d / "gripper_events.csv"))
                 if e["event"] == "send" and e["command"] == "grasp"), None)
    ok = (meta.get("final_cube_vs_goal") or {}).get("success")
    if send is None:
        print(f"{d.name[4:15]:<18}{alias.get(k, k):<9}{int(bool(ok)):>4}   닫기 명령 없음"); continue
    near = lambda s: min(range(len(t)), key=lambda i: abs(t[i] - s))
    i = near(send)
    m = next((j for j in range(i, len(t)) if width[j] < width[i] - 0.002), None)
    tail = f"{t[m]:>13.2f}{dist[m]:>11.1f}" if m is not None else "      안 움직임"
    print(f"{d.name[4:15]:<18}{alias.get(k, k):<9}{int(bool(ok)):>4}{send:>10.2f}{dist[i]:>11.1f}{tail}")
EOF
```
→ 11-09 실물 `model_4000`에 돌린 예:
```
1109_131313       gripper_busy   1      0.06       23.0         0.91        3.7
1109_132837       gripper_busy   1      0.06       26.2         0.86        4.2
```
- 예상: C·A·`vis`·`novis`는 10 cm 넘게 떨어져서, `nodelay`는 2 cm 안팎에서 보낸다. 두 시각의 차이가 그날 실제 그리퍼 시작 지연이다.
- `안 움직임`은 손가락이 2 mm 넘게 닫히기 전에 정지한 것이다.

### 7-3. 비전 보정과 쥔 큐브 비전

```bash
for f in $R/cube_pose_check/2*/summary.csv; do echo "== $f"; column -t -s, $f; done
cat $R/cube_pose_check/object_position_offset_m.txt
ls $R/cube_pose_check/held 2>/dev/null
```
→ 자리 R1–R5마다 dx, dy, dz와 판정 열, 그리고 1-5에서 쓴 보정값. `held`는 1-6을 했을 때만 있다.

### 7-4. 무엇과 비교하나

| 무엇 | 실물 (7-2) | sim 예상 | 판정 |
|---|---|---|---|
| C·A 대 `nodelay`, 자연 5회 | 성공 수, 닫기를 보낸 거리 | 실측 지연에서 C 127, A 128, `nodelay` 0 of 128. 보낸 거리 15–21 cm 대 1.5–1.9 cm | `nodelay`가 0–1/5이고 거리가 sim처럼 갈리면 "그리퍼 지연을 넣은 학습이 필요하다"의 실물 근거. `nodelay`가 여러 번 성공하면 그 회차의 실제 지연부터 본다 |
| `vis` 대 `nodelay`, R1–R3 | 성공 수 | `vis` 113–117, `nodelay` 0 of 128 | 지연 모델 하나만 다른 짝(seed는 다름) |
| C 대 A, 자연 10회씩 | 성공 수, xy 중앙 | 2절 표 (실측 그리퍼 C 127 / A 128 of 128) | 둘 다 대부분 성공이면 배포 후보 C 유지. C가 눈에 띄게 낮으면 실패 모양(쥐기·운반·놓기)을 영상과 trace로 |
| `vis` 대 `novis`, 자연 3회 | 성공 수 | `vis` 117, `novis` 98 of 128 | 회차가 적어 차이를 가를 수 없다. 방향만 |
| 지연 +0.3 s, 3회 | 성공 수 | `vis` 124, `novis` 24 of 128 (400 ms) | 예상: `vis` 3/3, `novis` 0–1/3 |
| 운반 중 가림 2 s, 5회 | 성공 수 | `vis` 116 / 114, `novis` 69 / 69 of 128 (1.8 / 2.4 s) | 예상: `vis` 4–5/5, `novis` 2–3/5 |
| 자연 가림 | 모든 명령 회차의 쥔 채 끊김 회차 수, `longest_gap_s` | 11-09: 명령 12회 중 5회, 0.3–1.8 s | "이 카메라 배치에서 운반 중 가림이 몇 % 회차에서 몇 s" 한 줄 |
| 비전 보정 | 1-5 `RESULT`, 보정값 | 학습 비전 잡음 1 cm | 12-08의 (6.9, 9.6) cm 어긋남이 놓은 자리 탓이었나 보정 탓이었나 |

- 2·4절 결과는 요약 문서 나. 그리퍼 "실로봇 검증"과 4-8에 넣는다.
- 3절 결과는 요약 문서 4-8 비전 줄과 task 선택 문서 2-5 비전 줄에 넣는다. 3-3의 판정 기준을 따른다.
- 실패 회차는 회차 폴더의 `trace.csv`(정책이 본 pose 나이 `object_pose_age_ms`, 실제 끊김 `object_raw_age_ms`)와 영상으로 어디서 놓쳤는지(쥐기·운반·놓기) 적는다.

---

# 상세

## 이번에 하지 않는 것

- **정책 주기 비교(4 Hz 대 20 Hz).** Kataoka 외의 250 ms는 비전 지연이 아니라 정책 주기다. 주기를 바꾸려면 다시 학습해야 해서 실물 비교는 하지 않는다. 필요하면 sim에서 4 Hz 큐브 정책을 학습해 같은 비전 지연 sweep에 넣는다(예상: 짧은 지연에 덜 민감하고 반응이 느림).
- **다른 카메라 배치.** 카메라를 옮기면 보정(TF_base2cam)을 새로 해야 한다. 이번에는 지금 배치를 기록(1-3)하고 가림을 잰다(1-6, 회차 요약).
- **박스 비전 지연 주입.** 박스 노드에는 주입 파라미터가 없다. 큐브에서 먼저 본다.

## 비전 주입을 어떻게 했나

- 노드 `ppo_pickplace_cube_policy_node`, ROS 없는 부분은 `pickplace_cube_core.CubeVisionInjector`(테스트 `test_pickplace_cube_core.py`).
- 받은 pose(작업 공간 밖 이상치는 전처럼 버림)는 두 길로 간다.
  - **원래 pose**(`object_raw_*`): 시작 검사, 성공 정지(0.5 s 유지), 최종 결과, 회차 요약의 실제 끊김.
  - **정책이 보는 pose**: 큐에 넣고, 받은 지 `vision_extra_delay_s`가 지난 것 가운데 가장 새 것을 정책 관측에 쓴다. 0이면 바로 쓴다(12-10까지와 같음).
- 가림: 세션마다 한 번, 마지막 그리퍼 명령이 grasp이고 손가락 폭이 30–60 mm로 0.5 s 이어지고(빈손으로 닫힐 때는 0.5 s 안에 지나감) 손끝이 큐브 중심 높이보다 3 cm 위이면 시작한다. 그때부터 `vision_carry_blackout_s` 동안 들어오는 pose를 정책 쪽에서 버린다. 원래 pose는 계속 갱신돼서 성공 판정은 영향이 없다.
- 값 범위: 지연 0–1 s, 가림 0–5 s. 세션 중(RUNNING)에는 바꿀 수 없다(`can only change while IDLE`).
- 기록: trace.csv `object_raw_age_ms`, `object_raw_stamp_age_ms`, `vision_extra_delay_ms`, `vision_blackout`. metadata.json `vision_test`, results.csv `vision_*` 네 열.
- 5070 mock(shadow, 가짜 관절·큐브 pose)으로 확인했다: 지연 0.3 s에서 정책 pose 나이 중앙 316 ms 대 원래 16 ms, 가림 1 s는 쥔 뒤 한 번 1.03 s에 시작해 20 tick(30 pose) 동안, 끈 상태는 두 나이가 같다.

## 문제 생길 때

| 증상 | 조치 |
|---|---|
| `ros2 param set ... vision_extra_delay_s 0` → `Wrong parameter type` | 정수가 들어갔다. `0.0`, `0.3`, `2.0`처럼 소수점을 붙인다(블록은 이미 그렇게 돼 있다) |
| `ros2 param set ... vision_*` → `can only change while IDLE (RUNNING)` | 세션이 아직 돈다. T1 `Session ended` 뒤 다시 |
| `ros2 param set ... vision_*` → `parameter not set` 또는 `Parameter not declared` | 12-11 노드가 아니다. 0-1 받기·빌드, T1 다시 띄우기 |
| `ros2 run fr3_husky_nn_policy cube_run_summary` → `No executable found` | 0-1 빌드를 안 했거나 그 터미널에서 `source ~/jw_ws/install/setup.bash`를 안 했다 |
| 가림 회차에서 T1에 `VISION TEST: carry blackout ...`이 없음 | 쥐지 못했거나 들지 않았다. 기록 표 '가림 시작'에 `없음`, 자연 회차로 센다. 다시 하지 않는다 |
| 자연 회차 시작 메시지에 `VISION TEST`가 보임 | 조건이 남아 있다. 정지 → 그 회차의 ③ 조건 블록(0.0, 0.0)을 다시 → 다시 시작 |
| `cube_pose_check`가 `FAIL NO POSES` | 비전 노드가 떴는지, 마커가 카메라에 보이는지. 팔이 W1이 아니면 W1 블록 |
| `cube_pose_check`가 `poses skipped: no TF base <- ...` | T3 static TF를 띄우고 다시 |
| 비전 블록 `FAIL noise` / `FAIL tilt` / `FAIL dropouts` | 그 자리에서 비전이 흔들린다(12-08 R4). 조명·마커 각도를 바꿔 그 자리만 다시 잰다. 안 되면 그 쌍의 회차를 건너뛴다 |
| Rn 아래에서 손끝이 책상에 닿음 | Rn 위 블록으로 올린다. 책상 윗면이 base z 0.345인지 본다 |
| start 거부 `cube (...) outside the trained x ..., y ...` | 큐브가 테이프 자리인지, 보정값이 들어갔는지(`ros2 param get ... object_position_offset_m`) |
| start 거부 `goal is ... m from the cube (trained >= 0.1 m)` 또는 goal 범위 밖 | 시험 쌍의 큐브·목표인지 본다(38D는 학습 배치 범위로 검사한다) |
| start 거부 `cube centre z ... is not a standing cube` | 책상 높이, 또는 비전이 마커 pose를 냄(0.445 근처) |
| start 거부 `cube tilt ... deg (> 20)` | 큐브를 세운다. 서 있는데도 나오면 그 자리 비전이 흔들린다 |
| start 거부 `right arm is not at the training ready pose` | T2 `ros2 run fr3_husky_task_manager move_to_joint` |
| start 거부 `open the right gripper first` | T2 `ros2 action send_goal /right_franka_gripper/move franka_msgs/action/Move "{width: 0.08, speed: 0.1}"` |
| start 거부 `waiting for the cube pose` / `cube pose is stale` | 비전 노드, 마커 가림 |
| start 거부 `FK link7 is ... mm from TF link7` | URDF·TF 확인 |
| start 거부 `franka gripper grasp/move action servers are not ready` | 그리퍼 노드가 떴는지(T1 로그) |
| 그리퍼가 `[ERROR]`로 멈춤 | T2: `ros2 service call /right_franka_gripper/stop std_srvs/srv/Trigger {}` → 열기. 그래도 안 되면 `ros2 action send_goal /right_franka_gripper/homing franka_msgs/action/Homing {}` |
| `Loaded` 줄의 source나 `in-flight obs`/`mode`가 표와 다름 | 다른 모델이나 다른 모드를 띄웠다. T1 Ctrl+C 후 맞는 블록을 다시 |
| launch 직후 `communication_constraints_violation` reflex | T1 Ctrl+C 후 다시 띄운다. 움직이는 중에 나면 기록한다 |
| 통신 reflex(`communication_constraints_violation`)가 정책 중에 | 고질 문제(오른팔 NIC CRC). 회차는 실패로 두고 다시 띄운다. 시각만 적는다 |

reflex 종류 보기:
```bash
find ~/.ros/log -maxdepth 1 -name "ros2_control_node_*.log" -newermt "$(date +%F) 00:00" -exec grep -Hn "reflex" {} +
```

## 변경

- 261231: 노드가 C·A도 학습 범위(`real`)로 검사하고 RViz에 시작·놓을 범위를 따로 그린다. launch 기대 출력의 `full region`을 `real region`으로 고쳤다
- 261231: 그리퍼 지연 없이 학습한 `nodelay`(SettleDR-NoGripDelay s42 model_5999, 12-31 export) 5회를 2-3으로 더했다. 닫기를 보낸 시각·거리 표(7-2)와 판정 줄(7-4)을 더했다. 0·1절은 `experi_261231_cube_prep`으로 옮겼다.
- 261223: experi_261211(하지 않음)을 옮김. 0-5 비전 PC 코드 확인(`aruco_realsense` `rgbd-record` 71dfaa7, `7_publish_cube_tf.py`)과 1-2 비전 노드 명령, 0-6 Husky 시험 뒤 자리 되돌리기, 1-1 왼팔 EE는 단 것 그대로, 7절 결과 확인(5070: `cube_run_summary --all`, 정책 × 조건 표, 보정·끊김, sim 비교표)을 더했다.
- 261211: 처음 씀. experi_261210 5절(큐브 C·A, 하지 않음)을 옮기고, 3절 비전 지연·가림 시험(`vis` = SettleDR s43, `novis` = SettleDR-NoVisionModel s43, 12-11 export; 노드 파라미터 `vision_extra_delay_s`, `vision_carry_blackout_s`), 1-3 카메라 배치 기록, 1-6 쥔 큐브 비전, 회차마다 `cube_run_summary`를 더했다. 순서는 C·A 블록 1 → 비전 시험 → C·A 블록 2(시간이 모자라면 건너뜀).
