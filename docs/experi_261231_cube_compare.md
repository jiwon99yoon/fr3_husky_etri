# 큐브 정책 비교 진행표 (12-31): C · A · nodelay

updated : 261231 (1판, 이 순서로는 실물에서 아직 돌려 보지 않음)

카메라 calibration과 자리 표시([experi_261231_cube_prep.md](experi_261231_cube_prep.md))를 끝낸 뒤, **세 정책을 같은 자리에서 돌려 비교하는 문서**다. [experi_261223_gripper.md](experi_261223_gripper.md) 2·4·5·7절에서 정책 비교만 뽑았다. 이 문서만 보고 위에서 아래로 하면 된다.

## 한눈에 보기

| 정책 | 학습 때 그리퍼 지연 | 그 밖의 차이 | 모델 파일 (`dual_fr3_pick_place_cube_...`) |
|---|---|---|---|
| **C** | 실측보다 넓게 (시작 지연 0.25–1.2 s) | 오른팔 실측 마찰 포함 | `prevact_sysid3dr_gripwide_s43_model5999` |
| **A** | 실측 정도 (0.42–0.9 s, 10%는 0.9–1.5 s) | 기본 팔 모델 | `prevact_s43_model5999` |
| **nodelay** | **없음** | 관측 38개(C·A는 37개), seed 42 | `settledr_nogripdelay_s42_model5999` |

| 비교 | 묻는 것 | sim 성공 (128개 중, 실측 그리퍼) | 실물 예상 |
|---|---|---|---|
| **C·A 대 nodelay** | 그리퍼 지연을 넣고 학습해야 하나 | C 127, A 128, nodelay **0** | C·A는 대부분 성공, nodelay는 0/5 근처 |
| C 대 A | 지연을 더 넓혀 학습하면 나은가 | 거의 같음 | 5–10회로는 차이가 안 보일 수 있다 |

| ☐ | 순서 | 회차 | 시간 |
|---|---|---|---|
| ☐ | 1. 준비 | – | 5분 |
| ☐ | 2. 블록 1: C → A → nodelay | 5 + 5 + 5 | 1시간 |
| ☐ | 3. 블록 2: A → C (시간이 되면) | 5 + 5 | 40분 |
| ☐ | 4. 집계 | – | 5분 |

블록 2에서 순서를 뒤집는 것은 시간이 지나며 생기는 변화(조명, 큐브 자리)가 한 정책에만 몰리지 않게 하려는 것이다.

### 이번 시험의 큐브 위치 오차

- 12-31 17시의 R1–R5 비전 확인은 `POSITION-DEPENDENT OFFSET`이었다(R2는 기울기 49°로 잘못 잰 값, 나머지는 x −1.9 – +0.2, y +0.5 – +0.9, z +0.8 – +1.7 cm). **2 cm까지는 괜찮다고 보고 다시 재지 않는다.** 보정값은 넣지 않는다(`[0, 0, 0]`).
- 정책 사이 비교는 할 수 있다. **세 정책 모두 같은 테이프에, 같은 방법으로** 세우기 때문이다. 큐브 자리를 중간에 바꾸지 않는다.
- 성공률의 절댓값은 이 오차만큼 낮게 나올 수 있다. sim 숫자와 바로 견주지 않는다. 학습 때 비전 잡음은 약 1 cm다.
- 한 자리에서만 **세 정책이 모두** 실패하면 정책보다 그 자리의 위치 오차를 먼저 의심한다.

---

## 1. 준비

### 1-1. 시작 전 확인

- [ ] 왼팔 판, 오른팔 그리퍼(UMI 손끝). R1–R5 테이프가 붙어 있다.
- [ ] calibration 뒤로 Husky, 책상, 카메라를 움직이지 않았다.
- [ ] 책상 위에는 큐브만 있다. 책상 오른쪽 바닥에 부드러운 것을 깐다(nodelay에서 큐브가 떨어질 수 있다).
- [ ] 비상정지를 쥘 사람이 있다. 팔은 최대 약 2 rad/s로 **빠르게** 움직인다.

### 1-2. 터미널마다 (T1–T4, 열 때마다)

| 터미널 | 쓰는 곳 |
|---|---|
| T1 | 정책 launch |
| T2 | 자세, 그리퍼, 시작, 요약 |
| T3 | **정지 전용** |
| T4 | bag 기록 |

아래 블록을 네 터미널에 모두 붙여 넣는다.

```bash
source ~/jh_ws/ros2_ws/install/setup.bash
source ~/jw_ws/install/setup.bash
cd ~/jw_ws/src/fr3_husky
NODE=/ppo_pickplace_cube_policy_node
M=$HOME/jw_ws/src/fr3_husky/fr3_husky_nn_policy/models/dual_fr3_pick_place_cube

# 정책 launch: cubelaunch C|A|nodelay shadow|command
cubelaunch() {
  local f s
  case "$1" in
    C) f=prevact_sysid3dr_gripwide_s43 ;;
    A) f=prevact_s43 ;;
    nodelay) f=settledr_nogripdelay_s42 ;;
    *) echo "정책: C, A, nodelay"; return 1 ;;
  esac
  case "$2" in
    shadow) s=true ;;
    command) s=false ;;
    *) echo "모드: shadow, command"; return 1 ;;
  esac
  ros2 launch fr3_husky_nn_policy dual_fr3_pick_place_cube_policy.launch.py shadow_mode:=$s launch_move_group:=true \
    goal_xy_m:="[0.50, -0.34]" model_path:=${M}_${f}_model5999.npz
}

# 두 팔을 ready로, 오른손 열기 (로봇이 움직인다)
cubeready() {
  ros2 run fr3_husky_task_manager move_to_joint
  ros2 action send_goal /right_franka_gripper/move franka_msgs/action/Move "{width: 0.08, speed: 0.1}"
}

# 목표를 넣고 정책 시작: cubego R1 ... R5 (명령 모드면 로봇이 바로 움직인다)
cubego() {
  local g out
  case "$1" in
    R1) g="[0.50, -0.34]" ;;
    R2) g="[0.50, -0.30]" ;;
    R3) g="[0.47, -0.42]" ;;
    R4) g="[0.53, -0.25]" ;;
    R5) g="[0.46, -0.45]" ;;
    *) echo "자리: R1 ~ R5"; return 1 ;;
  esac
  out=$(ros2 param set $NODE goal_xy_m "$g" 2>&1); echo "$out"
  [[ $out == *successful* ]] || { echo "목표를 못 넣어서 시작하지 않음"; return 1; }
  ros2 service call $NODE/start_policy std_srvs/srv/Trigger {}
}

# 정책 정지
cubestop() { ros2 service call $NODE/stop_policy std_srvs/srv/Trigger {}; }

# bag: cubebag C 01
cubebag() {
  mkdir -p ~/jw_ws/bags/pickplace_cube && ros2 bag record --include-hidden-topics \
    -o ~/jw_ws/bags/pickplace_cube/cube_pp_$1_$2_$(date +%m%d_%H%M%S) \
    /dual_fr3/joint_states /right_franka_robot_state_broadcaster/robot_state \
    /right_franka_gripper/joint_states /right_franka_gripper/grasp/_action/status /right_franka_gripper/move/_action/status \
    /policy_joint_command /cube_tf /rosout
}
```

### 1-3. 비전 PC

```bash
cd ~/jw_ws/src/aruco_realsense && python3 7_publish_cube_tf.py
```

- T1을 띄운 뒤 `fps`가 30 근처이고 `no TF` 경고가 없어야 한다. 시험이 끝날 때까지 그대로 둔다.
- `fps`가 몇 fps로 떨어지면 시험을 멈추고 카메라 전원과 USB를 다시 꽂는다. 이때 카메라 몸체를 건드리지 않는다.

---

## 2. 블록 1: C → A → nodelay

### 2-1. 자리와 목표

| 회 | 자리 | 큐브 시작 (x, y) | 목표 (x, y) |
|---|---|---|---|
| 01 | R1 | 0.50, −0.05 | 0.50, −0.34 |
| 02 | R2 | 0.47, 0.00 | 0.50, −0.30 |
| 03 | R3 | 0.50, −0.10 | 0.47, −0.42 |
| 04 | R4 | 0.53, 0.04 | 0.53, −0.25 |
| 05 | R5 | 0.46, −0.06 | 0.46, −0.45 |

### 2-2. 한 회차 (모든 정책 공통)

예시는 C 01회, R1이다. 정책 이름, 회차, 자리만 바꾼다.

**① T2 — ready, 그리퍼 열기** → `SUCCEEDED`
```bash
cubeready
```

**② 큐브를 그 자리 테이프에 세운다.** 50 × 50 mm 면이 바닥, 앞면이 책상 모서리와 나란하게. 손을 뗀다.

**③ T4 — bag 켜기**
```bash
cubebag C 01
```

**④ T3 — 정지 명령을 쳐 두고 Enter는 누르지 않는다**
```bash
cubestop
```

**⑤ 비상정지에 손 → T2 — 시작**
```bash
cubego R1
```
→ `Set parameter successful`, `success=True`. 최대 14초 뒤 스스로 끝난다. T1에 `Final cube vs goal: ...`, `Session result appended to ...`

**⑥ T4에서 Ctrl+C → T2 — 요약**
```bash
ros2 run fr3_husky_nn_policy cube_run_summary
```
→ 마지막 줄 `for the table: ...`을 5절 표에 옮긴다.

**볼 것**
- **먼저 닫힘:** 손가락이 큐브에 닿기 전에 닫혀 큐브를 밀거나 놓치는가.
- **떨림:** 내려놓고 열기 전 약 2초 동안 팔이 떠는가(없음 / 조금 / 큼).
- **실패한 곳:** 쥐기 / 옮기기 / 놓기.
- 큐브를 쥐었는지 확인하기 전에 들기 시작하는 것은 정상이다.

**실패한 회차도 다시 하지 않고 그대로 센다.** 통신 reflex도 실패로 적고 메모에 남긴다. 시작이 거부된 것은 회차가 아니니 고치고 다시 한다.

### 2-3. C (5회)

C의 shadow는 12-31 17:06에 했다(정책이 본 큐브 `[0.495, -0.044, 0.408]`). 바로 명령 모드로 띄운다.

**T1**
```bash
cubelaunch C command
```
→ `Loaded ... (37->8 tanh, real region, source 152e95e47b51...)`, `mode=COMMAND`, `Connected to gripper`

2-2를 R1–R5로 다섯 번 한다. 끝나면 T1을 Ctrl+C로 끈다.

### 2-4. A (shadow 1회 + 5회)

**T1 — shadow 먼저**
```bash
cubelaunch A shadow
```
→ `Loaded ... (37->8 tanh, real region, source e70e56ad2514...)`, `mode=SHADOW`

**T2 — 준비** (이 명령은 shadow여도 로봇이 움직인다). 그다음 큐브를 R1에 세운다.
```bash
cubeready
```

**T2 — 시작** (정책은 팔을 움직이지 않는다)
```bash
cubego R1
```

**T2 — 14초 뒤 정책이 본 큐브 자리**
```bash
D=$(ls -td data/dual_fr3_pick_place_cube/2*/ | head -n 1); echo $D
python3 -c "import csv; r=next(csv.DictReader(open('${D}trace.csv'))); print('cube', [round(float(r[f'obs_{i}']), 3) for i in (15, 16, 17)])"
```
→ `[0.50, -0.05, 0.395]`에서 각각 2 cm 안이면 T1을 Ctrl+C로 끄고 명령 모드로 띄운다.

**T1**
```bash
cubelaunch A command
```
→ `mode=COMMAND`. 2-2를 `cubebag A 01`–`05`, R1–R5로 다섯 번 한다. 끝나면 T1을 끈다.

### 2-5. nodelay (shadow 1회 + 5회)

**이 정책은 큐브를 넘어뜨릴 것으로 예상한다.** sim에서는 손끝이 큐브 앞 1.5–1.9 cm에 와서야 닫기를 보내고, 손가락이 늦게 움직이는 동안 열린 손이 큐브를 민다.

- **노드는 큐브가 넘어져도 멈추지 않는다.** 넘어지거나 밀려나면 **바로 T3의 `cubestop`에 Enter.** 그대로 두면 손끝이 책상을 누를 수 있다. 책상을 계속 누르면 비상정지한다.
- 휴대폰으로 옆에서 찍는다(손과 큐브가 함께 보이게).
- 세 번 연속 같은 모양으로 넘어뜨리고 큐브나 손끝이 상할 것 같으면 그만두고 `3/3 실패`로 적는다.

**T1 — shadow 먼저**
```bash
cubelaunch nodelay shadow
```
→ `Loaded ... (38->8 tanh, in-flight obs, real region, source d476a5db9e8b...)`, `mode=SHADOW`

2-4와 똑같이 `cubeready` → R1에 큐브 → `cubego R1` → 큐브 자리 확인을 한다. 통과하면 T1을 끄고 명령 모드로 띄운다.

**T1**
```bash
cubelaunch nodelay command
```
→ `mode=COMMAND`. 2-2를 `cubebag nodelay 01`–`05`, R1–R5로 한다. 끝나면 T1을 끈다.

---

## 3. 블록 2: A → C (시간이 되면)

shadow 없이 바로 명령 모드로 한다. 회차 번호는 06–10, 자리는 다시 R1–R5다.

| 순서 | T1 | T4 |
|---|---|---|
| 1 | `cubelaunch A command` | `cubebag A 06` – `10` |
| 2 | `cubelaunch C command` | `cubebag C 06` – `10` |

---

## 4. 집계

T2에서 한다. 파일을 읽기만 하고, 회차 표는 `/tmp`에 쓴다.

**① 정책별 성공 수.** `SINCE`보다 뒤에 시작한 명령 모드 회차만 센다. 비교에 넣지 않을 시험 삼아 돌린 회차가 있으면 `SINCE`를 그 뒤로 바꾼다.

```bash
export SINCE=20261231_170700
ros2 run fr3_husky_nn_policy cube_run_summary --all data/dual_fr3_pick_place_cube > /tmp/cube_compare.tsv
python3 - <<'EOF'
import csv, os
from collections import defaultdict
alias = {"prevact_sysid3dr_gripwide_s43": "C", "prevact_s43": "A", "settledr_nogripdelay_s42": "nodelay"}
g = defaultdict(list)
for r in csv.DictReader(open("/tmp/cube_compare.tsv"), delimiter="\t"):
    run = os.path.basename((r.get("run") or "").rstrip("/"))
    if r.get("mode") != "command" or run < os.environ["SINCE"]:
        continue
    k = r["model"].replace("dual_fr3_pick_place_cube_", "").split("_model")[0]
    g[alias.get(k, k)].append((run, r))
print(f"{'policy':<9}{'success':>9}{'xy cm median':>14}{'gap while holding':>19}")
for p, rs in sorted(g.items()):
    ok = sum(r["success"] in ("True", "1") for _, r in rs)
    xy = sorted(float(r["error_xy_cm"]) for _, r in rs)
    gap = sum(int(r["n_gaps_holding"] or 0) > 0 for _, r in rs)
    print(f"{p:<9}{ok:>5}/{len(rs):<3}{xy[len(xy) // 2]:>14.1f}{gap:>15}/{len(rs)}")
    for run, r in rs:
        print(f"    {run[:15]}  success {r['success']:<5} xy {float(r['error_xy_cm']):5.1f} cm  {r['end']}")
EOF
```

**② 닫기를 언제, 얼마나 떨어져서 보냈나.** 그리퍼 지연을 배웠는지 직접 보여 주는 값이라 **성공 수만큼 중요하다.**

```bash
python3 - <<'EOF'
import csv, json, os
from pathlib import Path
alias = {"prevact_sysid3dr_gripwide_s43": "C", "prevact_s43": "A", "settledr_nogripdelay_s42": "nodelay"}
num = lambda v: float(v) if v not in ("", None) else float("nan")
print(f"{'run':<17}{'policy':<14}{'close sent s':>13}{'distance cm':>13}{'fingers move s':>16}{'distance cm':>13}")
for d in sorted(Path("data/dual_fr3_pick_place_cube").glob("2*/")):
    if d.name < os.environ["SINCE"] or not (d / "gripper_events.csv").exists():
        continue
    meta = json.loads((d / "metadata.json").read_text())
    if meta.get("mode") != "command":
        continue
    k = Path(meta["model_path"]).name.replace("dual_fr3_pick_place_cube_", "").split("_model")[0]
    rows = list(csv.DictReader(open(d / "trace.csv")))
    t = [num(r["elapsed_s"]) for r in rows]
    dist = [100 * sum(num(r[f"obs_{i}"]) ** 2 for i in (22, 23, 24)) ** 0.5 for r in rows]
    width = [num(r["finger_width_m"]) for r in rows]
    send = next((num(e["elapsed_s"]) for e in csv.DictReader(open(d / "gripper_events.csv"))
                 if e["event"] == "send" and e["command"] == "grasp"), None)
    head = f"{d.name[:15]:<17}{alias.get(k, k):<14}"
    if send is None:
        print(head + "  no close command"); continue
    i = min(range(len(t)), key=lambda j: abs(t[j] - send))
    m = next((j for j in range(i, len(t)) if width[j] < width[i] - 0.002), None)
    print(head + f"{send:>13.2f}{dist[i]:>13.1f}" + (f"{t[m]:>16.2f}{dist[m]:>13.1f}" if m is not None else "   did not move"))
EOF
```

- sim 예상: C는 **15–21 cm** 떨어져서 미리 보내고, nodelay는 **1.5–1.9 cm**까지 가서 보낸다.
- `close sent`와 `fingers move`의 차이가 그날 실제 그리퍼 시작 지연이다. 12-08 실측은 0.3–1.1 s다.

### 어떻게 읽나

| 결과 | 결론 |
|---|---|
| C·A 대부분 성공, nodelay 0–1/5, 닫기 거리가 sim처럼 갈림 | **그리퍼 지연을 넣고 학습해야 한다**는 실물 근거 |
| nodelay도 여러 번 성공 | sim 예상과 다르다. ②의 거리와 실제 지연부터 본다 |
| C·A도 많이 실패 | 어디서 실패했는지 본다. 같은 자리에서만 실패하면 위치 오차 탓일 수 있다. R1–R5를 다시 재고 C를 다시 한다 |
| C와 A의 차이가 1–2회 | 이 회차 수로는 **차이가 있다고 말할 수 없다** |

- C와 A는 지연 범위와 팔 마찰이 함께 다르다. 차이가 나도 어느 쪽 덕분인지는 알 수 없다.
- nodelay는 C·A와 지연 말고 관측과 seed도 다르다. 그래서 ②의 닫기 거리를 함께 근거로 쓴다.
- 결과 문서는 [experi_261210_results.md](experi_261210_results.md)의 형식을 따른다.

---

## 5. 기록 표

날짜·시작 시각 ______, 비전 fps ______, 비상정지 담당 ______

| 블록 | 정책 | 회 | 자리 | 성공 | xy cm | 기울기 ° | 가장 긴 끊김 s | 실패한 곳 | 먼저 닫힘 | 떨림 | 메모 (영상) |
|---|---|---|---|---|---|---|---|---|---|---|---|
| 1 | C | 01 | R1 |  |  |  |  |  |  |  |  |
| 1 | C | 02 | R2 |  |  |  |  |  |  |  |  |
| 1 | C | 03 | R3 |  |  |  |  |  |  |  |  |
| 1 | C | 04 | R4 |  |  |  |  |  |  |  |  |
| 1 | C | 05 | R5 |  |  |  |  |  |  |  |  |
| 1 | A | 01 | R1 |  |  |  |  |  |  |  |  |
| 1 | A | 02 | R2 |  |  |  |  |  |  |  |  |
| 1 | A | 03 | R3 |  |  |  |  |  |  |  |  |
| 1 | A | 04 | R4 |  |  |  |  |  |  |  |  |
| 1 | A | 05 | R5 |  |  |  |  |  |  |  |  |
| 1 | nodelay | 01 | R1 |  |  |  |  |  |  |  |  |
| 1 | nodelay | 02 | R2 |  |  |  |  |  |  |  |  |
| 1 | nodelay | 03 | R3 |  |  |  |  |  |  |  |  |
| 1 | nodelay | 04 | R4 |  |  |  |  |  |  |  |  |
| 1 | nodelay | 05 | R5 |  |  |  |  |  |  |  |  |
| 2 | A | 06 | R1 |  |  |  |  |  |  |  |  |
| 2 | A | 07 | R2 |  |  |  |  |  |  |  |  |
| 2 | A | 08 | R3 |  |  |  |  |  |  |  |  |
| 2 | A | 09 | R4 |  |  |  |  |  |  |  |  |
| 2 | A | 10 | R5 |  |  |  |  |  |  |  |  |
| 2 | C | 06 | R1 |  |  |  |  |  |  |  |  |
| 2 | C | 07 | R2 |  |  |  |  |  |  |  |  |
| 2 | C | 08 | R3 |  |  |  |  |  |  |  |  |
| 2 | C | 09 | R4 |  |  |  |  |  |  |  |  |
| 2 | C | 10 | R5 |  |  |  |  |  |  |  |  |

## 6. 문제 생길 때

| 증상 | 할 일 |
|---|---|
| `cube (...) outside the trained x ...` | 큐브가 테이프 자리인지 본다. **R5는 비전에 x 0.441로 보여 경계(0.44)에 가깝다.** 거부되면 모든 정책에서 R5를 똑같이 1 cm 안쪽에 놓고 메모에 적는다 |
| `cube tilt ... deg (> 20)` | 큐브를 세운다. 서 있는데도 나오면 마커와 조명을 본다(R2에서 49°로 읽힌 적이 있다) |
| `right arm is not at the training ready pose` | `cubeready` |
| `open the right gripper first` | `cubeready` |
| `cube pose is stale` | 비전 노드의 fps, 마커 가림 |
| `목표를 못 넣어서 시작하지 않음` | 앞 회차가 아직 도는지, T1이 떠 있는지 본다 |
| `full region`이 나옴 | 옛 launch다. `fr3_husky_nn_policy`를 다시 빌드한다 |
| 그리퍼가 오류로 멈춤 | T2 `ros2 service call /right_franka_gripper/stop std_srvs/srv/Trigger {}` → `cubeready` |
| `communication_constraints_violation` | 회차는 실패로 적고 T1을 다시 띄운다. 시각을 적는다 |

## 7. 파일

| 무엇 | 어디 |
|---|---|
| 회차 기록 | `data/dual_fr3_pick_place_cube/<날짜_시각>_KST/` |
| 결과 한 줄씩 | `experi_result/dual_fr3_pick_place_cube/results_*.csv` |
| bag | `~/jw_ws/bags/pickplace_cube/` |
| 자리 확인 값 | `data/cube_pose_check/20261231/summary.csv` |

5070으로 옮길 때는 [experi_261223_gripper.md](experi_261223_gripper.md) 6절을 쓴다. 비전 지연·가림 시험(`vis` 대 `novis`)은 두 모델이 로봇 PC에 없어 여기서는 하지 않는다.
