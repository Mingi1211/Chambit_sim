# Chambit_sim — AI Worker 2대 박스 협동 운반 (Gazebo)

광운대 DREAM Lab 참빛설계 · AI Worker2(FFW-SG2) 두 대가 박스를 손잡이로 잡고 → 들고 → 베이스 2 m 이동 → 옆 받침대에 내려놓는다.

- **상위 제어(김현대)**: Docker 환경, 로봇 2대 Gazebo, Cyclo QP(MoveL) 위치 제어 — 원본 [jacob020328/KW_Internship](https://github.com/jacob020328/KW_Internship), 설명은 [docs/README_hyundai.md](docs/README_hyundai.md)
- **하위 제어(김민기)**: 파지 이후 **토크 제어 — 중력 보상 + 작업공간 임피던스 + 리더–팔로워 강성 차등** (`mingi_control/`)

Ubuntu 24.04 / ROS 2 Jazzy / Gazebo Harmonic / Docker 기준.

---

## 폐루프 베이스 협조 제어

`feature/base-cooperative-control`은 `mingi/final-1124`의 임피던스 제어와 파지·운반 시나리오에 베이스 협조 제어를 추가한 Gazebo 실험 브랜치다. 두 로봇의 중점이 목표 경로를 따르도록 공통 속도를 보정하고, 조향 전 상대 위치와 방위를 유지하도록 두 로봇에 서로 다른 보정 속도를 준다.

- [제어식](src/coop_carry_bringup/coop_carry_bringup/cooperative_control.py) · [상태 동기화와 완료 판정](src/coop_carry_bringup/coop_carry_bringup/cooperative_node.py) · [게인과 허용 오차](src/coop_carry_bringup/config/base_cooperative.yaml)
- [파지 시퀀스](mingi_control/grasp_sequence.py)에서 두 로봇의 오른손 목표 방위를 180° 돌려 손목 카메라가 바깥을 향하게 했다. 그리퍼 각도가 0.1 rad 미만인 표본은 접촉 판정에서 제외하고 최대 15초까지 기다린다.

### 실행 방법

[빌드 및 실험 안내](docs/cooperative_control.md)에 따라 호스트와 Docker 이미지를 준비한다. Gazebo와 두 로봇이 이미 실행 중이면 저장소 루트에서 다음 명령으로 폐루프 노드를 실행한다.

```bash
unset ZENOH_CONFIG_OVERRIDE ZENOH_SESSION_CONFIG_URI
source scripts/environment.bash
ros2 launch coop_carry_bringup base_move.launch.py control_mode:=closed_loop
```

노드는 들어올림 완료 신호와 주행 시작 요청을 기다린다. 제어 모드를 생략하면 기존 직선 주행(`legacy`)을 사용한다. 비교 실험에는 `open_loop`(보정 없음), `tangent`(진행 방향 보정), `closed_loop`(중심·상대 자세 보정)를 사용한다.

자동 실험은 [compare_run.bash](scripts/compare_run.bash)가 Gazebo와 제어 노드를 직접 실행한다. 위 수동 실행을 종료한 뒤 [자동 실험 절차](docs/cooperative_control.md#전체-실험-자동-실행)를 따른다.

### Gazebo 직선 운반 결과

2 kg 박스를 2 m 운반한 실험에서 각 방식의 완료 회차 3개를 비교했다. 주행 시작 후 10초 동안 회차별 지표를 구한 뒤 평균했다.

| 지표 | 개루프 | 폐루프 | 감소율 |
|---|---:|---:|---:|
| 로봇 1 위치 RMSE | 30.46 mm | 11.22 mm | 63.2% |
| 로봇 2 위치 RMSE | 35.44 mm | 12.49 mm | 64.8% |
| 상대 위치 RMSE | 60.94 mm | 21.78 mm | 64.3% |
| 손의 수평 내력 최댓값 | 20.26 N | 17.66 N | 12.8% |
| 손의 수평 내력 중앙값 | 12.13 N | 11.20 N | 7.7% |

[분석 코드](mingi_control/stiffness/base_control_analysis.py)는 손목 힘과 모멘트에서 추정한 손별 수평 내력에 1초 이동 중앙값 필터를 적용한다. 아래 강성·마찰 실험과는 주행 조건과 내력 집계 방식이 다르다. 표는 운반을 완료한 회차의 비교이며 파지 성공률이나 실물 성능을 나타내지 않는다.

---

## 0. 기존 강성·마찰 실험과 인수인계 (12/16)

아래 내용은 기준 브랜치 [`mingi/final-1124`](https://github.com/Mingi1211/Chambit_sim/tree/mingi/final-1124)의 실험 기록이다. **폐루프 실험을 이어갈 때는 현재 브랜치를 유지한다.**

- 발표자료 장별 코드 대응: [docs/1124_final/발표자료_코드_대응.md](https://github.com/Mingi1211/Chambit_sim/blob/mingi/final-1124/docs/1124_final/발표자료_코드_대응.md)
- 최종 보고·검증표: [보고_최종재측정_1124.md](https://github.com/Mingi1211/Chambit_sim/blob/mingi/final-1124/docs/1124_final/보고_최종재측정_1124.md), [final_check.md](https://github.com/Mingi1211/Chambit_sim/blob/mingi/final-1124/docs/1124_final/final_check.md)
- 베이스 오차 → 강성 재설계 안내: [HANDOFF_베이스오차_강성재설계.md](https://github.com/Mingi1211/Chambit_sim/blob/mingi/final-1124/docs/1124_final/HANDOFF_베이스오차_강성재설계.md)
- 그림·GIF·영상 만드는 방법: [mingi_control/viz/README.md](https://github.com/Mingi1211/Chambit_sim/blob/mingi/final-1124/mingi_control/viz/README.md), 재생성 스크립트 [make_report_media.bash](https://github.com/Mingi1211/Chambit_sim/blob/mingi/final-1124/mingi_control/viz/make_report_media.bash)

| 질문 | 답 |
|---|---|
| 마찰 보상 유무 비교는 Gazebo에 마찰을 구현한 상태에서 했나? | **예.** 모든 런에서 Gazebo 관절에 실측 마찰(쿨롱 + 점성)이 들어가 있음 (`robots.yaml` `joint_friction` → `simulation.py`가 URDF `<dynamics friction damping>`으로 → DART). 비교는 **제어기 쪽 보상(`impedance_node.py` `fric_ff`)만 켜고 끈 것** (최종 강성에서 보상 없음 M1 ~ M3 vs 있음 L 7회) |
| 강성에 따른 비교(K_F 40 vs 500)도 같은 상태에서 했나? | **예.** 플랜트 마찰 있음 + 보상 있음 + 같은 베이스 설정(옆 이탈 0.0575 m)에서 팔로워 강성만 바꿈 (L vs P, 리더는 둘 다 531 / 180 / 837) |
| 베이스 오차 지령 코드를 건드렸나? | **지령 생성(`base_curve.py` `CurveProfile`, 옆 이탈 모양·크기)은 그대로.** 바꾼 것은 ① 정렬 완료 판정(차체 속도 → 조향 관절 각) ② 켰을 때 지령 위에 진행 방향 위치 보정(MR 11.17) ③ 기록 필드. **전부 파라미터이고 기본값 = 기존 동작** (켜는 파일 `mingi_control/stiffness/run/base_fix_s00575.yaml`, `side_offset`도 여기서 0.0575로 덮어씀). 단위 테스트 102개 통과. 자세히는 [BASE_FIX_현대공유.md](https://github.com/Mingi1211/Chambit_sim/blob/mingi/final-1124/docs/1124_final/BASE_FIX_현대공유.md) |


### 0.1 기존 강성·마찰 실험 재현
**1) 기존 실험을 재현할 별도 폴더에 코드 받기**
```bash
git clone --recurse-submodules git@github.com:Mingi1211/Chambit_sim.git ~/Desktop/Chambit_Sim
cd ~/Desktop/Chambit_Sim && git checkout mingi/final-1124
```
main에는 11/23까지의 코드만 있음. 아래 파일 경로는 전부 `mingi/final-1124` 기준. 설치·빌드·실행 환경은 아래 1장과 같음.

**2) 원본 데이터 (필요할 때만)** — 저장소에 없음. 김민기 Google Drive `실물테스트_1108/최종_재측정_1124/원본데이터_전체_1216/` (조각 54개 + `00_풀기_안내.txt`, 권한은 김민기에게 요청). 풀어서 나온 `real_logs/`를 저장소 최상위에 두면 `mingi_control/viz/make_report_media.bash`로 보고서 표·그림·영상이 다시 만들어짐. 영상·그림만 필요하면 같은 폴더의 `영상_그림_자료/`.

**3) 현재 확정 상태 (11/25, 시뮬)**
| 항목 | 값 | 근거 |
|---|---|---|
| 리더 강성 (x, y, z) | 531, 180, 837 N/m | MR 하한 K_L ≥ F_dist / e_allow (`mingi_control/stiffness/k_window.py` ④) |
| 팔로워 강성 | 40, 40, 837 N/m | 상한 K_F ≤ 461 (손잡이 마찰 원뿔 36.4 N, MR 12.2.1), 하한 없음 |
| 마찰 보상 | `fric_ff:=true fric_src:=both` | 계획 속도(MR 11.32) + 측정 속도(MR 11.65) |
| 베이스 | `mingi_control/stiffness/run/base_fix_s00575.yaml` (옆 이탈 0.0575 m, 정렬 판정·진행 방향 보정 켬) | 출발 시각 차 0 s, 36/36 합격 |
| 결과 | 손별 수평 내력 ≤ 28.9 N, 리더 오차 ≤ 20 mm, 낙하 없는 런은 내려놓기 모두 성공 | `docs/1124_final/final_check.md` |
| 한계 | 파지 멈춤 각 불량(모서리 접촉)이면 주행 중 낙하 가능 (최종 설계 7회 중 2회) | `docs/1124_final/보고_최종재측정_1124.md` 8장 |

**4) 파일 지도**
| 하는 일 | 파일 |
|---|---|
| 접근·파지 → 토크 전환 | `mingi_control/grasp_sequence.py` |
| 들기 → 주행 → 내려놓기 → 팔 빼기, 리더/팔로워 강성 전달 | `mingi_control/transport_scenario.py` |
| 임피던스 + 중력·영공간·무게·마찰 보상 토크 | `mingi_control/impedance_node.py` (`on_state`) |
| 베이스 (현대 코드 + 추가 파라미터) | `src/coop_carry_bringup/coop_carry_bringup/base_move_node.py`, `base_move_curve_node.py`, `base_curve.py` |
| Gazebo 관절 마찰 | `src/coop_carry_bringup/config/robots.yaml` `joint_friction` → `simulation.py` |
| 강성 계산 (MR 부등식) | `mingi_control/stiffness/k_window.py` |
| 시뮬 1회 실행·묶음 실행 | `mingi_control/stiffness/run/run1.bash`, `queue.bash` (사용법은 파일 머리 주석) |
| 검증표·분석 | `mingi_control/stiffness/final_check.py`, `curve_analysis.py`, `follower_stretch.py` |
| 손 힘·내력 시각화, 그림·영상 | `mingi_control/viz/` (README에 방법 정리) |
| 발표자료 ↔ 코드 | `docs/1124_final/발표자료_코드_대응.md` |

**5) 지켜야 할 것**
- 강성·허용값의 근거는 **Modern Robotics 식만** (문서의 15 N, 이산화 조건 ρ < 1은 MR에 없어 쓰지 않음). 리더는 위치를 지키는 쪽(힘이 주어지고 오차 제한 → 하한), 팔로워는 따라가는 쪽(변위가 주어지고 힘 제한 → 상한).
- 현대 베이스 코드 변경은 **파라미터로만, 기본값 = 기존 동작** 유지.
- 시뮬은 실시간의 3 ~ 13 % → 런당 6 ~ 15분. 프로세스는 `pkill` 말고 PID로 종료, 주행 중 `/robotN/cmd_vel` echo·구독 금지(현대 노드가 구독자 수 검사 → FAULT). 현대 노드 피드백 시간 초과가 벽시계 기준이라 시뮬이 느려지면 FAULT 날 수 있음(다시 돌리면 됨).

**6) 다음 할 일 — 베이스 지령 추종 오차 최적화 → 강성 재설계** (상세 [HANDOFF_베이스오차_강성재설계.md](https://github.com/Mingi1211/Chambit_sim/blob/mingi/final-1124/docs/1124_final/HANDOFF_베이스오차_강성재설계.md))
- 두 베이스 간 오차 Δ(최대 65 mm)는 대부분 **일부러 준 옆 이탈 지령 57.5 mm**. 지령 대비 추종 오차는 −6 ~ +15 mm.
- Δ를 줄이면 팔로워 **상한**이 올라감(팔로워 값 40은 이미 하한 없음). 리더 하한은 베이스 최종 위치 오차가 19 → 0 mm가 돼도 x 531 → 464 (약 13 %)만 내려감 — 리더 외란 69.6 N 중 67 N이 손끝 정지 마찰(보상 0 최악 가정)이기 때문.
- 다시 계산: `cd mingi_control/stiffness && python3 k_window.py --urdf ../../docs/1124_final/robot_description.urdf --delta <Δx> <Δy> --F_s 6.0 4.7 --base_final <최종 오차>` (단위 m, N)
- 새 강성 검증: `run1.bash`로 돌리고 `final_check.py`로 같은 기준(손별 수평 내력 ≤ 36.4 N, 리더 오차 ≤ e_allow, 놓을 때 낙하 ≤ 10 mm) 비교.

---

## 1. 따라하기

### 1-1. 처음 한 번: 설치

```bash
# 코드 + 외부 소스 4개(ai_worker, cyclo_control, robotis_interfaces, realsense-ros — 고정 커밋)
git clone --recurse-submodules git@github.com:Mingi1211/Chambit_sim.git ~/Desktop/Chambit_Sim

# 시스템 패키지 (docker compose 플러그인, Zenoh 통신, Pinocchio)
sudo apt update && sudo apt install -y docker-compose-v2 ros-jazzy-rmw-zenoh-cpp ros-jazzy-pinocchio

# 빌드: 호스트(명령 도구) + Docker 이미지(로봇·Gazebo). 이미지 첫 빌드는 수십 분
cd ~/Desktop/Chambit_Sim && bash scripts/build_host.bash && docker compose -f docker/compose.yaml build
```

> `src/` 아래 코드나 `src/coop_carry_bringup/config/robots.yaml`을 바꾸면 `docker compose ... build`를 다시 한다. `mingi_control/` 파이썬은 빌드 불필요.

### 1-2. 실행: 터미널 4개

**터미널 1 — 시뮬레이션 (GUI)**
```bash
cd ~/Desktop/Chambit_Sim && docker compose -f docker/compose.yaml down && xhost +si:localuser:root && COOP_GUI=true docker compose -f docker/compose.yaml up -d --no-build
```
터미널 1에서 이어서 **현대 베이스 노드** (스워브 주행, 시나리오가 서비스로 시작시킴 — 공통 셸 설정 후):
```bash
ros2 launch coop_carry_bringup base_move.launch.py
```
⚠️ Gazebo 창을 닫으면 시뮬 전체가 종료된다(최소화만).

**터미널 2·3·4 — 공통으로 먼저**: `~/.bashrc`의 다른 ROS 설정과 섞이지 않게 깨끗한 셸 + 현대 환경(Zenoh, domain 71)
```bash
env -i HOME="$HOME" USER="$USER" DISPLAY="$DISPLAY" TERM="$TERM" PATH=/usr/bin:/bin bash --norc
cd ~/Desktop/Chambit_Sim && source scripts/environment.bash && cd mingi_control
```

**터미널 2 — robot1 임피던스 노드**
```bash
python3 impedance_node.py --ros-args -r __ns:=/robot1 -p robot:=robot1 -p "sides:=[r,l]" -p mode:=position
```

**터미널 3 — robot2 임피던스 노드**
```bash
python3 impedance_node.py --ros-args -r __ns:=/robot2 -p robot:=robot2 -p "sides:=[r,l]" -p mode:=position
```

**터미널 4 — 시나리오**
```bash
python3 grasp_sequence.py          # 접근(현대 QP) → 그리퍼 접촉 감지 → 토크(임피던스) 전환
python3 transport_scenario.py      # 들기 → 현대 스워브 2 m → 내려놓기 → 놓기 → 팔 빼기 → 위치 제어 복귀 (끝에 판정 출력)
python3 analyze.py carry $(ls -t ~/impedance_logs/*_carry_box.csv | head -1)   # 단계별 처짐·내력·박스 이동 + 그래프
```

| 확인 | 기준 |
|---|---|
| `grasp_sequence.py` 끝 | `완료: 임피던스로 현재 자세 유지 중`, 4팔 `멈춤 q` 0.75~0.95 |
| 운반 끝 박스 위치 (판정 줄) | 약 (0, 2.0, 0.85) = 옆 받침대 위, 기울기 < 2° |

게인은 `gains.yaml` (= `python3 gain_design.py --urdf control.urdf` 결과, 근거는 [mingi_control/GAIN_RATIONALE.md](mingi_control/GAIN_RATIONALE.md)). 베이스 간 거리 오차 측정: `python3 base_error.py` (박스 없이).

다른 시나리오: `carry_scenario.py`(베이스 고정, 리더만 옆 이동 — 리더–팔로워 내력 비교), 허공 시험 `step.py`(계단 응답), `push.py`(외력), `mode:=gravity`(중력 보상만).

### 1-3. 끝내기·다시 하기
- 노드 종료: 그 터미널에서 `Ctrl + C` (`clear`는 화면만 지움). 어디서 도는지 모르면 `pkill -f "impedance_node.py --ros-args"`
- 처음부터: 터미널 1의 명령(down → up)을 다시, 노드 2개 다시, 터미널 4부터 반복

---

## 2. 내 파트: 하위 제어 구현

### 2-1. 흐름

```
[현대] Cyclo QP 위치 제어로 손잡이 앞까지 접근 (mode:=position, 팔은 위치 서보)
   ↓ grasp_sequence: 그리퍼 닫기 → 손가락이 닫힘 위치 전에 멈추면 "접촉"(센서 없이)
[김민기] mode:=task 전환 — 그 순간 자세를 목표로 토크 제어
   ↓ 무게 피드포워드 → 들기 → 베이스 이동(리더–팔로워) → 내려놓기 → 놓기
[현대] mode:=position 복귀
```

토크 경로: `impedance_node`(PC) → `/sim/<robot>/effort` → Gazebo 플러그인이 관절에 **힘(JointForceCmd)** 으로 인가. 0.1 s 끊기면 그 자세로 위치 고정(안전).

### 2-2. 이론 → 코드 (`mingi_control/impedance_node.py`)

근거: 「작업공간 임피던스 제어 PD gain 설정」(문서 #1~#13), Modern Robotics(MR), Khatib(1987). 코드의 `# [문서 #n]` 주석이 아래 표와 대응.

| 문서 | 식 | 줄 | 뜻 |
|---|---|---|---|
| #12 · MR 8.3 | g(q) = RNEA(q, 0, 0) | 223 | 자세마다 팔 무게를 지탱하는 토크 → τ에 **+g** (중력 보상) |
| #1 · MR 8.6 | M 대칭화, J = 팔 7축(리프트 제외) | 227, 249 | crba는 위 삼각만 채움, J는 base_link 축 6×7 |
| #1 · Khatib | Λ = (J M⁻¹ Jᵀ)⁻¹ | 253 | 손에서 본 유효 질량 |
| #4 | e = [p_d − p ; log3(R_d Rᵀ)], ė = V_d − J q̇ | 254 | 위치·자세 오차 |
| #5 · MR 11.2 | D = 2ζ√(Λ_ii K_ii), ζ = 1 | 258, 262 | 축마다 임계감쇠, Λ가 자세마다 바뀌어 매 주기 재계산 |
| #8 | K_ii ≤ Λ_ii ω_max², D_ii ≤ 2Λ_ii/T | 260, 263 | 이산 시간 안정 조건(실측 루프 주기 T) |
| #2 · MR 11.7.1 | F_cmd = K e + D ė, τ_task = Jᵀ F_cmd | 266 | 손에 스프링·댐퍼 → 관절 토크(MR 5.2 τ = JᵀF) |
| #3 · Khatib | J̄ᵀ = Λ J M⁻¹, N_T = I − Jᵀ J̄ᵀ, τ0 = K_q(q_nom − q) − D_q q̇ | 244, 269 | 7축의 남는 1자유도(팔꿈치) 자세 유지·관절 한계 회피, 손에는 영향 없음 |
| #9 | τ += J_vᵀ[0, 0, m g/2]ᵀ (램프) | 279 | 박스 무게 미리 보상 → K_z는 추정 오차만 |
| #2 | τ_cmd = τ_task + g + τ_null (+ff), 포화 | 283 | 최종 토크 |
| #11 | F̂_ext = Λë + Dė + Ke | 295 | 센서 없는 외력 지표(로그) |
| #7 | 리더 K = (500, 500, 400), 팔로워 (40, 40, 400) N/m, K_rot 5 — `gains.yaml` | 114 | 값마다 사양→식→값: [GAIN_RATIONALE.md](mingi_control/GAIN_RATIONALE.md) |

적분항 없음(#13). 문서에 없는 제어 방법은 쓰지 않음. 게인 범위는 `gain_design.py`(#5~#9), 식 검증은 `check_theory.py`(T3 영공간, T6 문서 예제).

### 2-3. 결과 (2026-11-04)

| 항목 | 예측(이론) | 측정 |
|---|---|---|
| 박스 무게 처짐 e = F/K (#4) | 4.9 mm | 3~4.5 mm |
| 무게 피드포워드 후 (#9) | ≈ 0 | 0.1 mm |
| 계단 응답 오버슈트 (#5, ζ=1) | ≈ 0 | 0.0 % |
| 리더 옆 이동 시 박스 추종 (#7) | 3.6 cm | 3.1 cm |
| 팔로워 내력: 부드러움 vs 단단함 (#7) | 부드러움 < 단단함 | 5.3 N < 8.7 N |
| 영공간 간섭 T3 (#3) | < 1e-9 | 2.9e-11 |
| 문서 예제 T6 (#6) | K 1000, D 126.5, Tₛ 0.37 s | 동일 |
| **전체 운반 (11/5, 현대 스워브·고정 구속 없음·쥐는 힘 0.88 N·m)** | 받침대 (0, 2.0, 0.85), 기울기 < 2° | **(−0.026, 1.982, 0.850), 기울기 0.0° (운반 중 최대 0.4°)** |
| 피드포워드 전 z 처짐 (K_z 400) | F/K = 4.905/400 = 12.3 mm | 12.2 mm |
| 베이스 이동 중 손 수평 내력 | ≤ 15 N | 최대 4.1 N |

### 2-4. 파일

| 파일 | 역할 |
|---|---|
| `mingi_control/impedance_node.py` | 토크 제어 노드 (mode position / gravity / task, 그리퍼 명령, 리더·팔로워, 실물 전류 출력 `output:=dxl`) |
| `mingi_control/grasp_sequence.py` | 접근 → 그리퍼 접촉 감지 → task 전환 |
| `mingi_control/transport_scenario.py` | 들기 → 베이스 이동(팔로워 지연) → 내려놓기 → 놓기 |
| `mingi_control/carry_scenario.py` | 베이스 고정, 리더–팔로워 내력 비교 |
| `mingi_control/analyze.py` · `gain_design.py` · `check_theory.py` · `push.py` · `step.py` | 분석·게인 설계·식 검증·외력·계단 시험 |
| `mingi_control/real/`, `calib_kt.py`, `motor_params.yaml` | 실물 DYNAMIXEL 전류 모드(코드만, **실물 미검증**, 값 비면 실행 거부) |
| `src/coop_carry_hardware/src/gazebo_joint_actuator.cpp` | Gazebo 플러그인: 토크·그리퍼 위치·베이스 목표 입력 추가 |
| `src/coop_carry_bringup/.../simulation.py`, `model_factory.py`, `config/robots.yaml` | `control_mode: effort`일 때만: 물리 1 ms, 상태 500 Hz, 박스·손잡이·받침대, 그리퍼 effort 한계, 베이스 슬라이드 관절 |

`control_mode: position`이면 현대 원본 동작 그대로.

---

## 3. 트러블슈팅

| 증상 | 원인 | 해결 |
|---|---|---|
| `docker compose`가 help만 출력 | compose 플러그인 없음 | `sudo apt install docker-compose-v2` |
| `librmw_zenoh_cpp.so` 없음 | 호스트에 Zenoh RMW 미설치 | `sudo apt install ros-jazzy-rmw-zenoh-cpp` |
| `No module named 'pinocchio'` / 노드 0개로 보임 | 깨끗한 셸·`environment.bash` 생략 → 다른 ROS 설정(domain, RMW) | 1-2 공통 명령 먼저 |
| `--status`가 `waiting or disconnected` | Gazebo만 재시작되고 로봇은 옛 월드에 연결 | 전체 down → up |
| 노드가 "하나여야/0개" 에러, Ctrl+C 안 먹음 | 닫은 창에 노드가 남아 있음 | `pkill -f "impedance_node.py --ros-args"` |
| 토크 전환 시 손목 11~13° 떨림, 12.3 Hz 진동 | 관성 작은 손목에 고정 게인 과대(D·dt/M > 1) + 물리 10 ms 지연 | 물리 1 ms, 축별 ωn·D 상한(#8), 영공간 게인 관절 관성 비례 |
| 놓은 뒤·특이 자세에서 57 Hz 떨림 | 시뮬에 없는 모터 관성(armature)을 모델에 넣어 D 과대 | 시뮬은 armature 0(모델=플랜트), 실물에서만 사용 |
| 손 위치 일정한데 팔꿈치가 처짐 | 7축의 영공간(팔꿈치)은 τ0로만 버팀 | 영공간 게인 관절 관성 비례(#3, #5) |
| 박스가 전혀 안 들림, 시뮬이 굳은 듯 | 그리퍼 effort 1000 → 손잡이에 파고들어 접촉 계산 폭주, **RTF 0.007** | 물리 모델 그리퍼 effort 한계 (현재 0.88 N·m, 아래) |
| 그리퍼가 q ≈ 0.53에서 멈추고 운반 중 박스 낙하 | 손잡이와 손가락 닫힘 중심이 어긋나 한쪽만 닿음 | grasp_sequence 정렬 수정(접촉 q 0.84~0.93) |
| 들기·이동 시 한 손이 막혀 전체가 안 움직임 | 관절 가동 한계에 붙음 → 박스로 묶인 닫힌 고리 전체 잠김 | 영공간 자세 목표를 한계 9° 안쪽(#3), 한계 근접 경고 |
| 베이스가 2 m 대신 0.65~0.72 m만 감 (박스 유무 무관) | 스워브 제어기는 조향이 이동 방향에 정렬될 때까지 구동을 막는데(정지 시 0.01 rad), 10초 속도 패턴은 시작과 동시에 흘러 정렬 시간(≈5.8 s)만큼 명령 거리 손실 | `base_move_node`에 정렬 단계 추가: 작은 속도로 방향만 주고 두 로봇 차체가 실제로 움직이면 공통 10초 패턴 시작 → 1.98 / 2.03 m |
| 파지하면 RTF 0.01 → 베이스 노드가 피드백 끊김으로 출발 거부 | 그리퍼 effort 100으로 손잡이를 계속 조여 메시 접촉 계산 폭주 | 쥐는 힘을 역학으로 설계(gain_design ⑨, 0.88 N·m) → 쥔 상태 RTF 0.17 |
| 쥐는 힘을 낮췄더니 4손 모두 끝까지 닫힘 | 시뮬 mimic 관절(2·3·4)도 같은 effort 한계 → 손잡이에 밀려 접힘 (실물은 강체 링크) | 한계는 구동 관절(joint1)에만 |
| 토크 모드 전환 직후 팔이 처지며 토크 한계 (100 Hz, K 3000) | 축별 Λ 근사로는 손목 관절 모드를 못 봄: 실제 최고 모드 95 rad/s > 62.8 | 이산 폐루프 ρ(Φ) < 1로 재설계(K_L 500). 시뮬은 armature가 없어 100 Hz 불안정 → 500 Hz에서 검증 |
| 놓은 뒤 task 모드 떨림 | 박스 질량이 빠지며 손목 불안정 — **원인 분석 중** | 놓으면 위치 제어 복귀 |
| 화면 동작이 느림 | 두 로봇 1 ms 물리로 RTF ≈ 0.3 | 결과엔 영향 없음, 기다리면 됨 |

남은 과제: T12(중력만)·T4(외력) 재측정, 정착 시간은 시뮬 시간(/clock) 기준 분석, 중력 모델 오차 2~5 mm 원인, 실물 전류 모드 검증.
