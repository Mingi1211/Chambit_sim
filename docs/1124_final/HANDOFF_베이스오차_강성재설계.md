# 베이스 오차 최적화 → 강성 재설계 인수인계 (김민기, 12/16)

브랜치 `mingi/final-1124`. 최종 보고·검증표는 같은 폴더 `보고_최종재측정_1124.md`, `final_check.md`, `k_window.txt`.
영상·그림은 Drive `실물테스트_1108/최종_재측정_1124/영상_그림_자료/`. 원본 런 데이터(472 MB)는 저장소에 없음 → 필요하면 요청.

## 1. 현재 설계 (MR 식만)
| | 식 | 입력 (실측) | 값 |
|---|---|---|---|
| 허용 내력 | 손잡이 마찰 원뿔 F_cone = μ(2N + mg/4) (MR 12.2.1) | N 15.7 N, μ 1 | 36.4 N |
| 팔로워 상한 | √((F_s,x + K_F Δx)² + (F_s,y + K_F Δy)²) ≤ F_cone | Δ = 곡선 주행 중 두 베이스 간 오차 최대 (65.0 / 1.7 mm), F_s = 보상 후 정지 중 남는 내력 (6.0 / 4.7 N) | K_F ≤ 461 → **40** 사용 (하한 없음) |
| 리더 하한 | K_L ≥ F_dist / e_allow (MR (11.64) e = F/K) | F_dist = 손끝 정지 마찰 \|J̄ᵀ\|b_static (67.0 / 32.5 / 8.4 N) + K_F Δ, e_allow = 받침대 반폭 − 베이스 최종 위치 오차 (19 mm), z = 1 cm | **(531, 180, 837)** |

## 2. 베이스 오차가 강성에 들어가는 곳 — 먼저 알아둘 것
- **Δ (두 베이스 간 오차)는 대부분 지령값**: 시뮬에서 `side_offset: 0.0575` (`mingi_control/stiffness/run/base_fix_s00575.yaml`)으로 로봇1을 일부러 옆으로 57.5 mm 이탈시킴 (= 1주차 실물 두 베이스 거리 오차). 실측 Δx 52 ~ 72 mm 중 지령 대비 추종 오차는 −6 ~ +15 mm. 지령 대비 추종 오차를 줄여도 Δ는 지령만큼 남음.
- **Δ를 줄이면 팔로워 상한이 올라감 (더 단단하게 해도 됨)**, 팔로워 값을 낮추는 근거는 아님 — 팔로워는 하한이 없어 지금도 40.
- **리더 하한에서 베이스 오차는 두 군데**:
  - e_allow의 "베이스 최종 위치 오차" (19 mm) → 줄이면 e_allow가 커져 K_L이 작아짐
  - F_dist의 K_F Δ 항 (2.6 N, 전체 69.6 N의 4 %) → 영향 작음
  - **지배항은 정지 마찰 67 N (96 %)** — 멈춰 있으면 보상이 0이라는 최악 가정
- `k_window.py`로 계산한 리더 하한 (K_F 40, 나머지 같음):

| 베이스 최종 오차 | K_L x / y (z 837 고정) |
|---|---|
| 19 mm (현재) | 531 / 180 |
| 10 mm | 497 / 171 |
| 5 mm | 480 / 167 |
| 0 mm | 464 / 163 |
| Δ → 0 (최종 오차 19 mm) | 511 / 180 |

→ 베이스 오차만으로 리더를 줄일 수 있는 폭은 최대 약 13 %. 더 크게 줄이려면 F_dist(정지 마찰 최악값) 쪽 근거를 바꿔야 함 (예: 정지 상태 마찰 보상을 MR (11.65) 측정 속도 + 계획 속도로 하는 지금 방식에서 남는 마찰 F_s를 실측해 최악값 대신 쓰는 것 — 이 경우도 MR 식 안에서 근거를 세울 것).

## 3. 다시 계산하는 법
```bash
cd mingi_control/stiffness
source ../../scripts/environment.bash
# Δx Δy [m], F_s x y [N], 베이스 최종 오차 [m]
python3 k_window.py --urdf ../../docs/1124_final/robot_description.urdf \
    --delta 0.0650 0.0017 --F_s 6.0 4.7 --base_final 0.019 --K_F 40
```
- 출력 ① 손끝 마찰 ② 마찰 원뿔 ③ 팔로워 상한 ④ 리더 하한 (`k_window.txt`와 같은 형식)
- URDF는 `docs/1124_final/robot_description.urdf` (11/8 로봇 robot_description 덤프, `real_logs/`와 같은 파일)

## 4. 베이스 오차 측정·검증 도구
| 파일 | 내용 |
|---|---|
| `src/coop_carry_bringup/coop_carry_bringup/base_move_node.py` | 현대 베이스 노드 + 수정 파라미터 (`align_mode`, `start_floor`, `track_feedback`·`track_kp` = MR (11.17) 진행 방향 추종, `lag_limit`). 자세한 내용 `BASE_FIX_현대공유.md` |
| `mingi_control/stiffness/run/base_fix_*.yaml` | 옆 이탈 0.0575 / 0.2 / 0 m 설정 |
| `mingi_control/stiffness/curve_analysis.py` `base_check()` | 출발 시각 차, Δx·Δy 최대, 최종 위치 오차, 합격 판정 |
| `mingi_control/stiffness/run/run1.bash`, `queue.bash` | 시뮬 1회 (파지 → 운반 → 정리) 실행·기록. 사용법은 파일 머리 주석 |
| `mingi_control/stiffness/final_check.py` | 강성 검증표 (내력 ≤ 36.4 N, 리더 오차, 놓을 때 낙하, 파지 멈춤 각) |

## 5. 주의
- 시뮬 RTF 3 ~ 13 % → 런당 6 ~ 15분. `pkill` 쓰지 말고 PID로 종료, 주행 중 `/robotN/cmd_vel` echo 금지 (현대 노드가 구독자 수 검사 → FAULT).
- 현대 베이스 노드의 피드백 수신 시간 초과가 벽시계 기준 → 시뮬이 느려지면 FAULT 날 수 있음 (그냥 다시 돌리면 됨).
- 파지 멈춤 각이 0.855에서 벗어나면 (모서리 접촉) 주행 중 낙하 가능 — 강성과 무관한 파지 한계 (`보고_최종재측정_1124.md` 8장).
- 새 강성으로 검증할 때는 `final_check.py` 기준(손별 수평 내력 1 s 중앙값 ≤ 36.4 N, 리더 오차 ≤ e_allow, 놓을 때 낙하 ≤ 10 mm)을 그대로 쓰면 지금 결과와 비교 가능.
