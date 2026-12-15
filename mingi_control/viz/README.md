# 손끝 힘 시각화 (RViz) + VLA 입력 토픽 (11/22, 김민기)

손목 F/T로 각 손이 박스에 주는 힘과 박스 내력을 실시간으로 보이고, 같은 값을 토픽으로 내보낸다.

## 무엇을 하나
| 단계 | 내용 |
|---|---|
| 센서 | 손목–그리퍼 고정 관절 `gripper_{r,l}_joint`에 Gazebo force_torque 센서 (`simulation.py`, effort 모드) → `/sim/robotN/ft_{r,l}` |
| 그리퍼 무게 제거 | 정지(준정적) 힘 평형: 손 → 박스 힘 f = F_s + m_g·g, 모멘트 τ = T_s + r_c × m_g·g (m_g, r_c = URDF 그리퍼 링크) |
| 박스 내력 | 손 4개 렌치 h, 박스 기준점 = 손 위치 평균, grasp matrix G → 박스 합 렌치 Gh, 내력 (I − G†G)h (Liu et al., 노션의 −G†h_o) |
| 표시 | RViz: 파랑 = 손 힘, 빨강 = 내력, 로봇 번호와 손 힘 크기(예: `R1:7.6N`), 네 손을 잇는 선. 화살표·숫자는 1 s 지수 평균(표시만, 토픽은 원신호) |

## 실행
시뮬과 파지(README 1장: impedance_node 두 개 + `grasp_sequence.py`)를 띄운 뒤, 깨끗한 셸에서:
```bash
bash mingi_control/viz/run_viz.bash
```
(`hand_wrench_node.py` + `rviz2 -d hand_wrench.rviz`. 로봇 모델의 머리 카메라 메시 하나는 컨테이너 경로라 안 보임 — 팔·손 표시에는 영향 없음)

## 토픽 (VLA 입력용)
| 토픽 | 형식 | 내용 |
|---|---|---|
| `/robotN/hand_wrench_{r,l}` | WrenchStamped | 손 → 박스 렌치, 그리퍼 좌표 |
| `/coop/hand_state` | Float64MultiArray (40) | [손 4개 × (f 3, τ 3), 월드] 24 + [손 4개 내력 f_int 3] 12 + [‖f_int‖] 4. 순서 robot1_r, robot1_l, robot2_r, robot2_l |
| `/coop/hand_markers` | MarkerArray | RViz 표시용 |

## 확인 결과 (`real_logs/1122_handforce/`)
- 손에 아무것도 없을 때 손 힘 ≈ 0.01 N (그리퍼 무게 4.1 N이 빠짐)
- 박스(2 kg)를 잡고 있을 때 네 손이 위로 받치는 힘의 합 19.56 N (1 s 평균) = 박스 무게 19.6 N
- 내력 손당 약 10 N (1 s 평균), 임피던스 전환 순간 최대 380 N
- 파지 중 손 힘이 약 12 Hz(벽시계)로 떨림 — 11/17 임피던스 감쇠항 떨림과 같은 현상으로 추정, 미확인

## 한계
- 그리퍼 무게 보정은 정지 평형 기준 (빠른 가감속 중에는 관성력 몫이 섞임)
- 박스 자체는 Gazebo에만 있어 RViz에 그리지 않음 (손 위치만 사용)
- 실물에는 손목 F/T가 없음 → 실물에서는 관절 전류(토크) 기반 추정으로 바꿔야 함

## 비교 GIF (11/23)
- `hand_wrench_rec.rviz`: 녹화용 시점 (곡선 주행 2 m가 화면에 들어오게)
- `compare_gif.py`: 두 런을 나란히 — 위 RViz 녹화, 아래 같은 시뮬 시각의 손 내력(4손 × 1 s 중앙값), `--drop`으로 박스 낙하 뒤 회색 처리. 사용법은 `../stiffness/README.md`

## 그림·GIF·영상 만드는 방법 전체 (11/25 최종 보고 기준)
모든 명령은 `make_report_media.bash`에 실제 쓴 그대로 모아 둠 (`bash make_report_media.bash [표|그림|gif|영상|전부]`). 원본 런 데이터 `real_logs/1124_final/`이 있어야 함 (저장소에 없음).

| 결과물 | 스크립트 | 방법 |
|---|---|---|
| 검증표 `final_check.md` | `../stiffness/final_check.py` | 런마다 베이스 합격, 손별 수평 내력 1 s 이동 중앙값 최대 (주행 1 s 전부터 계산해 창이 늘 꽉 차게), 리더 손 오차, 놓을 때 낙하, 파지 멈춤 각 |
| 개발 과정 표 `final_table.md` | `../stiffness/final_table.py` | 조건별 묶음 통계 |
| 강성 계산 `k_window.txt` | `../stiffness/k_window.py` | 손끝 마찰 → 마찰 원뿔 → 팔로워 상한 → 리더 하한 (MR 식) |
| 베이스 수정 전·후 그림 | `../stiffness/plot_curve.py base` | 두 베이스 Gazebo 자세(`_base.csv`)로 패턴 시뮬 시간 대비 Δx·Δy, 출발 시각 |
| 손 내력 비교 그림 | `../stiffness/plot_curve.py force` | `/coop/hand_state` 4손 내력 중앙값의 1 s 이동 중앙값, 회색 = 주행 구간 |
| 떨림 스펙트럼 | `../stiffness/hand_spectrum.py` | F/T 원신호 σ(MAD = 1.4826·MAD), 10σ 넘는 스파이크 비율 |
| 비교 GIF (`gif_final_*.gif` 등) | `compare_gif.py` | 위: 두 런의 RViz 녹화(`hand_wrench_rec.rviz`, 파랑 = 손 힘, 빨강 = 내력) 나란히, 아래: 같은 시뮬 시각의 손 내력 그래프. 시간축은 베이스 패턴의 시뮬 시간으로 맞춤 |
| Gazebo 주행 구간 클립 (`gazebo_*.mp4/.gif`) | ffmpeg (`make_report_media.bash` `gz_clip`) | 주행 구간만 녹화된 `_raw.mp4`를 20 s로 압축, 제목 자막(drawtext), GIF는 팔레트 96색 |
| 풀 구현 영상 (`final_full_*.mp4`, `final_curve_drive_*.mp4`) | `full_video.py` | 아래 |
| 팔로워 확대 영상 (`*_zoom.mp4`) | `zoom_box.py` | 박스(주황) 색 화소 중앙값을 0.9 s 이동 평균으로 따라가며 오른쪽(팔로워)을 2배 확대 |
| 팔로워 손 뻗음 수치 | `../stiffness/follower_stretch.py` | impedance_node 기록의 손 x(상대 로봇 방향)를 출발 전 5 s 중앙값과 비교 |

### 풀 구현 영상 만드는 과정
1. **녹화** — `../stiffness/run/run1.bash`를 `FULLREC=1`로 실행: 파지 시작부터 정리까지 Gazebo 창을 ffmpeg x11grab(10 fps, 커서 제외)으로 녹화(`_full_raw.mp4`)하고, `run/clock_log.py`가 `/clock`으로 벽시계↔시뮬 시간을 0.2 s마다 기록(`_clock.csv`).
   - 카메라: `CAM="position: {...}, orientation: {...}"` 고정 시점 (예: 직선 옆 시점 `fullrec.bash`), `CAMFOLLOW=<모델> CAMOFF="x: .., y: .., z: .."` 따라가는 시점 (`fullrec_follow.bash` 팔로워 뒤, `fullrec_top.bash` 박스 위, `fullrec_r2close.bash` r2 근접). Gazebo GUI는 follow를 켜면 오프셋이 초기화돼서 **follow 먼저 → offset**.
2. **시뮬 시간으로 다시 맞춤** — `full_video.py`: 프레임마다 시뮬 시간을 `_clock.csv`로 보간, 단계 시각은 `_grasp.log`(파지 단계)·`_events.csv`(운반 단계)·`_status.jsonl`(베이스 MOVING)에서 읽음. 단계별 배속(시뮬 시간 기준)으로 출력 프레임을 고름: 들기·주행·내려놓기·그리퍼 열기 ×0.5, 나머지 ×2. `--only "베이스 주행"`이면 그 단계만.
3. **자막** — 오른쪽 위에 단계 이름(한국어)과 배속. 힘 시각화는 넣지 않음.
4. **인코딩** — H.264 Main 프로파일, yuv420p, faststart (High 프로파일은 일부 미리보기에서 검은 화면).
