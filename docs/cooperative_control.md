# 두 베이스 협조 주행 실험

이 실험은 Chambit_sim `mingi/final-1124`의 `e09a735`에서 분기한 `feature/base-cooperative-control`을 기준으로 한다. ROS 2 Jazzy, Gazebo Harmonic과 Zenoh를 사용한다. 실물 명령 경로는 없다. 실행 시 시뮬레이션 도메인 71과 GZ 파티션 internship_dual을 전용으로 쓴다.

## 준비

저장소 최상위에서 실행한다. 서로 다른 실험은 동시에 실행하지 않는다.

```bash
git submodule update --init
bash scripts/build_host.bash
docker build -t carry1215:sim -f docker/Dockerfile .
unset ZENOH_CONFIG_OVERRIDE ZENOH_SESSION_CONFIG_URI
source scripts/environment.bash
python3 -m pytest -q src/coop_carry_bringup/test
```

기존 직선과 곡선 launch의 기본 동작은 유지한다. 베이스 노드만 직접 실행하려면 아래 중 하나를 선택한다.

```bash
ros2 launch coop_carry_bringup base_move.launch.py
ros2 launch coop_carry_bringup base_move_curve.launch.py
ros2 launch coop_carry_bringup base_move.launch.py control_mode:=open_loop
ros2 launch coop_carry_bringup base_move.launch.py control_mode:=tangent
ros2 launch coop_carry_bringup base_move.launch.py control_mode:=closed_loop
```

`mode:=mock`은 ROS 서비스와 가상 기구학만 시험한다. `trace_path:=/tmp/my_trial.csv`를 추가하면 새 파일에 기록한다. 기존 파일은 덮어쓰지 않는다. `params:=/절대경로/설정.yaml`로 base_move.yaml과 base_cooperative.yaml 위에 ROS 파라미터를 덮어쓸 수 있다. 예를 들어 월드 중심 (0, 2)와 초기 공동 방위에서 +0.1 rad를 목표로 줄 때 아래와 같이 쓴다. 각속도와 거리의 합성 속도 상한을 넘으면 시간을 늘린다.

```yaml
carry_base_move:
  ros__parameters:
    absolute_center: true
    goal_x: 0.0
    goal_y: 2.0
    target_yaw_delta: 0.1
    duration: 12.0
```

파지 전후 시나리오와 분리해 베이스만 수동 시험할 경우 Gazebo와 로봇 두 대를 먼저 실행하고 다른 터미널에서 같은 환경을 불러온 뒤 다음 명령을 사용한다. 아래 lift 허가는 박스를 잡지 않은 가상 시험 전용이다.

```bash
ros2 topic pub --once --qos-durability transient_local /carry/lift_done std_msgs/msg/Bool '{data: true}'
ros2 service call /carry/start_base_move std_srvs/srv/Trigger '{}'
ros2 service call /carry/get_base_move_status std_srvs/srv/Trigger '{}'
# 중단할 때
ros2 service call /carry/stop_base_move std_srvs/srv/Trigger '{}'
# 다음 회차 전 초기화
ros2 topic pub --once --qos-durability transient_local /carry/lift_done std_msgs/msg/Bool '{data: false}'
ros2 service call /carry/reset_base_move std_srvs/srv/Trigger '{}'
```

## 전체 실험 자동 실행

위의 수동 실행과 별개다. 실험마다 새 경로를 지정한다. 각 명령이 전용 Docker 프로젝트 carry1215를 시작하고 종료한다. 기존 실험 폴더와 다른 프로젝트의 컨테이너는 지우지 않는다. `empty`는 박스와 접촉하지 않고 두 베이스만 주행한다. 박스와 받침대가 월드에는 남아 있다. `carry`는 기존 파지 → 무게 보상 → 5 cm 들어올림 → 베이스 → 내려놓기 → 팔 빼기를 실행한다. `turn`은 파지 없이 중심 기준 +15° 회전한다.

```bash
out="$HOME/base_trials_$(date +%Y%m%d_%H%M%S)"
for kind in empty carry; do
  for i in 1 2 3; do
    for mode in open_loop closed_loop; do
      bash scripts/compare_run.bash "$mode" "$kind" "$out/${kind}_${mode}_$i"
    done
  done
done
bash scripts/compare_run.bash tangent empty "$out/empty_tangent_1"
bash scripts/compare_run.bash open_loop turn "$out/turn_open_loop_1"
bash scripts/compare_run.bash closed_loop turn "$out/turn_closed_loop_1"
python3 mingi_control/stiffness/base_control_analysis.py "$out"
python3 scripts/kinematic_check.py "$out/kinematics"
```

분석에는 NumPy, Matplotlib이 필요하다. 파지 시 기존 Pinocchio와 ROS 메시지를 사용한다. 명목 시간을 바꾼 실험은 별도 상위 폴더를 사용하고 분석기에 `--duration`을 지정한다.

## 설계 근거

- `base_sequence.py`가 기존 승인, 시계, 통신, 정지 감시를 담당한다. `cooperative_node.py`는 기존 노드를 상속하고 명령 소유권, 하드웨어와 서비스 검사를 그대로 사용한다. `base_interface.py`가 동일 Gazebo 시각의 두 측정값을 찾을 수 있게 데이터를 보관한다. `/sim/robotN/base_odometry`의 pose는 월드 기준, twist는 차체 기준이다. 이는 시뮬레이터의 차체 상태로 실물 바퀴 적분 오차를 포함하지 않는다.
- 조향 전 실측 자세를 기준으로 저장한다. 역구동을 고려해 바퀴 방향 오차를 π 주기로 접는다. 6개가 0.02 rad 미만을 0.2 s 유지한 후 10초 궤적을 시작한다. 15초 안에 정렬하지 못하면 정지한다. 벽시계 50 Hz 감시를 유지하되 같은 시각의 두 베이스 측정이 새로 들어올 때만 제어량을 갱신한다. 동기 표본이 0.12 s 이상 지연되거나 측정 간격이 한계를 넘으면 정지한다.
- 개루프 비교군은 5차 시간 스케일링과 초기 yaw를 사용한다. 회전은 가상 강체의 목표 접선 속도와 목표 yaw로 계산한다. tangent는 진행 방향만 보정한다. 세 실험은 출발 최저 속도, 조향 판정, 시계와 제한을 공유한다. 원본 legacy와 실험용 개루프는 정렬과 종료 감시 조건이 다르다.
- `cooperative_control.py`는 두 위치의 평균 c, 초기 대비 두 yaw 변화의 원형 평균 ψ를 사용한다. s=10τ³−15τ⁴+6τ⁵, τ=clip(t/T,0,1)로 목표를 보간한다. v_c=v_d+k_c(c_d−c), ω_c=ω_d+k_yaw wrap(ψ_d−ψ)다.
- r=R₁ᵀ(p₂−p₁), e_r=r−r₀, e_θ=wrap(θ₂−θ₁−θ₁₂,₀). ω₁,₂=ω_c±k_θ e_θ/2. 미분하면 ṙ=R₁ᵀ(v₂−v₁)−ω₁Sr가 된다. S는 +90° 회전이다. Δv=R₁(ω₁Sr−k_r e_r)를 두고 v₁,₂=v_c∓Δv/2로 배분하면 이상적인 추종에서 ė_r=−k_r e_r, ė_θ=−k_θ e_θ다. 게인 네 개는 1/s로 시작하며 이상적인 시정수는 1초다. 직선에서 동일 게인이면 순수 병진 오차 보정은 두 개의 개별 위치 P 제어와 같을 수 있다.
- 저속 조향 지연을 줄이기 위해 직선 구간 측면 명령을 전진 속도 × tan(0.065)로 제한한다. 이 값은 주행 중 정렬 기준 0.1 rad보다 작게 잡았다. 10초 이후에는 측면 제한을 해제한다. 두 베이스 명령에 같은 배율을 적용해 0.4 m/s, 0.35 rad/s를 지킨다. 이전 명령에서 목표 명령까지 공통 비율로 보간해 변화율을 0.5 m/s² 및 0.5 rad/s²로 제한한다. 실제 가속도는 구동 지연과 접촉 때문에 명령 제한과 다를 수 있다. 포화, 조향 정렬, 시간 지연, 접촉이 있는 실제 시스템의 안정성은 이 유도로 보장되지 않는다.
- 폐루프는 각 베이스 및 상대 위치 오차 1 cm, 각 베이스 및 상대 yaw 오차 약 1° 이내에서 감속하고 실제 차체와 바퀴가 0.5 시뮬 초간 정지해야 완료한다. 오차가 다시 커지면 보정을 재개한다. 8초의 추가 시간 안에 완료하지 못하면 FAULT로 정지한다. 개루프와 tangent는 패턴 종료 후 이동·정지만 확인한다. `at_goal`과 `done`을 구분한다.

## README 비교표 재현 기준

오른손 방위를 변경한 직선 운반 실험에서 개루프 2·3·4회차와 폐루프 2·3·7회차를 사용했다. 열린 그리퍼를 접촉으로 판정한 예비 실험 2회와 파지 단계에서 중단된 3회는 제외했다. 두 조건 모두 내려놓기 판정을 통과한 회차를 포함했다. 개루프는 정지하면 완료되므로 목표 허용 오차를 벗어난 회차도 포함한다.

- 로봇별 위치 RMSE는 `control.csv`에서 각 로봇의 실측 위치와 같은 시각의 목표 위치 차이로 계산한다. 0~10초를 20 ms 간격으로 보간하고, 각 시점의 x 오차 제곱과 y 오차 제곱을 합한 뒤 시간 평균의 제곱근을 구한다. 로봇 1은 `q0,q1`과 `goal0,goal1`, 로봇 2는 `q3,q4`와 `goal3,goal4`를 비교한다.
- 나머지 세 지표는 `analysis/metrics.csv`의 `rel_rmse_mm`, `force_peak_N`, `force_median_N`이다. 각 열을 제어 방식별로 평균한다. 원본 로그는 저장소에 포함하지 않는다.

## 데이터 해석

- `control.csv`의 q, goal, cmd, ff, fb, vel은 로봇 1과 2 순서로 x, y, yaw 또는 vx, vy, ω가 이어진다. q00~q05는 정렬 전 초기 자세다. ec는 목표−측정, er은 Robot 1 기준 현재−초기다. ff와 fb는 제한 전, cmd는 제한 후 월드 기준 명령이다. scale과 rate는 공통 속도 및 변화율 제한 계수다. elapsed가 음수면 정렬 중이다.
- `samples.csv`는 네 손목 원본 시각과 두 관절 시각, 월드 Wrench 24개, 내력 성분 12개, 네 팔 관절각 28개를 기록한다. 순서는 1R, 1L, 2R, 2L이다. 손목 F/T에서 중력을 보정하고 준정적으로 추정한 h에 (I−G†G)를 적용한다. 가감속 관성, TF 지연이 남을 수 있다. 임피던스 목표 힘이나 직접 접촉력과 구분한다.
- `analysis/metrics.csv`는 주행 시작부터 10초까지 20 ms 공통 격자로 계산한다. 종료 오차와 추가 정착 구간은 별도다. 최종 위치는 두 베이스 중 큰 오차다. 손 내력은 시각 차 20 ms 이내의 측정을 사용하며 주행 전 1초도 포함해 손별 수평 크기의 후행 1초 중앙값을 계산한다. 네 손 중 최대값, 전체 중앙값, 한 손이라도 36.4 N을 넘는 시간을 기록한다. 이 기준은 팀 설계의 비교 기준이다. 원본 최대값도 별도 기록한다. 팔 관절 이동량은 20 ms 격자에 보간한 28개 관절의 절대 변화량 합이다.
- 박스는 기존 gz model 측정의 수신 시각을 제어 로그로 보간하므로 동기화 오차가 있다. 팔을 뺀 뒤 받침대 도달, 낙하·끌림 1 cm 미만, 최종 기울기 2° 미만 여부는 기존 시나리오가 판정한다. `summary.csv`의 평균과 표본 표준편차는 지표별 유효 횟수와 함께 확인한다. 누락·실패는 0으로 치환하지 않는다.
- 별도 `kinematics`는 4~5초 Robot 2 응답 저하를 가정한 수치 적분이다. Gazebo 결과에 포함하지 않는다.
