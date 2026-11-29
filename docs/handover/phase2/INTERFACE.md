# 담당 A와 B 접점

소스 기준은 `work/diag2/combo/pkg_h4_combo`; 1단계는 기존 handover의 기준 소스를 따른다. 아래 구조체는 합의를 위한 제안이고 현재 C++ 구현이 아니다.

장애물 한 행은 `[s_start, s_end, d_lo, d_hi, vs, vd]`이다. d_lo는 d_right, d_hi는 d_left이고 s는 트랙 진행 방향 좌표, d 양수는 진행 방향 왼쪽이다. vs와 vd는 각각 종·횡 속도다. 정적 장애물 입력은 속도 0이다. 트랙은 폐곡선이며 상대 s는 랩 경계를 고려한 최단 부호 거리다 (`pkg_h4_combo/mppi_racer/track.py:63#s_diff`).

그룹 결과는 knots_s(차 기준 상대 s), knots_d(목표 d), sides(장애물별 +1 왼쪽, -1 오른쪽), cost, n이며 실패하면 결과 없음이다 (`pkg_h4_combo/mppi_racer/group_plan.py:99#plan`). MPPI는 결과에 car_s를 추가한다. 추종 비용에서는 `pkg_h4_combo/mppi_racer/mppi.py:300#dref_profile`, PP 안내에서는 `pkg_h4_combo/mppi_racer/mppi.py:427#dref_profile`을 사용한다. knots 보간과 기억 상태를 양측에서 동일하게 해석한다.

```cpp
struct Obstacle { double s_start, s_end, d_lo, d_hi, vs, vd; };
struct State { double x, y, yaw, v; };
struct GroupPlan { std::vector<double> knots_s, knots_d; std::vector<int> sides; double cost; int n; double car_s; };
struct Track { double length, spacing; int n; std::vector<double> s, x, y, vx, d_left, d_right, psi, cos_psi, sin_psi, kappa; };
struct MPPIParams;  // Python 이름과 타입을 그대로 대응
struct MPPIResult { double steer, accel, speed; Trajectory traj; Array steer_plan; double min_ttc; bool shield; double cost; };
MPPIResult step(const State& state, const std::vector<Obstacle>& obstacles,
                bool shift, std::optional<double> steer_now, Profile* profile);
```

step은 Track과 MPPIParams를 보유한 상태 객체의 메서드로 가정한다. warm start, prev_u, 투영 인덱스, 그룹 기억과 RNG를 콜백 사이에 보존한다. `steer_now`가 없으면 이전 조향 명령이다. profile은 선택적인 구간별 ms 기록이다. 출력 speed는 MPPI 내부 shield 처리 이후 값이며 ROS 최종 발행 명령은 node의 후처리를 거친다. 명시된 각 필드는 Python 소스에 존재한다.

공통 파라미터 구조체 이름은 MPPIParams, 필드명은 Python의 snake_case를 그대로 사용한다. 노드 전용 파라미터는 별도 구조체로 두고 같은 이름과 자료형을 유지한다. 40 Hz는 25 ms 주기이고 한 스텝 25 ms 미만을 목표로 하며 전체 콜백 p99와 초과율도 측정한다. Python 평균 약 15 ms는 요청에서 제공된 참고값으로, 이 기록만으로 장치·부하·측정 범위를 확인하지 못했으므로 보장치로 사용하지 않는다. MPPI dt=0.05 s는 콜백 주기와 별개다.
