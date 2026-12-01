# 팀장 검토용 · 벽 비용에 반영할 차체 형상

2026-12-01 · A 이주환 · 12/7 의견 제출용. 설치된 SIM에서 **벽 TTC의 유효 사각형은 LiDAR 중심, 폭 0.2032 m, 종방향 0.33020 m**다. 반면 A는 차량 상태를 투영한 Frenet 횡좌표에 고정 반폭 0.155 m를 적용한다. 정렬된 직선에서는 A가 측면을 0.0534 m 더 넓게 보지만, 차가 비스듬하면 전방으로 이동한 모서리가 A의 고정 반폭 밖으로 나갈 수 있다. 첫 비교 대상으로 국소 횡 돌출을 이용한 연속 비용을 제안한다. 네 모서리 투영과 저장된 scan은 이 근사의 오차를 평가하는 오프라인 기준으로 쓴다.

## 1. 설치 소스에서 확인한 판정

컨테이너 `adp_cpp_dev`, 이미지와 A/B SHA는 [검증 기록](VALIDATION.md)에 있다. 아래 경로는 컨테이너 내 `R=/home/misys/forza_ws/race_stack`, `G=$R/base_system/f110_simulator/f1tenth_gym/gym/f110_gym/envs` 기준이다. Python이 찾은 `f110_gym`도 이 소스 트리다. race_stack HEAD는 `bfba899165e4de371ac4014cad52add06f27559d`, 조사한 Gym 네 파일에 대한 Git 상태 출력은 비어 있었다.

| 근거 | 읽은 동작 |
|---|---|
| 설치 `stack_master/share/stack_master/launch/base_system_launch.xml:26` → 설치 `f1tenth_gym_ros/share/f1tenth_gym_ros/launch/gym_bridge_launch.py:74` (둘 다 `$R/install/` 아래) | 시뮬레이터 launch가 stack_master의 `config/SIM/sim_params.yaml`을 선택한다. |
| 설치 `gym_bridge.py:131–146` 및 `$G/f110_env.py:123–126,182` | 브리지가 YAML 값을 float로 읽어 `gym.make(...,params=sim_params)`에 전달하고 환경이 Simulator를 생성한다. Gym 단독 생성의 기본 폭은 0.31 m다. |
| 설치 SIM `sim_params.yaml:4–5,17–18`, `$G/base_classes.py:120–164` | 폭 0.2032, lf 0.15875, lr 0.17145, length 0.58 (m). 첫 ScanSimulator 생성 때 빔별 차체 거리 배열을 만든다. 좌우 거리 0.1016 m, 앞뒤 거리 (lf+lr)/2 = 0.16510 m. TTC에 쓰는 길이와 설정의 length 용도가 다르다. |
| `base_classes.py:456–461,488–501` | 새 상태에서 x,y를 차체 yaw 방향으로 0.27 m 옮겨 지도 scan을 생성한다. 정적 장애물 ray cast에도 같은 오프셋을 쓴다(250–264). 지도+정적 장애물 scan으로 TTC를 판정한 뒤 상대 차량 scan을 합친다. SIM의 `sim.yaml:40`에도 TF용 오프셋 0.27 m가 있다. |
| `laser_models.py:189–219`, `base_classes.py:279–304` | 속도가 0이 아니면 빔 각 α에 대해 `ttc=(scan[i]-side_distances[i])/(v*cos(α))`를 계산해 **0 ≤ ttc < 0.005 s**인 첫 빔에서 충돌 처리한다. TTC 함수는 정지 시 신규 충돌을 검출하지 않으며 이미 충돌한 정지 차량은 상위 함수에서 상태를 유지한다. 충돌 빔의 거리를 정적 장애물이 단축했으면 obstacle, 그 밖에는 wall로 분류하고 속도 등을 0으로 만든다. |
| `base_classes.py:587–601,616–640`, `collision_models.py:238–260` | 차량끼리는 상태 위치 중심, 설정 length × width = **0.58 × 0.2032 m** 꼭짓점에 별도 GJK 검사를 수행하고 환경 충돌 플래그와 함께 관측에 반영한다. |

빔 거리 `side_distances(α)`는 사각형 중심에서 각 빔을 따라 처음 만나는 변까지의 거리다. 축 방향의 극한을 포함하면 `min(0.16510/|cos α|, 0.1016/|sin α|)`로 해석할 수 있다. 환경 판정에는 광선 각도·거리·속도·스캔 시점이 모두 관여한다. 따라서 네 꼭짓점의 지도 경계 침범과 Gym의 충돌 플래그가 일대일 대응한다는 보장은 없다. 여기서 확인한 것은 이 이미지와 SIM 설정의 소스 경로다. 팀장의 과거 실행에서 로드된 파일 해시와 각 실패 프레임의 scan은 확인되지 않았다.

## 2. A 비용에서의 위치와 치수

| 경로 (A의 `c++1/cpp/` 기준) | 의미 |
|---|---|
| `src/model.cpp:57–78,104–108`, `include/mppi_racer/params.hpp:14,21–22` | 상태 x,y와 yaw를 적분한다. 기본 wheelbase 0.33, half_width 0.155, half_length 0.29 m. B는 pose 메시지의 위치·yaw를 저장하고 지연 보정이 켜지면 예측한 상태로 step을 호출한다. 수치 코어가 pose에 LiDAR 오프셋을 더하는 경로는 없다. 과거 PF pose의 실제 물리 기준점은 별도 TF 인수 항목이다. |
| `src/track.cpp:34–66,98–117`, `include/mppi_racer/track_geometry.hpp:43`, `src/mppi.cpp:131` | 주기 spline에서 접선·곡률을 구하고 waypoint의 좌우 폭을 보간한다. 이전 인덱스 주변을 기본 뒤 3·앞 12까지 랩 경계에서 감아 탐색한다. 양의 d는 접선의 왼쪽. 각 예측 상태 x,y의 투영 인덱스에서 폭을 읽는다. |
| `src/mppi_stage.cpp:43–100`, `src/costs.cpp:100–109` | 후보 [K,T]마다 d, 좌우 폭 L,R (m)을 사용한다. h=half_width, m=bounds_margin일 때 `w_bounds·(max(d−L+h+m,0)+max(−d−R+h+m,0))²`. `wall_hit_w>0`이면 추가로 `wall_hit_w·1{d>L−h 또는 −d>R−h}`가 붙는다. 두 번째 식에서는 마진이 대수적으로 상쇄된다. yaw 오차는 tracking 항에 쓰이고 두 벽 항에는 직접 전달되지 않는다. 그룹이 지정한 dref도 벽 판정의 중심을 옮기지 않는다. |
| `src/mppi_step.cpp:149–177` | 후보 비용으로 가중 정규화한 제어열을 만들고, 평균 제어열을 한 번 더 rollout하여 [1,T]로 평가한다. 최종 shield에 사용하는 값은 장애물 TTC다. 벽 비용이 최종 출력을 자동으로 거부하는 장치는 없다. |
| `src/costs.cpp`의 `obstacle_gaps, obstacle_cost, time_to_collision, side_room`, `src/mppi_stage.cpp:32` | 장애물 [K,T,M]의 s 앞뒤 거리는 half_length, 횡 간격은 half_width로 보정한다. `obs_inflate`와 장애물 상대속도 TTC는 별도 항이다. `side_room`은 장애물 중점의 트랙 폭·경계 마진으로 통과 공간을 계산하고 squeeze는 그 폭에서 차폭과 slack을 뺀다. B GroupPlanner의 clearance, escape에도 치수가 흘러간다. |

Python Phase 1 기준에서도 `costs.py:28–59,154`와 `mppi.py:293–302`가 같은 벽 식과 장애물 간격을 사용한다. 후보 비용 필드의 단위는 가중 비용이고 입력 거리와 침범량은 m다. [Python 기준](../c++1/python_reference/mppi_racer/costs.py) · [A 비용 구현](../c++1/cpp/src/costs.cpp) · [후보·최종 호출부](../c++1/cpp/src/mppi_step.cpp)

## 3. 제안하는 계산과 선택 기준

차체 x축은 전방, y축은 좌측이다. 상태 기준 종좌표는 뒤 `u_r=0.27−0.16510=+0.10490`, 앞 `u_f=0.27+0.16510=+0.43510` m다. `v=±0.1016` m로 두면 각 모서리의 지도 좌표는 다음과 같다.

```text
X = x + u cos ψ − v sin ψ
Y = y + u sin ψ + v cos ψ
θ = wrap(ψ − ψ_ref)
d_corner ≈ d + u sin θ + v cos θ
left_over  = max(max(d_corner) − (L − margin), 0)
right_over = max(−min(d_corner) − (R − margin), 0)
```

네 점에서 최솟값과 최댓값을 구한다. 꼭짓점이 이미 반폭을 포함하므로 두 위반량에 또 반폭을 빼면 차체 폭을 두 번 반영한다. 예를 들어 d=0, θ=+30°에서 가장 왼쪽 돌출은 약 0.306 m다. θ=0°일 때는 0.1016 m다. 이 예는 국소 직선 기하 계산이다.

| 대안 | 후보 하나·스텝 하나당 작업 | 평가 |
|---|---|---|
| 현 고정 반폭 | 기존 투영 후 스칼라 계산 | 재현 기준. 헤딩·오프셋에 따른 좌우 비대칭을 표현할 수 없다. |
| LiDAR 중심 보정 | 전방 이동한 점 하나의 투영 | 기준점 차이를 분리할 때 유용. 길이에 따른 돌출을 놓친다. |
| 국소 횡 돌출 | 기존 접선·d와 sin/cos, 위 식의 극값. 전체 O(KT) | 연속 비용의 첫 실험 후보. 급곡선과 폭이 빠르게 달라지는 구간에서 같은 L,R를 쓰는 근사가 틀릴 수 있다. |
| 앞뒤 대표점 | 두 번의 국소 투영과 폭 보정, O(2KTW) | 휜 기준선의 앞뒤 폭을 반영한다. 각 단면에서 실제 좌우 모서리가 투영될 s 차이가 남는다. |
| 네 모서리 개별 투영 | 각 점에서 `project(X,Y,hint)`, 해당 인덱스의 L,R로 위반량 계산, O(4KTW) | 오프라인 비교 기준. 헤어핀에서 옆 가지로 투영되는지와 랩 이음부 hint를 확인해야 한다. 비볼록 경계에서는 변 중간의 침범을 놓칠 수 있다. W는 탐색 창 크기다. |
| 지도·가상 광선 | scan/차체 빔 거리와 속도로 TTC 판독, 비용은 빔 수·지도 탐색 길이에 의존 | 보존 scan을 이용해 Gym과 결과가 갈리는 이유를 분석하는 데 적합하다. 후보별 raycast는 부하, 지도 해상도, 가시 범위와 GT 사용 여부가 추가 변수다. |
| 후보 제거 | 위반 후보의 가중치를 0으로 처리 | 전부 제거될 때 대체 제어, 유한한 정규화, 이산적 전환과 최종 평균 rollout 재검사가 선행 조건이다. 살아남은 두 경로의 평균도 벽을 침범할 수 있다. |

## 4. 팀장 실험의 해석과 후속 비교

팀장 정정 요청서에 따르면 Python 국소 돌출(앞 +0.435, 뒤 +0.105, 반폭 **0.155** m)은 seed 2029·2030 네 판 중 1판 완주, 같은 seed의 설정 C는 2/4였다. 실패는 초반 벽 2건, 장애물 1건이었다. 보고된 step 시간 증가는 무장애물 약 18%, 장애물 2개에서 2~9%다. 설치 SIM 반폭 **0.1016**에 대한 시험은 없었다. 표본 네 판, 치수·안전 여유 및 비용 균형, 다른 B 구현 사본이라는 제약이 있어 방식별 인과나 최신 결선의 성적을 확정할 수 없다. [팀장 정정 요청서](https://github.com/juwjang/ADP/blob/d032f76a2c308f5eddf8fbf236aadef2d489d73a/c%2B%2B1/leader_request_20261201/REQUEST_A.md)

승인 후 첫 비교에서는 같은 저장 상태·후보·제어열에 현 방식, 국소 근사, 네 점 개별 투영을 적용한다. 직선, 급곡선, 좁은 통로, 큰 yaw 오차, 랩 이음부에서 좌우 침범량(m), 판정 불일치, 어느 s로 투영됐는지, 후보와 평균 rollout의 차이 및 추가 step 시간을 기록한다. 오프셋 → 종방향 길이 → 반폭 → 비용 마진을 한 변수씩 바꾼다. 정상 통과 구간과 팀장 충돌 구간(s≈18.3, 11.2, 48.4)을 같은 기준으로 비교하고, scan이 있으면 빔·속도·시점도 대조한다. 구간 좌표는 평가 표본 식별에만 사용한다. 장애물 치수·그룹 clearance까지 전역 변경하는 실험은 별도 설계가 필요하다.

## 5. 설치 원본 SHA-256

| 파일 | SHA-256 |
|---|---|
| `$G/base_classes.py` | `ec30e0e0e7dc5a9d579bf3dff4ef1a5030deb6b8f26107b1c758c9936f2a978b` |
| `$G/laser_models.py` | `3f8bd1fe1a6ec9e011462197841bd385694ed2d1b4ed49a317e0fe64b2c5da0c` |
| `$G/f110_env.py` | `8f614b839b68ffd286a47127c72f5d5bf35e830d89d11fcbe466f73db3a25514` |
| `$G/collision_models.py` | `8f41130beab646d45eee6f79cd7e549b9c9732ca4ef7290d479871f77449ef02` |
| `$R/install/stack_master/share/stack_master/config/SIM/sim_params.yaml` | `761f1f31c2f24ab7a60bd75c46a4d7763b1e1ba56b103877f709aa1b472ff646` |
| 설치 `f1tenth_gym_ros/lib/python3.10/site-packages/f1tenth_gym_ros/gym_bridge.py` 및 대응 소스 | `314c407acf307145f62b9874afaa0d84030752fd2fe0c01d50ea274a771d2462` |
| 설치 `gym_bridge_launch.py` | `7fc3c23ffb3954a0461f13180500106545651305e127a1838fe73c4d8773fe22` |
| 설치 `base_system_launch.xml` | `ce813d6da659284be7e2ed6832740e9afb78310c5381973c42040560d1ebebd7` |
