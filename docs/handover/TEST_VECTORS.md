# 고정 입력 벡터

`vectors/clear.json`, `vectors/obstacle.json`은 CPU 원본 함수를 계측한 한 스텝 결과다. 반경 10m의 인공 원형 트랙, seed 2026, 64표본, 30스텝, ST 2서브스텝, warm start와 직전 입력 0, 측정 조향 0을 사용한다. 64표본은 신속한 구성요소 비교용이며 실험의 1024표본과 같지 않다. 장애물 없음과 shield 발동을 각각 포함한다. 실제 Berlin 맵이나 ROS 콜백, 정지 해소 상태기계의 연속 동작을 검증하는 벡터는 아니다.

생성 도구 `tools/make_vectors.py`는 원래 작업공간의 `tables/archive_1127/pkg_h4_stuck` 및 `handover/vectors` 경로를 가정한다. 이 저장소에서 바로 실행하는 방법은 미검증이며 경로 조정이 필요하다. Python 3, NumPy, SciPy가 필요하다. Numba는 선택 사항이며 없으면 원본의 NumPy ST 폴백을 사용한다. 실행 환경과 `numba_fast`가 JSON에 기록된다. 난수 소비를 바꾸지 않도록 원본 메서드를 메모리에서 감싸고 원본을 수정하지 않는다. 각각 상태, 트랙 생성 입력, 장애물, 전체 설정, 선형 보간된 노이즈, clip된 후보, 단계별 비용, 총비용, 가중치, 가중 제어열, 평균 궤적, shield, LPF와 lookahead를 적용한 최종 명령을 저장한다. 선택 공통 속도 상한은 꺼져 있다. `inf`, `-inf`, `nan`은 JSON 문자열이다.

C++에서 동일한 트랙과 입력을 구성한 다음 먼저 `noise`를 주입한다. 후보, stage_costs, total_costs, weights, mean_controls, trajectory, shield, final_command 순으로 비교하고 최초 불일치를 찾는다. 배열 모양·순서, 분기, 비유한값 종류는 정확히 일치해야 한다. 같은 연산과 동일 라이브러리 환경에서는 비트 동일을 진단하고 일반 이식 허용치로 `abs(a-b) <= 1e-12 + 1e-9*abs(reference)`를 제안한다. 경계값의 shield 분기는 오차 허용 없이 일치해야 한다. 합산 순서와 수학 라이브러리 차이로 실패하면 실제 오차를 기록하고 완화 여부를 별도 결정한다. 동일 seed만 입력하는 시험은 난수 알고리즘이 달라 별도의 통계 시험이다.

노이즈는 스케일과 보간 및 후보 0 초기화 후 값이다. RNG 검증은 별도 정규 난수 64개로 수행한다. ROS 콜백 자체는 실행하지 않았다.

## 연속 합성 입력

vectors/continuous.json은 인공 원형 트랙에서 K=1024, 30회 입력으로 저장한 잡음, 상태, 직전 제어, 제어열, 투영 인덱스, raw 후보, 그룹 결과, TTC 및 shield를 포함한다. 2콜백마다 warm start를 이동하며 추적 장애물 대신 raw 확정 입력을 사용한다. 실험 override의 MPPI 파라미터를 사용하되 ROS 콜백 자체를 실행한 것은 아니다. NumPy 2.4.6, SciPy 1.17.1, Numba 미설치 환경에서 생성했고 seed 2026 정규 난수 64개와 각 콜백 잡음을 저장한다. 같은 환경에서 2회 생성한 네 JSON의 SHA-256은 각각 일치했다. 비교는 위의 비트 진단 및 상대 1e-9 기준을 사용한다. 각 단계의 그룹 기억과 raw 후보도 저장한다.

## 비용과 경계 사례

clear와 obstacle에는 원본 비용 함수에서 계측한 tracking, speed 및 트랙 횡가속 합, 차량 횡가속, bounds, 장애물 합, TTC 항과 별도로 계산한 근접 및 충돌 항, smoothness, 투영 인덱스와 스텝 TTC가 있다. 이 설정의 terminal, wall hit, side preference 가중치는 0이다. 장애물 합은 근접과 충돌의 합이다. smoothness를 스텝 합에 더하면 총비용이 된다. 저장 잡음을 해당 콜백의 `_sample_noise` 반환값에 주입하면 RNG와 무관하게 후보부터 비교할 수 있다.

`vectors/boundaries.json`은 TTC 0.499999, 0.5, 0.500001의 엄격한 shield 비교, 0.025초 간격의 합성 정지 해소 활성화와 shield 해제 reset을 저장한다. 입력은 원형 트랙이고 ROS나 물리 시뮬레이션의 안전 검증이 아니다. 기본 escape 설정과 shield_speed=1.5를 쓴다. 고정 정규 난수 벡터 및 30회 연속 벡터는 NumPy 2.4.6, SciPy 1.17.1, Numba 미설치에서 생성했다. 비트 동일은 동일 환경의 진단이고 이식 허용치는 `abs(a-b) <= 1e-12 + 1e-9*abs(reference)`이며 분기와 배열 형상 및 비유한값 종류는 정확히 일치해야 한다. 다른 환경에서 이 허용치가 실측으로 확정된 것은 아니다.
