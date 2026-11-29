# CPU MPPI C++ 인수 자료

11월 29일 이식 담당 두 명을 위한 기준은 `tables/archive_1127/pkg_h4_stuck/mppi_racer/`의 CPU 구현이다. 이 문서와 벡터는 이식의 근거이며 주행 안전이나 C++ 구현 완료의 증명이 아니다. 기준 소스는 저장소의 `mppi/mppi_racer`와 담당별 `python_reference`에서 확인한다.

| 범위 | 상태 |
|---|---|
| 트랙, 인식 확정과 병합, MPPI 샘플·모델·비용·평균, 그룹 가이드, shield, 속도 처리, 조향 필터 | 포함 |
| shield 정지 해소 | 포함, 소스 기본 OFF, 해당 실험에서는 ON |
| 단순 unstick, conditional deceleration, visibility cap, start cap, shield_fix | 선택 기능의 분기와 기본 OFF 상태 보존. 설정 확인 없이 활성화하지 않는다 |
| GPU와 CUDA, 진단용 로깅과 계측 | 이식 제외. 실험 시 진단 패키지의 추가 플래그는 CPU 원본 인자가 아닐 수 있다 |
| 후진 복구, C형 복구 신규 설계 | 제외. 기존 shield 정지 해소의 적용 범위와 구별 |

읽는 순서: ALGORITHM, PARAMS, TEST_VECTORS, VERIFY, KNOWN_ISSUES, HISTORY. `tools/`는 생성·검증 스크립트, `vectors/`는 고정 입력 예제, 담당별 체크리스트는 `c++1/`과 `c++2/`에 있다. 생성 도구는 원본 작업공간 경로를 가정하므로 저장소에서 재생성하려면 경로 조정이 필요하다.

문서의 `tables/archive_1127/pkg_h4_stuck/mppi_racer/` 코드 참조는 원본 작업공간 기준이다. 저장소에서는 해당 1단계 소스를 `mppi/mppi_racer/mppi_racer/` 또는 담당자별 `python_reference/mppi_racer/`에서 찾는다. `phase2` 문서의 `pkg_h4_combo/mppi_racer/`는 `mppi/phase2/mppi_racer/`에 해당한다. 원본 경로와 줄 번호는 당시 기준이며 파일이 달라지면 다시 확인한다.

구조를 바꾸면 변경 전후 diff와 영향 및 검증 결과를 팀에 공유한다. `grp_c_pref`, `grp_c_min`, `bounds_margin`, 속도 배율 등의 튜닝은 설정으로 읽고 코드 상수로 굳히지 않는다. 값 변경도 실행별 설정과 결과를 기록한다.

이식 범위는 ROS 입출력과 콜백 상태기계까지 포함한 CPU 동작이다. 진단 파일 I/O와 GPU만 제외하며 반환 API 호환은 불필요하되 speed_step의 인덱스 예외 동작은 유지한다.
