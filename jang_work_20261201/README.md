# 장주원 브랜치 · 2026-12-01 작업 정리

기준: A는 `origin/이주환`(d032f76) 위, B(`c++2`)는 `origin/주성호`(3325577) 위에 우리 변경을 얹었다. 변경은 모두 기본값 OFF라 기존 동작은 그대로다. 컨테이너 Release 빌드와 시뮬 주행으로만 확인했고, 이 브랜치 전체의 ctest 재실행은 아직 하지 않았다.

## 변경 내용
| 위치 | 내용 |
|---|---|
| `c++1/cpp` (A) | 차체 형상 옵션 `footprint`(0=기존, 1=횡 돌출, 2=모서리별 벽 조회)와 파라미터, `test/footprint_test.cpp`. 기본 0이라 수치 동일 |
| `c++2/cpp` (B) | 진단 로그 확장(trace에 그룹 계획 결과 열 `g_n,g_cost,g_sides,g_knots`), 가시거리 상한 `vis_cap_auto`(기본 0), `grp_lock_override`(기본 무한대=OFF), 정지 해제 진단 |
| `c++2/ros` | 위 파라미터 선언, 진단 로그 열 |
| `gt_removal_patches/` | race_stack에서 GT를 제거한 패치(perception TF를 PF로, 속도 입력, IMU yaw). `README_applied.md` 참조 |
| `gt_audit_1201.md` | GT 의존성 정적 조사 |
| `LEDGER_scenes.md` | 장면별 시도와 폐기 기록 |

## 시험 결과 요약(소규모, 설정 C, 배율 0.7)
- GT-free C++ 10랩 16판 중 9판 완주. 실패는 대부분 벽 충돌(s≈18.3, 11.2, 48.4)과 정지 1건.
- 같은 장면(seed 2030 8번째 랩 s≈11.2 왼쪽 벽)에서 `bounds_margin`, `wall_hit_w`, `w_bounds`, `grp_cl_thr`, 반폭, `obs_inflate`, footprint 1·2, `grp_lock_override`를 시도했으나 모두 해결 못 함. 다음은 그룹 계획 선택을 로그로 확인하는 단계.
