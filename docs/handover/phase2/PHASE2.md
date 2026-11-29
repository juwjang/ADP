# 2단계 이식: 기본 OFF 개선

기존 handover와 `tables/archive_1127/pkg_h4_stuck`을 1단계 기준으로 유지한다. 추가 기능은 기본 OFF이므로 기본 포팅과 분리하고 1단계 벡터 및 연속 상태 검증 뒤 이식한다. `phase2.diff`는 생성 캐시를 제외한 mppi_racer 및 test의 변경을 포함한다. LF 조건을 위해 diff에서 CR을 제거했으므로 단독 적용 뒤 새 대상 파일의 줄바꿈 패턴을 참고해 복원해야 대상과 일치한다. 기준에만 존재하는 바이너리 캐시 14개는 제외했다. 적용 증거는 `phase2_apply_check.txt`다. 기존 그룹 설정 값과 신규 활성 스위치를 구분한다.

## 새 파라미터

기본값은 Python `MPPIParams` 선언값이다. 권장값은 설정 Y(아래 '권장 설정 Y')에서 사용한 값이며 명시되지 않은 것은 기본 유지다. `grp_clip`을 켜는 Y+clip은 선택 사항이다. 그룹 관련 값은 grp_plan=1이 필요하다.

| 이름 | 기본값 | 단위와 의미 | 권장 | 소스 위치 | 영향 함수 |
|---|---:|---|---:|---|---|
| margin_squeeze | 0 | 정수 스위치, 장애물 좌우 통로별 근접 횡 마진 조정 | 1 | `pkg_h4_combo/mppi_racer/mppi.py:46#margin_squeeze` | MPPI.__init__, _obstacle_margins, _stage_costs |
| squeeze_floor_d | 0.10 | m, 조정된 마진 하한 | 0.05 | `pkg_h4_combo/mppi_racer/mppi.py:47#squeeze_floor_d` | MPPI.__init__, _obstacle_margins |
| squeeze_slack | 0.04 | m, 통로 폭에서 차폭과 함께 빼는 여유 | 0.04 | `pkg_h4_combo/mppi_racer/mppi.py:48#squeeze_slack` | MPPI._obstacle_margins |
| grp_merge | 0 | 정수 스위치, 연속 같은 방향 장애물 목표를 묶음 | 1 | `pkg_h4_combo/mppi_racer/mppi.py:80#grp_merge` | MPPI.step, GroupPlanner._evaluate |
| grp_ramp_k | 0 | 정수 스위치, 전이 구간의 유효 곡률 고려 | 1 | `pkg_h4_combo/mppi_racer/mppi.py:81#grp_ramp_k` | MPPI.step, GroupPlanner._evaluate |
| grp_pair_w | 0.0 | 인접 장애물 쌍의 여유 부족 비용 가중치 | 0.0 | `pkg_h4_combo/mppi_racer/mppi.py:82#grp_pair_w` | MPPI.step, GroupPlanner._evaluate |

기존 파라미터 중 설정 Y에서 변경하는 값: grp_cl_w 기본 1000.0, 권장 50.0 (`pkg_h4_combo/mppi_racer/mppi.py:95#grp_cl_w`); grp_c_min 기본 0.10 m, 권장 0.05 m (`pkg_h4_combo/mppi_racer/mppi.py:85#grp_c_min`); bounds_margin 기본 0.10 m, 권장 0.08 m (`pkg_h4_combo/mppi_racer/mppi.py:43#bounds_margin`). 선택 사항(권장하지 않음, 아래 시험 기록 참조): grp_clip 기본 0, 시험값 2 (`pkg_h4_combo/mppi_racer/mppi.py:89#grp_clip`); grp_clip_margin 기본 0.10 m, 시험값 0.05 m (`pkg_h4_combo/mppi_racer/mppi.py:90#grp_clip_margin`). grp_cl_w는 grp_clearance=1일 때 작동한다. squeeze는 0 < squeeze_floor_d <= obs_margin_d를 요구한다.

## 권장 설정 Y 덮어쓰기

기존 실험 설정 위에 적용할 정확한 추가 문자열이다. 이 문자열만으로 기존 실험 전체 설정이 구성되는 것은 아니다. 기존 실험에서 grp_plan=1, grp_clearance=1을 확인한다.

`--mppi-params "grp_merge=1,margin_squeeze=1,grp_ramp_k=1,grp_cl_w=50.0,grp_c_min=0.05,squeeze_floor_d=0.05,bounds_margin=0.08"`

선택 사항인 Y+clip은 위 문자열에 `grp_clip=2,grp_clip_margin=0.05`를 더한 것이다. 0.7 seed 2026에서 벽 충돌을 줄였지만 seed 2028 군집과 seed 2030에서 퇴보 가능성이 있어 기본 권장에서 제외했다.

실수형 ROS 파라미터는 50.0처럼 소수점으로 지정한다. 정수형으로 전달하면 타입 불일치로 노드가 종료될 수 있다. grp_pair_w는 기본 0.0 유지다. 다른 실험값과 우선순위는 기존 PARAMS를 확인한다.

## LEDGER 시험 기록

유효 분모와 설정을 섞지 않는다. 3랩의 소표본이며 시험 원자료를 이번 작업에서 재실행하지 않았다. 정리된 환경의 seed 2026, 장애물 3개, 0.7은 Y+clip 7/8, Y 6/7이며 시작 오류 1건은 Y에서 제외했다. 0.8은 각각 3/6, 2/5이고 Y의 시작 오류 1건을 제외했다. 같은 정리 환경의 0.7 퇴보 점검은 2028 o3 Y 1/1, clip 시작 오류; 2028 o5 양쪽 1/1; 2030 o5 양쪽 1/1; 2031 o5 Y 시작 오류, clip 1/1이다.

이전 Y 0.7 기록은 2026 o3 7/9, 2028 o3 6/6, 2028 o5 5/5, 2030 o5 4/4, 2031 o5 4/4다. Y 0.8은 2026 o3 4/6, 2028 o3 3/3(완주 후 접촉 1건), 2028 o5 3/3이다. 이전 Y+clip 기록은 0.7의 2026 o3 7/8, 2028 o3 1/2, 2028 o5 2/2, 2030 o5 1/1, 2031 o5 1/2이고, 0.8의 2026 o3 4/6이다. 오염 환경 결과 Y 2/8, clip 3/8은 무효이며 오염 구간 시험은 신뢰도가 낮다. 시작 오류 제외 여부와 접촉 기록을 보존한다.

0.8 seed 2026은 정리 후 약 50%로 여전히 취약하다. clip은 벽을 넘는 복귀 경로를 줄일 근거가 있지만 벽 충돌과 장애물 충돌의 교환 및 일부 장면 퇴보 가능성이 있다. bounds_margin 0.05와 0.08 비교에서 횡 오차 약 ±3 cm 안에 두 실패가 교환된다. clip_margin 0.10은 6/11로 0.05의 3/6 대비 뚜렷한 개선 근거가 없다. 기록된 0.7 퇴보 점검은 표본이 작아 안전성이나 일반화의 증명이 아니다.

폐기된 후보: grp_track_gain은 조향 진동과 충돌, grp_clr_speed_gain은 0/6, bounds_squeeze는 5/16과 원인 미확인, sigma_steer 0.045는 4/8과 정지 증가, samples 2048은 후보 제외, bounds_margin 0.05는 벽 충돌 증가 및 0.12는 2026 0/7, 속도 상한표는 효과 없고 하드코딩, cond_decel은 7/10이나 랩 약 1.5초 증가, 별도 정지 해소 시도는 효과 없음이다. 단독 시도 margin_squeeze는 3/6, grp_pair_w는 합성에서 효과 없음, grp_merge는 2028 군집 10/10이나 2026 0/10, grp_ramp_k 단독은 부족했다. 각 시도의 원래 환경과 세부 분모는 LEDGER를 확인한다.

0.8배율 다른 seed 비교(정리된 환경, 3랩, 2026-11-29 21시): 설정 Y는 seed 2028 장애물 3개 2/3, 5개 2/2, seed 2030 장애물 5개 2/3으로 합쳐 6/8이다. Y+clip(grp_clip=2)은 seed 2028 장애물 3개 0/2, 5개 1/2, seed 2030 장애물 5개 0/3, seed 2031 장애물 5개 2/3으로 seed 2028과 2030에서 1/7이었다. 이 비교가 기본 권장에서 clip을 제외한 근거이며 표본은 작다.

## OFF 동등성 검증

margin_squeeze=0, grp_merge=0, grp_ramp_k=0, grp_pair_w=0.0에 기존 파라미터를 동일하게 둔다. 같은 플랫폼·연산 순서·고정 잡음·초기 상태 및 연속 상태에서 기준 이식과 2단계 이식의 후보, 비용, 가중치, 그룹 기억, 제어열, 궤적, TTC, shield, 최종 명령의 바이트 동일을 요구한다. 최초 불일치와 재현 입력을 기록한다. Python과 C++처럼 라이브러리나 합산 순서가 다른 비교는 기존 TEST_VECTORS의 수치 허용치를 병행하며 바이트 동일이 자동 보장되지 않는다. 각 플래그 ON 시험 벡터는 새로 생성해 별도 비교한다. 본 문서 작성에서 실행 동등성은 검증하지 않았다.
