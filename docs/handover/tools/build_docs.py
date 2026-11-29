#!/usr/bin/env python3
"""고정된 설명과 소스에서 추출한 매개변수 표로 인수 문서를 작성한다."""
import ast
import json
import re
from pathlib import Path

root = Path(__file__).resolve().parents[2]
pack = root / 'handover'
src = root / 'tables/archive_1127/pkg_h4_stuck/mppi_racer'
prefix = 'tables/archive_1127/pkg_h4_stuck/mppi_racer/'
def ref(file, symbol):
    for i, line in enumerate((src/file).read_text(encoding='utf-8').splitlines(), 1):
        if re.search(r'\b(?:def|class)\s+' + re.escape(symbol) + r'\b', line):
            return f'`{prefix}{file}:{i}#{symbol}`'
    raise ValueError(symbol)
def write(name, s):
    (pack/name).write_text(s.strip()+'\n', encoding='utf-8', newline='\n')

write('README.md', '''# CPU MPPI C++ 인수 자료

11월 29일 이식 담당 두 명을 위한 기준은 `tables/archive_1127/pkg_h4_stuck/mppi_racer/`의 CPU 구현이다. 이 문서와 벡터는 이식의 근거이며 주행 안전이나 C++ 구현 완료의 증명이 아니다. 작업 당시 소스 SHA-256은 `source_hashes.sha256`이다.

| 범위 | 상태 |
|---|---|
| 트랙, 인식 확정과 병합, MPPI 샘플·모델·비용·평균, 그룹 가이드, shield, 속도 처리, 조향 필터 | 포함 |
| shield 정지 해소 | 포함, 소스 기본 OFF, 해당 실험에서는 ON |
| 단순 unstick, conditional deceleration, visibility cap, start cap, shield_fix | 선택 기능의 분기와 기본 OFF 상태 보존. 설정 확인 없이 활성화하지 않는다 |
| GPU와 CUDA, 진단용 로깅과 계측 | 이식 제외. 실험 시 진단 패키지의 추가 플래그는 CPU 원본 인자가 아닐 수 있다 |
| 후진 복구, C형 복구 신규 설계 | 제외. 기존 shield 정지 해소의 적용 범위와 구별 |

읽는 순서: ALGORITHM, PARAMS, TEST_VECTORS, VERIFY, KNOWN_ISSUES, HISTORY. `tools/`는 생성·검증 스크립트, `vectors/`는 고정 입력 예제, `progress.md`는 체크리스트다. 이 자료를 옮길 때 원본 CPU 패키지와 함께 동일한 상대 경로를 유지한다.

구조를 바꾸면 변경 전후 diff와 영향 및 검증 결과를 팀에 공유한다. `grp_c_pref`, `grp_c_min`, `bounds_margin`, 속도 배율 등의 튜닝은 설정으로 읽고 코드 상수로 굳히지 않는다. 값 변경도 실행별 설정과 결과를 기록한다.
''')

algorithm = f'''# 제어 알고리즘

아래 표기는 프로젝트 루트 기준 실제 Python 파일, 한 줄 및 해당 줄의 함수 이름이다. 재현 대상은 40 Hz 콜백이며 MPPI dt=0.05초와 다르다.

## 입력과 시간

{ref('node.py','control_cb')}에서 PF 기반 pose `(x,y,yaw)`, odom 속도 `max(v,0)`, 추정 조향과 장애물을 읽는다. pose가 0.5초 이상 오래되면 0 명령이다. {ref('node.py','waypoints_cb')}의 scaled raceline은 Track에서 간격 약 0.1m로 보간하고 좌우 폭과 곡률을 계산한다. 장애물 `M×6 = [s_start,s_end,d_right,d_left,vs,vd]`은 track의 진행 방향 s와 왼쪽 양의 d다. raw 장애물은 {ref('raw_confirm.py','update')}로 프레임 연관·확정하고 {ref('raw_confirm.py','merge_obstacles')}로 추적 결과를 우선해 합친다. {ref('track.py','project')}는 이전 인덱스 주변 최근접점을 사용한다.

## 후보와 그룹 계획

{ref('mppi.py','step')}은 시간 누적이 dt 이상일 때만 이전 `u`를 한 칸 당기며 마지막 행을 반복한다. {ref('mppi.py','_sample_noise')}는 `normal(K, knots, 2)`을 한 번 뽑아 조향과 가속 표준편차를 곱하고 시간축 선형 보간, 후보 0을 0으로 덮는다. σ조향은 `1/(1+sigma_curv_gain*max|kappa|)` 배다. 마지막 `int(K*exploration_fraction)`개는 warm start 없이 노이즈만 쓴다. 그 다음 마지막 `int(K*pp_fraction)`개 조향을 PP 계획과 해당 잡음으로 교체하므로 탐색 구간과 겹칠 수 있다. 선택 offset 후보는 앞쪽 일부를 나중에 덮는다. 모든 조향과 가속을 각각 ±steer_max, ±a_max로 clip한다.

{ref('group_plan.py','plan')}은 전방 장애물을 거리로 묶고 좌우 조합과 여유·곡률·전이 비용을 평가하며 선택 유지와 전환 잠금을 적용한다. 결과 d 참조를 {ref('group_plan.py','dref_profile')}로 보간하여 추종 비용과 PP 안내에 사용한다. {ref('mppi.py','pp_steering_plan')}은 `Ld=max(pp_ld_min, pp_ld_gain*v)`, `delta=atan2(2*L*sin(alpha), Ld)`를 사용하고 조향 속도를 제한하며 예상 위치를 진행시킨다. 세부 조합의 거부와 tie 처리는 원본을 따른다.

## 롤아웃과 비용

{ref('mppi.py','_rollout')}은 `model_st_substeps>0`이면 {ref('model.py','rollout_st')}의 single-track 타이어 모델을 선택한다. 실험 2 서브스텝은 각 dt를 둘로 나누는 Euler 적분이다. 속도 0.5 m/s 미만은 운동학 모드이며 그 이상은 yaw rate와 slip을 포함한다. 초기 yaw rate와 slip은 자전거 정상상태 추정이다. ST 상수와 정확한 미분식은 해당 함수와 `ST_PARAMS`가 기준이다. 0이면 {ref('model.py','rollout_with_steering_lag')}의 `x+=v*cos(yaw)*dt`, `y+=v*sin(yaw)*dt`, `yaw+=v*tan(delta)/L*dt`, `v=clip(v+a*dt,0,v_max)` 및 조향 변화 제한을 쓴다.

{ref('mppi.py','_stage_costs')}에서 매 후보와 각 스텝을 Frenet에 투영하고 다음을 더한다. 단 `d_ref`는 그룹 계획이 없으면 0이다.

| 항 | 식과 가중치 |
|---|---|
| 추종 | `w_d*(d-d_ref)^2 + w_heading*wrap(yaw-psi_ref)^2` |
| 속도·횡가속 | `w_speed*(v-v_ref*vref_gain)^2 + w_alat*max(v^2*abs(kappa)-a_lat_max,0)^2`; `w_speed_under`가 0 이상이면 미달 구간에 대체 |
| 차량 횡가속 | `w_alat_car*max(v_prev^2*abs(tan(steer))/wheelbase-a_lat_max,0)^2` |
| 경계 | `w_bounds*(max(d-(left-half_width-margin),0)+max(-d-(right-half_width-margin),0))^2`; 선택 `wall_hit_w`는 실제 벽 넘음 고정 벌점 |
| 장애물 | 종방향 `gap_s=max(ahead,behind)`가 `obs_margin_s` 미만일 때 `w_near*clip(1-gap_d/obs_margin_d,0,1)^2`, 겹침에 `w_collision`; 각 장애물 합 |
| TTC | `w_ttc*clip(1-TTC/ttc_threshold,0,1)^2` |
| 부드러움 | 최초 항은 `prev_u`, 나머지는 직전 후보 스텝과의 차를 사용해 `w_dsteer*(Δsteer)^2+w_daccel*(Δaccel)^2`를 시간 합. 곡률 가중을 적용할 수 있음 |

`w_terminal`은 마지막 스텝의 추종 비용을 추가로 곱하며 선택 side preference는 {ref('costs.py','side_pref_cost')}와 원본 분기를 따른다. 종방향·횡방향 간격은 {ref('costs.py','obstacle_gaps')}, 정확한 근접 벌점은 {ref('costs.py','obstacle_cost')}이다. 충돌 여부와 근접 비용은 별개다.

후보별 `J=sum(stage)+smooth`, `w=exp(-(J-min(J))/lam)`, `w/=sum(w)`, `u=sum(w*candidate)`다. {ref('mppi.py','step')}은 그 평균 제어열을 다시 롤아웃하고 첫 입력을 `prev_u`로 저장한다. 최소 비용 후보 자체를 선택하지 않는다.

## shield와 정지 해소

{ref('costs.py','time_to_collision')}: 같은 횡영역이고 앞 간격이 양수이며 접근 상대속도 `v-vs>0.001`이면 `ahead/(v-vs)`, 이미 종횡 겹치면 0, 그 외 inf다. 평균 제어열 롤아웃의 전 스텝 최소 TTC가 `ttc_floor` 미만이면 shield다. {ref('costs.py','shield_command')} 기본 fix=0은 `min(v,shield_speed)`이고 fix=1은 `v<shield_speed`에서 `min(shield_speed,max(v,v_plan))`이다.

{ref('stuck_release.py','consider')}는 shield 중, 장애물 존재, 강제 정지 아님, 유한 accel≥1.0, 이전 명령과 실속도 ≤0.1, 이동 s≤0.05m, 2초 유지 및 `0.08≤TTC<ttc_floor`일 때 후보 진입한다. 시간 역행·0.15초 초과 공백, shield 해제, 조건 실패, 활성 중 속도≥0.30 등은 리셋한다. {ref('stuck_release.py','_safe')}는 앞쪽 겹침 상자와 0.4m 이상 간격, 한쪽 통로 0.4m 이상, 현재 및 0.1초 자전거 예측 중 벽 0.03m, 예측 상자 간격 0.35m 이상을 확인한다. 속도 0.30부터 0.10까지 5개를 시험하며 일부 예측 실패만 다음 속도로 시도한다. 이는 완전한 충돌 안전 보장이 아니며 shield 밖 정지는 다루지 않는다.

## 최종 명령 순서

{ref('node.py','control_cb')}의 실제 분기는 다음과 같다. shield일 때 `shield_command` → 선택 `shield_stop_dist` 강제 0 → 선택 정지 해소 `max(speed,creep)`이고 일반 speed_command와 lookahead는 거치지 않는다. shield가 꺼지면 정지 해소를 reset한 후 다음을 순서대로 적용한다.

1. {ref('command.py','speed_command')}: `clip(v+accel/(k_accel if accel≥0 else k_brake),0,v_max)`.
2. lookahead 활성 시 `clip(traj[n,v],0,v_max)`로 교체, `v<speed_lookahead_vmin`이면 직전 speed_command와 최댓값.
3. 선택 speed_profile은 `min_i sqrt(min(v_ref_i,sqrt(profile_a_lat/max(abs(kappa_i),0.001)))^2+2*profile_a_dec*distance_i)`를 가감속 한계로 clip하고 장애물 또는 모드 2의 강한 제동이면 기존 명령과 최솟값, 아니면 교체한다.
4. 두 분기 공통으로 선택 conditional deceleration은 {ref('cond_decel.py','cond_decel_cap')}의 `sqrt(2*cd_a_dec*max(ahead-cd_margin,0))+cd_vmin`과 min, visibility cap은 지도 보간 상한과 min, 단순 unstick은 일정 정지 후 일정 시간 max, start cap은 출발 시간에 min을 차례로 적용한다. unstick이 앞선 제한을 다시 올릴 수 있으므로 옵션 조합이 중요하다.
5. 최종 속도를 정지 해소기에 observe하고 발행한다. 조향은 {ref('command.py','lowpass')}의 `prev+alpha*(new-prev)` 후 ±steer_max로 제한한다.

## 수치와 난수

NumPy 배열은 기본 float64, `inf` TTC는 유효 충돌 예측 없음의 정상 상태다. 소스는 최소 비용을 빼 exp overflow를 줄이지만 모든 비용 inf 또는 NaN의 일반 복구 처리는 없다. 이를 이미 처리한다고 가정하지 말고 C++에서 정책을 정하면 동작 변경으로 기록한다. λ는 양수여야 한다. JSON은 비유한 값을 문자열로 저장한다. `default_rng(2026)`의 정규 난수는 호출 한 번에 K×knots×2개를 소비하고 후보 0도 뽑은 뒤 버린다. 동일 seed라도 C++ 정규 난수와 비트 동일을 보장하지 않는다. 비트 비교에는 저장 잡음 또는 동일 NumPy RNG 알고리즘과 소비 순서를 사용한다.
'''
write('ALGORITHM.md', algorithm)

tree = ast.parse((src/'mppi.py').read_text(encoding='utf-8'))
cls = next(n for n in tree.body if isinstance(n, ast.ClassDef) and n.name == 'MPPIParams')
lines = (src/'mppi.py').read_text(encoding='utf-8').splitlines()
table = []
for n in cls.body:
    if isinstance(n, ast.AnnAssign):
        name=n.target.id; val=ast.literal_eval(n.value)
        comment=lines[n.lineno-1].partition('#')[2].strip().replace('|','/')
        unit = 'm/s²' if name in ('sigma_accel','a_max','a_lat_max','profile_a_lat','profile_a_dec','profile_a_acc','grp_shift_ay') else '초' if name in ('dt','ttc_floor','ttc_threshold','side_keep_ttl') else 'm' if name in ('wheelbase','half_width','half_length','bounds_margin','obs_margin_s','obs_margin_d','grp_c_pref','grp_c_min','grp_range','grp_gap','grp_release') else '무차원 또는 항별 단위'
        table.append(f'| `{name}` | `{val}` | {unit} | {comment or "원본 필드와 적용 분기 참조"} | `{prefix}mppi.py:{n.lineno}#{name}` |')
node_lines = (src/'node.py').read_text(encoding='utf-8').splitlines()
node_table = []
for n in ast.walk(ast.parse('\n'.join(node_lines))):
    if not isinstance(n, ast.Call) or not isinstance(n.func, ast.Attribute) or n.func.attr != 'declare_parameter' or len(n.args) < 2:
        continue
    try:
        name = ast.literal_eval(n.args[0]); default = ast.literal_eval(n.args[1])
    except (ValueError, TypeError):
        continue
    if not isinstance(name, str):
        continue
    units = '초' if name.endswith(('_s', '_timeout')) else 'm/s' if name in ('escape_speed','escape_speed_min','escape_v_max','unstick_speed','start_speed_cap','shield_speed') else 'm' if name in ('escape_ahead_min','escape_corridor_min','escape_wall_min','escape_pred_gap_min','escape_stationary_s_max','shield_stop_dist','cd_margin','cd_lat') else '無次元 또는 항별 단위'
    node_table.append((n.lineno, f'| `{name}` | `{default}` | {units} | 노드 설정 또는 해당 조건의 임계값 | `{prefix}node.py:{n.lineno}#{name}` |'))
args_path=root/'work/1/lab_diag_results_20261127_172859_1894906_copy_20261127_180207_760301/copies/LAB_ST_2031_o3_B/args.json'
args=json.loads(args_path.read_text(encoding='utf-8'))['argv']; actual=args[args.index('--mppi-params')+1]
param = '''# 파라미터와 적용값

아래 기본값은 CPU 소스 `MPPIParams` 자체의 값으로 실험 덮어쓰기와 다르다. 항목 주석과 사용 분기는 원본이 최종 기준이다. 가중치의 물리 단위는 비용 정의에 따른다.

| 이름 | 소스 기본값 | 단위 | 의미 | 코드 위치 |
|---|---:|---|---|---|
''' + '\n'.join(table) + f'''

## 노드와 정지 해소 추가 설정

| 이름 | 소스 기본값 | 단위 | 의미 | 코드 위치 |
|---|---:|---|---|---|
''' + '\n'.join(row for _, row in sorted(node_table)) + f'''

노드 파라미터의 기본값과 실제 읽는 위치는 {ref('node.py','__init__')}에 있다. 주요 값은 control_rate 40 Hz, k_accel 4.755, k_brake 19.02, lookahead 0, LPF 1, raw 0, cond_decel 0, shield_stuck_escape 0이다. 정지 해소 설정 기본은 {ref('stuck_release.py','EscapeConfig')}에서 확인한다.

## 실제 실행 인자

아래는 `work/1/lab_diag_results_20261127_172859_1894906_copy_20261127_180207_760301/copies/LAB_ST_2031_o3_B/args.json`의 `--mppi-params` 전체다. Berlin, PF, 장애물 seed 2031, 3개, 10랩, 180초, scale 0.7, controller seed 2026이다. 진단 사본의 `gpu`, `diag_log`는 CPU 원본 MPPIParams 필드가 아니다. 명령줄에 별도로 k-brake 7.0, k-accel 2.4가 있으며 덮어쓰기의 6.0, 2.5와 충돌하므로 실행 산출 `extra_params.yaml`과 적용 로그로 우선순위를 확인한다.

```text
{actual}
```

| 항목 | 상태 | 판단 |
|---|---|---|
| shield_stuck_escape | 확정 범위, 실험 ON | 소스 기본 OFF 및 안전 관문 유지. 모든 정지를 해소한다는 뜻 아님 |
| 제어기 seed 2026 | 확정 | 장애물 seed와 별개 |
| 실험 scale 0.7 | 현재 기준 | 추가 튜닝 가능, 성능 목표 충족은 미확정 |
| grp_c_pref, grp_c_min, bounds_margin, obs_margin_d 및 scale 추가 값 | 미정 | 구성 파일로 주입. 값 변경 결과를 기록 |

speed_scaler의 `global_limit`은 기준 경로의 속도 프로필을 배율로 낮추는 외부 경로이며 MPPI 속도비용의 `w_speed`, `vref_gain`, `v_max`, 차량 명령의 `k_accel`, `k_brake`와 서로 다른 파라미터다. `scale=0.7`을 이득이나 `v_max`에 한 번 더 곱하지 않는다. 실제 전달된 scaled waypoint와 런 설정을 확인한다.
'''
write('PARAMS.md',param)

write('TEST_VECTORS.md', '''# 고정 입력 벡터

`vectors/clear.json`, `vectors/obstacle.json`은 CPU 원본 함수를 계측한 한 스텝 결과다. 반경 10m의 인공 원형 트랙, seed 2026, 64표본, 30스텝, ST 2서브스텝, warm start와 직전 입력 0, 측정 조향 0을 사용한다. 64표본은 신속한 구성요소 비교용이며 실험의 1024표본과 같지 않다. 장애물 없음과 shield 발동을 각각 포함한다. 실제 Berlin 맵이나 ROS 콜백, 정지 해소 상태기계의 연속 동작을 검증하는 벡터는 아니다.

생성은 프로젝트 루트에서 `python -B handover/tools/make_vectors.py`로 수행한다. Python 3, NumPy, SciPy가 필요하다. Numba는 선택 사항이며 없으면 원본의 NumPy ST 폴백을 사용한다. 실행 환경과 `numba_fast`가 JSON에 기록된다. 난수 소비를 바꾸지 않도록 원본 메서드를 메모리에서 감싸고 원본을 수정하지 않는다. 각각 상태, 트랙 생성 입력, 장애물, 전체 설정, 선형 보간된 노이즈, clip된 후보, 단계별 비용, 총비용, 가중치, 가중 제어열, 평균 궤적, shield, LPF와 lookahead를 적용한 최종 명령을 저장한다. 선택 공통 속도 상한은 꺼져 있다. `inf`, `-inf`, `nan`은 JSON 문자열이다.

C++에서 동일한 트랙과 입력을 구성한 다음 먼저 `noise`를 주입한다. 후보, stage_costs, total_costs, weights, mean_controls, trajectory, shield, final_command 순으로 비교하고 최초 불일치를 찾는다. 배열 모양·순서, 분기, 비유한값 종류는 정확히 일치해야 한다. 같은 연산과 동일 라이브러리 환경에서는 비트 동일을 진단하고 일반 이식 허용치로 `abs(a-b) <= 1e-12 + 1e-9*abs(reference)`를 제안한다. 경계값의 shield 분기는 오차 허용 없이 일치해야 한다. 합산 순서와 수학 라이브러리 차이로 실패하면 실제 오차를 기록하고 완화 여부를 별도 결정한다. 동일 seed만 입력하는 시험은 난수 알고리즘이 달라 별도의 통계 시험이다.

노이즈는 스케일과 보간 및 후보 0 초기화 후 값이다. 원본 정규 난수 매듭을 저장하지 않으므로 동일 RNG 구현 자체를 검증하는 용도는 아니다. `stage_costs`는 항목별 분해가 아니라 각 스텝에서 항들을 합친 값이다. raw 인식, 그룹 잠금 이월, shield 해소와 ROS 최종 분기 전체는 별도 단위 및 연속 입력 시험이 필요하다.
''')
write('VERIFY.md', '''# 이식 후 검증

1. 단위: TEST_VECTORS의 고정 노이즈 주입으로 배열과 최종 명령을 비교한다. Track 투영·경계, TTC 겹침·접근·무한, 모델의 0.5m/s 전환, 그룹 선택과 잠금, shield 정지 해소의 시간·안전 경계 및 reset, raw 확정·병합과 모든 속도 단계의 분기를 별도 시험한다. 입력 누락과 오래된 pose도 검사한다.
2. 연속 재생: 이전 제어열과 직전 제어, RNG, 트랙 인덱스, 그룹 기억, 조향 필터와 관측기, 정지 해소 상태를 보존하고 같은 입력·시각·잡음으로 비교한다. ROS 입력을 재구성한 기존 trace는 실제 입력과 다를 수 있다.
3. 폐루프는 사용자와 실습실 실행 조건에 따라 별도로 수행한다. Berlin, PF, scale 0.7, 10랩, 시간 제한, 장애물 개수·배치 seed·제어 seed와 패키지 해시를 맞춰 CPU ST와 C++를 쌍 비교한다. 충돌·벽충돌·time_limit·완주, 유효 분모와 제외 사유, 랩 시간 분포를 각각 보고한다. 지시서가 제시한 참고치는 ST 10랩 무충돌 24/33 및 21/30, 랩 중앙 약 12.6초다. 두 비율은 서로 다른 집계이며 합산하지 않는다. 지시서 이외 원자료의 집계 정의는 이 문서 작성 중 독립 확인하지 못했으므로 합격 기준이 아닌 참고치로 취급한다.
4. 지연은 실제 배포 환경에서 40Hz 전체 콜백의 중앙값, p95, p99, 최대와 25ms 초과 비율을 측정한다. 목표 p99 <25ms는 목표이며 실시간 보장은 아니다. 초기 컴파일과 정상 상태를 구분한다.

실습실 번들의 전송과 무결성 검사는 `work/diag2/sweep/bundle14/LAB_DIAG_START.md`, 반복·보존은 같은 폴더의 `LAB_DIAG5.md`를 참고한다. 해당 안내는 과거 진단 번들과 마감 시각이며 C++ 이식 실행기가 아니다. 실제 환경에서 소스와 번들 일치, 마감, 결과 보존 경로를 먼저 확인하고 새 C++ 번들을 별도로 준비한다. 각 판의 args, 설정, 결과와 로그를 보존하고 본인이 시작한 프로세스만 정리한다.

평가 조건은 docs/2026-11-23-final-eval-notice.md를 확인한다. PF를 최종 주행 입력으로 사용하고 GT는 개발 검증용으로만 분리한다.
''')
write('KNOWN_ISSUES.md', '''# 알려진 한계

충돌 자료 `work/diag2/coll/report.md`의 r10은 총 60판 중 시작 충돌을 제외한 57판, 충돌 26사건이다. 아래는 표의 근사 s값을 주변 위치별로 묶은 직접 집계이며 빈 구간은 생략한다. 사건 단위이고 인과관계가 아니다.

| s 근방 m | 사건 수 | 비고 |
|---:|---:|---|
| 10.7–11.4 | 3 | 장애물 2, 벽 1 |
| 15.8–16.7 | 7 | 벽 3, 장애물 4 |
| 19.1–19.3 | 3 | 장애물 |
| 23.0–23.5 | 3 | 장애물 |
| 31.8–32.2 | 5 | 장애물 |
| 40.1–44.2 | 5 | 장애물 |

진단의 감지 지연 표지는 제동거리보다 첫 전달 간격이 짧은 경우 0/26으로 기재되지만 실제 상자 매칭은 21건뿐이다. 이는 센서 최초 raw 시각과 ID 안정성이 없는 근사 분석이며 늦은 감지가 없다는 증명이 아니다. 다봉 평균 정황은 엄격한 대리 조건에서 0/21이며 전 구간 다봉 부재의 증거가 아니다. 충돌 위치는 결과 좌표 최근접 trace 표본이라 실제 접촉 순간과 다를 수 있다.

정지에는 shield 유지형뿐 아니라 shield가 꺼지고 음의 가속을 선택하는 C형도 있다. `work/diag2/crecovery_design.md`의 저속 근시안 및 비용 경쟁은 가설이며 비용항별 반사실은 없어 원인을 확정하지 못했다. 기존 shield 정지 해소는 shield 밖 C형에 발동하지 않는다.

시작점 장애물 접촉은 일반 충돌 성적과 따로 기록한다. 기존 ST/S07 정의는 출발점 (0.47,0.30) 반경 0.15m 및 1초 이내, GP는 t=0이다. 공통 정의는 확정되지 않았고 두 표지를 따로 남긴다. 이번 r10 분석은 시작 충돌 표식과 t≤0.1초를 제외했다. 결과 누락은 무충돌로 처리하지 않는다.

`obs_margin_d` 0.35 또는 0.30 완화는 충돌 증가가 지시서에서 보고된 실패 후보이다. 수치와 적용 대조군은 원시 결과를 재검증하기 전 일반 법칙으로 해석하지 않는다. 물리 충돌 여유를 바꾸는 구조적 수정은 안전성 검증이 필요하다.
''')
write('HISTORY.md', '''# 결정과 출처

- GPU K=4096과 CPU K=1024 비교에서 이점이 확인되지 않고 충돌 수가 같았다는 지시서에 따라 GPU 이식은 제외한다. 실행 경로와 K가 함께 달랐으므로 GPU 또는 K 단독 인과 효과로 해석하지 않는다. 근거 `docs/superpowers/reports/2026-11-25-gpu-k4096-sim36.md`, `2026-11-27-design-multimodal-mppi.md`.
- CPU `pkg_h4_stuck`의 shield 정지 해소를 인수 범위로 채택한다. 기본 OFF이나 진단 실험에는 ON이다. shield 밖 C형 후속 설계는 제안이고 채택된 구현이 아니다.
- 배율 0.7을 현재 비교 조건으로 사용한다. 이는 구조에 박는 상수가 아니라 설정이다.
- 11월 26일 결정 `docs/superpowers/reports/2026-11-26-1105-decision-controller-seed-keep.md`: 컨트롤러 2026 유지, 금지 목록은 장애물 seed에 적용한다.
- 제출 저장소는 `juwjang/ADP`이며 기존 준비 문서 `docs/superpowers/reports/2026-11-25-review-submit-repo-prep.md`는 신규 MPPI 패키지·launch, speed_scaler 변경과 테스트, 후속 패키지 및 설정·테스트의 의존 순서를 구분한다. 11월 25일 로컬 준비 기록은 미커밋 상태였고 원격 현재 상태는 이번에 확인하지 않았다. 강의 배포 코드의 포함 권한과 패치 의존성도 별도로 확인해야 한다.
''')
