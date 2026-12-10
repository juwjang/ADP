# ST82 ROS 계산 지연

## 환경과 고정 조건

- LG 16Z90S-H.ADB9U1, Core Ultra 7 155H(논리 CPU 22개), 물리 RAM 31.56 GiB, WSL 할당 15.39 GiB. Windows 빌드 26300.9974, WSL 2.7.14.0/Linux 6.18.33.2, Docker Engine 29.1.3, 컨테이너 Ubuntu 22.04.4/ROS Humble. 실습실 i5-13400 측정은 미실행이다.
- 측정 전용 `adp-st82-latency-b`는 `misys:forza_full` 이미지 `e59f36ceb44b61eb8ca81d164a518b5466ffbfb43c8290ac0679c870a36520cc`에서 생성했다. 공식 설치 스크립트의 온라인 fetch로 `4cb05186762f478f3bab312f1db52fdd65588373`을 받았다. race_stack 패치 6개를 적용하고 동일 소스의 A/B를 G++ 9.5.0 Release로 빌드했다. 바이너리 SHA256은 `2096441f367433fccc6040fe8933e5ec93b89b3b5dac50013543ed7cbfe8b074`, ST82 YAML은 `b7e42e756e84fd169536d587925e93fd2a6ade61eb51f11742b92329405bcdce`이다.
- Berlin에서 장애물 1 → 3 → 5개 순으로 조건당 한 번 실행했다. `-1`은 race_manager의 무작위 연습 모드다. RViz는 세 판 모두 비활성이다. 원본 이미지 위에 최종 패치의 PF 설정(max_particles 3000, odom_catchup 1)을 사용했다.
- 실행 중 K1024, T30, dt 0.05초, 40 Hz, 속도 배율 1.0, `st_imu=1`, `grp_forget=0.5`, raw obstacle 구독을 확인했다. 아래 행의 파라미터 일치 수는 실제 노드에서 dump한 값과 ST82 YAML의 비교다.
- 실행 그래프에서 MPPI는 /car_state/pose, /car_state/odom, /global_waypoints_scaled, 추적 및 raw 장애물, /vesc/sensors/imu/raw를 구독했다. IMU는 시뮬레이터 bridge에서 공급했다. 제어·측위·인식은 GT 없이 동작했고, 채점기 /scorer는 /car_state/odom_GT를 구독했다. `Racer`, ROS 입력·출력 및 IMU 구독은 주성호 담당이며, IMU를 MPPI에 전달하는 `ControlCore::imu`는 장주원 담당이다.

## 전체 유효 표본

| 장애물 수 | 완료 랩 | 충돌 | 표본 수 | 중앙값(ms) | p95(ms) | p99(ms) | 최대(ms) | 25ms 초과 비율 |
| --- | --- | --- | --- | --- | --- | --- | --- | --- |
| 1 | 10 | 0 | 4139 | 9.98 | 14.39 | 17.04 | 74.30 | 0.02% |
| 3 | 1 | 1 | 7091 | 16.64 | 22.61 | 29.01 | 408.24 | 2.52% |
| 5 | 1 | 1 | 7158 | 16.12 | 21.40 | 25.91 | 119.21 | 1.31% |

| 요청 / 배치 확인 | 종료 조건 | 기동부터 정지 요청 (초) | 랩 합계 (초) | best lap (초) | ST82 파라미터 일치 |
| --- | --- | --- | --- | --- | --- |
| 1 / 1 | 10랩 도달 | 124.78 | 102.003 | 9.65 | 107/107 |
| 3 / 3 | 첫 계측선 통과 후 180초 | 203.22 | 10.976 | 10.976 | 107/107 |
| 5 / 4, 5 | 첫 계측선 통과 후 180초 | 201.45 | 11.79 | 11.79 | 107/107 |

- 장애물 1개. 충돌은 장애물 0건, 벽 0건이었다. trace 4139행과 profile의 행 순서·계산 지연 대조 일치. ROS stamp/시스템 wall 역행 4/4건, 최대 wall 역행 0.756초. profile 시간 역행 0건. 관측된 /drive 발행자는 /mppi_racer, 직접 수신한 양의 속도 명령은 51건이다. 실행 종료 코드 0.

- 장애물 3개. 충돌은 장애물 1건, 벽 0건이었다. trace 7091행과 profile의 행 순서·계산 지연 대조 일치. ROS stamp/시스템 wall 역행 6/6건, 최대 wall 역행 0.783초. profile 시간 역행 0건. 관측된 /drive 발행자는 /mppi_racer, 직접 수신한 양의 속도 명령은 26건이다. 실행 종료 코드 0.

- 장애물 5개. 충돌은 장애물 1건, 벽 0건이었다. trace 7158행과 profile의 행 순서·계산 지연 대조 일치. ROS stamp/시스템 wall 역행 5/5건, 최대 wall 역행 0.787초. profile 시간 역행 0건. 관측된 /drive 발행자는 /mppi_racer, 직접 수신한 양의 속도 명령은 21건이다. 실행 종료 코드 0.

## 측정 경계와 한계

`callback_ms`는 steady clock으로 타이머 콜백 진입부터 `ControlCore::control`, /drive publish와 `core_->published`를 거쳐 채록한다. trace·profile 기록은 이 시점 뒤에 수행되고, 명령 없이 즉시 반환한 주기는 CSV에 없다. 40 Hz의 목표 주기 25ms보다 긴 유효 표본의 비율을 집계했다. 발행률과 전체 타이머의 마감 초과율은 이 계측으로 산출할 수 없다.

팀장 제공 집계기로 정렬한 값의 위치 `(n-1)p/100` 전후를 선형 보간했다. 입력 헤더·빈 파일·누락값·비유한값을 검사했다. 초기·고지연·충돌 뒤 정지 구간을 포함해 기록된 유효 표본 전체를 썼다. 파일의 행 순서와 출력 정밀도 내의 `callback_ms`를 대조했다. trace의 ROS/system clock과 profile의 steady clock은 시간 기준이 다르다. 시각 역행 표본은 보존했고 Windows/WSL 시간 설정은 그대로 사용했다.

공식 스크립트가 시작한 race_manager의 GUI report는 headless 환경에서 디스플레이가 없어 종료했다. 채점 및 장애물 배치 노드는 계속 동작했다. 시뮬레이터의 충돌 정지 뒤 재배치나 재시도 없이 고정 종료 조건까지 기록했다.

## 증거와 재현

- 장애물 1개 SHA256. `profile.csv` `48ff2a92d71852dbaaa974bc5020952232f3b027a058ac3fd491bd7dcd8e8387`, `trace.csv` `f76e4eed499448488a9559a058027e99e4e72baea7f7b67610d1434ff7d9280d`, `race_result_20261211_013606.json` `99bf574d24e893270b645c1c0326b71aad79acff2e5e76a143370af644c608bd`.
- 장애물 3개 SHA256. `profile.csv` `fb212b8ad4832b503c5a776cbbec47211af1f93d200c357bdb5d15d8e92ed8d5`, `trace.csv` `68ba819596bad01912c1174063d7c9feac3cadd76edab2797a06abd370fdc987`, `race_result_20261211_013808.json` `6a9b12b887d5622eec491b61cbdb54922e9a38888e8644f1ef42d79d50f3be92`.
- 장애물 5개 SHA256. `profile.csv` `23fb9baca6527f32731593af4f2a4c996ee3e8bbb706fdb9474cba0ab8762ebb`, `trace.csv` `ed7228caff7f7bf9032aa93ad723736b55bfaf234600445a86062593bbf21444`, `race_result_20261211_014130.json` `ccc4d00c9900c2511e6918b53fa139bc97c5ed7b18500d5e4f82982d1c6113c4`.

```bash
bash /home/misys/run_final_demo.sh 1 -1 --no-rviz
bash /home/misys/run_final_demo.sh 3 -1 --no-rviz
bash /home/misys/run_final_demo.sh 5 -1 --no-rviz
python3 c++2/latency/latency_stats.py <obs1-profile> <obs3-profile> <obs5-profile>
```

판별 기준은 첫 계측선 통과 후 단조 시계로 180초 또는 채점 JSON의 10랩이다. 레이스 결과를 기록한 뒤 스크립트에 SIGINT를 보내 해당 프로세스 그룹을 정리했다. 원시 로그·설정 dump·검증 도구는 로컬 `ADP-st82-evidence/step2` 및 상위 디렉터리에 보존했다. 제공 집계기 원본과 Git 파일의 SHA256은 `014a9ee3345e16792202cc324b5665c9af2a6821d613af1e578f4f9166a042fc`으로 일치한다.
