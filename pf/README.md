# PF 측정 담당

목표는 같은 Berlin 시뮬에서 `/initialpose` 이후 PF 수렴 시간과 위치 오차를 측정하고, 파티클 노이즈 파라미터 몇 개의 민감도를 표로 정리하는 것이다. 수업 제공 PF 소스는 저장소에 포함하지 않는다.

컨테이너에서 위치와 실제 파라미터 이름을 읽기 전용으로 확인한다.

```bash
ls -la ~/forza_ws/race_stack/particle_filter
rg -n -i 'noise|sigma|std|particle' ~/forza_ws/race_stack/particle_filter
```

`rg`가 없다면 `grep -RniE 'noise|sigma|std|particle' ~/forza_ws/race_stack/particle_filter`를 사용한다. 변경할 파라미터의 이름과 기본값은 실제 코드와 `ros2 param list /particle_filter`로 확인한다. 아래 순서의 실행은 이 환경에서 미검증이다.

```bash
cd ~/forza_ws/race_stack
source ./.activate_forza.sh
source /opt/ros/humble/setup.bash
source install/setup.bash
ros2 launch stack_master base_system_launch.xml map_name:=berlin pose_source:=pf
```

RViz의 **2D Pose Estimate**로 차량 출발 위치와 방향을 지정한다. 초기 지정이 없으면 파티클이 (0,0,0)에 있어 측위가 어긋난다. 필요하면 별도 터미널에서 같은 환경을 source한 후 `ros2 launch race_manager race_manager_launch.xml map_name:=berlin seed:=2026 num_obstacles:=3 plot:=false`를 실행한다. 주행에 들어가기 전 위치를 확인한다.

판당 3분 이내로 초기화 시각부터 측정한다. 같은 초기 위치, 맵, 장애물 조건과 비교 기준을 유지하고, 위치 오차는 개발 진단용 `/car_state/pose_GT`와 `/pf/viz/inferred_pose`의 같은 시각에 가까운 x,y 표본으로 유클리드 거리를 계산한다. 수렴 시간은 예를 들어 오차 0.1 m 이하가 연속 2초 유지되는 첫 시각에서 `/initialpose` 시각을 뺀 값으로 정의하고, 제한 내 수렴하지 않으면 미수렴으로 기록한다. 반복마다 파라미터 하나만 바꾸고 적용 성공 여부와 유효 표본 부재를 기록한다. GT 토픽은 개발 진단용이며 최종 주행의 pose 입력은 PF다. `EV1_posecmp.py`는 두 토픽을 CSV에 기록하며 [시험 묶음 설치](../sim_kit/INSTALL.md)를 참조한다. 동일한 시간 기준의 맞춤과 계산은 별도로 확인해야 한다.

별도 터미널에서 환경을 source한 뒤 초기화 전에 다음을 실행하고, RViz에서 위치를 지정한다. `initialpose.txt`의 메시지 header 시각과 CSV의 `t`가 같은 시뮬 시간 기준인지 확인해 수렴 시간을 계산한다. 두 로그의 표본 시각과 신선도를 비교할 수 없으면 그 판은 유효 수치로 기록하지 않는다. 녹화는 3분 이내에 Ctrl+C로 종료한다.

```bash
python3 ~/EV1_posecmp.py ~/m26/pf_posecmp.csv
```

또 다른 터미널에서 `ros2 topic echo /initialpose > ~/m26/initialpose.txt`를 초기화 전에 시작한다. posecmp는 GT 수신 시 가장 최근 PF를 기록하므로 정확한 동시 표본을 보장하지 않는다. 측정 방법과 명령은 미검증이다.

| 판 | 파라미터와 값 | 초기화 시각 | 수렴 시간(s) | 위치 오차(m) | 유효 표본/미수렴·비고 |
|---|---|---|---|---|---|
| | | | | | |
