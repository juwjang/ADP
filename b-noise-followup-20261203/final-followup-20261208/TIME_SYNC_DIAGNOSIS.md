# 시간 동기화 진단 — 2026-12-08

## 판정

당시 WSL에서 systemd-timesyncd의 NTP 보정이 반복적인 realtime 역행과 ROS default timer 공백에 관여함을 중지·재개 비교로 확인했다. Windows와 WSL 시계가 벌어지는 근본 원인, Hyper-V와 NTP의 경합은 확정하지 못했다. 영구 해결은 미완료다.

| 독립 timer 시험 | 길이 | 역행 횟수 | ROS 최대 공백 ms | >100ms 횟수 | steady 최대 ms |
|---|---:|---:|---:|---:|---:|
| 기존 timesyncd active | 150초 | 5 | 558.778 | 5 | 24.081 |
| 승인된 180초 중지 중 | 150초 | 0 | 21.814 | 0 | 24.495 |
| 자동 원복 후 active | 120초 | 2 | 467.073 | 2 | 30.944 |
| 외부 환경 재시작 후 active | 150초 | 0 | 23.229 | 0 | 26.967 |
| 중단 사고 원복 후 최종 검증 직전 active | 150초 | 0 | 26.449 | 0 | 24.056 |

steady timer의 100ms 초과 공백은 모두 0이었다. 마지막 행은 이전과 다른 부팅 환경이며, 정상화 전체를 NTP 중지 효과로 설명할 수 없다. 전체 수치는 [time_results.json](time_results.json)에 보존했다.

## 관측 근거와 한계

Windows UTC-QPC 150초 측정에서 20ms 초과 step은 0이었다. WSL에서는 4회 -514~-539ms 역행과 NTP 패킷 수 증가가 함께 관측됐다. 패킷 변화 확인 지연은 242~396ms이며 상태 조회 주기는 500ms이므로 정확한 패킷 도착 시각을 뜻하지 않는다. 컨테이너에서도 같은 역행이 나타났다. 센서와 제어기 없이 발생하므로 차량 제어만의 현상이 아니다.

Windows W32Time은 running/automatic, vmictimesync 서비스는 stopped/manual이었다. w32tm은 미동기화(leap 3, stratum 0), 공급자는 time.windows.com,0x9, 마지막 오류는 시간 데이터 없음이었다. WSL 커널은 6.18.33.2-microsoft-standard-WSL2, hv_utils.timesync_implicit=Y, timesyncd는 active/enabled, 최초 poll은 32초였다. Windows build는 26300이며 legacy ProductName 응답만으로 OS 제품명을 단정하지 않았다. Windows 이벤트와 원시 호스트 정보는 공개하지 않는다.

## 조치와 원복 사고

설정 파일, 부팅 enable, Windows 시간, Hyper-V, 커널 파라미터는 변경하지 않았다. 사용자의 별도 승인으로 WSL root에서 서비스만 일시 중지했다. 첫 180초 시험은 자동 재시작을 확인했다.

두 번째 최대 20분 승인에서는 `systemd-run --on-active=1200s /usr/bin/systemctl start systemd-timesyncd`를 먼저 예약했다. 그러나 2026-12-08 01:04:01 +09:00 중지 후 도구 응답이 장시간 지연됐다. 14:01에 확인했을 때 단조 시계 기반 timer는 약 19분을 남기고 서비스는 inactive였다. 호스트/WSL 정지·재개가 원인으로 추정되나 정확한 절전 사건은 확정하지 않는다. 승인된 실제 시각 20분 제한을 지키지 못했다.

발견 즉시 14:01:32 +09:00 `systemctl start systemd-timesyncd`로 원복하고 임시 timer를 중지했다. `active/enabled`, timer `inactive`를 재확인했다. 진행 중이던 비주행 probe는 중단했고 최종 6판은 시작되지 않았다. 이 중단 구간은 유효한 timer/주행 결과에 포함하지 않는다. OnActive timer만으로는 suspend를 포함한 실제 시각의 중지 상한을 보장할 수 없다.

## 재현 및 후속 조치

서비스를 변경하지 않는 독립 검사(소유 시험 컨테이너 실행 중):

```bash
docker exec adp-final-followup-20261208 bash -lc 'source /opt/ros/humble/setup.bash && ROS_DOMAIN_ID=75 ROS_LOCALHOST_ONLY=1 python3 /repair/timer_probe.py --seconds 150 --out /repair/timer-new.json'
systemctl show systemd-timesyncd -p ActiveState -p UnitFileState
timedatectl timesync-status
```

필요할 때의 명시적 원복 명령은 Windows에서 `wsl -d Ubuntu-24.04 -u root -- systemctl start systemd-timesyncd`이다. 현재는 이미 원복돼 추가 호스트 변경이 필요하지 않다. 영구 해결을 위한 Windows 시간 공급자/WSL-Hyper-V 정책 변경은 원인 확인과 별도 승인이 선행되어야 한다. 자동 중지 재현 명령은 제공하지 않는다. 새 중지 시험은 실시간 만료와 재개 시 원복을 설계하고 다시 승인받아야 한다. shim, preload, /clock, timestamp 위조, stale 완화는 사용하지 않았다.

## 실제 6판에서 재발 — 2026-12-09 확인

서비스 active 조건으로 마친 최종 6판 상세 기록에서 약 -418~-553ms 역행이 다시 나타났다. zero seed2/3에는 pose 입력 공백과 stop이 남았다. direct seed2에는 +216.416초 전진 step과 이후 충돌도 있어 환경 이상 판으로 구분했다. 전진 step 공급자는 미확정이다. 직전 150초 검사의 정상 결과를 장기 해결로 확대할 수 없다는 실제 반례다. [최종 현황](FINAL_NOISE_STATUS.md)에 전 판 결과를 보존했다. 추가 서비스 변경 없이 active/enabled 상태를 확인했으며 영구 시간 문제는 미해결로 인수한다.
