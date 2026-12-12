# ADP
자율주행프로그램_17조

## MPPI 플래너 준비본

MPPI 플래너·제어기 패키지와 race_stack 변경 패치를 모은 준비본이다. 기본 비활성인 정지 해소 기능은 shield 정지 상태의 제한된 조건에서 저속 이동을 시도한다. [구현과 오프라인 검증](docs/2026-11-25-stuck-release-impl.md)을 참고한다.

Berlin, PF 측위, 속도 배율 0.7, seed 2027–2038, 장애물 1·3·5개 시험에서 유효 33설정 중 25설정이 10랩을 완주했고 충돌은 7건이었다. [조건과 무효 판정, 제한](docs/2026-11-25-stuck-release-sim36.md)을 함께 확인해야 한다. 다른 조건에서의 안전성이나 최종 평가 성적을 보장하지 않는다.

```text
mppi/mppi_racer/        플래너 패키지와 테스트
mppi/race_stack_patches/ 런치 파일과 speed_scaler 변경 패치
mppi/gpu/               GPU 설계 안내
docs/                   실험·설계·평가 공지 정리
experiments/            실험 스크립트와 결과 표
```

### 알려진 한계와 TODO

- 저장소 경로의 파일을 실제 race_stack 설치 경로에 배치하는 방법은 미확정이다. 실행 명령과 함께 검증 후 작성한다.
- 최종 평가용 `/home/misys/README.md`의 네 필수 절과 설치 스크립트 등은 [평가 공지 정리](docs/2026-11-23-final-eval-notice.md)를 따른다.
- 정지 해소는 기본 off이며 다른 정지 유형과 충돌은 남아 있다. GPU 구현은 이 준비본에 포함되지 않는다.
- 시험 스크립트는 원래 실험 환경을 전제로 하며 그대로 재현되는지 확인하지 않았다.

## MPPI 이식과 시험 자료

현재 CPU Python MPPI를 1단계 기준으로 C++에 이식하고, 기본 OFF인 2단계 기능은 벡터 검증 뒤 적용한다. 설정 Y의 기록은 소표본이며 0.8 조건에서 실패가 남아 있다. 실제 C++ 통합과 배포 환경의 빌드·주행은 별도 검증이 필요하다.

- [c++1](c++1/README.md): 담당 이주환, 수치 핵심과 기준 테스트.
- [c++2](c++2/README.md): 담당 주성호, 그룹 계획과 ROS.
- [pf](pf/README.md): PF 수렴 시간과 위치 오차 측정.
- [sim_kit](sim_kit/INSTALL.md): 기본 이미지 설치, 패치 및 시험 실행 안내.
- [mppi/phase2](mppi/phase2/README.md): 2단계 소스, 테스트, 권장 설정.
- [docs/handover](docs/handover/README.md): 알고리즘, 벡터, 검증과 인수 자료.

기존에 미확정이던 배치 방법은 [sim_kit/INSTALL.md](sim_kit/INSTALL.md)에 정리했다. 명령은 실제 컨테이너에서 아직 검증하지 않았다.
