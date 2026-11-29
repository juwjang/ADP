# MPPI 2단계 소스

`mppi_racer/`와 `test/`는 2단계 Python 원본이다. 신규 `margin_squeeze`, `grp_merge`, `grp_ramp_k`는 기본 OFF, `grp_pair_w` 기본 0.0이다. 1단계 포팅과 벡터 검증 후 적용한다. 아래는 기존 `grp_plan=1,grp_clearance=1` 실험 설정에 추가하는 Y+clip 덮어쓰기다.

```text
grp_merge=1,margin_squeeze=1,grp_ramp_k=1,grp_cl_w=50.0,grp_c_min=0.05,squeeze_floor_d=0.05,bounds_margin=0.08
```

실험 결과, 한계와 OFF 동등성 조건은 [2단계 인수 문서](../../docs/handover/phase2/PHASE2.md), 사용법은 [시험 묶음](../../sim_kit/INSTALL.md)을 확인한다. 기본 OFF 자체가 실행 동등성 검증 완료를 뜻하지 않는다.
