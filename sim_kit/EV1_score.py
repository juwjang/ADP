# 필요 경로: /home/misys/forza_ws/race_stack, /home/misys/EV2_run.sh, /home/misys/EV2_sim_eval.py, /home/misys/EV1_posecmp.py, /tmp/codex_mppi_launch.xml, /tmp/mppi_extra_empty.yaml, /tmp/codex_speed_scaler, /tmp/pkg_h4_stuck 또는 /tmp/pkg_h4_combo. 선택 진단은 INSTALL.md 참조.
"""EV1: 한 판의 실험 지표 정리. 제공 race manager 결과(race_result_*.json)를 기준으로 하고 pf-GT 오차는 진단용으로만 기록한다. 읽기 전용.
usage: python3 EV1_score.py <run_dir> [--json out.json]
항목: 연속 무충돌 랩 수(첫 충돌 이전 완주 랩), best lap(연속 무충돌 랩 안의 최소, 참고로 전체 무충돌 최소), 0랩 여부, 충돌(종류·랩·위치), 충돌 후 정지, 장시간 정지(GT 위치 기준 5 s 이상 연속 정지, 충돌 후 정지는 별도),
pf-GT 오차(운행 자세 /car_state/pose, pf 추정 /pf/viz/inferred_pose 각각 전체 평균·p95·최대, 첫 실패 직전 5 s와 정지 시작 시점)."""
import sys, os, json, glob, csv, math
import numpy as np

run = sys.argv[1]
outj = sys.argv[sys.argv.index("--json") + 1] if "--json" in sys.argv else None
R = {"run": os.path.basename(run.rstrip("/"))}
rj = json.load(open(os.path.join(run, "run.json"))) if os.path.exists(os.path.join(run, "run.json")) else {}
R.update(reason=rj.get("reason"), pose_source=rj.get("pose_source"), obstacles=rj.get("obstacles"), seed=rj.get("seed"), seconds=rj.get("seconds"))
f = sorted(glob.glob(os.path.join(run, "race_result_*.json")))
race = json.load(open(f[-1])) if f else {}
laps = race.get("laps", []); ev = race.get("collision_events", [])
lead = []
for l in laps:
    if l.get("total") or l.get("partial"): break
    lead.append(l)
n_clean = len(lead)
if ev: n_clean = min(n_clean, int(ev[0]["lap"]))
lead = lead[:n_clean]
R.update(laps_completed=race.get("laps_completed", 0), clean_laps=n_clean,
         best_lap_clean=min([l["time"] for l in lead], default=None), best_lap_any_clean=race.get("best_lap"),
         zero_lap=(n_clean == 0), lap_times=[l["time"] for l in laps], collisions=race.get("collisions"),
         events=[dict(kind=e["kind"], lap=e["lap"], t=e["t"], x=e["x"], y=e["y"]) for e in ev])
# 시뮬 시간 기준 GT 위치와 pf 오차
pc = os.path.join(run, "posecmp.csv")
if os.path.exists(pc) and os.path.getsize(pc) > 200:
    rows = list(csv.reader(open(pc)))[1:]
    rows = [r for r in rows if len(r) == 11]
    T = np.array([float(r[0]) for r in rows]); A = np.array([[float(x) for x in r[1:10]] for r in rows]); coll = np.array([r[10] for r in rows])
    gt, pf, cs = A[:, 0:2], A[:, 3:5], A[:, 6:8]
    e_cs = np.hypot(*(cs - gt).T); e_pf = np.hypot(*(pf - gt).T)
    ok = ~np.isnan(e_cs) & ~np.isnan(e_pf)
    # 레이스 시작(첫 출발선 통과 이후가 아니라 GT 속도가 0.5 m/s를 처음 넘은 시점)부터만 통계
    sp = np.zeros(len(T))
    if len(T) > 10:
        k = 10; sp[k:] = np.hypot(*(gt[k:] - gt[:-k]).T) / np.maximum(T[k:] - T[:-k], 1e-3)
        # /initialpose가 차를 순간이동시킨 구간(한 행 0.3 m 초과 점프)을 지나는 창은 속도로 세지 않는다
        for j in np.where(np.hypot(*np.diff(gt, axis=0).T) > 0.3)[0] + 1: sp[j:j + k] = 0.0
    mv = np.where(sp > 0.5)[0]; i0 = int(mv[0]) if len(mv) else len(T)
    sel = ok.copy(); sel[:i0] = False
    st = lambda e: dict(mean=float(np.nanmean(e[sel])), p95=float(np.nanpercentile(e[sel], 95)), max=float(np.nanmax(e[sel]))) if sel.any() else None
    R["err_car_state_vs_gt_m"] = st(e_cs); R["err_pf_vs_gt_m"] = st(e_pf)
    # 충돌 상승 에지
    rise = [i for i in range(1, len(coll)) if coll[i] in ("obstacle", "wall") and coll[i - 1] == "none"]
    # 장시간 정지: GT 속도 < 0.1 m/s가 5 s 이상 이어진 구간(출발 전 구간 제외)
    stalls = []; i = i0
    while i < len(T):
        if sp[i] < 0.1:
            j = i
            while j + 1 < len(T) and sp[j + 1] < 0.1: j += 1
            if T[j] - T[i] >= 5.0: stalls.append((i, j))
            i = j + 1
        else:
            i += 1
    def at(i):
        w = (T >= T[i] - 5.0) & (T <= T[i]) & ok
        return dict(t_rel=float(T[i] - T[i0]) if i0 < len(T) else None, cs_m=float(e_cs[i]) if ok[i] else None, pf_m=float(e_pf[i]) if ok[i] else None,
                    cs_5s_max=float(e_cs[w].max()) if w.any() else None, pf_5s_max=float(e_pf[w].max()) if w.any() else None, gt_xy=[float(gt[i, 0]), float(gt[i, 1])])
    after_coll = [s for s in stalls if rise and s[0] >= rise[0] - 5]
    free = [s for s in stalls if not (rise and s[0] >= rise[0] - 5)]
    R["collision_rises"] = [at(i) for i in rise]
    R["stalls_free"] = [dict(dur=float(T[b] - T[a]), **at(a)) for a, b in free]
    R["stall_after_collision"] = [dict(dur=float(T[b] - T[a])) for a, b in after_coll]
    R["long_stop"] = bool(free)
    R["post_collision_stop"] = bool(rise and after_coll)
    R["gt_sim_span_s"] = float(T[-1] - T[i0]) if i0 < len(T) else 0.0
else:
    R["posecmp"] = "없음"
# 실패 유형(규칙: 충돌 > 장시간 정지 > 없음). pf 이탈은 실패 시점 pf 오차가 0.25 m를 넘을 때만 표시(경험적 표시 기준)
ft = "없음"; fe = None
if R.get("events"): ft = "충돌(%s, 랩 %d)" % (R["events"][0]["kind"], R["events"][0]["lap"]); fe = (R.get("collision_rises") or [None])[0]
elif R.get("long_stop"): ft = "교착(정지 %.0f s)" % R["stalls_free"][0]["dur"]; fe = R["stalls_free"][0]
R["failure"] = ft
if fe and fe.get("cs_5s_max") is not None:
    R["failure_pf_err_m"] = dict(cs_at=fe["cs_m"], pf_at=fe["pf_m"], cs_5s_max=fe["cs_5s_max"], pf_5s_max=fe["pf_5s_max"])
    R["pf_drift_flag"] = bool(max(fe["cs_5s_max"], fe["pf_5s_max"]) > 0.25)
sm = R.get("err_car_state_vs_gt_m") or {}
print("%s | obs%s %s seed%s | 종료 %s %.0fs | 연속무충돌 %d랩 best %s (완주 %d랩) | 실패 %s | pf오차 운행 평균 %s p95 %s | 충돌후정지 %s 장시간정지 %s" % (
    R["run"], R["obstacles"], R["pose_source"], R["seed"], R["reason"], R["seconds"] or 0, R["clean_laps"], R["best_lap_clean"], R["laps_completed"], R["failure"],
    "%.3f" % sm["mean"] if sm else "-", "%.3f" % sm["p95"] if sm else "-", R.get("post_collision_stop"), R.get("long_stop")))
if outj: json.dump(R, open(outj, "w"), ensure_ascii=False, indent=1)
