"""Summarize every frozen trial; never turn missing trials into zero success."""
import argparse
import json
from pathlib import Path
from statistics import mean


def average(values):
    values = [v for v in values if isinstance(v, (int, float))]
    return mean(values) if values else None


def metrics(result):
    errors = result.get("errors", {})
    pf = errors.get("pf", {})
    return {
        "laps_completed": result.get("laps_completed"),
        "pf_position_rmse": pf.get("position", {}).get("rmse"),
        "pf_position_p95": pf.get("position", {}).get("p95_abs"),
        "pf_yaw_rmse": pf.get("yaw", {}).get("rmse"),
        "ekf_speed_rmse": errors.get("ekf", {}).get("rmse"),
        "ekf_speed_p95": errors.get("ekf", {}).get("p95_abs"),
        "model_speed_rmse": errors.get("model", {}).get("rmse"),
        "drive_hz": result.get("drive_hz"),
        "callback_p95_ms": (result.get("callback_ms") or {}).get("p95"),
    }


def summarize(manifest, results):
    by_id = {}
    expected = {t["id"] for t in manifest["trials"]}
    for result in results:
        key = result["id"]
        if key not in expected or key in by_id:
            raise ValueError("Unknown or duplicate run ID: " + key)
        by_id[key] = result
    groups = {}
    pairs = []
    baseline = {t["mppi_seed"]: by_id.get(t["id"])
                for t in manifest["trials"] if t["condition"] == "A"}
    for condition in "ABCDE":
        trials = [t for t in manifest["trials"] if t["condition"] == condition]
        attempts = [by_id[t["id"]] for t in trials if t["id"] in by_id]
        driven = [r for r in attempts if r.get("window_header_seconds") is not None]
        complete = [by_id[t["id"]] for t in trials if t["id"] in by_id
                    and by_id[t["id"]].get("laps_completed", 0) >= t["laps"]
                    and by_id[t["id"]].get("window_header_seconds") is not None
                    and by_id[t["id"]].get("reason") not in ("collision", "timeout", "stall", "setup_failed", "setup_error")]
        reasons = {}
        for r in attempts:
            reason = r.get("reason", "unknown")
            reasons[reason] = reasons.get(reason, 0) + 1
        groups[condition] = {
            "planned": len(trials), "attempted": len(attempts),
            "not_run": [t["id"] for t in trials if t["id"] not in by_id],
            "driven": len(driven), "without_drive": len(attempts)-len(driven),
            "completed": len(complete),
            "completion_rate_all_attempts": len(complete)/len(attempts) if attempts else None,
            "completion_rate_driven": len(complete)/len(driven) if driven else None,
            "termination_reasons": reasons,
            "mean_metrics_driven": {k: average([metrics(r)[k] for r in driven])
                                    for k in metrics({})},
            "best_lap_mean_completed_only": average([r.get("best_lap") for r in complete]),
            "attempts": attempts,
        }
        if condition == "A":
            continue
        for t in trials:
            r = by_id.get(t["id"])
            a = baseline[t["mppi_seed"]]
            available = (r is not None and a is not None
                         and r.get("window_header_seconds") is not None
                         and a.get("window_header_seconds") is not None)
            delta = {}
            if available:
                rm, am = metrics(r), metrics(a)
                delta = {k: rm[k]-am[k] if rm[k] is not None and am[k] is not None else None
                         for k in rm}
            pairs.append({"id": t["id"], "mppi_seed": t["mppi_seed"],
                          "available": available, "condition_minus_A": delta})
    return {"conditions": groups, "paired": pairs,
            "limitations": "Five seeds per group. Descriptive run-level means, not pooled-sample RMSE. Missing metrics are null. Partial laps excluded. Paired errors may span different drive durations; inspect retained attempts and collision windows before attributing causality."}


if __name__ == "__main__":
    parser = argparse.ArgumentParser()
    parser.add_argument("--manifest", default=str(Path(__file__).with_name("trial_manifest.json")))
    parser.add_argument("--results", help="run_matrix summary.json; omit for an unexecuted matrix")
    parser.add_argument("--out", required=True)
    args = parser.parse_args()
    result = summarize(json.loads(Path(args.manifest).read_text()),
                       json.loads(Path(args.results).read_text()) if args.results else [])
    Path(args.out).write_text(json.dumps(result, indent=2, allow_nan=False)+"\n")
