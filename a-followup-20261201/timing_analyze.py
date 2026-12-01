"""Offline timing analysis (담당 A 이주환). Run with Python 3.10+ from the ADP checkout."""
import argparse
import csv
from collections import Counter
from dataclasses import dataclass
import json
from pathlib import Path
import sys

# Keep the historical calculation, including nearest rank and ms rounding.
sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "step5-prep-20261201"))
from timing import numeric, report as step5_stats

INPUTS = ("pose", "odom", "waypoint", "tracked", "raw")
STAMPS = ("cb_start_ns", "core_start_ns", "step_start_ns", "step_end_ns",
          "core_end_ns", "publish_begin_ns", "publish_end_ns", "bookkeeping_end_ns", "cb_end_ns")
OUTCOMES = {
    "published_normal": 1, "published_stop": 1, "skipped_not_ready": 0,
    "publish_error": 0, "unknown_skip": 0, "exception": None,
}
SPANS = {
    "callback": ("cb_start_ns", "cb_end_ns"),
    "callback_to_publish": ("cb_start_ns", "publish_end_ns"),
    "publish_call": ("publish_begin_ns", "publish_end_ns"),
    "core": ("core_start_ns", "core_end_ns"),
    "step": ("step_start_ns", "step_end_ns"),
    "ready_to_publish": ("ready_ns", "publish_end_ns"),
}
DEADLINE = 25_000_000
WARMUP = 100


def check(ok, message):
    if not ok:
        raise ValueError(message)


def uint(value, name, bits=64):
    if type(value) is int:
        number = value
    else:
        check(isinstance(value, str) and value.isascii() and value.isdecimal(),
              f"{name}: expected unsigned integer, got {value!r}")
        number = int(value)
    check(0 <= number < 2**bits, f"{name}: out of range")
    return number


def optional(row, name, bits=63):
    value = row.get(name, "")
    return uint(value, name, bits) if value != "" else None


def read_csv(path, required, *, report=None):
    with path.open(encoding="utf-8-sig", newline="") as file:
        reader = csv.DictReader(file, strict=True)
        columns = reader.fieldnames or []
        check(len(columns) == len(set(columns)) and "" not in columns, f"{path.name}: invalid header")
        check(set(required) <= set(columns), f"{path.name}: missing {sorted(set(required)-set(columns))}")
        rows = []
        try:
            for row in reader:
                check(None not in row and None not in row.values(), f"{path.name}:{reader.line_num}: row width")
                rows.append(row)
        finally:
            if report is not None:
                report["observed_rows"] = len(rows)
        return columns, rows


@dataclass
class Callback:
    number: int
    start: int
    publish: int | None
    outcome: str
    reason: str
    spans: dict


def load_events(path, run_id, warnings):
    _, rows = read_csv(path, ("run_id", "kind", "received_seq", "ingress_ns", "clock_domain", "accepted"))
    events = {}
    counts = Counter()
    previous_time = {}
    for row in rows:
        kind = row["kind"]
        check(row["run_id"] == run_id and kind in INPUTS, "input event: wrong run or kind")
        seq = uint(row["received_seq"], "received_seq")
        counts[kind] += 1
        check(seq == counts[kind], f"{kind}: missing, duplicated or reordered received_seq at {seq}")
        clock = row["clock_domain"]
        ingress = uint(row["ingress_ns"], "ingress_ns", 63)
        check(clock and row["accepted"] in ("0", "1"), f"{kind}/{seq}: invalid clock or accepted flag")
        check(ingress >= previous_time.get((kind, clock), 0), f"{kind}/{seq}: ingress time regressed")
        previous_time[kind, clock] = ingress
        try:
            header = optional(row, "header_stamp_ns")
        except ValueError:
            header = None
            warnings.add(f"{kind}: invalid header stamp; header-to-publish unavailable for this pair")
        generation = optional(row, "geometry_generation", 64)
        events[kind, seq] = (row["accepted"] == "1", ingress, clock, header,
                             row.get("header_clock_domain"), generation)
    return events, counts


def read_callback(row, domain, events, warnings):
    number = uint(row["callback_id"], "callback_id")
    check(row.get("clock_domain", domain) == domain, "callback clock domain differs from metadata")
    t = {name: optional(row, name) for name in (*STAMPS, "ready_ns", "timer_expected_ns")}
    check(t["cb_start_ns"] is not None, "missing cb_start_ns")
    if t["cb_end_ns"] is None:
        warnings.add("Some cb_end_ns values are missing; callback duration uses only closed spans")
    ordered = [t[name] for name in STAMPS if t[name] is not None]
    check(ordered == sorted(ordered), "timestamp order")
    if t["ready_ns"] is not None:
        check(t["ready_ns"] <= t["cb_start_ns"], "ready after callback entry")
    published = uint(row["published"], "published", 1)
    outcome = row["outcome"]
    check(outcome in OUTCOMES and OUTCOMES[outcome] in (None, published), "inconsistent outcome/published")
    check(row["reason"].strip(), "missing reason (use unknown when unobserved)")
    pub = t["publish_end_ns"]
    check(published == (pub is not None), "publish_end_ns must identify a successful return")
    if published:
        check(t["publish_begin_ns"] is not None, "missing publish_begin_ns")
    else:
        check(t["bookkeeping_end_ns"] is None, "bookkeeping without publication")
        if outcome not in ("publish_error", "exception"):
            check(t["publish_begin_ns"] is None, "publish attempt on skipped callback")
    if outcome == "publish_error":
        check(t["publish_begin_ns"] is not None, "publish_error without attempt")
    error_flag = optional(row, "publish_error", 1)
    if error_flag is not None:
        failed_call = t["publish_begin_ns"] is not None and not published
        check(error_flag == failed_call, "publish_error disagrees with publish call boundaries")
    for name in ("stop", "shield", "escape_active"):
        flag = optional(row, name, 1)
        if name == "stop" and flag is not None and outcome.startswith("published_"):
            check(flag == (outcome == "published_stop"), "stop flag disagrees with outcome")
    for stage in ("core", "step"):
        begin, end = t[stage+"_start_ns"], t[stage+"_end_ns"]
        check((begin is None) == (end is None) or (outcome == "exception" and end is None),
              f"incomplete {stage} span")
    spans = {name: t[end]-t[start] for name, (start, end) in SPANS.items()
             if t[start] is not None and t[end] is not None}
    if t["timer_expected_ns"] is not None:
        spans["timer_lateness"] = max(0, t["cb_start_ns"] - t["timer_expected_ns"])
    generation = optional(row, "geometry_generation", 64)
    for kind in INPUTS:
        seq = optional(row, kind+"_seq", 64)
        mirrored = optional(row, kind+"_ingress_ns")
        if seq is None:
            check(mirrored is None, f"{kind}: ingress without consumed sequence")
            continue
        event = events.get((kind, seq))
        check(event and event[0], f"{kind}/{seq}: missing or rejected input reference")
        _, ingress, clock, header, header_clock, event_generation = event
        if kind == "waypoint" and generation is not None and event_generation is not None:
            check(generation == event_generation, f"{kind}/{seq}: geometry generation mismatch")
        check(mirrored is None or mirrored == ingress, f"{kind}/{seq}: inconsistent ingress")
        if clock == domain:
            check(ingress <= t["cb_start_ns"], f"{kind}/{seq}: consumed before ingress")
            spans[kind+"_age"] = t["cb_start_ns"] - ingress
            if published:
                spans[kind+"_ingress_to_publish"] = pub - ingress
        else:
            warnings.add(f"{kind}: ingress clock differs; age and ingress-to-publish unavailable for this pair")
        if header and header_clock == domain:
            check(header <= t["cb_start_ns"], f"{kind}/{seq}: header after consumed snapshot")
            if clock == domain:
                check(header <= ingress, f"{kind}/{seq}: header after ingress")
            if published:
                spans[kind+"_header_to_publish"] = pub - header
        elif header is not None and (not header or header_clock != domain):
            warnings.add(f"{kind}: zero or unsynchronized header; header-to-publish unavailable for this pair")
    return Callback(number, t["cb_start_ns"], pub, outcome, row["reason"], spans), ordered[-1]


def metric(samples):
    valid = [v for v in samples if v is not None]
    if not valid:
        return {"n": 0, "status": "unavailable"}
    result = step5_stats(valid)
    streak = longest = 0
    for value in samples:
        streak = streak + 1 if value is not None and value > DEADLINE else 0
        longest = max(longest, streak)
    result["longest_over_25"] = longest
    return result


def intervals(times):
    return [b-a for a, b in zip(times, times[1:])]


def scope(rows):
    starts = [r.start for r in rows]
    pubs = [r.publish for r in rows if r.publish is not None]
    metric_names = [*SPANS, "timer_lateness"]
    for kind in INPUTS:
        metric_names.extend(kind+suffix for suffix in ("_age", "_ingress_to_publish", "_header_to_publish"))
    metrics = {name: metric([r.spans.get(name) for r in rows]) for name in metric_names}
    metrics["timer_interval"] = metric(intervals(starts))
    metrics["publish_interval"] = metric(intervals(pubs))
    elapsed = pubs[-1]-pubs[0] if len(pubs) >= 2 else 0
    return {
        "callbacks": len(rows), "published": len(pubs), "unpublished": len(rows)-len(pubs),
        "unpublished_pct": 100*(len(rows)-len(pubs))/len(rows) if rows else None,
        "publish_hz": (len(pubs)-1)*1e9/elapsed if elapsed else None,
        "publish_window_ns": elapsed if len(pubs) >= 2 else None,
        "outcomes": dict(Counter(r.outcome for r in rows)),
        "reasons": dict(Counter(r.reason for r in rows)), "metrics": metrics,
    }


def native(path, result):
    errors = result["errors"]
    try:
        meta = json.loads((path/"run_metadata.json").read_text(encoding="utf-8"))
    except (ValueError, OSError) as exc:
        errors.append(f"run_metadata.json: {exc}")
        meta = {}
    valid_schema = isinstance(meta, dict) and type(meta.get("schema_version")) is int and meta["schema_version"] == 1
    if valid_schema:
        for key in ("run_id", "config_id", "writer_status", "termination"):
            if isinstance(meta.get(key), str):
                result[key] = meta[key]
        if meta.get("writer_status") != "finalized":
            errors.append("missing final writer seal (writer_status must be finalized)")
        if meta.get("termination") not in ("completed", "setup_error", "run_error"):
            errors.append("missing or unknown final execution outcome")
        for key in ("callback_count", "log_dropped_count"):
            try:
                result[key] = uint(meta.get(key), key)
            except ValueError as exc:
                errors.append(str(exc))
        if result.get("log_dropped_count"):
            errors.append(f"writer reported {result['log_dropped_count']} dropped records")
    _, source = read_csv(path/"callback_timing.csv", ("run_id", "callback_id", "cb_start_ns",
                         "cb_end_ns", "published", "outcome", "reason", "publish_begin_ns", "publish_end_ns"),
                         report=result)
    check(valid_schema, "unsupported schema_version")
    run_id, domain = meta["run_id"], meta["clock_domain"]
    check(isinstance(run_id, str) and run_id.strip(), "empty run_id")
    check(isinstance(domain, str) and domain.startswith("steady:") and domain[7:], "invalid steady clock domain")
    check(isinstance(meta["config_id"], str) and meta["config_id"].strip(), "empty config_id")
    if "callback_count" not in result or "log_dropped_count" not in result:
        return
    expected, losses = result["callback_count"], result["log_dropped_count"]
    ids = [uint(row["callback_id"], "callback_id") for row in source]
    present = {i for i in ids if 1 <= i <= expected}
    result["missing_callbacks"] = expected-len(present)
    if result["missing_callbacks"] or ids != list(range(1, len(ids)+1)) or len(ids) != expected:
        errors.append("callback ID sequence or final callback_count mismatch")
        bounds = [0, *sorted(present), expected+1]
        result["missing_id_ranges"] = [[a+1, b-1] for a, b in zip(bounds, bounds[1:]) if b-a > 1]
    warnings = set()
    events, counts = load_events(path/"input_events.csv", run_id, warnings)
    check(isinstance(meta.get("input_counts"), dict) and set(meta["input_counts"]) == set(INPUTS),
          "final input_counts must cover all five streams")
    for kind in INPUTS:
        check(counts[kind] == uint(meta["input_counts"][kind], kind), f"{kind}: final input count mismatch")
    rows = []
    last_time = last_dropped = 0
    for index, row in enumerate(source, 2):
        try:
            check(row["run_id"] == run_id, "wrong run_id")
            cb, last_stamp = read_callback(row, domain, events, warnings)
            check(cb.start >= last_time, "overlapping or reversed callback time")
            last_time = last_stamp
            dropped = optional(row, "log_dropped_count", 64)
            if dropped is not None:
                check(last_dropped <= dropped <= losses, "invalid cumulative drop count")
                last_dropped = dropped
            rows.append(cb)
        except ValueError as exc:
            errors.append(f"callback_timing.csv:{index}: {exc}")
    result["warnings"] = sorted(warnings)
    if errors:
        return
    cutoff = len(rows)
    published = 0
    for i, cb in enumerate(rows, 1):
        published += cb.publish is not None
        if published == WARMUP:
            cutoff = i
            break
    result["scopes"] = {label: scope(part) for label, part in
                        (("all", rows), ("warmup", rows[:cutoff]), ("steady", rows[cutoff:]))}
    result["unavailable"] = ["DDS drops", "executor-ready without ready_ns",
                             "sensor-to-publish without a matching nonzero header clock"]


def legacy_scope(rows):
    """Step 5 fields and denominators, using the already validated CSV rows."""
    result = {"rows": len(rows)}
    if not rows:
        return result
    fields = rows[0]
    if "callback_ms" in fields:
        result["callback_through_bookkeeping"] = step5_stats([v*1e6 for v in numeric(rows, "callback_ms")])
    for name in ("cb_start_ns", "drive_publish_ns", "drive_receive_ns"):
        if name in fields:
            times = [int(row[name]) for row in rows]
            result[name+"_interval"] = step5_stats(intervals(times))
            if times[-1] > times[0]:
                result[name+"_hz"] = (len(times)-1)*1e9/(times[-1]-times[0])
    if "drive_publish_ns" in fields:
        for start in ("cb_start_ns", "ready_ns", "sensor_ingress_ns"):
            if start in fields:
                result[start+"_to_publish"] = step5_stats([int(r["drive_publish_ns"])-int(r[start]) for r in rows])
    if "rss_kib" in fields:
        result["max_sampled_rss_kib"] = max(int(row["rss_kib"]) for row in rows)
    return result


def legacy(path, result, clock_domain):
    columns, rows = read_csv(path, (), report=result)
    ids = set()
    if "run_id" in columns:
        ids = {row["run_id"] if row["run_id"].strip() else "" for row in rows}
    check(len(ids) <= 1, "ambiguous legacy run_id: mixed IDs or blank and explicit IDs")
    result["run_id"] = next(iter(ids), "") or path.stem
    recorder = {"event", "receive_monotonic_ns"} <= set(columns)
    timestamp_columns = set(columns) & {"cb_start_ns", "drive_publish_ns", "drive_receive_ns",
                                       "ready_ns", "sensor_ingress_ns"}
    supported = recorder or "callback_ms" in columns or bool(
        timestamp_columns & {"cb_start_ns", "drive_publish_ns", "drive_receive_ns"})
    check("callback_id" not in columns and "published" not in columns and
          supported, "unknown legacy schema")
    if len(timestamp_columns) > 1:
        check(clock_domain and clock_domain.startswith("steady:") and clock_domain[7:],
              "multiple legacy timestamps need a verified --legacy-clock-domain")
        for row in rows:
            for name in ["clock_domain", *(col[:-3]+"_clock_domain" for col in timestamp_columns)]:
                check(row.get(name, clock_domain) == clock_domain, f"{name}: conflicting legacy clocks")
        result["legacy_clock_domain"] = clock_domain
    domains = set()
    for row in rows:
        if "callback_ms" in row:
            check(0 <= float(row["callback_ms"]) < 2**63/1e6, "invalid legacy callback_ms")
        for name in timestamp_columns:
            uint(row[name], name, 63)
            domains.add(row.get(name[:-3]+"_clock_domain", row.get("clock_domain", clock_domain)))
        if recorder and row["event"] == "drive":
            uint(row["receive_monotonic_ns"], "receive_monotonic_ns", 63)
            domains.add(row.get("receive_monotonic_clock_domain", row.get("clock_domain", clock_domain)))
    check(len(domains) <= 1, "legacy timestamp domain changed within the file")
    result.update(config_id=None, unavailable=["total timer callbacks", "unpublished rate"])
    if not {"cb_start_ns", "drive_publish_ns"} <= timestamp_columns:
        result["unavailable"].append("callback-to-publish")
    if recorder:
        rows = [{"drive_receive_ns": row["receive_monotonic_ns"]} for row in rows if row["event"] == "drive"]
    if recorder and not rows:
        result["legacy"] = {"drive_receipts": 0}
    else:
        check(rows, "empty input")
        result["legacy"] = {label: legacy_scope(part) for label, part in
                            (("all", rows), ("warmup", rows[:WARMUP]), ("steady", rows[WARMUP:]))}
    result["warnings"] = ["Only recorded publications or subscriber receipts are represented."]


def analyze(path, legacy_clock_domain=None):
    result = {"source": str(path), "format": "v1" if path.is_dir() else "step5", "errors": []}
    try:
        if path.is_dir():
            native(path, result)
        else:
            legacy(path, result, legacy_clock_domain)
    except (OSError, ValueError, KeyError, csv.Error) as exc:
        result["errors"].append(str(exc))
    result["integrity"] = "incomplete" if result["errors"] else ("legacy_partial" if path.is_file() else "ok")
    return result


def analyze_batch(paths, legacy_clock_domain=None):
    results = [analyze(path, legacy_clock_domain) for path in paths]
    counts = Counter(r["run_id"] for r in results if r["format"] == "v1" and r.get("run_id"))
    for report in results:
        run_id = report.get("run_id")
        if report["format"] == "v1" and counts[run_id] > 1:
            report["errors"].append(f"duplicate run_id {run_id!r} in {counts[run_id]} v1 inputs")
            report["integrity"] = "incomplete"
            report.pop("scopes", None)
    return results


def csv_rows(result):
    """Long form keeps counts, units, run diagnostics and metric denominators together."""
    def flatten(obj, keys):
        if isinstance(obj, dict):
            for key, value in obj.items():
                yield from flatten(value, [*keys, key])
        elif isinstance(obj, list):
            for value in obj:
                yield keys, value
        else:
            yield keys, obj

    for key, value in result.items():
        if key in ("source", "run_id", "config_id", "integrity", "format"):
            continue
        if key in ("scopes", "legacy") and isinstance(value, dict):
            for phase, data in value.items():
                for keys, item in flatten(data, []):
                    yield phase, ".".join(keys) or phase, item
        else:
            for keys, item in flatten(value, [key]):
                yield "run", ".".join(keys), item


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("inputs", type=Path, nargs="+", help="one v1 directory per run, or a Step 5 CSV")
    parser.add_argument("--out", type=Path, required=True, help="new summary directory")
    parser.add_argument("--legacy-clock-domain", help="verified common steady domain for optional Step 5 clock columns")
    args = parser.parse_args()
    results = analyze_batch(args.inputs, args.legacy_clock_domain)
    try:
        args.out.mkdir(parents=True, exist_ok=False)
        (args.out/"summary.json").write_text(json.dumps(results, indent=2, ensure_ascii=False,
                                             allow_nan=False)+"\n", encoding="utf-8")
        with (args.out/"summary.csv").open("x", encoding="utf-8", newline="") as file:
            writer = csv.writer(file)
            keys = ("source", "format", "run_id", "config_id", "integrity")
            writer.writerow([*keys, "scope", "field", "value"])
            for result in results:
                for line in csv_rows(result):
                    writer.writerow([*(result.get(key) for key in keys), *line])
    except OSError as exc:
        parser.exit(2, f"{exc}\n")
    return int(any(r["errors"] for r in results))


if __name__ == "__main__":
    sys.exit(main())
