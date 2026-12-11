"""Analyze one run. Existing callback_ms and optional monotonic timestamps have distinct scopes."""
import argparse
import csv
import json
import math
from pathlib import Path

from restore_gaps import stats


def numeric(rows, name):
    values=[float(row[name]) for row in rows]
    if not all(math.isfinite(v) and v>=0 for v in values):
        raise ValueError("invalid "+name)
    return values


def report(ns):
    if not ns:
        return {"n":0}
    if min(ns)<0:
        raise ValueError("negative interval")
    keys=("n","mean_ms","p50_ms","p95_ms","p99_ms","max_ms","over_25ms","over_25_pct","longest_over_25")
    return dict(zip(keys,stats(ns)))


def summarize(path, warmup):
    with path.open() as f:
        data=list(csv.DictReader(f))
    if not data: raise ValueError("empty input")
    if "receive_monotonic_ns" in data[0] and "event" in data[0]:
        data=[{"drive_receive_ns":row["receive_monotonic_ns"]} for row in data if row["event"]=="drive"]
        if not data: return {"drive_receipts":0}
    output={}
    for label,rows in (("all",data),("warmup",data[:warmup]),("steady",data[warmup:])):
        result={"rows":len(rows)}
        output[label]=result
        if not rows: continue
        if "callback_ms" in rows[0]:
            result["callback_through_bookkeeping"]=report([v*1e6 for v in numeric(rows,"callback_ms")])
        for name in ("cb_start_ns","drive_publish_ns","drive_receive_ns"):
            if name in rows[0]:
                times=[int(row[name]) for row in rows]
                gaps=[b-a for a,b in zip(times,times[1:])]
                result[name+"_interval"]=report(gaps)
                if len(times)>1 and times[-1]>times[0]:
                    result[name+"_hz"]=(len(times)-1)*1e9/(times[-1]-times[0])
        for start in ("cb_start_ns","ready_ns","sensor_ingress_ns"):
            if {start,"drive_publish_ns"}<=rows[0].keys():
                result[start+"_to_publish"]=report([int(r["drive_publish_ns"])-int(r[start]) for r in rows])
        if "rss_kib" in rows[0]:
            result["max_sampled_rss_kib"]=max(int(r["rss_kib"]) for r in rows)
    return output


if __name__=="__main__":
    parser=argparse.ArgumentParser()
    parser.add_argument("csv",type=Path)
    parser.add_argument("--warmup",type=int,default=100)
    args=parser.parse_args()
    if args.warmup<0: parser.error("warmup must be nonnegative")
    print(json.dumps(summarize(args.csv,args.warmup),indent=2))
