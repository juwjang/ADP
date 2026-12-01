"""Summarize preserved per-run steady-clock counters. No benchmark execution."""
import argparse
import csv
import hashlib
import itertools
import math
import statistics
from pathlib import Path


def stats(ns):
    s = sorted(ns)
    quantiles = [s[math.ceil(q*len(s))-1] for q in (.5,.95,.99,1.)]
    runs = [sum(1 for _ in g) for over,g in itertools.groupby(ns,lambda x:x>25_000_000) if over]
    return [len(s), *[round(v/1e6,6) for v in [statistics.mean(ns), *quantiles]], sum(runs),
            round(100*sum(runs)/len(s),6),max(runs,default=0)]


def restore(src, out):
    out.mkdir()
    hashes=[]
    def load(p):
        hashes.append(f"{hashlib.sha256(p.read_bytes()).hexdigest()}  {p.relative_to(src)}")
        with p.open() as f: return list(csv.DictReader(f))
    header=["mode","rep","obs","version","scope","samples","mean_ms","p50_ms","p95_ms","p99_ms","max_ms","over25","over_pct","longest"]
    with (out/"summary.csv").open("x") as f:
        writer=csv.writer(f);writer.writerow(header)
        for mode,rep,n,ver in itertools.product(("plain","split"),(1,2),(0,3,5),("base","new")):
            directory=src/"logs"/f"{mode}-{rep}-{n}-{ver}"
            rows=load(directory/"callbacks.csv")
            assert len(rows)==(1100 if mode=="plain" else 500)
            for i,r in enumerate(rows):
                assert [int(r[k]) for k in ("rep","observations","callback","warmup","group_n","evaluations")]==[rep,n,i,int(i<100),n,32 if n else 0]
            writer.writerow([mode,rep,n,ver,"step",*stats([int(r["step_ns"]) for r in rows[100:]])])
            if mode=="split":
                spans=load(directory/"spans.csv")
                assert len(spans)==len(rows)
                for i,r in enumerate(spans):
                    assert [int(r[k]) for k in ("rep","n","i")]==[rep,n,i]
                for k in ("plan","candidate","frenet","fields","relative","dref","gaps","obstacle","ttc"):
                    writer.writerow([mode,rep,n,ver,k,*stats([int(r[k]) for r in spans[100:]])])
    (out/"raw.sha256").write_text("\n".join(sorted(hashes))+"\n")


if __name__=="__main__":
    p=argparse.ArgumentParser()
    p.add_argument("source",type=Path);p.add_argument("output",type=Path)
    args=p.parse_args();restore(args.source,args.output)
