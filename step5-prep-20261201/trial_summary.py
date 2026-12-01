"""Offline evaluation metadata. Preserve missing observations, incomplete laps and wiring failures."""
import csv
import json
import re
import sys
from pathlib import Path


def summarize(out):
    stage=(out/"stage").read_text().strip()
    result={"stage":stage,"shield_episodes":None,"shield_duration_s":None,"escape_episodes":None}
    path=out/"controller/run.json"
    if not path.exists():
        result["reason"]="setup_error"
        return result
    run=json.loads(path.read_text())
    result.update(run)
    beginning=run["first_drive_receive_ns"]
    if beginning is None: return result
    score=out/"score.json"
    result["score"]=json.loads(score.read_text()) if score.is_file() else None
    with (out/"controller/events.csv").open() as f:
        rows=[r for r in csv.DictReader(f) if int(r["receive_monotonic_ns"])>=beginning]
    for key in ("raw","tracked"):
        counts=[int(r["value"]) for r in rows if r["event"]==key]
        result[key]={"messages":len(counts),"empty":counts.count(0),"max_count":max(counts,default=None)}
    result["reverse_commands"]=sum(r["event"]=="drive" and float(r["value"])<0 for r in rows)
    contact=None
    stopped=None
    last=None
    stalls=[]
    def close_stall():
        if stopped is not None and last-stopped>=5_000_000_000:
            stalls.append({"start_s":(stopped-beginning)/1e9,"duration_s":(last-stopped)/1e9,
                           "contact_observed_by_end":contact is not None and contact<=last})
    for row in rows:
        t=int(row["receive_monotonic_ns"])
        if row["event"]=="scorer_contact" and row["value"] in ("wall","obstacle") and contact is None:
            contact=t
        if row["event"]!="odom_speed": continue
        if last is not None and t-last>500_000_000:
            close_stall();stopped=None
        if abs(float(row["value"]))<.1:
            if stopped is None: stopped=t
        elif stopped is not None:
            close_stall();stopped=None
        last=t
    close_stall()
    result["stops_ge_5s_ekf"]=stalls
    race=out/"race.log"
    if race.is_file():
        events=re.findall(r'lap (\d+) \[.*?\]: (\d+) obstacles [^\n]*',race.read_text(errors="replace"))
        result["placed_by_lap"]={k:int(v) for k,v in events}
        result["short_placement_laps"]=[int(k) for k,v in events if int(v)!=run["obstacles"]]
    return result


if __name__=="__main__":
    print(json.dumps(summarize(Path(sys.argv[1])),indent=2,ensure_ascii=False))
