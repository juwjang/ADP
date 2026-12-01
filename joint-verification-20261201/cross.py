"""Compare typed official actual-B fields with B's serialized fields, by case/callback."""
import hashlib
import json
import os
from pathlib import Path

import numpy as np

from strict import SCENARIOS, Trace

out, base = (Path(os.environ[k]) for k in ("OUT", "BASE"))
mapping = {"mean_controls":"u_after", "stage":"stage_cost", "ttc":"candidate_ttc", "totals":"total_costs",
           "knots_s":"group.knots_s", "knots_d":"group.knots_d", "sides":"group.sides",
           "group_cost":"group.cost","n":"group.n","car_s":"group.car_s"}
extra_mapping = {"projection_idx":"projection.idx","side_memory":"side_memory","idx":"idx_after",
                 "obs_mode":"obs_mode","group_present":"group_present"}
counts = {}
fields = {}
checks = {}


def same(x, y, label):
    x, y = np.asarray(x, dtype="<f8"), np.asarray(y, dtype="<f8")
    assert x.shape == y.shape, (label, x.shape, y.shape)
    ok = x.view("<u8") == y.view("<u8")
    if not np.all(ok):
        i = np.unravel_index(int(np.flatnonzero(~ok)[0]), x.shape)
        raise AssertionError((label, i, x[i], y[i], abs(x[i]-y[i])))
    return x.size


for n, tag in ((1,"old"),(2,"new")):
    frozen = Path(os.environ.get("REF","/tmp/adp-off-eNM27s"))/"inputs.sha256"
    for line in frozen.read_text().splitlines():
        sha, name = line.split()
        f = out/f"release{n}"/name[6:] if name.startswith("build/") else base/f"a{n}"/name
        assert hashlib.sha256(f.read_bytes()).hexdigest() == sha, f
    fixture = out/f"release{n}/a"
    for case, count in SCENARIOS.items():
        if case == "narrow":
            continue
        b = Trace(out/f"joint/{case}_{tag}")
        ext = Trace(out/f"extra/{case}_{tag}")
        src = json.loads((out/f"joint/{case}_input.json").read_text())
        vector = json.loads((base/f"a{n}/docs/handover/vectors/{case}.json").read_text())
        assert src["params"] == vector["params"]
        cf = json.loads((fixture/("continuous_reference.json" if case=="continuous" else "step_reference.json")).read_text())
        tr = cf if case=="continuous" else cf[case]
        for k in ("x","y"):
            same(tr[k],src["track"][k],(case,k))
        for k, other in [("v","speed"),("l","wall"),("r","wall")]:
            coord = tr[other] if case=="continuous" else np.full(len(tr["x"]),vector["track_input"]["speed" if k=="v" else "boundary"])
            same(coord,src["track"][k],(case,k))
        for i,row in enumerate(src["frames"]):
            d = out/f"official{n}/actual-B/{case}/{i}"
            schema = json.loads((d/"schema.json").read_text())["fields"]
            raw = (d/"values.bin").read_bytes()
            def read(key):
                f = schema[key]; shape=f["shape"]
                return np.frombuffer(raw, dtype=f["dtype"], count=int(np.prod(shape)), offset=f["offset"]).reshape(shape)
            for k in ("state","shift","steer_now","noise","observations"):
                value = np.asarray(row["obstacles"]).reshape(-1,6) if k=="observations" else row[k]
                same(value,read(k),(n,case,i,k))
            if case=="continuous":
                same(row["time"],read("time"),(n,case,i,"time"))
            if i==0:
                assert not read("idx_present_before") and not read("u_before").any() and not read("prev_u_before").any()
            for k in b.frames[i]:
                if k=="memory":
                    mem = np.column_stack([read("group_memory."+col) for col in ("s","d","side")]).ravel()
                    expected = mem
                else:
                    expected = read(mapping.get(k,k))
                size = same(b.read(i,k),expected,(n,case,i,k))
                counts[n] = counts.get(n,0)+size
                fields[k] = fields.get(k,0)+1
            for k,field in extra_mapping.items():
                same(ext.read(i,k),read(field),(n,case,i,k))
            for k in b.frames[i]:
                same(b.read(i,k),ext.read(i,k),(n,case,i,k,"unchanged by observer"))
            checks[f"{n}/{case}"] = i+1

result=dict(frames=checks,original_matched_elements=counts,field_occurrences=fields,
            supplementary_fields=extra_mapping,manifest="6/6 per build")
(out/"cross.json").write_text(json.dumps(result,indent=2))
print(json.dumps(result,indent=2))
