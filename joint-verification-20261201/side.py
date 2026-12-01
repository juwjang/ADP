"""Exercise active side memory separately from the fixed Y inputs; compare real planners."""
import json
import os
import sys
import subprocess
from pathlib import Path

from strict import Trace, compare

out = Path(os.environ["OUT"])
base = Path(os.environ["BASE"])
work = out/"observer-build"
dest = out/"side"
dest.mkdir()
# Reuse the observer's reference definition, without invoking its four-scenario main.
code = (work/"observed.py").read_text().split("\nsummary={}")[0]
sys.argv = ["observe", str(base/"a2"), "", "", str(dest)]
ns = {}
exec(compile(code, str(work/"observed.py"), "exec"), ns)
data = json.loads((out/"joint/narrow_input.json").read_text())
data["params"].update(side_keep=1, side_pref_w=20., side_keep_ttl=.05)
frames = data["frames"]
# Add consecutive losses past the last sighting, including the TTL boundary.
for i in (7, 8, 9):
    frames.append(dict(frames[-1], obstacles=[], time=i*.025, shift=i%2==0))
source = dest/"input.json"
source.write_text(json.dumps(data))
results = {}
for mode in ("y", "yclip"):
    actual, expected = dest/(mode+"_cpp"), dest/(mode+"_python")
    subprocess.run([work/"observed2", source, actual, mode], check=True)
    ns["reference"](data, expected, mode)
    results[mode] = compare(actual, expected, len(frames), False)
    trace = Trace(actual)
    counts = [trace.read(i,"side_memory").shape[0] for i in range(len(frames))]
    groups = [trace.read(i,"memory").size // 3 for i in range(len(frames))]
    print(mode, "side counts", counts, "group counts", groups)
    assert counts[1] > 0 and counts[2] > 0 and counts[7] > 0 and counts[-1] == 0
    assert groups[1] > 0 and groups[2] == 0
    results[mode].update(side_counts=counts, group_counts=groups)
(dest/"result.json").write_text(json.dumps(results,indent=2))
