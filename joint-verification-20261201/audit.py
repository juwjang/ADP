"""Audit compile provenance, manifests, scenario contracts and observer transparency."""
import hashlib
import json
import os
import shlex
from pathlib import Path

import numpy as np

from strict import SCENARIOS, Trace


out = Path(os.environ["OUT"])
base = Path(os.environ["BASE"])
required = {"-O3","-DNDEBUG","-fno-fast-math","-ffp-contract=off"}
for n in (1,2):
    for directory in [out/f"release{n}",out/f"trace{n}"] + ([out/"ros/build/adp_mppi_racer"] if n == 2 else []):
        cache = (directory/"CMakeCache.txt").read_text()
        a,b = base/f"a{n}/c++1/cpp",base/f"b{n}/c++2/cpp"
        assert f"ADP_A_SOURCE:PATH={a}\n" in cache
        is_trace = directory.name.startswith("trace")
        src = base/"b2/c++2/cpp/test/trace_build" if is_trace else b if directory.name.startswith("release") else base/"b2/c++2/ros/adp_mppi_racer"
        assert f"CMAKE_HOME_DIRECTORY:INTERNAL={src}\n" in cache
        if is_trace:
            assert any(line.endswith("="+str(b)) for line in cache.splitlines() if line.startswith("B_SOURCE:"))
        comp = json.loads((directory/"compile_commands.json").read_text())
        checked_core = set()
        for entry in comp:
            cmd = shlex.split(entry["command"]); file = Path(entry["file"])
            assert required <= set(cmd) and Path(cmd[0]).samefile("/usr/bin/g++"), file
            assert cmd.count("-ffast-math")==0 and not any(arg.startswith("-ffp-contract=") and arg!="-ffp-contract=off" for arg in cmd)
            # Included/generated A test utilities may also be compiled in a GNU++17 B harness.
            std = "-std=c++17" if "/a/CMakeFiles/" in (entry["directory"]+"/"+cmd[cmd.index("-o")+1]) or Path(entry["directory"]).name=="a" else "-std=gnu++17"
            assert std in cmd,(directory,file,std)
            if file.parent in (a/"src", b/"src"):
                checked_core.add(str(file.parent))
            assert "/.refs/" not in entry["command"]
        assert checked_core == {str(a/"src"),str(b/"src")}
        print("PASS compile",directory,len(comp),"translation units",sorted(checked_core))
settings = json.loads((base/"b2/c++2/cpp/PHASE2_TEST_SETTINGS.json").read_text())
prior = json.loads((base/"b2/c++2/cpp/test/phase2_joint_summary.json").read_text())
current = json.loads((out/"joint/summary.json").read_text())
off = dict(margin_squeeze=0,grp_merge=0,grp_ramp_k=0,grp_pair_w=0.,squeeze_floor_d=.10,squeeze_slack=.04)
y = dict(grp_plan=1,grp_clearance=1,grp_merge=1,margin_squeeze=1,grp_ramp_k=1,grp_cl_w=50.,grp_c_min=.05,squeeze_floor_d=.05,bounds_margin=.08,grp_pair_w=0.,squeeze_slack=.04)
for case,n in SCENARIOS.items():
    data = json.loads((out/f"joint/{case}_input.json").read_text())
    assert (out/f"joint/{case}_input.json").read_bytes()==(out/f"extra/{case}_input.json").read_bytes()
    cfg = settings[case]
    assert cfg["callbacks"] == n and all(cfg[k]==[f[k] for f in data["frames"]] for k in ("time","shift","steer_now"))
    for mode,over in [("off",off),("y",y),("yclip",y|dict(grp_clip=2,grp_clip_margin=.05))]:
        assert cfg[mode] == data["params"]|over
    assert current[case+"_off"]["payload_sha256"] == prior[case+"_off"]["payload_sha256"]
    for tag in ("new","old","y_cpp","y_python","yclip_cpp","yclip_python"):
        old = Trace(out/f"joint/{case}_{tag}"); ext = Trace(out/f"extra/{case}_{tag}")
        for i in range(n):
            for k in old.frames[i]:
                x,yval = old.read(i,k),ext.read(i,k)
                assert x.shape==yval.shape and np.array_equal(x.view("<u8"),yval.view("<u8")),(case,i,tag,k)
            ttc = ext.read(i,"final_ttc")
            assert ttc.shape==(1,cfg["off"]["horizon"])
            assert ttc.min()==ext.read(i,"min_ttc"),(case,i,tag)
    print("PASS pinned settings, OFF published SHA, observer bit preservation, final TTC reduction",case)
