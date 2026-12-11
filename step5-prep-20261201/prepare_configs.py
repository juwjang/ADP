"""Produce scalar ROS YAML and a counterbalanced run plan without launching anything."""
import argparse
import csv
import itertools
import re
from pathlib import Path

import yaml

GROUPS = ("p1_base", "p2_off", "p2_y")
OFF = dict(grp_merge=0, grp_ramp_k=0, grp_pair_w=0.0, margin_squeeze=0,
           squeeze_floor_d=0.10, squeeze_slack=0.04)
Y = dict(grp_plan=1, grp_clearance=1, grp_merge=1, margin_squeeze=1, grp_ramp_k=1,
         grp_cl_w=50.0, grp_c_min=0.05, squeeze_floor_d=0.05, bounds_margin=0.08,
         grp_pair_w=0.0, squeeze_slack=0.04)


def prepare(out):
    repo = Path(__file__).resolve().parents[1]
    scene = (repo/"sim_kit/scene_ab.sh").read_text()
    raw = re.search(r"^BASE='([^']+)'$", scene, re.M)[1]
    assert f"BASE='{raw}'" in (repo/"sim_kit/INSTALL.md").read_text()
    base = {k: yaml.safe_load(v) for k,v in (item.split("=") for item in raw.split(","))}
    assert base.pop("gpu") == 0  # Python harness CPU selector; absent from C++ node declarations.
    base.update(seed=2026, control_rate=40.0, horizon=30)
    out.mkdir(exist_ok=False)
    for group,extra in zip(GROUPS, ({}, OFF, Y)):
        params = {"mppi_racer_cpp":{"ros__parameters":base | extra}}
        (out/(group+".yaml")).write_text(yaml.safe_dump(params,sort_keys=True))
    with (out/"matrix.csv").open("x") as f:
        w=csv.writer(f); w.writerow(("block","order","arm","obstacle_seed","obstacles","speed_scale","paired_rep","planner_seed"))
        for i,(speed,seed,n) in enumerate(itertools.product((.7,.8),(2026,2028,2030,2031),(1,3,5))):
            cycle = GROUPS if i % 2 == 0 else GROUPS[::-1]
            for rep in range(3):
                for order,arm in enumerate(cycle[rep:]+cycle[:rep],1):
                    w.writerow((3*i+rep+1,order,arm,seed,n,speed,rep+1,2026))


if __name__ == "__main__":
    parser=argparse.ArgumentParser()
    parser.add_argument("output",type=Path)
    prepare(parser.parse_args().output)
