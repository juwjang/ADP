"""Compute Berlin placement schedules with the installed spawner's pure geometry and draw functions."""
import argparse
import csv
import itertools
import random
from pathlib import Path

import yaml
from ament_index_python.packages import get_package_share_directory
from race_manager.placement import draw, generate_candidates, parse_recipe
from race_manager.track import Track


def schedule(waypoints, output):
    source=Path(get_package_share_directory("race_manager"))/"config/race_manager_params.yaml"
    p=yaml.safe_load(source.read_text())["obstacle_spawner"]["ros__parameters"]
    track=Track(str(waypoints))
    common={k:p[k] for k in ("wall_margin","car_width","squeeze_clearance")}
    common["size"]=p["obstacle_size"]
    candidates=generate_candidates(track,**common,spacing=p["candidate_spacing"],d_step=p["candidate_d_step"],
                                   thetas=p["candidate_thetas"],exclusion_ahead=p["exclusion_ahead"],
                                   exclusion_behind=p["exclusion_behind"],min_severity=p["min_severity"])
    recipes=[(r,*parse_recipe(r)) for r in p["recipes"]]
    with output.open("x") as f:
        writer=csv.writer(f)
        writer.writerow(("seed","obstacles","lap","candidate_count","placed","recipe","relaxed","candidate_ids"))
        for seed,n in itertools.product((2026,2028,2030,2031),(1,3,5)):
            rng=random.Random(seed)
            for lap in range(10):
                recipe,spread,slots=rng.choice(recipes)
                placed,relaxed=draw(candidates,n,rng,track,**common,min_obstacle_gap=p["min_obstacle_gap"],
                                    slots=slots,chicane_span=p["chicane_span"],spread=spread)
                writer.writerow((seed,n,lap,len(candidates),len(placed),recipe,"; ".join(relaxed)," ".join(str(c.id) for c in placed)))


if __name__=="__main__":
    p=argparse.ArgumentParser()
    p.add_argument("waypoints",type=Path);p.add_argument("output",type=Path)
    a=p.parse_args();schedule(a.waypoints,a.output)
