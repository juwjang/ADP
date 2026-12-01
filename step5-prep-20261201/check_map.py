"""Read the launch-resolved assets with the installed ROS message and race-manager readers."""
import hashlib
import json
from pathlib import Path

import numpy as np
import yaml
from ament_index_python.packages import get_package_prefix
from f110_msgs.msg import Wpnt
from f1tenth_gym_ros.map_selection import prefer_orig_map_yaml
from global_planner.readwrite_global_waypoints import read_global_waypoints
from race_manager.track import Track
from PIL import Image
from speed_scaler import speed_scaler

root = (Path(get_package_prefix("stack_master")) / "../../stack_master/maps/berlin").resolve()
path = root / "global_waypoints.json"
assert Path(prefer_orig_map_yaml(str(root / "berlin.yaml"))).resolve() == root / "berlin.yaml"
config = yaml.safe_load((root / "berlin.yaml").read_text())
with Image.open(root / config["image"]) as png:
    size = png.size
    png.verify()
props = read_global_waypoints(str(root))
msg = props[5]
source = json.loads(path.read_text())["global_traj_wpnts_iqp"]["wpnts"]
fields = Wpnt.get_fields_and_field_types()
assert [w.id for w in msg.wpnts] == list(range(len(source)))
assert all(getattr(w, k) == row[k] for w, row in zip(msg.wpnts, source) for k in fields)
race = Track(str(path))
for key, attr in (("x_m","x"), ("y_m","y"), ("s_m","s"), ("d_left","d_left"), ("d_right","d_right")):
    assert np.array_equal([getattr(w,key) for w in msg.wpnts], getattr(race,attr))
assert "/ADP/sim_kit/codex_speed_scaler/" in speed_scaler.__file__
print(json.dumps(dict(map_dir=str(root), pixels=size, config=config, scaler_source=speed_scaler.__file__,
                      fields=fields, rows=len(source), race_length=race.length,
                      ranges={k:[min(w[k] for w in source),max(w[k] for w in source)] for k in fields},
                      sha256={p.name:hashlib.sha256(p.read_bytes()).hexdigest() for p in sorted(root.iterdir())}),indent=2))
