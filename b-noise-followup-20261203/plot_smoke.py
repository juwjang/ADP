"""Standalone diagnostic plot from local raw records; map image is not bundled."""
import json,sys
from pathlib import Path
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
import numpy as np
from analyze import read_signals,align
out=Path(sys.argv[1]);dest=Path(sys.argv[2]);g=read_signals(Path(str(out)+'-monitor')/'signals.csv')
s=json.loads(Path('/evidence/smoke-summary.json').read_text())[-1];start=s['window_header_seconds'][0];end=s['collision_ros_log_time']
fig,axes=plt.subplots(1,2,figsize=(11,4),layout='constrained')
for key,color in [('gt_pose','#23354d'),('pf','#e27d39')]:
 rows=[r for r in g[key] if start<=r['stamp_ns']*1e-9<=end]
 axes[0].plot([r['x'] for r in rows],[r['y'] for r in rows],label=key,color=color,lw=1.4)
axes[0].scatter([-2.244],[-4.649],marker='x',s=75,color='crimson',label='wall collision')
axes[0].set(xlabel='map x (m)',ylabel='map y (m)',title='No-noise smoke: first-lap collision');axes[0].axis('equal');axes[0].legend()
e,t=align(g['pf'],g['gt_pose'],['x','y'],start,end)
axes[1].plot(np.array(t)-start,[np.hypot(*v) for v in e],color='#e27d39',lw=1.)
axes[1].set(xlabel='seconds after first positive drive',ylabel='PF position error (m)',title='Header-time alignment; brackets <= 50 ms');axes[1].grid(alpha=.25)
fig.savefig(dest,dpi=150)
