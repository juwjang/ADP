"""Offline diagnosis only: no ROS publishers, simulator, or environment mutations."""
import argparse, csv, hashlib, json, math, re, sqlite3
from pathlib import Path
import numpy as np
from analyze import read_signals, align, stats

def interval(rows, key="stamp_ns"):
    t=np.array(sorted(set(float(r[key])*1e-9 for r in rows)))
    d=np.diff(t)*1000
    return dict(n=len(t),hz=float((len(t)-1)/(t[-1]-t[0])) if len(t)>1 else None,
                interval_p50_ms=float(np.median(d)) if len(d) else None,
                interval_p95_ms=float(np.quantile(d,.95)) if len(d) else None,
                interval_max_ms=float(max(d)) if len(d) else None)

def main():
    parser=argparse.ArgumentParser();parser.add_argument('run');parser.add_argument('--out',required=True);a=parser.parse_args()
    run=Path(a.run);out=Path(a.out);out.mkdir(parents=True,exist_ok=True)
    monitor=Path(str(run)+'-monitor');g=read_signals(monitor/'signals.csv')
    trace=list(csv.DictReader((run/'trace.csv').open()))
    start=next(r['stamp_ns']*1e-9 for r in g['drive'] if r['v']>.1)
    collision=float(re.search(r'\[(\d+\.\d+)\] \[scorer\]: wall collision',(run/'race.log').read_text()).group(1))
    pre=lambda rows:[r for r in rows if start<=r['stamp_ns']*1e-9<=collision]
    tr=[r for r in trace if start<=float(r['t'])<=collision]
    warnings=[]
    for line in (run/'mppi.log').read_text().splitlines():
        m=re.search(r'\[(\d+\.\d+)\].*TF too far from scan time \(([^ ]+) s\)',line)
        if m and start<=float(m[1])<=collision:warnings.append(dict(t=float(m[1])-start,age_s=float(m[2])))
    from rclpy.serialization import deserialize_message
    from rosidl_runtime_py.utilities import get_message
    bag={};bag_details=[]
    for db in sorted((run/'bag').glob('*.db3')):
        connection=sqlite3.connect('file:'+str(db)+'?mode=ro',uri=True)
        topics={i:(name,get_message(typ)) for i,name,typ in connection.execute('select id,name,type from topics')}
        for topic_id,receipt,data in connection.execute('select topic_id,timestamp,data from messages order by timestamp'):
            name,typ=topics[topic_id];msg=deserialize_message(data,typ)
            if not hasattr(msg,'header'):continue
            stamp=msg.header.stamp.sec+msg.header.stamp.nanosec*1e-9
            if not start<=stamp<=collision:continue
            row=dict(stamp_ns=stamp*1e9,bag_receipt_ns=receipt)
            if hasattr(msg,'obstacles'):row['count']=len(msg.obstacles)
            if hasattr(msg,'poses'):row['count']=len(msg.poses)
            bag.setdefault(name,[]).append(row)
        connection.close()
        bag_details.append(dict(file=db.name,sha256=hashlib.sha256(db.read_bytes()).hexdigest()))
    events=[]
    for name,field,threshold in [('n_obs','n_obs',0),('shield','shield',0),('stop','stop',0),('forced_stop','forced_stop',0),('callback_over_40ms','callback_ms',40)]:
        selected=[r for r in tr if float(r[field])>threshold]
        events.append(dict(event=name,n=len(selected),first_t=float(selected[0]['t'])-start if selected else None))
    pf,pt=align(g['pf'],g['gt_pose'],['x','y','yaw'],start,collision)
    ek,et=align(g['ekf'],g['gt_odom'],['v'],start,collision)
    pe=np.array([math.hypot(r[0],r[1]) for r in pf]);ye=np.array([r[2] for r in pf])
    for name,values,times,threshold in [('pf_pos_over_0.3m',pe,pt,.3),('pf_pos_over_0.5m',pe,pt,.5),('pf_yaw_over_0.1rad',abs(ye),pt,.1),('ekf_abs_error_over_0.5mps',np.abs([r[0] for r in ek]),et,.5)]:
        ts=[t-start for t,v in zip(times,values) if v>threshold]
        events.append(dict(event=name,n=len(ts),first_t=ts[0] if ts else None))
    bins=[]
    for sec in range(math.ceil(collision-start)):
        selected=[r for r in tr if sec<=float(r['t'])-start<sec+1]
        indices=[i for i,t in enumerate(pt) if sec<=t-start<sec+1]
        ee=[r[0] for r,t in zip(ek,et) if sec<=t-start<sec+1]
        bins.append(dict(second=sec,pf_position=stats(pe[indices]),pf_yaw=stats(ye[indices]),ekf_speed=stats(ee),
                         trace_n=len(selected),n_obs_max=max([int(r['n_obs']) for r in selected],default=None),
                         callback_p95_ms=float(np.quantile([float(r['callback_ms']) for r in selected],.95)) if selected else None,
                         speed_min=min([float(r['speed']) for r in selected],default=None),speed_max=max([float(r['speed']) for r in selected],default=None),
                         steer_min=min([float(r['steer']) for r in selected],default=None),steer_max=max([float(r['steer']) for r in selected],default=None)))
    summary=dict(start_ros=start,collision_ros=collision,collision_after_first_drive_s=collision-start,
                 signals={k:interval(pre(g[k])) for k in ['pf','ekf','model','drive']},
                 bag_topics={k:interval(v) for k,v in bag.items()},bag_files=bag_details,
                 tf_drop_warnings=warnings,warning_count_is_lower_bound=True,events=events,bins=bins,
                 last_trace_before_collision=tr[-1],
                 limitations=['TF warnings throttled to 1s: exact discarded scan count unavailable.',
                 'TF CSV has no receipt clock: cannot reconstruct per-callback TF cache or fallback decisions.',
                 'Header alignment is not callback arrival order; no causal attribution from these thresholds.',
                 'No historical host CPU/load samples available.'])
    (out/'baseline_timeline.json').write_text(json.dumps(summary,indent=2,allow_nan=False)+'\n')
    import matplotlib;matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    fig,axs=plt.subplots(5,1,figsize=(11,12),sharex=True)
    axs[0].plot(np.array(pt)-start,pe,label='PF position error (m)');axs[0].plot(np.array(pt)-start,abs(ye),label='absolute yaw error (rad)');axs[0].legend()
    pft=np.array([r['stamp_ns']*1e-9 for r in pre(g['pf'])]);axs[1].plot(pft[1:]-start,np.diff(pft)*1000,label='PF header interval (ms)');axs[1].scatter([w['t'] for w in warnings],[w['age_s']*1000 for w in warnings],c='r',label='logged rejected TF age (ms)');axs[1].legend()
    axs[2].plot(np.array(et)-start,[r[0] for r in ek],label='EKF speed error (m/s)');axs[2].legend()
    tt=np.array([float(r['t'])-start for r in tr]);axs[3].plot(tt,[float(r['callback_ms']) for r in tr],label='callback (ms)');axs[3].step(tt,[int(r['n_obs'])*10 for r in tr],label='observed obstacles x10');axs[3].legend()
    axs[4].plot(tt,[float(r['speed']) for r in tr],label='published speed (m/s)');axs[4].plot(tt,[float(r['steer']) for r in tr],label='published steer (rad)');axs[4].legend()
    for ax in axs:ax.axvline(collision-start,c='r',ls='--');ax.grid(alpha=.25)
    axs[-1].set_xlabel('Seconds since first positive drive; red dashed = scorer collision')
    fig.suptitle('B smoke-base-r1: pre-collision timeline (unaltered baseline)');fig.tight_layout();fig.savefig(out/'baseline_timeline.png',dpi=130)
    print(json.dumps({k:v for k,v in summary.items() if k not in ['bins','last_trace_before_collision']},indent=2))
    print('BINS',json.dumps(bins));print('LAST',json.dumps({k:tr[-1][k] for k in ['speed','steer','stop','shield','forced_stop','n_obs','callback_ms']}))
if __name__=='__main__':main()
