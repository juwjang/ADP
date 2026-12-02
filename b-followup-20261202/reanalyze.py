"""Reanalyse preserved B CSV; not an A-v1 converter or a new benchmark."""
import csv, hashlib, json, math, subprocess, sys
from pathlib import Path

def metric(values):
    v=[x for x in values if x is not None]
    if not v:return {"n":0}
    a=sorted(v);run=longest=0
    for x in values:
        run=run+1 if x is not None and x>25 else 0
        longest=max(longest,run)
    return dict(n=len(v),mean_ms=sum(v)/len(v),p50_ms=a[math.ceil(.5*len(v))-1],p95_ms=a[math.ceil(.95*len(v))-1],p99_ms=a[math.ceil(.99*len(v))-1],max_ms=a[-1],over25=sum(x>25 for x in v),longest_over25=longest)

def analyze(path):
    raw=path.read_bytes();rows=list(csv.DictReader(raw.decode('utf-8').splitlines()))
    assert rows
    for i,r in enumerate(rows):
        assert int(r['callback_id'])==i+1
        assert int(r['cb_end_ns'])>=int(r['cb_start_ns'])
        if int(r['published']):assert int(r['cb_start_ns'])<=int(r['drive_publish_ns'])<=int(r['publish_return_ns'])<=int(r['cb_end_ns'])
    end=next((i+1 for i,r in enumerate(rows) if sum(int(x['published']) for x in rows[:i+1])==100),len(rows))
    spans={'callback_to_publish_begin':('cb_start_ns','drive_publish_ns'),'callback_to_publish_end':('cb_start_ns','publish_return_ns'),'publish_call':('drive_publish_ns','publish_return_ns'),'external_step':('step_begin_ns','step_end_ns'),'post_until_trace':('step_end_ns','post_end_ns'),'callback':('cb_start_ns','cb_end_ns'),'after_publish_to_pre_row':('publish_return_ns','pre_timing_write_ns'),'row_construction':('pre_timing_write_ns','cb_end_ns'),'pre_step_mixed':('cb_start_ns','step_begin_ns')}
    out={'source':str(path),'sha256':hashlib.sha256(raw).hexdigest(),'integrity':'observed_rows_only_no_final_writer_counters','scopes':{}}
    for name,data in [('all',rows),('warmup_including_initialization',rows[:end]),('steady',rows[end:]),('steady_normal',[r for r in rows[end:] if r['status']=='normal']),('stopped',[r for r in rows if r['status'] in ('fault','stale_pose','stale_odom')])]:
        m={}
        for key,(start,finish) in spans.items():
            vals=[]
            for row in data:
                a,b=int(row[start]),int(row[finish]);vals.append((b-a)/1e6 if a and b and b>=a else None)
            m[key]=metric(vals)
        for key in ('prepare','sample','rollout','cost','update','final','total'):
            m['profile_'+key]=metric([float(r[key+'_ms']) if r[key+'_ms'] else None for r in data])
        times=[int(r['drive_publish_ns']) for r in data if int(r['published'])]
        out['scopes'][name]={'attempts':len(data),'published':len(times),'publish_begin_hz':(len(times)-1)*1e9/(times[-1]-times[0]) if len(times)>1 else None,'metrics':m}
    # Deduplicate latest input snapshots; events overwritten between ticks are absent.
    out['observed_input_callback_spans']={}
    for kind in ('waypoint','pose','odom','tracked','raw'):
        seen={int(r[kind+'_seq']):(int(r[kind+'_ready_ns'])-int(r[kind+'_ingress_ns']))/1e6 for r in rows if int(r[kind+'_seq']) and int(r[kind+'_ready_ns'])>=int(r[kind+'_ingress_ns'])}
        out['observed_input_callback_spans'][kind]=metric(list(seen.values()))
    return out

if __name__=='__main__':
    root=Path(sys.argv[1]);out=Path(sys.argv[2])
    old=json.loads((Path(__file__).resolve().parents[1]/'c++2/cpp/test/acceptance_results.json').read_text())
    result={}
    for n in (0,1,3,5):
        p=root/f'adp-load-final-{n}.csv';a=analyze(p)
        assert a['sha256']==old['external_evidence_sha256'][str(p)]
        previous=json.loads(subprocess.check_output([sys.executable,str(Path(__file__).resolve().parents[1]/'c++2/ros/adp_mppi_racer/test/timing_summary.py'),str(p)],text=True))
        for scope in ('all','initialization','warmup','steady','normal','stopped'):assert previous[scope]==old['loads'][str(n)][scope],(n,scope)
        a['prior_summary_recomputed_equal']=True;result[str(n)]=a
    out.write_text(json.dumps(result,ensure_ascii=False,indent=2)+'\n',encoding='utf-8')
    for n,a in result.items():
        m=a['scopes']['steady_normal']['metrics']
        print(n,'normal_n',a['scopes']['steady_normal']['published'],{k:round(m[k].get('p95_ms',0),4) for k in ('external_step','profile_prepare','profile_sample','profile_rollout','profile_cost','profile_update','profile_final','post_until_trace','publish_call','row_construction')})
