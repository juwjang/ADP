"""Publisher-side steady-clock statistics. Never subtract ROS header time."""
import csv,json,sys,math,collections
rows=list(csv.DictReader(open(sys.argv[1])));assert rows
for i,r in enumerate(rows):
 assert int(r['callback_id'])==i+1
 assert int(r['cb_end_ns'])>=int(r['pre_timing_write_ns'])>=int(r['cb_start_ns'])
 if int(r['published']):assert int(r['cb_start_ns'])<=int(r['drive_publish_ns'])<=int(r['publish_return_ns'])<=int(r['cb_end_ns'])
def stats(values):
 if not values:return dict(n=0)
 sort=sorted(values);run=longest=0
 for v in values:run=run+1 if v>25 else 0;longest=max(longest,run)
 return dict(n=len(values),mean=sum(values)/len(values),p50=sort[math.ceil(.5*len(sort))-1],p95=sort[math.ceil(.95*len(sort))-1],p99=sort[math.ceil(.99*len(sort))-1],max=max(values),over25=sum(v>25 for v in values),over25_rate=sum(v>25 for v in values)/len(values),longest_over25=longest)
def summarize(data):
 published=[r for r in data if int(r['published'])];times=[int(r['drive_publish_ns']) for r in published]
 result=dict(attempts=len(data),published=len(published),unpublished=collections.Counter(r['status'] for r in data if not int(r['published'])),states=collections.Counter(r['status'] for r in data))
 result['callback_ms']=stats([(int(r['cb_end_ns'])-int(r['cb_start_ns']))/1e6 for r in data])
 result['publish_latency_ms']=stats([(int(r['drive_publish_ns'])-int(r['cb_start_ns']))/1e6 for r in published])
 result['publish_interval_ms']=stats([(b-a)/1e6 for a,b in zip(times,times[1:])])
 result['publish_hz']=(len(times)-1)*1e9/(times[-1]-times[0]) if len(times)>1 else None
 result['input_age_ms']={name:stats([int(r[name+'_age_ns'])/1e6 for r in data if int(r[name+'_age_ns'])>=0]) for name in ('pose','odom','waypoint','raw','tracked')}
 result['ingress_to_publish_ms']={name:stats([(int(r['drive_publish_ns'])-int(r[name+'_ingress_ns']))/1e6 for r in published if int(r[name+'_seq'])]) for name in ('pose','odom','waypoint','raw','tracked')}
 return result
published_indices=[i for i,r in enumerate(rows) if int(r['published'])];first=published_indices[0] if published_indices else len(rows);end=published_indices[99]+1 if len(published_indices)>=100 else len(rows)
result={name:summarize(part) for name,part in [('all',rows),('initialization',rows[:first]),('warmup',rows[first:end]),('steady',rows[end:]),('normal', [r for r in rows if r['status']=='normal']),('stopped',[r for r in rows if r['status'] in ('fault','stale_pose','stale_odom')])]}
print(json.dumps(result,indent=2))
