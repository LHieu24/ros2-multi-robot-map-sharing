"""Read C01 snapshots and complete global costmaps offline; no ROS node/playback."""
from pathlib import Path
import csv,json,numpy as np,rosbag2_py
from collections import Counter
from rclpy.serialization import deserialize_message
from rosidl_runtime_py.utilities import get_message
ROOT=Path(__file__).resolve().parents[3];OUT=Path(__file__).parent
r=rosbag2_py.SequentialReader();r.open(rosbag2_py.StorageOptions(uri=str(ROOT/'reports/kiem_tra_map_2026-11-30/bag_costmap_C01'),storage_id='mcap'),rosbag2_py.ConverterOptions('cdr','cdr'))
known={x.name:x.type for x in r.get_all_topics_and_types()};topics=['/robot2/shared_obstacles','/shared_obstacles','/robot2/global_costmap/costmap','/robot2/navigation_status','/shared_map_bridge/status'];r.set_filter(rosbag2_py.StorageFilter(topics=topics));types={t:get_message(known[t]) for t in topics};snap=[];grids=[];states=Counter();bridge=[]
while r.has_next():
 topic,raw,ns=r.read_next();m=deserialize_message(raw,types[topic])
 if topic=='/robot2/navigation_status':
  try:states[json.loads(m.data).get('state','UNKNOWN')]+=1
  except (ValueError,TypeError):states['UNPARSED']+=1
 elif topic=='/shared_map_bridge/status':bridge.append(m.data)
 elif topic.endswith('/costmap'):grids.append((ns,m))
 else:snap.append(dict(topic=topic,receipt_ns=ns,stamp_ns=m.header.stamp.sec*10**9+m.header.stamp.nanosec,xy=[(p.position.x,p.position.y) for p in m.poses],count=len(m.poses)))
r.close();receiver=[x for x in snap if x['topic']=='/robot2/shared_obstacles'];union={p for x in receiver for p in x['xy']};rows=[]
for ns,m in grids:
 data=np.asarray(m.data).reshape(m.info.height,m.info.width);r=m.info.resolution;ox=m.info.origin.position.x;oy=m.info.origin.position.y
 cells={(int(np.floor((x-ox)/r+1e-8)),int(np.floor((y-oy)/r+1e-8))) for x,y in union};cells={(x,y) for x,y in cells if 0<=x<m.info.width and 0<=y<m.info.height};values=[int(data[y,x]) for x,y in cells]
 last=next((s for s in reversed(receiver) if s['receipt_ns']<=ns),None)
 rows.append(dict(receipt_ns=ns,stamp_ns=m.header.stamp.sec*10**9+m.header.stamp.nanosec,frame=m.header.frame_id,roi_cells=len(cells),roi_max=max(values,default=None),roi_min=min(values,default=None),roi_lethal_100=sum(v==100 for v in values),roi_cost_99plus=sum(v>=99 for v in values),latest_shared_count=last['count'] if last else None))
with (OUT/'costmap_roi_timeline.csv').open('w',encoding='utf-8-sig',newline='') as f:
 w=csv.DictWriter(f,fieldnames=list(rows[0]));w.writeheader();w.writerows(rows)
changes={}
for topic in ['/shared_obstacles','/robot2/shared_obstacles']:
 prev=None;seq=[]
 for s in snap:
  if s['topic']==topic and s['count']!=prev:seq.append({k:s[k] for k in ['receipt_ns','stamp_ns','count']});prev=s['count']
 changes[topic]=seq
phases={}
nonempty=[s for s in receiver if s['count']]
if nonempty:
 first=nonempty[0]['receipt_ns'];last=nonempty[-1]['receipt_ns'];zero=next((s['receipt_ns'] for s in receiver if s['receipt_ns']>last and s['count']==0),None)
 for name,rr in [('before_first_shared',[x for x in rows if x['receipt_ns']<first]),('while_shared_present',[x for x in rows if first<=x['receipt_ns']<=last]),('after_final_empty_shared',[x for x in rows if zero and x['receipt_ns']>=zero])]:
  phases[name]=dict(costmap_messages=len(rr),roi_max_values=sorted({x['roi_max'] for x in rr if x['roi_max'] is not None}),first_sample=rr[0] if rr else None,last_sample=rr[-1] if rr else None)
report=dict(snapshot_count_changes=changes,global_costmap_full_messages=len(grids),receiver_snapshot_messages=len(receiver),roi_definition='Union of all robot2 shared pose positions during C01, mapped to each full global costmap; descriptive region, not independent ground truth',roi_unique_pose_positions=len(union),phases=phases,navigation_status_messages=dict(states),bridge_last=bridge[-1] if bridge else None,limitations=['Full costmap and shared co-occur; cannot isolate shared from direct scan or other sources using these data alone.','No OccupancyGridUpdate messages; analysis uses recorded full OccupancyGrid snapshots.','No odom/action-status/plan in this bag, so no navigation completion-time or executed-distance claim.','Perceived removal event is not independently timestamped.','Read-only offline analysis; no ROS nodes/goals/playback.'])
(OUT/'ket_qua.json').write_text(json.dumps(report,ensure_ascii=False,indent=2)+'\n')
print(json.dumps(dict(changes=changes,full_costmaps=len(grids),roi_positions=len(union),phases=phases,statuses=dict(states)),ensure_ascii=False,indent=2))
