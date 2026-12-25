from pathlib import Path
import json,csv,collections
import rosbag2_py
from rclpy.serialization import deserialize_message
from geometry_msgs.msg import PoseArray
B=Path(__file__).resolve().parents[1];r=rosbag2_py.SequentialReader();r.open(rosbag2_py.StorageOptions(uri=str(B/'bag'),storage_id='mcap'),rosbag2_py.ConverterOptions('cdr','cdr'))
types={x.name:x.type for x in r.get_all_topics_and_types()}; topics=[t for t,v in types.items() if v=='geometry_msgs/msg/PoseArray'];r.set_filter(rosbag2_py.StorageFilter(topics=topics)); rows=[]; data=collections.defaultdict(list)
while r.has_next():
 t,b,n=r.read_next();m=deserialize_message(b,PoseArray); pts={(round(p.position.x,5),round(p.position.y,5)) for p in m.poses}; s=m.header.stamp.sec*10**9+m.header.stamp.nanosec;data[t].append((n,s,pts));rows.append(dict(topic=t,receipt_ns=n,stamp_ns=s,count=len(m.poses)))
r.close(); start=min(x['receipt_ns'] for x in rows)
summary={}
for t,seq in data.items():
 changes=[];prev=None
 for n,s,p in seq:
  if len(p)!=prev:changes.append(dict(elapsed_s=(n-start)/1e9,count=len(p)));prev=len(p)
 summary[t]=dict(messages=len(seq),first_s=(seq[0][0]-start)/1e9,last_s=(seq[-1][0]-start)/1e9,nonempty=sum(bool(p) for n,s,p in seq),changes=changes if 'free_region' not in t else [])
shared=data['/shared_obstacles']; non=[x for x in shared if x[2]]; last=non[-1]; zero=next(x for x in shared if x[0]>last[0] and not x[2]); targets=set.union(*(x[2] for x in non)); hits={str(p):[(n-start)/1e9 for n,s,ps in data['/shared_input/robot2/free_region'] if p in ps and n<=zero[0]] for p in targets}
result=dict(topics=summary,reference_cells_ever_present=len(targets),last_nonempty_reference_s=(last[0]-start)/1e9,first_empty_after_s=(zero[0]-start)/1e9,robot2_free_hits_before_empty=hits,limitations=['Receipt times relative to first recorded PoseArray; not physical removal latency.','No live nodes or playback used. Attribution based on recorded source evidence and snapshot sequence.'])
O=Path(__file__).parent;(O/'ket_qua.json').write_text(json.dumps(result,ensure_ascii=False,indent=2))
with (O/'timeline.csv').open('w',newline='') as f:
 w=csv.DictWriter(f,fieldnames=list(rows[0]));w.writeheader();w.writerows(rows)
print(json.dumps(result,ensure_ascii=False))
