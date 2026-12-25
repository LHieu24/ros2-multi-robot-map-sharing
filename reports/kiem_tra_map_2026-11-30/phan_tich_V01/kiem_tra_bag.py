"""Read-only V01 evidence/snapshot timeline; no ROS nodes or playback."""
from pathlib import Path
import csv,json,sys
import numpy as np,yaml,rosbag2_py
from rclpy.serialization import deserialize_message
from geometry_msgs.msg import PoseArray
ROOT=Path(__file__).resolve().parents[3];OUT=Path(__file__).parent
bag=ROOT/'reports/kiem_tra_map_2026-11-30/bag_vat_can_V01'
r=rosbag2_py.SequentialReader();r.open(rosbag2_py.StorageOptions(uri=str(bag),storage_id='mcap'),rosbag2_py.ConverterOptions('cdr','cdr'))
known={x.name:x.type for x in r.get_all_topics_and_types()}
topics=['/shared_obstacles','/robot2/shared_obstacles','/robot1/free_region','/robot1/occupied_region','/shared_input/robot1/free_region','/shared_input/robot1/occupied_region']
r.set_filter(rosbag2_py.StorageFilter(topics=topics))
meta=yaml.safe_load((ROOT/'maps/map_robot1.yaml').read_text());ox,oy,_=meta['origin'];res=meta['resolution'];target=np.array([[54,206],[55,206]])
rows=[]
while r.has_next():
 topic,raw,receipt=r.read_next();m=deserialize_message(raw,PoseArray);xy=np.array([(p.position.x,p.position.y) for p in m.poses],dtype=float).reshape(-1,2)
 row=dict(topic=topic,receipt_ns=receipt,stamp_ns=m.header.stamp.sec*10**9+m.header.stamp.nanosec,frame=m.header.frame_id,count=len(xy))
 if topic!='/robot2/shared_obstacles':
  cells=np.floor((xy-np.array([ox,oy]))/res+1e-8).astype(int)
  for cell in target:row[f'cell_{cell[0]}_{cell[1]}']=int(np.any(np.all(cells==cell,axis=1)))
 rows.append(row)
r.close();rows.sort(key=lambda x:x['receipt_ns']);start=rows[0]['receipt_ns']
for row in rows:row['receipt_elapsed_s']=(row['receipt_ns']-start)/1e9
fields=list(dict.fromkeys(k for x in rows for k in x))
with (OUT/'timeline.csv').open('w',encoding='utf-8-sig',newline='') as f:
 w=csv.DictWriter(f,fieldnames=fields);w.writeheader();w.writerows(rows)
changes={}
for topic in topics:
 seq=[x for x in rows if x['topic']==topic];compact=[];previous=None
 for x in seq:
  if x['count']!=previous:
   compact.append({k:x[k] for k in ['receipt_ns','stamp_ns','receipt_elapsed_s','count']});previous=x['count']
 changes[topic]=compact if 'free' not in topic else dict(messages=len(seq),last_count=seq[-1]['count'] if seq else None)
source=[x for x in rows if x['topic']=='/robot1/occupied_region'];nonempty=[x for x in source if x['count']]
last_occ=nonempty[-1] if nonempty else None
first_source_zero=next((x for x in source if last_occ and x['receipt_ns']>last_occ['receipt_ns'] and x['count']==0),None)
receiver=[x for x in rows if x['topic']=='/robot2/shared_obstacles'];first_shared_zero=next((x for x in receiver if first_source_zero and x['receipt_ns']>first_source_zero['receipt_ns'] and x['count']==0),None)
free_target={}
for cell in target:
 key=f'cell_{cell[0]}_{cell[1]}';hits=[x for x in rows if x['topic']=='/robot1/free_region' and first_source_zero and x['receipt_ns']>=first_source_zero['receipt_ns'] and x.get(key)==1]
 free_target[key]=[dict(receipt_ns=x['receipt_ns'],stamp_ns=x['stamp_ns'],receipt_elapsed_s=x['receipt_elapsed_s']) for x in hits]
report=dict(bag=str(bag),topics_counts={t:sum(x['topic']==t for x in rows) for t in topics},changes=changes,last_nonempty_source=last_occ,first_source_empty_after_last_nonempty=first_source_zero,first_receiver_empty_after_source_empty=first_shared_zero,source_empty_to_receiver_empty_s=((first_shared_zero['receipt_ns']-first_source_zero['receipt_ns'])/1e9 if first_shared_zero and first_source_zero else None),last_two_reference_cells_free_hits=free_target,limitations=['This interval starts at first recorded empty source OCC message after the last nonempty one, not at physical removal and not necessarily the first valid FREE confirmation.','Shared aggregates all robots; bag includes source evidence only for robot1, so deletion cannot be uniquely attributed to one source.','Snapshot pose counts are cells, not number of physical objects. No external position accuracy or navigation outcome is measured.','No ROS nodes, goals or playback were used.'])
(OUT/'ket_qua.json').write_text(json.dumps(report,ensure_ascii=False,indent=2)+'\n')
print(json.dumps(dict(topics_counts=report['topics_counts'],shared_count_changes=changes['/shared_obstacles'],receiver_count_changes=changes['/robot2/shared_obstacles'],source_empty_to_receiver_empty_s=report['source_empty_to_receiver_empty_s'],late_free_hits={k:len(v) for k,v in free_target.items()}),indent=2))
