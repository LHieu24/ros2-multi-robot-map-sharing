"""Reproducible analysis of exported D01 CSVs; no live ROS activity."""
from pathlib import Path
import csv,json,math,re,sys
ROOT=Path(__file__).resolve().parents[3];BASE=Path(__file__).parent
sys.path.insert(0,str(ROOT/'reports/thesis_expansion_2026-11-29/cong_cu_so_lieu'))
from tinh_chi_so import trajectory
results=[]
for mode in ['OFF','ON']:
 folder=BASE/mode;data=folder/'du_lieu_xuat';actions=list(csv.DictReader((data/'actions.csv').open()));goals={}
 for row in actions:goals.setdefault(row['goal_id'],[]).append(row)
 logfile=(folder/'nav2.log').read_text();starts=re.findall(r'\[INFO\] \[(\d+\.\d+)\].*Begin navigating from current location \(([-\d.]+), ([-\d.]+)\) to \(([-\d.]+), ([-\d.]+)\)',logfile)
 for uuid,rows in goals.items():
  active=next((r for r in rows if r['status']=='2'),None)
  if active is None:continue # historical terminal result published on subscription
  end=next((r for r in rows if r['status'] in ['4','5','6']),None)
  if end is None:continue
  begin_ns=int(active['receipt_ns']);end_ns=int(end['receipt_ns']);path=trajectory(data/'trajectory_odom.csv',begin_ns,end_ns)
  match=min(starts,key=lambda s:abs(float(s[0])-begin_ns/1e9)) if starts else None
  if match and abs(float(match[0])-begin_ns/1e9)>1:match=None
  result=dict(mode=mode,goal_id=uuid,start_receipt_ns=begin_ns,end_receipt_ns=end_ns,terminal_status={'4':'SUCCEEDED','5':'CANCELED','6':'ABORTED'}[end['status']],elapsed_to_terminal_s=(end_ns-begin_ns)/1e9,odom=path,start_map_xy_rounded_log=[float(match[1]),float(match[2])] if match else None,goal_map_xy_rounded_log=[float(match[3]),float(match[4])] if match else None,scope='Time to recorded terminal status by same recorder clock; odometry estimate over same interval, not external ground truth.')
  results.append(result)
report=dict(trials=results,comparison_valid=False,reasons=['OFF outward goal was preempted by return goal and terminated ABORTED; do not treat as successful completed run.','Start and goal positions differ across outward OFF and ON; no controlled OFF/ON performance conclusion.','No proof here that robot2 was blind to the obstacle or that shared uniquely caused avoidance.'],runtime_modified=False)
(BASE/'ket_qua_D01.json').write_text(json.dumps(report,ensure_ascii=False,indent=2)+'\n')
with (BASE/'ket_qua_tung_goal.csv').open('w',encoding='utf-8-sig',newline='') as f:
 fields=['mode','goal_id','terminal_status','elapsed_to_terminal_s','odom_length_m','start_map_xy','goal_map_xy'];w=csv.DictWriter(f,fieldnames=fields);w.writeheader()
 for x in results:w.writerow(dict(mode=x['mode'],goal_id=x['goal_id'],terminal_status=x['terminal_status'],elapsed_to_terminal_s=x['elapsed_to_terminal_s'],odom_length_m=x['odom']['length_m'],start_map_xy=x['start_map_xy_rounded_log'],goal_map_xy=x['goal_map_xy_rounded_log']))
for x in results:print(x['mode'],x['terminal_status'],round(x['elapsed_to_terminal_s'],3),'s',round(x['odom']['length_m'],3),'m','max gap',x['odom']['max_sample_gap_s'],'max step',x['odom']['max_step_m'])
