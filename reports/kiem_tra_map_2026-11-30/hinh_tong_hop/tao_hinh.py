from pathlib import Path
import json,csv
import numpy as np
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
ROOT=Path(__file__).resolve().parents[3];OUT=Path(__file__).parent
r=json.loads((ROOT/'reports/map_relations/encounter_ab2c7a31f3644960a23aa04ff67b45a7.json').read_text()); rep=r['report']
a=np.load(ROOT/'reports/map_relations/diagnostics/fit_input_1e735c07ef994a669a25087ab73370c4.npz',allow_pickle=False)
# Same training selection as recorded initializer: every third pair is held out.
s=[];t=[]
for i,held in enumerate(a['holdout_mask']):
 if not held:
  s.append(a['source_points'][a['source_offsets'][i]:a['source_offsets'][i+1]])
  t.append(a['target_points'][a['target_offsets'][i]:a['target_offsets'][i+1]])
s=np.concatenate(s);t=np.concatenate(t);T=np.array(rep['relative_base_matrix']);q=s@T[:2,:2].T+T[:2,2]
fig,axs=plt.subplots(1,2,figsize=(12,5))
for ax,pts,title in zip(axs,[s,q],['Trước đăng ký: chồng số tọa độ ở hai hệ thân riêng','Sau đăng ký: cùng hệ thân neo robot2']):
 ax.scatter(t[:,0],t[:,1],s=3,c='#d97706',label='robot2');ax.scatter(pts[:,0],pts[:,1],s=3,c='#2563eb',label='robot1');ax.set_aspect('equal');ax.set_title(title,fontsize=10);ax.set_xlabel('x (m)');ax.set_ylabel('y (m)');ax.legend();ax.grid(alpha=.2)
fig.suptitle('Đăng ký LiDAR robot1 → robot2 — dữ liệu huấn luyện đã lưu')
fig.tight_layout();fig.savefig(OUT/'HT04_dang_ky_LiDAR.png',dpi=200);plt.close(fig)
fig,ax=plt.subplots(figsize=(8,5));pos={'robot1':(0,1),'robot2':(-1,0),'robot3':(1,0)}
for name,(x,y) in pos.items():ax.text(x,y,name,ha='center',va='center',bbox=dict(boxstyle='round,pad=.7',fc='#dbeafe'),fontsize=14)
for u,v in [('robot1','robot2'),('robot1','robot3'),('robot2','robot3')]:
 ax.annotate('',xy=pos[v],xytext=pos[u],arrowprops=dict(arrowstyle='<->',color='#334155',shrinkA=40,shrinkB=40))
ax.set(xlim=(-1.6,1.6),ylim=(-.5,1.5));ax.axis('off');ax.set_title('Ba cặp quan hệ được chấp nhận trong phiên thực nghiệm\nSơ đồ liên kết; vị trí nút không phải vị trí robot thực tế')
fig.savefig(OUT/'HT05_do_thi_ba_robot.png',dpi=200,bbox_inches='tight');plt.close(fig)
M=np.array(r['matrix']);fig,ax=plt.subplots(figsize=(10,4));ax.axis('off');ax.set_title('Quan hệ tọa độ từ map robot1 sang map robot2')
mat=' \\\\ '.join(' & '.join(f'{v:.6f}' for v in row) for row in M)
# Plain monospaced matrix preserves readability without external TeX.
ax.text(.05,.65,'T(map2 ← map1) =\n'+np.array2string(M,formatter={'float_kind':lambda x:f'{x: .6f}'}),fontfamily='monospace',fontsize=15,va='center')
ax.text(.05,.17,'[x₂, y₂, 1]ᵀ = T(map2 ← map1) [x₁, y₁, 1]ᵀ\nDịch chuyển tính bằng mét; số trên hình được làm tròn.',fontsize=12)
fig.savefig(OUT/'HT09_ma_tran_map1_sang_map2.png',dpi=200,bbox_inches='tight');plt.close(fig)
with (ROOT/'reports/kiem_tra_map_2026-11-30/moc_map1_map2/bang_sai_lech_moc.csv').open(encoding='utf-8-sig') as f:rows=list(csv.DictReader(f))
e=np.array([float(x['sai_lech_m']) for x in rows]);fig,ax=plt.subplots(figsize=(7,4));bars=ax.bar([x['ma_moc'] for x in rows],e,color='#2563eb');ax.bar_label(bars,fmt='%.3f m');ax.set_ylim(0,.65);ax.set_ylabel('Sai lệch (m)');ax.set_title('Sai lệch tọa độ mốc sau chuyển map1 → map2');ax.grid(axis='y',alpha=.2);fig.text(.5,.01,'Mốc chọn thủ công trên hai map; không phải sai số so với chuẩn thực địa.',ha='center',fontsize=9);fig.tight_layout(rect=(0,.04,1,1));fig.savefig(OUT/'TN06_sai_lech_ba_moc.png',dpi=200);plt.close(fig)
(OUT/'NGUON_HINH.txt').write_text('HT04: NPZ khớp toàn bộ scan_stamps_ns của encounter_ab2c7a31f3644960a23aa04ff67b45a7; dùng 8 cặp training, phép relative_base_matrix đã lưu. Trước đăng ký chỉ chồng số tọa độ, chưa cùng hệ.\nHT05: Ba cạnh trực tiếp ACCEPTED phiên sáng; không minh chứng phép thử chỉ có hai cạnh gián tiếp.\nHT09: Ma trận map-map từ cùng encounter; khác phép thân-thân ở HT04.\nTN06: CSV mốc thủ công, không phải ground truth thực địa.\nChỉ dựng hình từ dữ liệu lưu; không chạy lại tối ưu hoặc sửa main.pdf.\n',encoding='utf-8')
print('Created four figures in',OUT)
