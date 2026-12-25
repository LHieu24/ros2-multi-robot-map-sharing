"""Crop actual saved PGM maps and mark recorded xy; no change to source maps/PDF."""
from pathlib import Path
import json,yaml,hashlib,csv
from PIL import Image,ImageDraw,ImageFont
B=Path(__file__).parent;OUT=B/'hinh';OUT.mkdir(exist_ok=True)
report=json.loads((B/'ket_qua_P01_P03.json').read_text())
fontpath='/usr/share/fonts/truetype/dejavu/DejaVuSans.ttf'
font=ImageFont.truetype(fontpath,22);small=ImageFont.truetype(fontpath,16);title=ImageFont.truetype(fontpath,26)
manifest=[];panels={}
for robot,key in [('robot1','source_xy_m'),('robot2','target_clicked_xy_m')]:
 meta=yaml.safe_load((B/f'map_{robot}.yaml').read_text());im=Image.open(B/Path(meta['image']).name).convert('RGB');w,h=im.size;r=meta['resolution'];ox,oy,_=meta['origin'];scale=4
 overview=im.resize((w*scale,h*scale),Image.Resampling.NEAREST);draw=ImageDraw.Draw(overview)
 for point in report['landmarks']:
  code=point['landmark'];x,y=point[key];u=(x-ox)/r-.5;v=h-.5-(y-oy)/r
  assert 0<=u<w and 0<=v<h
  cx,cy=(u+.5)*scale,(v+.5)*scale
  draw.ellipse((cx-8,cy-8,cx+8,cy+8),outline='#c41725',width=3)
  lx=min(max(cx+12,8),overview.width-65);ly=min(max(cy-29,8),overview.height-30)
  draw.rectangle((lx-3,ly-2,lx+55,ly+27),fill='white');draw.text((lx,ly),code,font=font,fill='#c41725')
  # 40x40 source pixels = 2x2 m; clip at real map boundary rather than invent pixels.
  left=max(0,int(u)-20);top=max(0,int(v)-20);right=min(w,left+40);bottom=min(h,top+40)
  left=max(0,right-40);top=max(0,bottom-40)
  crop=im.crop((left,top,right,bottom));cw,ch=crop.size
  image=crop.resize((400,400),Image.Resampling.NEAREST);p=ImageDraw.Draw(image)
  mx=((u-left)+.5)*400/cw;my=((v-top)+.5)*400/ch
  p.line((mx-11,my,mx+11,my),fill='#c41725',width=3);p.line((mx,my-11,mx,my+11),fill='#c41725',width=3)
  panel=Image.new('RGB',(440,500),'white');panel.paste(image,(20,55));pd=ImageDraw.Draw(panel)
  pd.text((20,14),f'{code} — {robot}',font=title,fill='#16324f')
  pd.text((20,466),f'x={x:.4f} m; y={y:.4f} m'.replace('.', ','),font=small,fill='#333333')
  path=OUT/f'TN02_{code}_{robot}_can_canh.png';panel.save(path);panels[code,robot]=panel
  manifest.append(dict(file=path.name,robot=robot,landmark=code,recorded_xy_m=[x,y],source_map=f'map_{robot}.pgm',source_sha256=hashlib.sha256((B/Path(meta['image']).name).read_bytes()).hexdigest(),crop_source_pixels=[left,top,right,bottom],note='Cross marks recorded manually selected xy. Does not infer ground truth or shift point onto wall. Original map pixels enlarged with nearest-neighbor.'))
 ov=Image.new('RGB',(overview.width+40,overview.height+100),'white');ov.paste(overview,(20,60));d=ImageDraw.Draw(ov);d.text((20,16),f'{robot}: P01–P03',font=title,fill='#16324f');d.text((20,ov.height-28),'Dấu đỏ: tọa độ đã nhấp trên map riêng',font=small,fill='#333333');ov.save(OUT/f'TN02_tong_quan_moc_{robot}.png')
for code in ['P01','P02','P03']:
 canvas=Image.new('RGB',(900,550),'white');canvas.paste(panels[code,'robot1'],(0,0));canvas.paste(panels[code,'robot2'],(460,0));d=ImageDraw.Draw(canvas)
 d.text((20,515),'Ảnh cắt từ map gốc, đánh dấu theo tọa độ đã lưu.',font=small,fill='#333333')
 canvas.save(OUT/f'TN05_{code}_hai_map.png')
(OUT/'nguon_va_cach_dung_hinh.json').write_text(json.dumps(manifest,ensure_ascii=False,indent=2)+'\n')
(OUT/'GHI_CHU.txt').write_text('''Hình được cắt trực tiếp từ PGM giữ cùng phiên đo P01–P03. P01 là phần tường lồi, P02 là cụm vật cố định theo xác nhận người vận hành, P03 là góc tường dưới bên trái theo ảnh chỉ vị trí. Dấu đỏ lấy từ tọa độ đã lưu riêng trên mỗi map, không tự dời cho trùng cạnh và không chỉnh sai lệch.
Tọa độ và phép quy đổi pixel theo YAML, trục y ảnh được đảo theo map. Không đổi nguồn map/ma trận. Các ảnh là minh họa hậu xử lý, không phải ảnh RViz tại thời điểm nhấp hoặc ảnh vật lý. Hai overview + sáu crop + ba hình ghép dùng cho TN-02/TN-05. Chưa sửa nguồn khóa luận/main.pdf. Ba ảnh điện thoại chỉ thấy trong hội thoại, chưa có tệp để lưu/cắt.
''')
print('Created 2 overviews, 6 crops, 3 paired panels; source maps unchanged.')
