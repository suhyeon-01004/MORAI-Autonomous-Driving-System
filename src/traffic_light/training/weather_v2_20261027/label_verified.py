#!/usr/bin/env python3
"""Label verified ego-lane heads using visible lamps and spatial bulb layout."""
import csv
import html
import json
from collections import Counter,defaultdict
from pathlib import Path
import cv2
import numpy as np

ROOT=Path(__file__).resolve().parent
NAMES=['go','left_turn','prepare_stop','stop']
BOXES=json.loads((ROOT/'target_boxes.json').read_text())
COLORS=[(0,220,0),(255,220,0),(0,220,255),(0,0,255)]


def classify(crop,signal,strict=False):
    hsv=cv2.cvtColor(crop,cv2.COLOR_BGR2HSV)
    h,s,v=cv2.split(hsv)
    gate=(s>=(50 if strict else 35))&(v>=65)
    x=np.broadcast_to(np.arange(crop.shape[1])/crop.shape[1],h.shape)
    four=signal in ['TL03','TL04']
    red_mask=gate&((h<=12)|(h>=170))&(x<.35)
    yellow_mask=gate&(h>=15)&(h<=48)&(x>.23)&(x<(.49 if four else .68))
    green_mask=gate&(h>=48)&(h<=95)
    straight_mask=green_mask&(x>(.77 if four else .68))
    arrow_mask=green_mask&(x>.49)&(x<.77) if four else np.zeros_like(gate)
    red=int(red_mask.sum());yellow=int(yellow_mask.sum())
    minimum=max(2,int(crop.shape[0]*crop.shape[1]*.0015))
    def components(mask):
        count,_,stats,centroids=cv2.connectedComponentsWithStats(mask.astype(np.uint8))
        return [(int(stats[i,4]),float(centroids[i,0])/crop.shape[1]) for i in range(1,count) if stats[i,4]>=minimum]
    green_components=components(green_mask)
    threshold=max(minimum,int(red*.20),int(yellow*.60))
    arrow=sum(area for area,cx in green_components if four and .49<cx<.77)
    straight=sum(area for area,cx in green_components if cx>(.77 if four else .68))
    scores=[arrow+straight,yellow,red]
    if four and red>=minimum and arrow+straight>=threshold:return 1,scores
    if arrow>=threshold:return 1,scores
    if four and straight>=threshold and 0<arrow<threshold:return None,scores
    if straight>=threshold:return 0,scores
    if yellow>=minimum and yellow>=red*.15:return 2,scores
    if red>=minimum:return 3,scores
    return None,scores


def self_check():
    for color,expected,start in [((0,0,255),3,3),((0,255,255),2,27),((0,255,0),0,48)]:
        crop=np.zeros((12,60,3),np.uint8);crop[3:9,start:start+6]=color
        assert classify(crop,'TL01')[0]==expected
    crop=np.zeros((12,60,3),np.uint8);crop[3:9,33:39]=(0,255,0)
    assert classify(crop,'TL04')[0]==1
    assert classify(np.full((12,60,3),150,np.uint8),'TL04')[0] is None


def main():
    self_check()
    output=ROOT/'labels_v2'
    if output.exists():raise RuntimeError(f'Refusing to overwrite {output}')
    for sub in ['labels','review','crops']: (output/sub).mkdir(parents=True,exist_ok=True)
    audit=[];counts=Counter();groups=defaultdict(list)
    for manifest in sorted((ROOT/'extracted').glob('*/frames.csv')):
        rows=list(csv.DictReader(manifest.open()))
        for row in rows:
            path=manifest.parent/row['image'];image=cv2.imread(str(path))
            signal=row['signal'];pose=int(row['pose_index']);x1,y1,x2,y2=BOXES[signal][pose]
            crop=image[y1:y2,x1:x2]
            state,scores=classify(crop,signal)
            strict,_=classify(crop,signal,True)
            # The earliest TL02 pose is too small/oblique to distinguish lamp
            # colors reliably; keep the original image but exclude its labels.
            if signal=='TL02' and pose==0:state=strict=None
            reason='visible_lamps' if state is not None and state==strict else 'ambiguous_lamps'
            if state!=strict:state=None
            record={**row,'source':str(path),'state':NAMES[state] if state is not None else 'excluded',
                    'reason':reason,'green_pixels':scores[0],'yellow_pixels':scores[1],'red_pixels':scores[2],
                    'x1':x1,'y1':y1,'x2':x2,'y2':y2}
            audit.append(record)
            if state is None:counts[(row['weather'],'excluded')]+=1;continue
            stem=path.stem
            label=f'{state} {(x1+x2)/2560:.6f} {(y1+y2)/1440:.6f} {(x2-x1)/1280:.6f} {(y2-y1)/720:.6f}\n'
            (output/'labels'/f'{stem}.txt').write_text(label)
            assert x2>x1>=0 and y2>y1>=0 and x2<=1280 and y2<=720
            review=image.copy();cv2.rectangle(review,(x1,y1),(x2,y2),COLORS[state],2)
            cv2.putText(review,NAMES[state],(x1,max(16,y1-4)),cv2.FONT_HERSHEY_SIMPLEX,.5,COLORS[state],1)
            cv2.imwrite(str(output/'review'/path.name),review)
            zoom=cv2.resize(crop,(320,120),interpolation=cv2.INTER_NEAREST)
            cv2.imwrite(str(output/'crops'/path.name),zoom)
            counts[(row['weather'],NAMES[state])]+=1
            groups[(manifest.parent.name,pose,NAMES[state])].append(record)
    with (output/'audit.csv').open('w',newline='') as f:
        writer=csv.DictWriter(f,fieldnames=list(audit[0]));writer.writeheader();writer.writerows(audit)
    (output/'counts.json').write_text(json.dumps({f'{w}/{c}':n for (w,c),n in sorted(counts.items())},indent=2)+'\n')
    parts=['<!doctype html><meta charset="utf-8"><title>Traffic light label QA</title>',
           '<style>body{background:#222;color:#eee;font-family:sans-serif}img{max-width:640px}details{padding:8px}a{color:#8cf}</style>',
           '<h1>진행 차로 신호 라벨 검수 — 자동 초안, 학습 승인 전</h1>',
           '<p>원본과 확대 crop을 함께 확인합니다. Foggy는 별도 필터로 찾을 수 있습니다. 제외 프레임은 audit.csv에 기록됩니다.</p>']
    for key,records in sorted(groups.items()):
        parts.append(f'<details><summary>{html.escape(str(key))} ({len(records)})</summary>')
        for r in records:
            name=r['image'];parts.append(f'<div><p>{name}</p><a href="review/{name}"><img loading="lazy" src="review/{name}"></a><img loading="lazy" src="crops/{name}"></div>')
        parts.append('</details>')
    (output/'all_labels.html').write_text('\n'.join(parts))
    print(json.dumps(dict((f'{w}/{c}',n) for (w,c),n in counts.items()),indent=2),flush=True)


if __name__=='__main__':main()
