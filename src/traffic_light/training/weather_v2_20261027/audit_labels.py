#!/usr/bin/env python3
"""Second-pass temporal checks and worst-signal crop sheets for label QA."""
import csv
import json
from collections import defaultdict,Counter
from pathlib import Path
import cv2
import numpy as np

ROOT=Path(__file__).resolve().parent
LABELS=ROOT/'labels_v2'
rows=list(csv.DictReader((LABELS/'audit.csv').open()))
groups=defaultdict(list)
for row in rows:groups[(row['signal'],row['weather'],row['hour'],row['pose_index'])].append(row)
output=ROOT/'qa/second_pass';output.mkdir(parents=True,exist_ok=True)
suspects=[];sheets=defaultdict(list)
for key,sequence in sorted(groups.items()):
    sequence.sort(key=lambda r:float(r['stamp']))
    for i,row in enumerate(sequence):
        if row['state']=='excluded':continue
        neighbors=sequence[max(0,i-1):i]+sequence[i+1:i+2]
        # Flag a single-frame state island; retain actual consecutive yellow phases.
        if len(neighbors)==2 and neighbors[0]['state']==neighbors[1]['state']!=row['state']:
            suspects.append(row['image'])
    by_state=defaultdict(list)
    for row in sequence:
        if row['state']!='excluded':by_state[row['state']].append(row)
    for state,values in sorted(by_state.items()):
        score=lambda r:max(int(r[c]) for c in ['green_pixels','yellow_pixels','red_pixels'])
        chosen=[min(values,key=score),values[len(values)//2]]
        for row in chosen:
            im=cv2.imread(str(LABELS/'crops'/row['image']))
            tile=np.zeros((155,320,3),np.uint8);tile[35:]=im
            cv2.putText(tile,f"{key[2]} p{key[3]} {state} n={len(values)}",(4,15),cv2.FONT_HERSHEY_SIMPLEX,.45,(255,255,255),1)
            cv2.putText(tile,f"pixels {score(row)}",(4,30),cv2.FONT_HERSHEY_SIMPLEX,.4,(255,255,255),1)
            sheets[key[:2]].append(tile)
for (signal,weather),tiles in sheets.items():
    while len(tiles)%5:tiles.append(np.zeros_like(tiles[0]))
    sheet=np.vstack([np.hstack(tiles[i:i+5]) for i in range(0,len(tiles),5)])
    cv2.imwrite(str(output/f'{signal}_{weather}.jpg'),sheet)
report={'audited_frames':len(rows),'pose_groups':len(groups),'temporal_islands':suspects,
        'unique_images':len({r['image'] for r in rows}), 'status':'requires_visual_sheet_review'}
assert report['unique_images']==len(rows)
(output/'audit.json').write_text(json.dumps(report,indent=2)+'\n')
print('groups',len(groups),'temporal islands',len(suspects),'sheets',len(sheets))
