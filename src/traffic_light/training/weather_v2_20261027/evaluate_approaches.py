#!/usr/bin/env python3
"""Measure full-frame model failures by signal, weather and approved pose."""
import csv
import json
from collections import defaultdict
from pathlib import Path
from ultralytics import YOLO

ROOT=Path(__file__).resolve().parent


def evaluate(model_path,name):
    rows=[r for r in csv.DictReader((ROOT/'dataset/accepted.csv').open()) if r['split']=='test']
    model=YOLO(str(model_path));records=[]
    for start in range(0,len(rows),4):
        batch=rows[start:start+4]
        predictions=model.predict([r['source'] for r in batch],imgsz=1280,conf=.4,device=0,verbose=False)
        for row,result in zip(batch,predictions):
            x1,y1,x2,y2=[float(row[k]) for k in ['x1','y1','x2','y2']]
            matches=[];outside=0
            for box in result.boxes:
                a,b,c,d=box.xyxy[0].cpu().tolist()
                intersection=max(0,min(c,x2)-max(a,x1))*max(0,min(d,y2)-max(b,y1))
                union=(c-a)*(d-b)+(x2-x1)*(y2-y1)-intersection
                iou=intersection/max(union,1e-6)
                if iou>=.3:matches.append((float(box.conf[0]),int(box.cls[0]),iou))
                else:outside+=1
            expected=['go','left_turn','prepare_stop','stop'].index(row['state'])
            predicted=max(matches)[1] if matches else -1
            records.append({**row,'predicted':predicted,'correct':int(predicted==expected),
                            'missed':int(predicted==-1),'wrong_state':int(predicted>=0 and predicted!=expected),
                            'outside_target_detections':outside})
    grouped=defaultdict(list)
    for r in records:grouped[(r['signal'],r['weather'],r['pose_index'])].append(r)
    summary=[]
    for key,values in sorted(grouped.items()):
        n=len(values)
        summary.append({'signal':key[0],'weather':key[1],'pose_index':key[2],'images':n,
            'correct_rate':sum(r['correct'] for r in values)/n,'miss_rate':sum(r['missed'] for r in values)/n,
            'wrong_state_rate':sum(r['wrong_state'] for r in values)/n,
            'outside_detections':sum(r['outside_target_detections'] for r in values)})
    output=ROOT/'evaluation'
    with (output/f'{name}_approach_predictions.csv').open('w',newline='') as f:
        writer=csv.DictWriter(f,fieldnames=list(records[0]));writer.writeheader();writer.writerows(records)
    return summary


if __name__=='__main__':
    paths={'baseline':ROOT.parent/'training_runs/yolo11m_far_v1/weights/best.pt',
           'finetuned':ROOT/'training_runs/yolo11m_weather_v2/weights/best.pt'}
    report={name:evaluate(path,name) for name,path in paths.items()}
    (ROOT/'evaluation/approach_comparison.json').write_text(json.dumps(report,indent=2)+'\n')
    print('Per-approach comparison saved',flush=True)
