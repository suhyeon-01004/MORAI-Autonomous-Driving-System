#!/usr/bin/env python3
"""Train the approved dataset, then compare baseline and new weights by weather."""
import csv
import json
import os
from collections import defaultdict
from datetime import datetime
from pathlib import Path
from ultralytics import YOLO
from evaluate_approaches import evaluate as evaluate_approaches

ROOT=Path(__file__).resolve().parent
BASE=ROOT.parent/'training_runs/yolo11m_far_v1/weights/best.pt'
RUN=ROOT/'training_runs/yolo11m_weather_v2'
DATA=ROOT/'dataset/data.yaml'


def evaluate(model_path,name,data,split='test'):
    m=YOLO(str(model_path)).val(data=str(data),split=split,imgsz=1280,batch=8,device=0,workers=4,
        project=str(ROOT/'evaluation'),name=name,exist_ok=True,plots=True,verbose=False)
    return {'precision':float(m.box.mp),'recall':float(m.box.mr),'map50':float(m.box.map50),'map50_95':float(m.box.map)}


def main():
    ROOT.joinpath('evaluation').mkdir(exist_ok=True)
    preparation=json.loads((ROOT/'dataset/preparation.json').read_text())
    assert preparation['accepted_unique']>4000
    last=RUN/'weights/last.pt'
    done=RUN/'training_finished.json'
    if not done.exists():
        if last.exists():YOLO(str(last)).train(resume=True)
        else:
            YOLO(str(BASE)).train(data=str(DATA),project=str(ROOT/'training_runs'),name=RUN.name,exist_ok=True,
                epochs=30,patience=8,imgsz=1280,batch=8,device=0,workers=6,optimizer='AdamW',
                lr0=.0002,lrf=.1,warmup_epochs=1,warmup_bias_lr=0.0,weight_decay=.0005,
                rect=True,mosaic=0.0,mixup=0.0,fliplr=0.0,scale=.15,translate=.03,degrees=.5,
                hsv_h=.005,hsv_s=.15,hsv_v=.15,cache=False,save_period=1,seed=27,plots=True)
        best=RUN/'weights/best.pt'
        if not best.exists():raise RuntimeError('No best checkpoint produced')
        done.write_text(json.dumps({'finished_at':datetime.now().astimezone().isoformat()})+'\n')
    best=RUN/'weights/best.pt'
    results={}
    # Same held-out images for both models; no model replacement is automatic.
    for name,path in [('baseline',BASE),('finetuned',best)]:
        report=ROOT/'evaluation'/f'{name}_metrics.json'
        if report.exists():results[name]=json.loads(report.read_text());continue
        values={'combined':evaluate(path,f'{name}_combined',DATA)}
        rows=list(csv.DictReader((ROOT/'dataset/accepted.csv').open()))
        for weather in ['sunny','foggy']:
            listing=ROOT/'evaluation'/f'{weather}_test.txt'
            selected=[r for r in rows if r['split']=='test' and r['weather']==weather]
            assert selected
            listing.write_text('\n'.join(str(ROOT/'dataset/images/test'/f'r0_{r["image"]}') for r in selected)+'\n')
            config=ROOT/'evaluation'/f'{weather}.yaml'
            config.write_text(f'path: {ROOT/"dataset"}\ntrain: images/train\nval: {listing}\ntest: {listing}\nnames: [go, left_turn, prepare_stop, stop]\n')
            values[weather]=evaluate(path,f'{name}_{weather}',config)
        values['approaches']=evaluate_approaches(path,name)
        report.write_text(json.dumps(values,indent=2)+'\n');results[name]=values
    export=YOLO(str(best)).export(format='onnx',imgsz=1280,batch=1,dynamic=False,simplify=True,opset=17,device=0)
    report={'completed_at':datetime.now().astimezone().isoformat(),'best_pt':str(best),'onnx':str(export),
        'preparation':preparation,'metrics':results,'runtime_deployed':False,
        'limitations':'No fresh driving-bag evaluation yet. Capture groups are separate, but geometry overlaps. All-frame manual QA is not claimed. Final review excluded 46 unresolved faint-arrow test images without changing training data. At confidence 0.4, top-clipped Foggy TL02 pose 4 and TL04 pose 4 are still missed. Runtime and sensors were not changed.'}
    (RUN/'completion.json').write_text(json.dumps(report,indent=2)+'\n')
    print(json.dumps(report,indent=2),flush=True)


if __name__=='__main__':main()
