#!/usr/bin/env python3
"""Approve conservative labels and split whole capture sessions without leakage."""
import csv
import json
import os
from collections import Counter
from pathlib import Path

ROOT=Path(__file__).resolve().parent
OLD=Path('/home/stier/traffic_light_training/datasets/traffic_light_v1')
OUT=ROOT/'dataset'
VAL={'TL01_foggy_13','TL02_sunny_13','TL03_foggy_13','TL04_sunny_13'}
TEST={'TL01_sunny_15','TL02_foggy_15','TL03_sunny_15','TL04_foggy_15'}


def main():
    if OUT.exists():raise RuntimeError(f'Refusing to overwrite {OUT}')
    for split in ['train','val','test']:
        for kind in ['images','labels']:(OUT/kind/split).mkdir(parents=True)
    audit=json.loads((ROOT/'qa/second_pass/audit.json').read_text())
    islands=set(audit['temporal_islands'])
    rows=list(csv.DictReader((ROOT/'labels_v2/audit.csv').open()))
    counts=Counter();accepted=[];rejected=[]
    for row in rows:
        reason=None
        if row['state']=='excluded':reason='color_not_resolved'
        elif row['image'] in islands:reason='isolated_temporal_state'
        elif row['signal']=='TL03' and row['state']=='go':reason='arrow_not_resolved'
        elif row['signal']=='TL04' and row['weather']=='foggy' and row['pose_index']=='1':reason='faint_arrow_not_resolved'
        if reason:rejected.append({**row,'final_rejection':reason});continue
        source=Path(row['source']);run=source.parent.name
        split='val' if run in VAL else 'test' if run in TEST else 'train'
        label=ROOT/'labels_v2/labels'/f'{source.stem}.txt'
        assert label.exists()
        # Fog is deliberately represented twice in train; holdouts stay unique.
        copies=2 if split=='train' and row['weather']=='foggy' else 1
        for repeat in range(copies):
            name=f'r{repeat}_{source.name}'
            (OUT/'images'/split/name).symlink_to(source)
            (OUT/'labels'/split/f'r{repeat}_{source.stem}.txt').symlink_to(label)
            counts[f'{split}/{row["weather"]}']+=1
        accepted.append({**row,'split':split})
    for split,stride in [('train',4),('val',10),('test',10)]:
        images=[]
        for directory,_,files in os.walk(OLD/'images'/split,followlinks=True):
            images.extend(Path(directory)/name for name in sorted(files) if name.endswith('.jpg'))
        for source in sorted(images)[::stride]:
            label=OLD/'labels'/split/source.parent.name/f'{source.stem}.txt'
            if not label.exists():raise RuntimeError(f'Missing legacy label {label}')
            name=f'legacy_{source.name}'
            (OUT/'images'/split/name).symlink_to(source.resolve())
            (OUT/'labels'/split/f'legacy_{source.stem}.txt').symlink_to(label.resolve())
            counts[f'{split}/legacy']+=1
    for name,records in [('accepted',accepted),('rejected',rejected)]:
        with (OUT/f'{name}.csv').open('w',newline='') as f:
            writer=csv.DictWriter(f,fieldnames=list(records[0]));writer.writeheader();writer.writerows(records)
    (OUT/'data.yaml').write_text(f'path: {OUT}\ntrain: images/train\nval: images/val\ntest: images/test\nnames: [go, left_turn, prepare_stop, stop]\n')
    report={'counts':dict(counts),'accepted_unique':len(accepted),'rejected_unique':len(rejected),
            'val_capture_groups':sorted(VAL),'test_capture_groups':sorted(TEST),
            'qa':'Full-frame target checks, 120 enlarged target-position checks, weakest-color/state sheets and temporal island exclusion',
            'limits':'Not every frame manually reviewed; unresolved faint arrows are excluded. Holdouts share scene geometry but not capture sessions.'}
    assert len(accepted)+len(rejected)==len(rows)
    assert not (VAL&TEST)
    assert all(p.exists() for p in (OUT/'images').rglob('*.jpg'))
    (OUT/'preparation.json').write_text(json.dumps(report,indent=2)+'\n')
    print(json.dumps(report,indent=2),flush=True)


if __name__=='__main__':main()
