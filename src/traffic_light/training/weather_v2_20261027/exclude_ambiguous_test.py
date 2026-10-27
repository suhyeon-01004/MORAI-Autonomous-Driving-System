"""Record the final visual review without using model predictions as ground truth."""
import csv
import json
import shutil
from pathlib import Path

ROOT = Path(__file__).resolve().parent


def write_csv(path, rows):
    with path.open('w', newline='') as stream:
        writer = csv.DictWriter(stream, fieldnames=list(rows[0]))
        writer.writeheader()
        writer.writerows(rows)


def main():
    accepted = ROOT / 'dataset/accepted.csv'
    rows = list(csv.DictReader(accepted.open()))
    ambiguous = [r for r in rows if r['image'].startswith('TL03_sunny_15_p2_')]
    assert len(ambiguous) == 46 and all(r['split'] == 'test' for r in ambiguous)
    backup = ROOT / 'backups/before_final_ambiguous_review'
    backup.mkdir(exist_ok=False)
    for relative in ['dataset/accepted.csv', 'dataset/rejected.csv', 'dataset/preparation.json', 'labels_v2/audit.csv']:
        shutil.copy2(ROOT / relative, backup / Path(relative).name)
    names = {r['image'] for r in ambiguous}
    write_csv(accepted, [r for r in rows if r['image'] not in names])
    rejected_path = ROOT / 'dataset/rejected.csv'
    rejected = list(csv.DictReader(rejected_path.open()))
    fields = list(rejected[0])
    reason = 'manual_review_unresolved_faint_arrow'
    for row in ambiguous:
        row['reason'] = reason
        rejected.append({key: row.get(key, '') for key in fields})
        for folder, suffix in [('images', '.jpg'), ('labels', '.txt')]:
            link = ROOT / 'dataset' / folder / 'test' / ('r0_' + Path(row['image']).stem + suffix)
            assert link.is_symlink(), link
            link.unlink()
    write_csv(rejected_path, rejected)
    audit_path = ROOT / 'labels_v2/audit.csv'
    audit = list(csv.DictReader(audit_path.open()))
    for row in audit:
        if row['image'] in names:
            row['state'] = 'excluded'
            row['reason'] = reason
    write_csv(audit_path, audit)
    preparation_path = ROOT / 'dataset/preparation.json'
    preparation = json.loads(preparation_path.read_text())
    preparation['accepted_unique'] -= len(ambiguous)
    preparation['rejected_unique'] += len(ambiguous)
    preparation['counts']['test/sunny'] -= len(ambiguous)
    preparation['final_review'] = {'excluded_test_images': 46, 'reason': reason, 'training_data_changed': False}
    preparation_path.write_text(json.dumps(preparation, indent=2) + '\n')
    for cache in (ROOT / 'dataset').rglob('*.cache'):
        cache.unlink()
    print('Excluded 46 ambiguous test images; training data unchanged.')


if __name__ == '__main__':
    main()
