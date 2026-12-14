"""Read-only source provenance capture; no imports or writes in the source tree."""
from pathlib import Path
import csv
import hashlib
import json
import shutil
import sys
from datetime import datetime, timezone

ROOT = Path(__file__).resolve().parents[1]
SOURCE = ROOT.parent / 'SB_IAR_ScrewFeed'

def sha256(path):
    h = hashlib.sha256()
    with path.open('rb') as f:
        for chunk in iter(lambda: f.read(1024 * 1024), b''):
            h.update(chunk)
    return h.hexdigest()

def capture():
    if not SOURCE.is_dir():
        raise FileNotFoundError(SOURCE)
    target = ROOT / 'data/source_snapshot'
    target.mkdir(parents=True, exist_ok=True)
    manifest = target / 'Source_SHA256.csv'
    if manifest.exists():
        raise RuntimeError('Initial manifest already exists; use --verify, never replace provenance.')
    rows = []
    for path in sorted(SOURCE.rglob('*')):
        if path.is_file():
            rows.append({'relative_path': path.relative_to(SOURCE).as_posix(), 'source_file': str(path),
                         'size_bytes': path.stat().st_size, 'sha256': sha256(path)})
    with manifest.open('w', encoding='utf-8-sig', newline='') as f:
        writer = csv.DictWriter(f, fieldnames=['relative_path', 'source_file', 'size_bytes', 'sha256'])
        writer.writeheader()
        writer.writerows(rows)
    shutil.copytree(SOURCE / 'rl_preparation', target / 'rl_preparation', dirs_exist_ok=True)
    handover = ROOT.parent / 'Project_Handover_CN.docx'
    if handover.exists():
        shutil.copy2(handover, target / handover.name)
    metadata = {'captured_at': datetime.now(timezone.utc).isoformat(), 'source_root': str(SOURCE),
                'source_file_count': len(rows), 'manifest_sha256': sha256(manifest),
                'rdk_path': str(SOURCE / 'Project/integrated_repair/Group14_3Robot_Repaired.rdk'),
                'rdk_sha256': sha256(SOURCE / 'Project/integrated_repair/Group14_3Robot_Repaired.rdk'),
                'selection_basis': 'Explicit user source path plus matching screw-feed audit, not mtime',
                'data_version': 'screw-feed-audit-2026-11-15-v1', 'reported_robodk_version': '6.2.0.27007'}
    (target / 'provenance.json').write_text(json.dumps(metadata, ensure_ascii=False, indent=2), encoding='utf-8')
    print(json.dumps(metadata, ensure_ascii=False))

def verify():
    with (ROOT / 'data/source_snapshot/Source_SHA256.csv').open(encoding='utf-8-sig', newline='') as f:
        rows = list(csv.DictReader(f))
    missing, changed = [], []
    original = set()
    for row in rows:
        path = SOURCE / row['relative_path']
        original.add(row['relative_path'])
        if not path.is_file():
            missing.append(row['relative_path'])
        elif sha256(path) != row['sha256']:
            changed.append(row['relative_path'])
    added = sorted(p.relative_to(SOURCE).as_posix() for p in SOURCE.rglob('*') if p.is_file() and p.relative_to(SOURCE).as_posix() not in original)
    result = {'verified_at': datetime.now(timezone.utc).isoformat(), 'files_checked': len(rows),
              'unchanged': not (missing or changed or added), 'missing': missing, 'changed': changed, 'added': added}
    (ROOT / 'reports/Source_Integrity.json').write_text(json.dumps(result, ensure_ascii=False, indent=2), encoding='utf-8')
    print(json.dumps(result, ensure_ascii=False))
    return result

if __name__ == '__main__':
    if '--verify' in sys.argv:
        sys.exit(0 if verify()['unchanged'] else 2)
    capture()
