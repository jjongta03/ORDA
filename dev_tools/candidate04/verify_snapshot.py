"""Check raw-byte SHA-256 identity against the preserved candidate04 source."""
import hashlib
import json
from pathlib import Path

repo = Path(__file__).resolve().parents[2]
manifest = json.loads((repo/'docs/candidate04/source_manifest.json').read_text(encoding='utf-8'))
package = repo/manifest['package']
changes = []
for rel, expected in manifest['all_snapshot_files_sha256'].items():
    p = package/rel
    if not p.is_file() or hashlib.sha256(p.read_bytes()).hexdigest() != expected:
        changes.append(rel)
print(json.dumps(dict(checked=len(manifest['all_snapshot_files_sha256']),
                      production_records=len(manifest['production_sha256']),
                      mismatches=changes), indent=2))
raise SystemExit(bool(changes))
