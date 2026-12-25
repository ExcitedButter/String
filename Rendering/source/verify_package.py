from pathlib import Path
import hashlib
r=Path(__file__).resolve().parent
rows=(r/'MANIFEST.sha256').read_text().splitlines()
for row in rows:
 h,name=row.split('  ',1);p=r/name
 assert p.is_file(),name
 assert hashlib.sha256(p.read_bytes()).hexdigest()==h,name
print('VERIFIED',len(rows),'files')
