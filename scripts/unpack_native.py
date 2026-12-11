from pathlib import Path
import gzip,hashlib,os,shutil
R=Path(__file__).resolve().parents[1];p=R/'native/bin/sumo';p.parent.mkdir(exist_ok=True)
expected='7b39fe78f8d117ccceeae4a527ddec3d00d306fc9fb155eb0d982a085e6da744'
if not p.exists():
 q=p.with_suffix('.tmp')
 with gzip.open(str(R/'native/sumo-linux-x86_64.gz'),'rb') as src,q.open('wb') as dst:shutil.copyfileobj(src,dst)
 assert hashlib.sha256(q.read_bytes()).hexdigest()==expected;q.chmod(0o755);q.replace(p)
assert hashlib.sha256(p.read_bytes()).hexdigest()==expected
print('SUMO binary verified:',expected)
