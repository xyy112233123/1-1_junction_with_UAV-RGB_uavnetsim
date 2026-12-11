#!/usr/bin/env python3
"""Stage and verify reviewed CCSP integration patches before touching source files."""
import argparse
import hashlib
import json
from pathlib import Path
import subprocess
import tempfile


def digest(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()


def main():
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('--ccsp',type=Path,default=Path('/ssd/xyy/for_carla/custom_maps/ccsp'))
    p.add_argument('--check',action='store_true')
    args=p.parse_args();here=Path(__file__).resolve().parent
    base=json.loads((here/'patches/cooperative.json').read_text())
    direct=json.loads((here/'patches/direct_upgrade.json').read_text())
    stable=json.loads((here/'patches/stability_upgrade.json').read_text())
    actual={n:digest(args.ccsp/n) for n in base}
    final={n:stable.get(n,v)['after_sha256'] for n,v in base.items()}
    before=all(actual[n]==v['before_sha256'] for n,v in base.items())
    after=all(actual[n]==v['after_sha256'] for n,v in base.items())
    old=all(actual[n]==direct[n]['before_sha256'] if n in direct else actual[n]==v['after_sha256'] for n,v in base.items())
    complete=actual==final
    if not any((before,after,old,complete)):
        raise SystemExit('CCSP files differ from reviewed baselines. Review/merge manually; nothing overwritten.')
    link=args.ccsp/'integrations/uavnetsim'
    if (link.exists() or link.is_symlink()) and link.resolve()!=here:
        raise SystemExit('Existing integration path points elsewhere; nothing overwritten.')
    patches=[]
    if before:patches.append('cooperative.patch')
    elif old:patches.append('direct_upgrade.patch')
    if not complete:patches.append('stability_upgrade.patch')
    with tempfile.TemporaryDirectory(prefix='ccsp-install-') as directory:
        staged=Path(directory)
        for name in base:
            dst=staged/name;dst.parent.mkdir(parents=True,exist_ok=True);dst.write_bytes((args.ccsp/name).read_bytes())
        for patch in patches:
            subprocess.run(['git','apply','--unidiff-zero',str(here/'patches'/patch)],cwd=staged,check=True)
        if any(digest(staged/n)!=expected for n,expected in final.items()):
            raise SystemExit('Staged source hash mismatch; nothing overwritten.')
        if not args.check:
            for name in base:
                if digest(args.ccsp/name)!=actual[name]:raise SystemExit('Source changed during staging; retry after review.')
            for name in base:
                if actual[name]!=final[name]:(args.ccsp/name).write_bytes((staged/name).read_bytes())
            if not link.exists():
                link.parent.mkdir(parents=True,exist_ok=True);link.symlink_to(here,target_is_directory=True)
    print('Already installed and verified' if complete else ('Patch chain verified' if args.check else 'Installed and verified'))


if __name__=='__main__':main()
