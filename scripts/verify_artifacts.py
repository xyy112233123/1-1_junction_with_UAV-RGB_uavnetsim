#!/usr/bin/env python3
"""Verify distributed bytes; never inspect/run reserved test seeds."""
import csv,hashlib,sys
from pathlib import Path
R=Path(__file__).resolve().parents[1]
def main():
 bad=[];n=0
 for row in csv.DictReader((R/'ARTIFACT_SHA256.csv').open()):
  p=R/row['path'];n+=1
  if not p.is_file() or hashlib.sha256(p.read_bytes()).hexdigest()!=row['sha256']:bad.append(row['path'])
 print('Verified',n,'files; mismatches:',len(bad))
 for p in bad:print(p)
 return bool(bad)
if __name__=='__main__':sys.exit(main())
