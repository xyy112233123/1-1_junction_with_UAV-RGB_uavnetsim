"""Compare regenerated metrics against frozen per-episode evidence, not rounded means."""
from pathlib import Path
import argparse,csv,json,math
R=Path(__file__).resolve().parents[1]
MET=['TT','P95','delay','fuel_L_per_100km','co2_g_per_km','ttc_original_directed_le3','ttc_original_directed_lt3','ttc_deduplicated_events','ttc_exposure_seconds','arrived','collisions','teleports']
def main():
 p=argparse.ArgumentParser();p.add_argument('--run',required=True);p.add_argument('--reference',help='Explicit frozen RESULTS.json for a separate demand set');a=p.parse_args();root=Path(a.run)
 ref=json.loads(Path(a.reference).read_text()) if a.reference else json.loads((R/'results/reference/RESULTS.json').read_text())+json.loads((R/'results/baselines/RESULTS.json').read_text())
 key=lambda x:(x['scenario'],x['seed_index'],x['group'],x['replica'] if x['group'] in ['B','D'] else 1)
 lookup={key(x):x for x in ref if x['end']==720};rows=[]
 for e in json.loads((root/'RESULTS.json').read_text()):
  old=lookup[key(e)]
  for m in MET:
   delta=e[m]-old[m];ok=math.isclose(e[m],old[m],rel_tol=1e-9,abs_tol=1e-7)
   rows.append(dict(scenario=e['scenario'],seed=e['seed_index']+1,group=e['group'],replica=e['replica'],metric=m,reference=old[m],reproduced=e[m],difference=delta,matched=ok))
 with (root/'REFERENCE_COMPARISON.csv').open('w') as f:
  w=csv.DictWriter(f,fieldnames=list(rows[0]));w.writeheader();w.writerows(rows)
 summary=dict(passed=all(x['matched'] for x in rows),compared_values=len(rows),mismatches=sum(not x['matched'] for x in rows),tolerance='rtol=1e-9, atol=1e-7',independent_test=False)
 (root/'REFERENCE_COMPARISON.json').write_text(json.dumps(summary,indent=2)+'\n');print(json.dumps(summary))
 if not summary['passed']:raise SystemExit(1)
if __name__=='__main__':main()
