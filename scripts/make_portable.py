from pathlib import Path
import json
R=Path(__file__).resolve().parents[1]
for folder in ['implementation','training']:
 b=R/folder;p=b/'common.py';s=p.read_text().replace("PROJECT=Path('/ssd/xyy/for_sumo')","PROJECT=Path(__file__).resolve().parents[1]")
 s=s.replace("NATIVE=PROJECT/'outputs/cav_ppo/three_in_two_out_exp_20261206_05/ssm_fix_01/sumo_src/bin/sumo'","NATIVE=Path(os.environ.get('COTV_SUMO', str(PROJECT/'native/bin/sumo')))")
 s=s.replace("NETCONVERT=PROJECT/'envs/cotv/lib/python3.7/site-packages/sumo/bin/netconvert'","NETCONVERT=Path(os.environ.get('COTV_NETCONVERT', '/usr/bin/netconvert'))")
 p.write_text(s)
p=R/'implementation/radio.py';p.write_text(p.read_text().replace("'/ssd/xyy/for_uavnetsim/.venv/bin/python'","os.environ.get('COTV_RADIO_PYTHON', str(B.parent/'.runtime/radio/bin/python'))"))
p=R/'implementation/rgb_engine.py';p.write_text(p.read_text().replace("str(PROJECT/'experiments/tshub_uav_1x1/.venv/bin/python')","os.environ.get('COTV_RENDER_PYTHON', str(PROJECT/'.runtime/render/bin/python'))"))
# Use packaged execution engine for training, without changing transition/reward logic.
for name in ['trainer.py','evaluate.py']:
 p=R/'training'/name;p.write_text(p.read_text().replace("PROJECT/'tools/cav_ppo/run_online.sh'","PROJECT/'scripts/run_training_episode.sh'"))
# Paths in asset metadata are provenance, not dependencies; leave the original bytes.
print('portable substitutions complete')
