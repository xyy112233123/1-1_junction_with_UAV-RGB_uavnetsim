#!/usr/bin/env python3
"""CPU import and exact binary checks; no SUMO episode or model update."""
import os,subprocess,json,hashlib
from pathlib import Path
R=Path(__file__).resolve().parents[1]
roles={'policy':"import tensorflow as tf,numpy,ray,gym,traci,sumolib;from policy import Policies;print(tf.__version__,numpy.__version__,ray.__version__)", 'render':"import numpy,cv2,panda3d,shapely,rtree;from perception_rgb_only import Tracker;from tshub.tshub_env3d.renderers.panda.tshub_render import TSHubRenderer;print(numpy.__version__,cv2.__version__)", 'radio':"import numpy,simpy,shapely,pydantic;from simulator.external import ExternalSession;print(numpy.__version__,pydantic.__version__)"}
for role,code in roles.items():
 exe=os.environ.get('COTV_'+role.upper()+'_PYTHON',str(R/'.runtime'/role/'bin/python'))
 env=dict(os.environ,PYTHONDONTWRITEBYTECODE='1',CUDA_VISIBLE_DEVICES='',OMP_NUM_THREADS='1',PYTHONPATH=str(R/'implementation')+':'+str(R/'implementation/TransSimHub')+':'+str(R/'implementation/UavNetSim'))
 subprocess.run([exe,'-B','-c',code],cwd=str(R),env=env,check=True)
p=Path(os.environ.get('COTV_SUMO',str(R/'native/bin/sumo')))
assert hashlib.sha256(p.read_bytes()).hexdigest()=='7b39fe78f8d117ccceeae4a527ddec3d00d306fc9fb155eb0d982a085e6da744'
subprocess.run([str(p),'--version'],check=True)
print('Preflight passed; no simulation or training started.')
