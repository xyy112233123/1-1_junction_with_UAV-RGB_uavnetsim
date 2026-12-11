"""Numerical vertical-ray check against exported triangle geometry."""
import json
from pathlib import Path
import numpy as np
import trimesh

import argparse
p=argparse.ArgumentParser(description=__doc__)
p.add_argument('--scene',type=Path,required=True,help='exported scene directory')
p.add_argument('--ccsp',type=Path,default=Path('/ssd/xyy/for_carla/custom_maps/ccsp'))
args=p.parse_args()
scene=args.scene
cfg=json.loads((args.ccsp/'runtime/junction353.json').read_text())
manifest=json.loads((scene/'ccsp_manifest.json').read_text())
origin=manifest['carla_origin']
points=[cfg['center']]+[a['lanes'][0]['xyz'] for a in cfg['approaches']]
hits=[{'carla_xyz':p,'photogrammetry_z':[],'rebuilt_road_z':[]} for p in points]
for record in manifest['meshes']:
    mesh=trimesh.load(scene/'meshes'/record['mesh'],process=False)
    tri=mesh.vertices[mesh.faces]
    for item in hits:
        x,y,z=item['carla_xyz'];p=np.array([x-origin[0],origin[1]-y])
        t=tri[(tri[:,:,:2].min(axis=1)<=p).all(axis=1)&(tri[:,:,:2].max(axis=1)>=p).all(axis=1)]
        if not len(t):continue
        a=t[:,0,:2];b=t[:,1,:2]-a;c=t[:,2,:2]-a;q=p-a
        det=b[:,0]*c[:,1]-b[:,1]*c[:,0]
        good=np.abs(det)>1e-10
        t,b,c,q,det=t[good],b[good],c[good],q[good],det[good]
        u=(q[:,0]*c[:,1]-q[:,1]*c[:,0])/det
        v=(b[:,0]*q[:,1]-b[:,1]*q[:,0])/det
        good=(u>=-1e-6)&(v>=-1e-6)&(u+v<=1+1e-6)
        heights=t[:,0,2]+u*(t[:,1,2]-t[:,0,2])+v*(t[:,2,2]-t[:,0,2])
        key='rebuilt_road_z' if record['source'].endswith('global_mesh.json') else 'photogrammetry_z'
        item[key].extend(float(h) for h in heights[good])
for item in hits:
    for key in ['photogrammetry_z','rebuilt_road_z']:
        item[key]=sorted(set(round(h,4) for h in item[key]))
    item['road_height_error_m']=min((abs(h-item['carla_xyz'][2]) for h in item['rebuilt_road_z']),default=None)
result={'method':'vertical triangle intersection at junction center and first lane of each approach',
        'scope':'source-coordinate consistency, not independent geodetic or RF calibration','samples':hits}
(scene/'geometry_validation.json').write_text(json.dumps(result,indent=2))
print(json.dumps(result,indent=2))
assert all(h['road_height_error_m'] is not None and h['road_height_error_m']<.5 for h in hits)
