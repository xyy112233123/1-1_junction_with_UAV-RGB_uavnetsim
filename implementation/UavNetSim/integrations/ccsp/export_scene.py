#!/usr/bin/env python3
"""Export the same 3D Tiles and road meshes used by CCSP to a local radio scene."""
import argparse
import hashlib
import json
from pathlib import Path
import sys
from urllib.parse import unquote

import numpy as np
import trimesh

sys.path.insert(0, str(Path(__file__).resolve().parents[2]))
from scene.compiler import _write_xml
from scene.models import SceneModel, GeoAnchor


def georeference(longitude, latitude, height=0):
    lon, lat = np.radians([longitude, latitude])
    a, e2 = 6378137., 6.6943799901413165e-3
    n = a / np.sqrt(1-e2*np.sin(lat)**2)
    origin = np.array([(n+height)*np.cos(lat)*np.cos(lon), (n+height)*np.cos(lat)*np.sin(lon), (n*(1-e2)+height)*np.sin(lat)])
    rotation = np.array([[-np.sin(lon),np.cos(lon),0],[-np.sin(lat)*np.cos(lon),-np.sin(lat)*np.sin(lon),np.cos(lat)],[np.cos(lat)*np.cos(lon),np.cos(lat)*np.sin(lon),np.sin(lat)]])
    result = np.eye(4)
    result[:3,:3] = rotation
    result[:3,3] = -rotation@origin
    return result


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument('--ccsp', type=Path, default=Path('/ssd/xyy/for_carla/custom_maps/ccsp'))
    p.add_argument('--output', type=Path, required=True)
    p.add_argument('--radius', type=float, default=400)
    p.add_argument('--lod-depth', type=int, default=1)
    args = p.parse_args()
    if not 100 <= args.radius <= 2000 or not 0 <= args.lod_depth <= 5:
        p.error('radius 100..2000 m; lod-depth 0..5')
    if args.output.exists():
        p.error('Use a new output directory')
    cfg = json.loads((args.ccsp/'runtime/junction353.json').read_text())
    alignment = json.loads((args.ccsp/'reports/original_alignment.json').read_text())
    geo = next(x['properties'] for x in alignment if 'OriginLongitude' in x['properties'])
    lon, lat, h = geo['OriginLongitude'],geo['OriginLatitude'],geo['OriginHeight']
    cx, cy, _ = cfg['center']
    # radio x=CARLA x-origin_x; radio y=origin_y-CARLA y; z unchanged.
    origin = [cx-args.radius, cy+args.radius, 0.]
    local = georeference(lon,lat,h)
    local[:3,3] += [-origin[0],origin[1],0]
    axis = np.array([[1,0,0,0],[0,0,-1,0],[0,1,0,0],[0,0,0,1.]])
    out = args.output
    (out/'meshes').mkdir(parents=True)
    records, meshes = [], []
    def intersects(tile, matrix):
        b=tile.get('boundingVolume',{}).get('box')
        if b is None: raise ValueError('Only oriented tile boxes supported')
        center=np.asarray(b[:3]);axes=np.asarray(b[3:]).reshape(3,3)
        corners=np.array([center+np.array([i,j,k])@axes for i in [-1,1] for j in [-1,1] for k in [-1,1]])
        v=trimesh.transform_points(corners,local@matrix)
        return np.all(v.max(axis=0)[:2]>=0) and np.all(v.min(axis=0)[:2]<=2*args.radius)
    def export(mesh, source, matrix, material):
        mesh.apply_transform(matrix)
        triangles=mesh.vertices[mesh.faces]
        keep=np.all(triangles.max(axis=1)[:,:2]>=0,axis=1)&np.all(triangles.min(axis=1)[:,:2]<=2*args.radius,axis=1)
        mesh.update_faces(keep);mesh.remove_unreferenced_vertices()
        if not len(mesh.faces): return
        name=f'mesh-{len(meshes):04d}.ply'
        # Geometry only: ignore optical textures; RF material is an explicit assumption.
        clean=trimesh.Trimesh(vertices=mesh.vertices,faces=mesh.faces,process=False)
        clean.export(out/'meshes'/name)
        meshes.append((f'meshes/{name}',material,f'ccsp-{len(meshes)}'))
        records.append({'source':str(source),'sha256':hashlib.sha256(source.read_bytes()).hexdigest(),
                        'mesh':name,'faces':len(clean.faces),'bounds':clean.bounds.tolist(),'material':material})
    def walk(tile, directory, parent, depth):
        matrix=parent@np.asarray(tile.get('transform',np.eye(4).flatten(order='F'))).reshape(4,4,order='F')
        if not intersects(tile,matrix): return
        uri=tile.get('content',{}).get('uri')
        source=(directory/unquote(uri)).resolve() if uri else None
        if source and source.suffix=='.json':
            walk(json.loads(source.read_text())['root'],source.parent,matrix,0)
            return
        children=tile.get('children',[])
        if children and (source is None or depth<args.lod_depth):
            for child in children: walk(child,directory,matrix,depth+1)
        elif source:
            if source.suffix!='.glb': raise ValueError(f'Unsupported tile {source}')
            mesh=trimesh.load(source,force='scene').to_geometry()
            export(mesh,source,local@matrix@axis,'itu_concrete')
    source=args.ccsp/'source/model1/tileset.json'
    walk(json.loads(source.read_text())['root'],source.parent,np.eye(4),0)
    roads=args.ccsp/'runtime/global_mesh.json'
    road_data=json.loads(roads.read_text())
    transform=np.diag([1.,-1.,1.,1.]);transform[:3,3]=[-origin[0],origin[1],0]
    for surface in road_data['surfaces']:
        if surface['name']!='Asphalt': continue
        mesh=trimesh.Trimesh(vertices=surface['vertices'],faces=np.asarray(surface['triangles']).reshape(-1,3),process=False)
        export(mesh,roads,transform,'itu_concrete')
    if len(meshes)<2: raise RuntimeError('No useful scene coverage')
    scene=SceneModel(name='CCSP junction 353 photogrammetry',anchor=GeoAnchor(latitude=lat,longitude=lon),size_x=2*args.radius,size_y=2*args.radius)
    (out/'scene.json').write_text(scene.model_dump_json(indent=2))
    _write_xml(meshes,{'itu_concrete'},out)
    manifest={'schema':1,'georeference':geo,'carla_origin':origin,'radio_offset':[0,0,0],'yaw_deg':0,
        'coordinate_equation':'radio=(carla_x-origin_x, origin_y-carla_y, carla_z)',
        'size_m':2*args.radius,'lod_depth':args.lod_depth,'meshes':records,
        'total_faces':sum(x['faces'] for x in records),'geometry_source':'CCSP original 3D Tiles plus rebuilt asphalt',
        'material_assumptions':'All surfaces ITU concrete; textures are not measured RF materials.',
        'propagation_calibrated':False,'supported_channel':'online',
        'georeference_source':str(args.ccsp/'reports/original_alignment.json')}
    (out/'ccsp_manifest.json').write_text(json.dumps(manifest,indent=2))
    print(json.dumps({'scene':str(out/'scene.xml'),'meshes':len(meshes),'faces':manifest['total_faces'],'carla_origin':origin}))


if __name__=='__main__': main()
