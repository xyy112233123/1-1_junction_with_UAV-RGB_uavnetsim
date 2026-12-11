import json,subprocess,xml.etree.ElementTree as X
from common import *
from flow.networks import TrafficLightGridNetwork
from flow.core.params import VehicleParams,NetParams,InitialConfig

def build(out):
 out=Path(out);out.mkdir(parents=True,exist_ok=False)
 grid=dict(short_length=300,inner_length=300,long_length=300,row_num=1,col_num=1,cars_left=0,cars_right=0,cars_top=0,cars_bot=0)
 n=TrafficLightGridNetwork('cotv2lane',VehicleParams(),NetParams(additional_params=dict(grid_array=grid,speed_limit=15,horizontal_lanes=2,vertical_lanes=2)),InitialConfig())
 def xml(name,tag,items):
  r=X.Element(name)
  for item in items:
   attrs={k:str(v) for k,v in item.items() if k!='signal_group'}
   if 'shape' in attrs and not isinstance(item['shape'],str):attrs['shape']=' '.join('%s,%s'%tuple(x) for x in item['shape'])
   X.SubElement(r,tag,attrs)
  X.ElementTree(r).write(str(out/(name+'.xml')))
 xml('nodes','node',n.nodes);xml('edges','edge',n.edges);xml('types','type',n.types)
 xml('connections','connection',[c for cc in n.connections.values() for c in cc])
 cmd=[str(NETCONVERT),'--node-files',str(out/'nodes.xml'),'--edge-files',str(out/'edges.xml'),'--type-files',str(out/'types.xml'),'--connection-files',str(out/'connections.xml'),'--no-turnarounds','true','--output-file',str(out/'network.net.xml')]
 r=subprocess.run(cmd,stdout=subprocess.PIPE,stderr=subprocess.STDOUT,text=True);(out/'netconvert.log').write_text(r.stdout);assert r.returncode==0,r.stdout
 root=X.parse(str(out/'network.net.xml')).getroot()
 lanes=[dict(edge=e.get('id'),lane=l.get('id'),length=float(l.get('length')),speed=float(l.get('speed'))) for e in root.findall('edge') if not e.get('id').startswith(':') for l in e.findall('lane')]
 cons=[c.attrib for c in root.findall('connection') if c.get('tl')=='center0']
 assert len(lanes)==16 and len(cons)==8
 assert all(c['fromLane']==c['toLane'] and c['dir']=='s' for c in cons)
 assert all(abs(l['length']-300)<.01 for l in lanes)
 csvwrite(out/'lane_geometry.csv',lanes);csvwrite(out/'controlled_connections.csv',cons)
 states={}
 for phase in [0,1]:
  state=['r']*(max(int(c['linkIndex']) for c in cons)+1)
  for c in cons:
   ns=c['from'].startswith(('left','right'))
   if ns==(phase==0):state[int(c['linkIndex'])]='G'
  states[str(phase)]=''.join(state)
 assert all(s.count('G')==4 for s in states.values())
 write(out/'network_manifest.json',dict(network_sha=sha(out/'network.net.xml'),states=states,native=str(NATIVE),native_sha=sha(NATIVE),netconvert_sha=sha(NETCONVERT),source='copied original TrafficLightGridNetwork',node_mapping=n.node_mapping))
 return out

if __name__=='__main__':build(sys.argv[1])
