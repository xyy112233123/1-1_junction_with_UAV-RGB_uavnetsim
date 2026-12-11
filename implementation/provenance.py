from common import *
import pkg_resources,platform

def manifest():
 packages={}
 for n in ['ray','tensorflow','numpy','gym','traci','sumolib','scipy']:
  try:packages[n]=pkg_resources.get_distribution(n).version
  except pkg_resources.DistributionNotFound:packages[n]='not_installed_as_distribution'
 return dict(python=platform.python_version(),executable=sys.executable,sys_path=sys.path,packages=packages,module_files={n:getattr(sys.modules.get(n),'__file__',None) for n in ['flow','traci','sumolib','numpy','tensorflow','ray','engine','policy','trainer']},native=str(NATIVE),native_sha=sha(NATIVE),source_files={str(p.relative_to(B)):sha(p) for p in B.glob('*.py')},config_sha=sha(B/'training_config.json'),demand_sha=sha(B/'demand_schedule.csv'),seeds_sha=sha(B/'seed_schedule.csv'))
