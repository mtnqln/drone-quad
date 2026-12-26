"""Shared by the runner and all tests: limits, results, adapter. Numbers come from limits.yaml, never from here."""
import importlib.util,json,math,os,sys
from dataclasses import dataclass,field
from pathlib import Path
import yaml
BENCH=Path(__file__).resolve().parent; ROOT=BENCH.parents[1]
sys.path.append(str(BENCH.parent/'commun'))  # last: commun/ also has a compare.py
from drones import interface

def load_limits(path=None):
    doc=yaml.safe_load(Path(path or os.environ.get('BENCH_LIMITS_FILE') or BENCH/'limits.yaml').read_text())
    return {l['id']:l for l in doc['limits']}
def spec(drone,part,name):
    """Value published in partage/interfaces, with its status: spec('petit-drone','electronique','moteur.masse')"""
    d=interface(drone)
    v=yaml.safe_load((d/f'{part}.yaml').read_text())['specs']
    for k in name.split('.'): v=v[k]
    if v['valeur'] is None: raise ValueError(f'{part} {name} has no value yet')
    return v['valeur'],v['statut']
def within(value,comparison,limit,noise=0):
    """noise: error of the calculation itself. A list is compared item by item."""
    if comparison=='in': return value in limit
    if isinstance(limit,list):
        return len(value)==len(limit) and all(within(v,comparison,l,noise) for v,l in zip(value,limit))
    if not math.isfinite(value): return False
    if comparison=='<=': return value<=limit+noise
    if comparison=='>=': return value>=limit-noise
    raise ValueError(f'unknown comparison {comparison}')
def text(v): return f'{v:.4g}' if isinstance(v,float) else 'x'.join(map(text,v)) if isinstance(v,(list,tuple)) else str(v)

class Report:
    """Results of one test. Call done() at the very end: without it, the runner counts a failure."""
    def __init__(self,drone=None):
        self.drone=drone or os.environ['BENCH_DRONE']; self.version=os.environ.get('BENCH_VERSION',''); self.all=load_limits(); self.ok=True
        self.file=os.environ.get('BENCH_RESULT')
    def limit(self,ident):
        """Value for this drone. A motor version may have its own value, written in limits.yaml under versions."""
        l=self.all[ident]; return None if l['status']=='a_definir' else l.get('versions',{}).get(f'{self.drone}/{self.version}',l['value'][self.drone])
    def write(self,d):
        if self.file:
            with open(self.file,'a') as f: f.write(json.dumps(d,ensure_ascii=False)+'\n')
    def check(self,name,ok,detail='',limit=None,show=True):
        """Yes or no result. With limit: the id of the limit it proves."""
        if limit and self.limit(limit) is None: raise ValueError(f'{limit} has no value: use measure()')
        ok=bool(ok); self.ok&=ok; self.write(dict(name=name,ok=ok,detail=str(detail),limit=limit))
        if show: print('OK   ' if ok else 'FAIL ',name,detail,flush=True)
        return ok
    def measure(self,ident,value,name,noise=0):
        """Compares a number with the limit. If the limit is a_definir, keeps the number and judges nothing."""
        l=self.all[ident]; lim=self.limit(ident); shown=f'{text(value)} {l["unit"]}'
        if lim is None:
            self.write(dict(name=name,ok=None,detail=shown,limit=ident)); print('?    ',name,shown,'not judged, limit not defined',flush=True); return None
        return self.check(name,within(value,l['comparison'],lim,noise),f'{shown}, limit {l["comparison"]} {text(lim)}',ident)
    def done(self): self.write(dict(done=True)); return 0 if self.ok else 1

@dataclass
class Part:
    """One printed part. shape: print position, z=0 on the bed. placed: list of the same part in the drone, z up, +X front."""
    shape: object
    placed: list
    material: str='PLA+'
@dataclass
class Mount:
    """Module holes of one part. pairs: [((x,y),(x,y)),...] in the print position, z: height of the cut that is checked."""
    part: str
    pairs: list
    diameter: float
    z: float=1.0
@dataclass
class Design:
    parts: dict                 # {name: Part} of the frame
    modules: dict               # {name: Part} example modules, {} if none
    mounts: list                # [Mount]
    motors: list                # [(x,y,z)] point where each motor sits, motor above it
    motor_height: float         # from the seat to the lowest point of the blade
    motor_screws: list          # [(screw length, printed thickness under the head)]
    propeller: float            # diameter
    propeller_z: tuple          # (low, high) of the blade in the drone
    battery: object             # function (l,w,h) -> shape in the drone
    stack: tuple                # (x,y,z) centre of the base of the ESC + controller stack
    front_module_x: float       # centre of gravity of the front module
    thrust: tuple               # (g per motor, status)
    masses: dict                # {name: (g, status)} everything on board except battery, modules and printed frame
    motor: dict=None            # chosen motor: {diameter, pattern: [a,b], screw, head}: diameters of the motor, of its screws and of their heads
    columns: dict=None          # {plate: [(x,y,R,height,hole radius)]} columns that must be solid. None: those of mods.json
    loads: dict=field(default_factory=dict)   # for strength and vibration (#98): {name: (value, unit, source)}
    structure: dict=None        # for strength: where the loads act, see README.md
    camera_z_min: float=None    # lowest camera or cradle point over all tilts, in drone coordinates

NEEDED=('DRONE','BUILD','PLATES')
def load_adapter(path):
    """The adapter is a Python file, see README.md. Constants are read here, design() is called by the tests."""
    path=Path(path).resolve(); sys.path[:0]=[str(path.parent),str(path.parent/'src')]
    s=importlib.util.spec_from_file_location('adapter',path); m=importlib.util.module_from_spec(s); s.loader.exec_module(m)
    miss=[n for n in NEEDED if not hasattr(m,n)]+([] if callable(getattr(m,'design',None)) else ['design()'])
    if miss: raise ValueError(f'{path.name}: missing {", ".join(miss)}')
    return m
def current(): return load_adapter(os.environ['BENCH_ADAPTER'])
