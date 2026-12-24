"""Motor families of ../motors.yaml. The version comes from BENCH_VERSION, set by the bench from VERSION in the adapter. Empty: the published version.
As a script: thrust and strength of every motor of the table, compared with the 12 N already verified."""
import os,sys,yaml
from pathlib import Path
CHASSIS=Path(__file__).resolve().parents[1]; TABLE=CHASSIS/'motors.yaml'
VOLTS,MARGIN=11.1,.88      # 3S battery. Margin: the interface keeps 500 g of the 568 g calculated for the RS2205
G=.00980665                # N per gram
def table(): return yaml.safe_load(TABLE.read_text())
def name(drone): return os.environ.get('BENCH_VERSION') or next(iter(table()[drone]))
def family(drone,version=None):
    t=table()[drone]; v=version or name(drone)
    if v not in t: raise ValueError(f'{drone}: unknown motor version {v!r}, known: {", ".join(t)}')
    return t[v]
def mount(drone): return family(drone)['mount']
def thrust_3s(m):
    """Estimate, grams: nearest row of the maker's table, moved to 11.1 V (thrust follows the square of the voltage), minus the margin."""
    v,throttle,g,_=m['bench']; return round(g*(VOLTS/(v*throttle))**2*MARGIN)
def motor(drone,spec,m=None):
    """The motor used by the bench: {name, diameter, pattern, mass:(g, status), thrust:(g, status)}. spec: function of bench/common.py."""
    m=m or family(drone)['motors'][0]
    if m.get('interface'):
        S=lambda n:spec(drone,'electronique','moteur.'+n); return dict(name=m['name'],diameter=S('diametre')[0],pattern=S('entraxes_fixation')[0],mass=S('masse'),thrust=S('poussee_max'))
    return dict(name=m['name'],diameter=m['diameter'],pattern=m['pattern'],mass=(m['mass'],'hypothese'),thrust=(thrust_3s(m),'hypothese') if 'bench' in m else None)
def main():
    sys.path.insert(0,str(CHASSIS/'bench')); from common import spec
    print('| Drone | Version | Motor | Mass g | Thrust on 3S, estimate | Most thrust in the maker table | Against the verified 12 N |\n|---|---|---|---|---|---|---|')
    for d,t in table().items():
        known=spec(d,'chassis','moteur.poussee_max_verifiee')[0]
        for v,f in t.items():
            for m in f['motors']:
                r=motor(d,spec,m); s=r['thrust']; full=m.get('full'); newton=lambda g:f'{g:g} g, {g*G:.1f} N'
                over=full and full[1]*G>known
                ok='too strong even on 3S' if s and s[0]*G>known else f'{"below on 3S, " if s else ""}NOT PROVEN at {full[0]:g} V' if over else 'below' if s else 'not verified, no thrust found'
                print(f'| {d} | {v} | {m["name"]} | {r["mass"][0]:g} | {newton(s[0]) if s else "not verified"} | {newton(full[1])+f" at {full[0]:g} V" if full else "not verified"} | {ok} |')
if __name__=='__main__': main()
