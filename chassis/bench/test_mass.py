"""Thrust to weight at the maximum mass: heaviest battery and heaviest central module. Printed mass read in the gcode, brim included."""
import re,sys
from common import Report,current
def main():
    R=Report(); a=current(); d=a.design(); m=dict(d.masses)
    for i,n in a.PLATES.items():      # n: how many times the plate is printed for the frame, 0 for module plates
        g=re.search(r'^; total filament used \[g\] = ([\d.]+)',open(f'plateau_{i}.gcode').read(),re.M)
        if n: m[f'plate {i} x{n}']=(float(g[1])*n,'calcule')
    for k,i in(('battery','mass.max_battery_mass'),('central module','modules.center_max_mass')): m[k]=(R.limit(i),R.all[i]['status'])
    total=sum(v for v,_ in m.values()); guess=[k for k,(_,s) in {**m,'thrust':d.thrust}.items() if s=='hypothese']
    print(f'{total:.0f} g:',', '.join(f'{k} {v:g}' for k,(v,_) in m.items()))
    R.measure('mass.thrust_to_weight',len(d.motors)*d.thrust[0]/total,f'thrust to weight at {total:.0f} g (not measured: {", ".join(guess) or "nothing"})')
    return R.done()
if __name__=='__main__': sys.exit(main())
