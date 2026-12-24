"""Print test of the bench (issue 99): thin walls, then time and filament of each plate and risk of lifting corners.
The other print checks are not done here again, see ../README.md."""
import sys
from pathlib import Path
sys.path[:0]=[str(Path(__file__).resolve().parent),str(Path(__file__).resolve().parents[1])]
from common import Report,current
from test_parts import mesh
from walls import thinnest
from info import setting,time_and_mass,lifting

def note(R,name,detail):
    """Information in the report, nothing is judged."""
    R.write(dict(name=name,ok=None,detail=detail,limit=None)); print('     ',name,detail,flush=True)
def main():
    R=Report(); a=current(); d=a.design(); total=[0,0]; config=''
    for i in a.PLATES:
        text=Path(f'plateau_{i}.gcode').read_text(errors='replace'); config=config or text; s,g=time_and_mass(text)
        if R.check(f'plate {i}: print time and filament in the gcode',s is not None and g is not None,f'{s} s, {g} g',show=False):
            note(R,f'plate {i}',f'{s//3600} h {s%3600//60:02d} min, {g:.0f} g of filament (slicer estimate)'); total=[total[0]+s,total[1]+g]
    note(R,'all plates, printed once',f'{total[0]//3600} h {total[0]%3600//60:02d} min, {total[1]:.0f} g')
    nozzle=float(setting(config,'nozzle_diameter')); line=float(setting(config,'external_perimeter_extrusion_width')); brim=float(setting(config,'brim_width'))
    for n,p in {**d.parts,**d.modules}.items():
        m=mesh(p.shape); t,z=thinnest(m)
        if t is None: note(R,f'{n}: smallest wall','no pair of opposite faces found')
        else:
            found=f'{t:.2f} mm at z={z:.0f}, nozzle {nozzle} mm, line {line} mm'
            R.measure('print.min_wall_thickness',t,f'{n}: smallest wall',.01)
            note(R,f'{n}: smallest wall',found+(', thinner than one line' if t<line-.01 else ''))
        score,f=lifting(m,brim)
        note(R,f'{n}: lifting corners, ESTIMATE',f'{score}/4: length {f["length"]:.0f} mm, contact {f["area"]:.0f} mm2, {f["sharp"]} sharp corner(s), brim {f["brim"]:g} mm')
    return R.done()
if __name__=='__main__': sys.exit(main())
