"""Gcode checks, one test of the bench (chassis/bench/run.py). Usage: test_gcode.py plateau_1.gcode [...]
Machine limits, islands printed in mid-air, screw column density. Limits read from limits.yaml."""
import sys,json,re,math,pathlib,numpy as np
from scipy import ndimage
sys.path.insert(0,str(pathlib.Path(__file__).resolve().parents[1]/'bench'))
from common import Report,current
PAS=.2;A_FIL=np.pi*1.75**2/4
def lire(f):
    """Segments (x0,y0,x1,y1,z,e,F) + temperatures. Relative E (M83)."""
    p=dict(X=0.,Y=0.,Z=0.,F=1500.);S=[];temp=[];typ=''
    for l in open(f):
        if l.startswith(';TYPE:'): typ=l[6:].strip()
        l=l.split(';')[0]
        if re.match(r'M1(04|09|40|90) ',l):
            for m in re.findall(r'[SR]([\d.]+)',l): temp.append((l[:4],float(m)))
        if l[:3] not in('G1 ','G0 '): continue
        d={c[0]:float(c[1:]) for c in l.split()[1:]};q={**p,**{k:v for k,v in d.items() if k in p}}
        S.append((p['X'],p['Y'],q['X'],q['Y'],q['Z'],d.get('E',0),q['F'],typ!='Custom'));p=q
    return np.array(S),temp
def points(S,pas):
    """Samples extrusions: x, y and volume per point."""
    L=np.hypot(S[:,2]-S[:,0],S[:,3]-S[:,1]);n=np.maximum(1,np.ceil(L/pas)).astype(int);i=np.repeat(np.arange(len(S)),n)
    t=(np.arange(len(i))-np.repeat(np.cumsum(n)-n,n)+.5)/n[i]
    return S[i,0]+t*(S[i,2]-S[i,0]),S[i,1]+t*(S[i,3]-S[i,1]),S[i,5]*A_FIL/n[i]
def _parse_pos_float(raw):
    try:
        v=float(raw.strip())
    except ValueError:
        return None
    return v if math.isfinite(v) and v>0 else None
def controle(f,R,colonnes=None):
    """colonnes: [(x,y,radius,height,hole radius)] to find solid. None: those from mods.json."""
    S,temp=lire(f);txt=pathlib.Path(f).read_text();nom=pathlib.Path(f).name;lit=R.limit('print.bed_xy');N=int(lit/PAS)
    xy=S[:,:4];R.check(f'{nom} X/Y inside the bed',xy.min()>=0 and xy.max()<=lit,f'{xy.min():.1f} to {xy.max():.1f} mm, limit 0 to {lit}','print.bed_xy')
    R.measure('print.bed_z',float(S[:,4].max()),f'{nom} highest Z')
    R.measure('print.max_hotend_temperature',max(t for c,t in temp if c in('M104','M109')),f'{nom} nozzle temperature');R.measure('print.max_bed_temperature',max(t for c,t in temp if c in('M140','M190')),f'{nom} bed temperature')
    b=re.search(r'^; nozzle_diameter = ([\d.]+)',txt,re.M);nozzle=float(b[1]);R.measure('print.nozzle_diameter',nozzle,f'{nom} nozzle diameter')
    L=np.hypot(S[:,2]-S[:,0],S[:,3]-S[:,1]);P=S[(S[:,5]>0)&(L>0)&(S[:,7]>0)];L=np.hypot(P[:,2]-P[:,0],P[:,3]-P[:,1]);k=L>.5
    q=(P[k,5]*A_FIL/L[k]*P[k,6]/60).max();R.measure('print.max_flow',float(q),f'{nom} flow')
    # islands: component of a layer that does not touch the previous layer (dilated by 0.4 mm)
    # a layer rests on the one just below: a step over its layer height (per-layer ;HEIGHT: when present, else header) leaves nothing under it
    # declared heights must be finite, > 0, and <= min(profile max_layer_height, 0.75 * nozzle_diameter)
    nozzle_max=0.75*nozzle;max_h=nozzle_max;errs=[];h={};missing=[]
    mp=re.search(r'^; max_layer_height = ([^\r\n]*)$',txt,re.M)
    if mp:
        pm=_parse_pos_float(mp[1])
        if pm is None: errs.append(f"invalid max_layer_height '{mp[1].strip()}'")
        else: max_h=min(pm,nozzle_max)
    for k in('first_layer_height','layer_height'):
        m=re.search(rf'^; {k} = ([^\r\n]*)$',txt,re.M)
        if not m: missing.append(k);continue
        v=_parse_pos_float(m[1])
        if v is None: errs.append(f"invalid {k} '{m[1].strip()}'")
        elif v>max_h+.005: errs.append(f"{k} {v:g} > max {max_h:g} mm")
        else: h[k]=v
    if missing: errs.insert(0,f"missing {', '.join(missing)} comment(s)")
    lh={}
    for m in re.finditer(r'^;LAYER_CHANGE\r?\n;Z:([^\r\n]*)\r?\n;HEIGHT:([^\r\n]*)',txt,re.M):
        try: z_val=float(m[1].strip())
        except ValueError: errs.append(f"invalid ;Z:{m[1].strip()}");continue
        if not math.isfinite(z_val): errs.append(f"invalid ;Z:{m[1].strip()}");continue
        h_val=_parse_pos_float(m[2])
        if h_val is None: errs.append(f"invalid ;HEIGHT:{m[2].strip()} at Z={z_val:g}")
        elif h_val>max_h+.005: errs.append(f";HEIGHT:{h_val:g} at Z={z_val:g} > max {max_h:g} mm")
        else:
            z_key=round(z_val,4)
            lh[z_key]=min(lh[z_key],h_val) if z_key in lh else h_val
    if errs:
        R.check(f'{nom} layer heights',False,'; '.join(errs),'print.no_floating_islands')
    else:
        prec=None;prev_z=0.;vide=[];rond=ndimage.generate_binary_structure(2,1)
        for z in np.unique(P[:,4]):
            x,y,_=points(P[P[:,4]==z],PAS/2);g=np.zeros((N,N),bool);g[np.clip((x/PAS).astype(int),0,N-1),np.clip((y/PAS).astype(int),0,N-1)]=1
            g=ndimage.binary_dilation(g,rond)
            expected=lh.get(round(float(z),4),h['first_layer_height' if prec is None else 'layer_height'])
            gap=float(z)-prev_z>expected+.005
            if prec is not None or gap:
                prec_layer=np.zeros((N,N),bool) if gap else prec
                lab,n=ndimage.label(g);touche=np.unique(lab[prec_layer&g]);vide+=[(round(float(z),1),i) for i in range(1,n+1) if i not in touche]
            prec=ndimage.binary_dilation(g,rond);prev_z=float(z)
        R.measure('print.no_floating_islands',len(vide),f'{nom} islands in free air (z, number) {vide[:5] or str()}')
    # solid columns in mods.json that carry a hole radius: material between the hole and the column edge
    p=pathlib.Path(f);r=[]
    if colonnes is None: colonnes=json.loads((p.parent/'mods.json').read_text()).get(p.stem.split('_')[-1],[])
    for X,Y,rc,h,*t in colonnes:
        if not t: continue
        a=(1.2,h-1.2) if h<8 else (6.5,h-6.5);Q=P[(P[:,4]>a[0])&(P[:,4]<a[1])&(np.minimum(P[:,0],P[:,2])<X+9)&(np.maximum(P[:,0],P[:,2])>X-9)&(np.minimum(P[:,1],P[:,3])<Y+9)&(np.maximum(P[:,1],P[:,3])>Y-9)]
        x,y,v=points(Q,.1);d=np.hypot(x-X,y-Y);r.append(v[(d>t[0])&(d<rc)].sum()/(np.pi*(rc**2-t[0]**2)*PAS*len(np.unique(Q[:,4]))))
    if r: R.measure('strength.screw_column_fill',float(min(r))*100,f'{nom} solid screw columns, worst of {len(r)}')
if __name__=='__main__':
    R=Report();c=current().design().columns
    for f in sys.argv[1:]: controle(f,R,None if c is None else c.get(int(pathlib.Path(f).stem.split('_')[-1]),[]))
    sys.exit(R.done())
