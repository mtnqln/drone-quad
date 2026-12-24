"""Controles du gcode. Usage, depuis build/: python3 test_gcode.py plateau_1.gcode [...]
Limites de la machine, ilots imprimes dans le vide, densite des colonnes de vis."""
import sys,json,re,pathlib,numpy as np
from scipy import ndimage
PAS=.2;N=int(225/PAS);A_FIL=np.pi*1.75**2/4
def lire(f):
    """Segments (x0,y0,x1,y1,z,e,F) + temperatures. E relatif (M83)."""
    p=dict(X=0.,Y=0.,Z=0.,F=1500.);S=[];temp=[];typ=''
    for l in open(f):
        if l.startswith(';TYPE:'): typ=l[6:].strip()
        l=l.split(';')[0]
        if re.match(r'M1(04|09|40|90) ',l): temp.append((l[:4],float(re.search(r'S(\d+)',l)[1])))
        if l[:3] not in('G1 ','G0 '): continue
        d={c[0]:float(c[1:]) for c in l.split()[1:]};q={**p,**{k:v for k,v in d.items() if k in p}}
        S.append((p['X'],p['Y'],q['X'],q['Y'],q['Z'],d.get('E',0),q['F'],typ!='Custom'));p=q
    return np.array(S),temp
def points(S,pas):
    """Echantillonne les extrusions: x,y et volume par point."""
    L=np.hypot(S[:,2]-S[:,0],S[:,3]-S[:,1]);n=np.maximum(1,np.ceil(L/pas)).astype(int);i=np.repeat(np.arange(len(S)),n)
    t=(np.arange(len(i))-np.repeat(np.cumsum(n)-n,n)+.5)/n[i]
    return S[i,0]+t*(S[i,2]-S[i,0]),S[i,1]+t*(S[i,3]-S[i,1]),S[i,5]*A_FIL/n[i]
def controle(f):
    S,temp=lire(f);ok=True
    def chk(n,c,v):
        nonlocal ok;ok&=bool(c);print('OK   ' if c else 'ECHEC',pathlib.Path(f).name,n,v)
    xy=S[:,:4];chk('X/Y dans 0-225',xy.min()>=0 and xy.max()<=225,f'{xy.min():.1f} a {xy.max():.1f}')
    chk('Z dans 0-280',S[:,4].max()<=280,f'max {S[:,4].max():.1f}')
    chk('temperatures',max(t for c,t in temp if c in('M104','M109'))<=230 and max(t for c,t in temp if c in('M140','M190'))<=70,sorted(set(temp)))
    L=np.hypot(S[:,2]-S[:,0],S[:,3]-S[:,1]);P=S[(S[:,5]>0)&(L>0)&(S[:,7]>0)];L=np.hypot(P[:,2]-P[:,0],P[:,3]-P[:,1]);k=L>.5
    q=(P[k,5]*A_FIL/L[k]*P[k,6]/60).max();chk('debit <= 12 mm3/s',q<=12,f'{q:.1f}')
    # ilots: composante d'une couche qui ne touche pas la couche d'avant (elargie de 0.4 mm)
    prec=None;vide=[];rond=ndimage.generate_binary_structure(2,1)
    for z in np.unique(P[:,4]):
        x,y,_=points(P[P[:,4]==z],PAS/2);g=np.zeros((N,N),bool);g[np.clip((x/PAS).astype(int),0,N-1),np.clip((y/PAS).astype(int),0,N-1)]=1
        g=ndimage.binary_dilation(g,rond)
        if prec is not None:
            lab,n=ndimage.label(g);touche=np.unique(lab[prec&g]);vide+=[(round(z,1),i) for i in range(1,n+1) if i not in touche]
        prec=ndimage.binary_dilation(g,rond)
    chk('aucun ilot dans le vide',not vide,vide[:5])
    # colonnes pleines de mods.json qui portent un rayon de trou: matiere entre le trou et le bord de la colonne
    p=pathlib.Path(f);i=p.stem.split('_')[-1];r=[]
    for X,Y,R,h,*t in json.loads((p.parent/'mods.json').read_text()).get(i,[]):
        if not t: continue
        a=(1.2,h-1.2) if h<8 else (6.5,h-6.5);Q=P[(P[:,4]>a[0])&(P[:,4]<a[1])&(np.minimum(P[:,0],P[:,2])<X+9)&(np.maximum(P[:,0],P[:,2])>X-9)&(np.minimum(P[:,1],P[:,3])<Y+9)&(np.maximum(P[:,1],P[:,3])>Y-9)]
        x,y,v=points(Q,.1);d=np.hypot(x-X,y-Y);r.append(v[(d>t[0])&(d<R)].sum()/(np.pi*(R**2-t[0]**2)*PAS*len(np.unique(Q[:,4]))))
    if r: chk('colonnes de vis pleines (>= 85 %)',min(r)>=.85,f'{min(r):.0%} a {max(r):.0%}')
    return ok
if __name__=='__main__': sys.exit(not all([controle(f) for f in sys.argv[1:]]))
