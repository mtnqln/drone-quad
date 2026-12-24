"""Tranche les plateaux (PrusaSlicer 2.7.x). Usage, depuis build/: python3 slice.py 1 2 3 [-- --brim-width 5 ...]
mods.json: {plateau: [[x,y,rayon,hauteur(,rayon du trou)],...]} = colonnes imprimees a 100 %."""
import os,sys,trimesh,json,zipfile,numpy as np,subprocess,re
from multiprocessing import Pool
import pathlib
INI=pathlib.Path(__file__).resolve().parent/'n3pro_plaplus.ini'
mods=json.load(open('mods.json'))
def mk(i):
    V=[];F=[];vols=[];nv=nf=0
    def add(m,mod):
        nonlocal nv,nf
        V.append(m.vertices);F.append(m.faces+nv);vols.append((nf,nf+len(m.faces)-1,mod));nv+=len(m.vertices);nf+=len(m.faces)
    add(trimesh.load(f'plateau_{i}.stl'),False)
    for x,y,r,h,*_ in mods.get(str(i),[]):
        c=trimesh.creation.cylinder(r,h+1,sections=48);c.apply_translation((x,y,(h+1)/2-1));add(c,True)
    V=np.vstack(V);F=np.vstack(F)
    xml='<?xml version="1.0" encoding="UTF-8"?>\n<model unit="millimeter" xml:lang="en-US" xmlns="http://schemas.microsoft.com/3dmanufacturing/core/2015/02" xmlns:slic3rpe="http://schemas.slic3r.org/3mf/2017/06">\n<metadata name="slic3rpe:Version3mf">1</metadata>\n<resources><object id="1" type="model"><mesh><vertices>\n'+''.join('<vertex x="%.5f" y="%.5f" z="%.5f"/>\n'%tuple(v) for v in V)+'</vertices><triangles>\n'+''.join('<triangle v1="%d" v2="%d" v3="%d"/>\n'%tuple(f) for f in F)+'</triangles></mesh></object></resources>\n<build><item objectid="1" transform="1 0 0 0 1 0 0 0 1 0 0 0" printable="1"/></build></model>'
    cfg='<?xml version="1.0" encoding="UTF-8"?>\n<config>\n<object id="1" instances_count="1">\n<metadata type="object" key="name" value="plateau_%d"/>\n'%i
    for a,b,m in vols:
        cfg+=f'<volume firstid="{a}" lastid="{b}">\n<metadata type="volume" key="name" value="{"plein" if m else "pieces"}"/>\n'
        if m: cfg+='<metadata type="volume" key="modifier" value="1"/>\n<metadata type="volume" key="volume_type" value="ParameterModifier"/>\n<metadata type="volume" key="fill_density" value="100%"/>\n<metadata type="volume" key="fill_pattern" value="rectilinear"/>\n'
        else: cfg+='<metadata type="volume" key="volume_type" value="ModelPart"/>\n'
        cfg+='</volume>\n'
    cfg+='</object>\n</config>'
    with zipfile.ZipFile(f'plateau_{i}.3mf','w',zipfile.ZIP_DEFLATED) as z:
        z.writestr('[Content_Types].xml','<?xml version="1.0" encoding="UTF-8"?>\n<Types xmlns="http://schemas.openxmlformats.org/package/2006/content-types"><Default Extension="rels" ContentType="application/vnd.openxmlformats-package.relationships+xml"/><Default Extension="model" ContentType="application/vnd.ms-package.3dmanufacturing-3dmodel+xml"/></Types>')
        z.writestr('_rels/.rels','<?xml version="1.0" encoding="UTF-8"?>\n<Relationships xmlns="http://schemas.openxmlformats.org/package/2006/relationships"><Relationship Target="/3D/3dmodel.model" Id="rel-1" Type="http://schemas.microsoft.com/3dmanufacturing/2013/01/3dmodel"/></Relationships>')
        z.writestr('3D/3dmodel.model',xml);z.writestr('Metadata/Slic3r_PE_model.config',cfg)
    g=pathlib.Path(f'plateau_{i}.gcode'); g.unlink(missing_ok=True); txt=[]
    # one CPU per plate: with more threads, PrusaSlicer prints the same lines in an order that changes at each run
    cpus=sorted(os.sched_getaffinity(0)); cpu={cpus[(os.getppid()+i)%len(cpus)]}
    p=subprocess.run(['prusa-slicer','--load',str(INI),*OPT,'--dont-arrange','--export-gcode','-o',f'plateau_{i}.gcode',f'plateau_{i}.3mf'],capture_output=True,text=True,preexec_fn=lambda:os.sched_setaffinity(0,cpu))
    out=p.stdout+p.stderr; txt.append(f"{[l for l in out.splitlines() if re.search('warn|error|fail',l,re.I)]} {p.returncode}")
    if p.returncode or not g.exists(): raise RuntimeError(f'PrusaSlicer failed on plate {i}: {out[-500:]}')
    x=[];y=[];typ='';X=Y=0
    for l in open(f'plateau_{i}.gcode'):
        if l.startswith(';TYPE:'):typ=l[6:].strip()
        if l.startswith(('; total filament used [g','; estimated printing time (n')):txt.append(l.strip())
        if l.startswith('G1'):
            d={c[0]:float(c[1:]) for c in l.split(';')[0].split()[1:]}
            X=d.get('X',X);Y=d.get('Y',Y)
            if d.get('E',0)>0 and('X' in d or 'Y' in d):
                if typ!='Custom': x.append(X);y.append(Y)
    txt.append(f'{i} bornes {min(x)} {max(x)} {min(y)} {max(y)}'); return '\n'.join(txt)
A=sys.argv[1:];k=A.index('--') if '--' in A else len(A);OPT=A[k+1:]     # options PrusaSlicer apres --, prioritaires sur l'ini
if __name__=='__main__':
    with Pool(min(3,k)) as pool:
        for t in pool.imap(mk,map(int,A[:k])): print(t,flush=True)
