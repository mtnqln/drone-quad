"""Natural frequencies of the frame with and without modules, compared with hover motor speed and software filters.
  test_vibration.py [--size mm] [--solid] [--modes N]"""
import argparse,json,math,os,resource,sys,time
from pathlib import Path
import yaml
HERE=Path(__file__).resolve().parent; BENCH=HERE.parent; CHASSIS=BENCH.parent; ROOT=CHASSIS.parent
sys.path[:0]=[str(HERE),str(BENCH/'strength'),str(BENCH),str(CHASSIS/'commun')]
import analysis,fem,modal,motors as mot,numpy as np,test_strength as ts
from common import Report,current,spec

STIFFNESS=(2000.,3000.)    # MPa, PLA+ stiffness range from VERIFICATION.md and chassis.yaml
MIN_CONNECTED_HZ=1.0       # below this, a 7th rigid-body mode means a disconnected part or mechanism

def load_iface(drone,part):
    d=ROOT/'partage/interfaces'; d=d if drone=='grand-drone' else d/drone
    return yaml.safe_load((d/f'{part}.yaml').read_text())['specs']

class Model:
    """Modal model of the adapter frame. Solves each unique solid once; mass cases update only the small Schur matrix."""
    def __init__(self,adapter,R,size=None,solid=False):
        self.d=d=adapter.design(); s=self.s=d.structure; self.R=R; self.size=size or max(8.,s.get('size',8.) if s else 8.)
        if not s: raise RuntimeError('the adapter gives no structure: vibration cannot be judged')
        P={k:v[0] for k,v in ts.PLASTIC.items()}; mods=json.load(open('mods.json')); plates={i:mods.get(str(i),[]) for i in adapter.PLATES}
        copies=[]; self.printed=0.
        for n in s['parts']:
            part=d.parts[n]; full=None if solid else ts.filling(part.shape,ts.columns_of(part.shape,plates)); t=time.time()
            o=modal.Solid(part.shape,self.size,P['young'],P['poisson'],P['density'],full)
            print(f'{n}: {len(o.dofs)} elements, {3*o.n} unknowns, {o.mass:.0f} g, {time.time()-t:.0f} s',flush=True)
            for q in part.placed:
                at=ts.place(ts.corners(part.shape),ts.middle(part.shape),ts.corners(q),ts.middle(q))
                if at is None: raise RuntimeError(f'{n}: position in the drone not found')
                copies.append(fem.Instance(n,o,*at)); self.printed+=o.mass
        a=self.a=modal.Assembly(copies); ring=lambda part,x,y,z,i,o:a.surface(part,*fem.ring(x,y,z,i,o),f'ring{i}-{o}')
        self.motors=[ring(s['motor_part'],x,y,z,*s['motor_ring']) for x,y,z in s['motors']]
        for one,two,x,y,z,i,o in s.get('joints',[]): a.tie(ring(one,x,y,z,i,o),ring(two,x,y,z,i,o))
        self.hold={k:self.support(k,v) for k,v in s['carried'].items()}
        m={k:v[0] for k,v in d.masses.items()}; self.has_motors='motors' in m
        self.motor_mass=m.pop('motors',0.); self.prop_mass=m.pop('propellers',0.)
        self.stack_mass=sum(m.values()); self.extra=[]
        for n,part in d.parts.items():
            if n in s['parts']: continue
            for q in part.placed:
                c=ts.middle(q); i=int(np.argmin([math.dist(c[:2],p[:2]) for p in s['motors']]))
                g=q.val().Volume()*P['density']; self.extra.append((self.motors[i],g,c)); self.printed+=g
        t=time.time(); a.finish(); print(f'modal setup done in {time.time()-t:.0f} s',flush=True)
    def support(self,name,v):
        sets=[fem.ring(x,y,v['z'],*v['ring']) for x,y in v['at']] if 'ring' in v else [fem.rectangle(x,y,v['z'],*v['size']) for x,y in v['at']]
        return self.a.surface(v['part'],np.concatenate([p for p,_ in sets]),np.concatenate([w for _,w in sets]),name)
    def items(self,motor_total=None,**g):
        mt=self.motor_mass if motor_total is None else motor_total; per=(mt+self.prop_mass)/len(self.motors)
        it=[(q,per,np.array([x,y,z+self.d.motor_height/2])) for q,(x,y,z) in zip(self.motors,self.s['motors']) if per>0]
        it+=[(self.hold['stack'],self.stack_mass,np.array(self.s['carried']['stack']['centre'],float))]+self.extra
        it+=[(self.hold[k],mg,np.array(self.s['carried'][k]['centre'],float)) for k,mg in g.items() if mg]
        return it,self.printed+sum(mg for _,mg,_ in it)

def load_cases(M,R):
    lim=R.limit; max_bat=lim('mass.max_battery_mass'); max_c=lim('modules.center_max_mass'); max_f=lim('modules.front_max_mass')
    out=[]
    if M.has_motors:
        nom_bat,_=spec(R.drone,'electronique','batterie.masse')
        if nom_bat<max_bat: out.append((f'without modules, {nom_bat:g} g battery',dict(battery=nom_bat)))
    out.append((f'without modules, {max_bat:g} g battery',dict(battery=max_bat)))
    out.append((f'with centre module ({max_c:g} g)',dict(battery=max_bat,centre=max_c)))
    out.append((f'with front module ({max_f:g} g)',dict(battery=max_bat,centre=M.s['centre_with_front'],front=max_f)))
    return out

def main():
    o=argparse.ArgumentParser(); o.add_argument('--size',type=float); o.add_argument('--solid',action='store_true'); o.add_argument('--modes',type=int,default=12)
    o=o.parse_args(); start=time.time(); R=Report(); M=Model(current(),R,o.size,o.solid)
    ch=load_iface(R.drone,'chassis'); sw=load_iface(R.drone,'software')
    hover=ch['vibrations']['rotation_stationnaire']['valeur']; hover_st=ch['vibrations']['rotation_stationnaire']['statut']
    rpm_band=analysis.parse_rpm_band(sw['vol']['filtre_dynamique_regime']['valeur'])
    notch=sw['vol']['filtre_coupe_bande']['valeur']; loop_hz=sw['vol']['frequence_boucle']['valeur']
    E0=ts.PLASTIC['young'][0]
    print(f'PLA+ stiffness {E0:g} MPa (range {STIFFNESS[0]:g} to {STIFFNESS[1]:g} MPa, hypothese), printed frame {M.printed:.0f} g')
    print(f'interface hover band: {hover[0]:g} to {hover[1]:g} Hz ({hover_st}); software RPM filter: {rpm_band}, notch: {notch}, loop: {loop_hz or "not verified"}')

    all_f1=[]; results={}
    for name,cfg in load_cases(M,R):
        t=time.time(); it,tot=M.items(**cfg); hz,rmax=M.a.modes(it,count=o.modes)
        f1=float(hz[0]); lo,hi=analysis.stiffness_band(f1,E0,STIFFNESS); all_f1+=[lo,hi]
        sep_nom=analysis.separation(f1,hover); sep=analysis.range_separation((lo,hi),hover)
        cov=analysis.filter_coverage(hz,hover,rpm_band,notch,loop_hz)
        results[name]=(hz,tot,lo,hi,sep_nom,sep,cov)
        R.check(f'connected frame ({name})',f1>=MIN_CONNECTED_HZ and rmax<.5,f'first mode {f1:.1f} Hz, max rigid {rmax:.3f} Hz')
        R.measure('vibration.min_mode_separation',round(sep,1),name)
        over=', '.join(f'{x:.1f}' for x in cov['overlapping']) or 'none'
        print(f'{name} ({tot:.0f} g, {time.time()-t:.0f} s): f1={f1:.1f} Hz ({lo:.1f}-{hi:.1f} Hz), sep={sep:.1f} Hz (nom {sep_nom:.1f} Hz), in hover [{hover[0]:g}-{hover[1]:g}]: {over}',flush=True)
        print('   modes Hz: '+', '.join(f'{x:.1f}' for x in hz),flush=True)
        R.write(dict(name=f'modes, {name}',ok=None,detail=f'f1={f1:.1f} Hz (PLA+ {lo:.1f}-{hi:.1f} Hz), all: {", ".join(f"{x:.1f}" for x in hz[:6])}; in hover: {over}',limit=None))

    # Extra motors of the same family in chassis/motors/ (reuses the factored matrices)
    if M.has_motors:
        fam=mot.family(R.drone,R.version or None); max_bat=R.limit('mass.max_battery_mass')
        active=mot.motor(R.drone,spec); motor_rows=[]
        for m in fam['motors']:
            info=mot.motor(R.drone,spec,m)
            if info['mass'] is None:
                motor_rows.append(f'{m["name"]} (mass not verified): not computed')
                print(f'motor {motor_rows[-1]}',flush=True)
                continue
            g4=4*info['mass'][0]
            if abs(g4-M.motor_mass)<1e-6:
                hz,tot,lo,hi,sep_nom,sep,cov=results[f'without modules, {max_bat:g} g battery']
            else:
                it,tot=M.items(motor_total=g4,battery=max_bat); hz,_=M.a.modes(it,count=6)
                lo,hi=analysis.stiffness_band(float(hz[0]),E0,STIFFNESS); sep=analysis.range_separation((lo,hi),hover)
            motor_rows.append(f'{m["name"]} ({info["mass"][0]:g} g): f1={hz[0]:.1f} Hz ({lo:.1f}-{hi:.1f} Hz), sep={sep:.1f} Hz')
            print(f'motor {motor_rows[-1]}',flush=True)
        if len(motor_rows)>1: R.write(dict(name='motors of this version',ok=None,detail='; '.join(motor_rows),limit=None))

    # Software filter coverage summary
    any_over=sorted({round(x,1) for hz,_,_,_,_,_,cov in results.values() for x in cov['overlapping']})
    hover_ok=all(cov['hover_covered'] for *_,cov in results.values())
    over_ok=all(cov['overlap_covered'] for *_,cov in results.values())
    nyq=next(iter(results.values()))[-1]['nyquist_ok']
    rpm_txt=f'{rpm_band[0]:g}-{rpm_band[1]:g} Hz' if rpm_band else 'none'
    sw_detail=(f'RPM filter {rpm_txt} {"covers" if hover_ok else "DOES NOT cover"} hover {hover[0]:g}-{hover[1]:g} Hz; '
               f'overlapping modes: {", ".join(f"{x:g}" for x in any_over) or "none"} ({"covered" if over_ok else "NOT covered"}); '
               f'fixed notch {notch}; loop Nyquist: {"ok" if nyq else "FAIL" if nyq is False else "not verified (loop rate a_definir)"}')
    print('software filter:',sw_detail,flush=True)
    R.write(dict(name='software filter coverage',ok=None,detail=sw_detail,limit=None))

    # Comparison with published modes of this drone (never tuned; informational)
    pub_f1=ch['vibrations']['premier_mode']['valeur']; pub_all=ch['vibrations'].get('modes_calcules',{}).get('valeur')
    first_case=next(iter(results.values()))[0]
    centre_key=next(k for k in results if 'centre module' in k)
    cmp_hz=results[centre_key][0] if pub_all else first_case
    err1=(cmp_hz[0]-pub_f1)/pub_f1*100
    pub_txt=f'f1={cmp_hz[0]:.1f} Hz vs published {pub_f1:g} Hz ({err1:+.1f} %)'
    if pub_all:
        errs=analysis.compare_published(cmp_hz,pub_all); n=min(6,len(errs))
        pub_txt+=f'; modes 1..{n} errors: '+', '.join(f'{100*e:+.1f}%' for _,_,e in errs[:n])
    print('published comparison:',pub_txt,flush=True)
    R.write(dict(name='comparison with published modes',ok=None,detail=pub_txt,limit=None))

    # Proposed interface values for software (report only; never edits partage/interfaces/)
    no_mod=results[f'without modules, {R.limit("mass.max_battery_mass"):g} g battery'][0]
    with_mod=results[centre_key][0]
    prop_txt=(f'first mode range (all loads, PLA+ 2000-3000 MPa): [{min(all_f1):.1f}, {max(all_f1):.1f}] Hz; '
              f'without modules: [{", ".join(f"{x:.1f}" for x in no_mod[:6])}] Hz; '
              f'with centre module: [{", ".join(f"{x:.1f}" for x in with_mod[:6])}] Hz')
    print('proposed for software:',prop_txt,flush=True)
    R.write(dict(name='proposed vibration values for software',ok=None,detail=prop_txt,limit=None))
    print(f'{time.time()-start:.0f} s, {resource.getrusage(resource.RUSAGE_SELF).ru_maxrss/1e6:.1f} GB')
    return R.done()

if __name__=='__main__': sys.exit(main())
