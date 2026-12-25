#!/usr/bin/env python3
"""Compare chassis architectures automatically: vary parameters, reject quickly, run full bench on the best, print a ranked table.
Usage: python3 -B chassis/bench/compare.py [--ideas onepiece,bolted,tubes] [--top 1] [--jobs 3] [--sort mass] [--screen-only]
Never picks a winner on a not-judged limit: the user chooses the next version."""
import argparse,json,math,os,re,subprocess,sys,time
from pathlib import Path

BENCH=Path(__file__).resolve().parent; CHASSIS=BENCH.parent; IDEAS=CHASSIS/'ideas'
if __name__=='__main__' and not os.environ.get('BENCH_PYTHON'):
    p=subprocess.run([str(CHASSIS/'tools.sh'),'--path'],stdout=subprocess.PIPE,text=True)
    if p.returncode: sys.exit('ERROR: CAD tools cannot be installed')
    py=p.stdout.strip().split(':')[0]+'/python3'
    os.environ.update(PATH=p.stdout.strip()+':'+os.environ['PATH'],BENCH_PYTHON=py); os.execv(py,[py,'-B',*sys.argv])

for p in (str(BENCH),str(BENCH/'print')):
    if p not in sys.path: sys.path.insert(0,p)
import run
from common import load_adapter,load_limits
from info import time_and_mass

MAX_JOBS=3
PLA_EUR_PER_KG=20.0      # hypothese, rough PLA+ spool price for repair estimate only (never used for ranking)
ALLOWED_SORT=('mass','print_time','repair_mass','tw')

def clamp_jobs(n): return max(1,min(int(n),MAX_JOBS))

def discover_ideas(root=IDEAS,names=None):
    root=Path(root)
    found=sorted(p for p in root.glob('*/adapter.py') if p.parent.name!='build')
    if names:
        want=set(names)
        found=[p for p in found if p.parent.name in want]
    return found

def write_variant_adapter(base_adapter,params,out_dir):
    """Writes a standalone adapter.py in out_dir with pinned params so run.py can run it directly."""
    out_dir=Path(out_dir); out_dir.mkdir(parents=True,exist_ok=True)
    base=Path(base_adapter).resolve(); target=out_dir/'adapter.py'
    code=(
        f"import json,os,sys\nfrom pathlib import Path\n"
        f"os.environ['IDEA_PARAMS']={json.dumps(params)!r}\n"
        f"_base=Path({str(base)!r}); sys.path.insert(0,str(_base.parent))\n"
        f"__file__=str(_base)\n"
        f"exec(_base.read_text(),globals())\n"
        f"BUILD=[[str(_base.parent/c[0]),*c[1:]] for c in BUILD]\n"
    )
    target.write_text(code)
    return target

def fast_cad_check(variant_adapter,out_dir,limits_file=None,timeout=120):
    """Stage-1b: runs BUILD + parts + fit only (skips slicing, FEM, modal). Returns (ok, reasons, seconds)."""
    start=time.time(); out=Path(out_dir).resolve(); (out/'bench').mkdir(parents=True,exist_ok=True)
    limits_file=Path(limits_file or BENCH/'limits.yaml')
    a=load_adapter(variant_adapter); drone=a.DRONE
    env=os.environ|dict(BENCH_ADAPTER=str(variant_adapter),BENCH_DRONE=drone,BENCH_VERSION=getattr(a,'VERSION',''),
                        BENCH_LIMITS_FILE=str(limits_file),PYTHONPATH=str(BENCH),OMP_NUM_THREADS='1',OPENBLAS_NUM_THREADS='1')
    env.pop('BENCH_RESULT',None)
    for i,c in enumerate(a.BUILD):
        code=run.run([sys.executable,'-B',variant_adapter.parent/c[0],*c[1:]],out,out/'bench'/f'fast_build_{i}.txt',timeout,env)
        if code!=0: return False,[f'build failed: {code}'],round(time.time()-start,1)
    reasons=[]
    for name in ('parts','fit'):
        rows=run.one(f'fast_{name}',run.COMMON[name],out,env,timeout)
        for r in rows:
            if r.get('ok') is False: reasons.append(f'{name}: {r["name"]} ({r["detail"]})')
        if reasons: break
    return (not reasons),reasons,round(time.time()-start,1)

def screen_variants(adapter_path,limits,top=1,fast_cad=True,out_dir=None,jobs=1,say=lambda s:None):
    """Stage 1: analytical screening of all VARIANTS, then fast CAD check on survivors until `top` pass."""
    mod=load_adapter(adapter_path); arch=getattr(mod,'ARCH_NAME',adapter_path.parent.name)
    variants=getattr(mod,'VARIANTS',[dict(name='default',params=getattr(mod,'PARAMS',{}))])
    survivors=[]; log=[]
    for v in variants:
        ok,reasons,est=mod.quick_check(v['params'],limits)
        if not ok:
            log.append(dict(arch=arch,variant=v['name'],ok=False,stage='analytical',reasons=reasons,est=est))
            say(f'reject {arch}/{v["name"]} (analytical): {"; ".join(reasons)}')
        else:
            survivors.append((v,est))
    # Order survivors by computed mass estimate (lightest first), tie-break by higher stiffness proxy
    survivors.sort(key=lambda item:(item[1]['mass_g'],-item[1].get('stiffness_index',0)))
    selected=[]
    for v,est in survivors:
        if len(selected)>=top:
            log.append(dict(arch=arch,variant=v['name'],ok=True,stage='skipped',reasons=[f'heavier than top {top}'],est=est))
            continue
        if fast_cad:
            vdir=Path(out_dir or IDEAS/'build'/arch/v['name'])/'screen'
            v_adapter=write_variant_adapter(adapter_path,v['params'],vdir)
            ok,reasons,sec=fast_cad_check(v_adapter,vdir)
            if not ok:
                log.append(dict(arch=arch,variant=v['name'],ok=False,stage='fast_cad',reasons=reasons,est=est,seconds=sec))
                say(f'reject {arch}/{v["name"]} (fast CAD, {sec:.0f}s): {reasons[0]}')
                continue
            log.append(dict(arch=arch,variant=v['name'],ok=True,stage='fast_cad',reasons=[],est=est,seconds=sec))
            say(f'keep   {arch}/{v["name"]} (fast CAD, {sec:.0f}s, est {est["mass_g"]:.0f} g)')
        else:
            log.append(dict(arch=arch,variant=v['name'],ok=True,stage='analytical',reasons=[],est=est))
        selected.append(dict(arch=arch,variant=v['name'],params=v['params'],est=est,base_adapter=adapter_path,
                             plates=mod.PLATES,repair_part=getattr(mod,'REPAIR_PART','body'),
                             repair_plate=getattr(mod,'REPAIR_PLATE',None)))
    return selected,log

def extract_metrics(report,out_dir,arch,variant,plates,repair_part,repair_fraction,repair_plate=None):
    """Extracts computed metrics from bench report.json and PrusaSlicer gcode."""
    out_dir=Path(out_dir)
    printed_mass=0.0; print_time=0; plate_count=0; plate_info={}
    for i,copies in plates.items():
        if not copies: continue
        plate_count+=copies
        gcode=out_dir/f'plateau_{i}.gcode'
        if gcode.is_file():
            s,g=time_and_mass(gcode.read_text(errors='replace'))
            plate_info[i]=(s,g)
            if g is not None: printed_mass+=g*copies
            if s is not None: print_time+=s*copies
    tw=None; total_mass=None
    sf_vals=[]; sep_vals=[]; f1_vals=[]; mod_spacings=[]
    for r in report.get('results',[]):
        lim=r.get('limit'); det=str(r.get('detail',''))
        if lim=='mass.thrust_to_weight':
            m=re.search(r'([\d.]+)',det); tw=float(m[1]) if m else tw
            m2=re.search(r'at\s+([\d.]+)\s*g',r.get('name','')); total_mass=float(m2[1]) if m2 else total_mass
        elif lim=='strength.min_safety_factor':
            m=re.search(r'([\d.]+)',det)
            if m: sf_vals.append((float(m[1]),r.get('name','')))
        elif lim=='vibration.min_mode_separation':
            m=re.search(r'([\d.]+)',det)
            if m: sep_vals.append(float(m[1]))
        elif r.get('test')=='vibration' and 'f1=' in det:
            m=re.search(r'f1=([\d.]+)',det)
            if m: f1_vals.append(float(m[1]))
        elif lim=='modules.hole_pattern':
            m=re.search(r'([\d.]+)',det)
            if m: mod_spacings.append(int(round(float(m[1]))))
    min_sf,worst_case=min(sf_vals,key=lambda x:x[0]) if sf_vals else (None,'n/a')
    min_sep=min(sep_vals) if sep_vals else None
    min_f1=min(f1_vals) if f1_vals else None
    unique_sp=sorted(set(mod_spacings))
    # Count unique hole pairs per drone (if both bottom and top plates share the same mounts, show total pairs)
    mod_pairs=len(mod_spacings)
    mod_summary=f'{mod_pairs} pairs ({"/".join(str(x) for x in unique_sp)} mm)' if mod_pairs else 'none'
    if repair_plate and repair_plate[0] in plate_info and plate_info[repair_plate[0]][1] is not None:
        rs,rg=plate_info[repair_plate[0]]; n_on=max(1,repair_plate[1])
        repair_mass=round(rg/n_on,1)
        repair_time=int(round(rs/n_on)) if rs is not None else None
    else:
        repair_mass=round(printed_mass*repair_fraction,1) if printed_mass else None
        repair_time=int(round(print_time*repair_fraction)) if print_time else None
    repair_eur=round(repair_mass*PLA_EUR_PER_KG/1000.0,2) if repair_mass is not None else None
    return dict(
        arch=arch,variant=variant,drone=report.get('drone',''),accepted=bool(report.get('accepted')),
        verdict=run.verdict(report),seconds=report.get('seconds',0.0),
        failures=[f'{f["test"]}: {f["name"]}' for f in report.get('failures',[])],
        not_judged=report.get('not_judged',[]),
        printed_mass_g=round(printed_mass,1) if printed_mass else None,
        total_mass_g=round(total_mass,1) if total_mass else None,
        tw=round(tw,2) if tw is not None else None,
        min_safety_factor=round(min_sf,2) if min_sf is not None else None,
        worst_case=worst_case,
        first_mode_hz=round(min_f1,1) if min_f1 is not None else None,
        mode_separation_hz=round(min_sep,1) if min_sep is not None else None,
        print_time_s=print_time,plates=plate_count,
        repair_part=repair_part,repair_mass_g=repair_mass,repair_time_s=repair_time,repair_eur_est=repair_eur,
        module_pairs=mod_pairs,module_spacings=unique_sp,module_summary=mod_summary,
        assumptions=['PLA+ stiffness/strength/density (hypothese)','hardware mass (hypothese)',f'filament price {PLA_EUR_PER_KG:g} EUR/kg (hypothese)'],
    )

def rank_rows(rows,sort_by='mass'):
    """Ranks candidates: ACCEPTED always before REJECTED, then by a judged-compatible computed metric.
    Refuses sorting on not-judged limits (safety factor, vibration)."""
    if sort_by not in ALLOWED_SORT:
        raise ValueError(f'cannot rank by {sort_by!r}: only judged-compatible computed metrics {ALLOWED_SORT} are allowed')
    def key(r):
        acc=0 if r.get('accepted') else 1
        if sort_by=='mass': val=r.get('printed_mass_g') if r.get('printed_mass_g') is not None else math.inf
        elif sort_by=='print_time': val=r.get('print_time_s') or math.inf
        elif sort_by=='repair_mass': val=r.get('repair_mass_g') if r.get('repair_mass_g') is not None else math.inf
        elif sort_by=='tw': val=-(r.get('tw') if r.get('tw') is not None else -math.inf)
        return (acc,val)
    return sorted(rows,key=key)

def fmt_time(sec):
    if not sec: return 'n/a'
    h,m=divmod(int(round(sec))//60,60)
    return f'{h}h {m:02d}m' if h else f'{m}m'

def format_table(rows,screened_log,sort_by='mass'):
    lines=[
        '# Chassis architecture comparison (petit-drone)',
        f'Ranked by `{sort_by}` among ACCEPTED designs (calculation only; **the user chooses the next version**).',
        '',
        '> [!WARNING]',
        '> - **No automatic winner is picked** on not-judged limits.',
        '> - **Strength safety factors are NOT JUDGED** (`strength.min_safety_factor` is `a_definir`) and are **still under check (issue #155)**.',
        '> - **Vibration separation is NOT JUDGED** (`vibration.min_mode_separation` is `a_definir`).',
        '> - Values marked `*` are `hypothese` (assumptions: PLA+ mechanical properties, hardware mass, 20 EUR/kg filament price).',
        '',
        '## Ranked table',
        '| Rank | Architecture | Verdict | Mass (g) | T/W | Safety min (not judged, #155)* | First mode (not judged)* | Print time | Repair 1 arm (g / time / ~EUR*) | Modules |',
        '|---|---|---|---|---|---|---|---|---|---|',
    ]
    for i,r in enumerate(rows,1):
        mass=f'{r["printed_mass_g"]:.0f} g' if r['printed_mass_g'] is not None else 'n/a'
        tw=f'{r["tw"]:.2f}' if r['tw'] is not None else 'n/a'
        sf=f'{r["min_safety_factor"]:.2f} ({r["worst_case"]})' if r['min_safety_factor'] is not None else 'n/a'
        f1=f'{r["first_mode_hz"]:.1f} Hz (sep {r["mode_separation_hz"]:.0f} Hz)' if r['first_mode_hz'] is not None and r['mode_separation_hz'] is not None else 'n/a'
        pt=f'{fmt_time(r["print_time_s"])} ({r["plates"]}p)' if r['print_time_s'] else 'n/a'
        rep=f'{r["repair_mass_g"]:.0f} g / {fmt_time(r["repair_time_s"])} / ~{r["repair_eur_est"]:.2f} EUR*' if r['repair_mass_g'] is not None else 'n/a'
        lines.append(f'| {i} | `{r["arch"]}` ({r["variant"]}) | {r["verdict"]} | {mass} | {tw} | {sf} | {f1} | {pt} | {rep} | {r["module_summary"]} |')
    if screened_log:
        lines+=['','## Stage-1 screening (fast rejection)','| Architecture | Variant | Stage | Result | Est. mass | Detail |','|---|---|---|---|---|---|']
        for s in screened_log:
            res='kept' if s['ok'] and s['stage']!='skipped' else ('skipped' if s['stage']=='skipped' else 'REJECTED')
            em=f'{s["est"]["mass_g"]:.0f} g' if s.get('est') else 'n/a'
            why='; '.join(s.get('reasons',[])) or 'passed'
            lines.append(f'| `{s["arch"]}` | `{s["variant"]}` | {s["stage"]} | {res} | {em} | {why} |')
    lines+=[
        '',
        '## Assumptions (`hypothese`) and limits not judged',
        '- PLA+ Young modulus (2500 MPa), tensile/inter-layer strength (45 / 20 MPa), density (1.24 g/cm3): `hypothese`, not measured.',
        '- Hardware mass (screws/nuts): `hypothese`.',
        '- Repair EUR estimate: `hypothese` (20 EUR/kg PLA+); repair filament mass (g) and print time are computed from CAD/slicer.',
        '- Strength safety factors are under check (issue #155) and `strength.min_safety_factor` is `a_definir` (not judged).',
    ]
    return '\n'.join(lines)+'\n'

def run_comparison(idea_paths,out_dir=None,top=1,jobs=3,sort_by='mass',fast_cad=True,screen_only=False,say=print):
    jobs=clamp_jobs(jobs); limits=load_limits()
    out_root=Path(out_dir or IDEAS/'build'/'compare').resolve(); out_root.mkdir(parents=True,exist_ok=True)
    selected=[]; screened_log=[]
    for path in idea_paths:
        sel,log=screen_variants(path,limits,top=top,fast_cad=fast_cad,out_dir=out_root/'screen'/path.parent.name,jobs=1,say=say)
        selected+=sel; screened_log+=log
    rows=[]
    if not screen_only:
        for cand in selected:
            cdir=out_root/'full'/f'{cand["arch"]}_{cand["variant"]}'
            v_adapter=write_variant_adapter(cand['base_adapter'],cand['params'],cdir)
            say(f'== full bench: {cand["arch"]}/{cand["variant"]} (jobs={jobs})')
            rep=run.bench(v_adapter,out=cdir,jobs=jobs,say=lambda s:say(f'   {s}'))
            row=extract_metrics(rep,cdir,cand['arch'],cand['variant'],cand['plates'],cand['repair_part'],cand['est']['repair_fraction'],cand.get('repair_plate'))
            rows.append(row)
            say(f'-> {cand["arch"]}/{cand["variant"]}: {row["verdict"]} ({rep["seconds"]:.0f} s)')
    ranked=rank_rows(rows,sort_by=sort_by) if rows else []
    md=format_table(ranked,screened_log,sort_by=sort_by)
    (out_root/'compare.md').write_text(md)
    (out_root/'compare.json').write_text(json.dumps(dict(sort_by=sort_by,ranked=ranked,screened=screened_log),indent=2))
    return ranked,screened_log,md,out_root

def main():
    ap=argparse.ArgumentParser(description=__doc__,formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--ideas',help='comma-separated architecture names in chassis/ideas/ (default: all)')
    ap.add_argument('--top',type=int,default=1,help='best variants per architecture sent to full bench (default: 1)')
    ap.add_argument('--jobs',type=int,default=3,help='max parallel processes (capped at 3)')
    ap.add_argument('--sort',default='mass',choices=ALLOWED_SORT,help='ranking metric among ACCEPTED designs (default: mass)')
    ap.add_argument('--out',help='output folder (default: chassis/ideas/build/compare)')
    ap.add_argument('--screen-only',action='store_true',help='run Stage-1 screening only (skip full bench)')
    ap.add_argument('--no-fast-cad',action='store_true',help='skip Stage-1b fast CAD check during screening')
    o=ap.parse_args()
    names=o.ideas.split(',') if o.ideas else None
    paths=discover_ideas(IDEAS,names)
    if not paths: sys.exit('ERROR: no architectures found in chassis/ideas/')
    ranked,_,md,out_root=run_comparison(paths,out_dir=o.out,top=o.top,jobs=o.jobs,sort_by=o.sort,fast_cad=not o.no_fast_cad,screen_only=o.screen_only)
    print('\n'+md)
    print(f'Saved: {out_root/"compare.md"} and {out_root/"compare.json"}')
    return 0 if (o.screen_only or any(r['accepted'] for r in ranked)) else 1

if __name__=='__main__': sys.exit(main())
