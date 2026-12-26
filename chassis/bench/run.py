#!/usr/bin/env python3
"""Accepts or rejects a chassis.  python3 chassis/bench/run.py grand-drone | petit-drone | path/to/adapter.py
Exit code: 0 accepted, 1 rejected. Reports: report.json and report.md in the build folder of the design. See README.md."""
import argparse,json,os,signal,subprocess,sys,threading,time
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path
BENCH=Path(__file__).resolve().parent; CHASSIS=BENCH.parent
if __name__=='__main__' and not os.environ.get('BENCH_PYTHON'):      # restart with the Python of the CAD tools
    path=subprocess.run([str(CHASSIS/'tools.sh'),'--path'],stdout=subprocess.PIPE,text=True)
    if path.returncode: sys.exit('REJECTED: the CAD tools cannot be installed')
    py=path.stdout.strip().split(':')[0]+'/python3'
    os.environ.update(PATH=path.stdout.strip()+':'+os.environ['PATH'],BENCH_PYTHON=py); os.execv(py,[py,'-B',*sys.argv])
from common import load_adapter,load_limits
from check_limits import validate_doc
import yaml

PLATE=BENCH/'test_plate.py'
GCODE=['print.bed_xy','print.bed_z','print.nozzle_diameter','print.max_flow','print.max_hotend_temperature','print.max_bed_temperature','print.no_floating_islands','strength.screw_column_fill']
# Common tests. after: waits for these tests. The limits of a test must all get a result, otherwise it is a failure.
COMMON={
 'parts':dict(cmd=[BENCH/'test_parts.py'],limits=['print.bed_xy','print.bed_z','print.max_overhang_area','print.max_overhang_angle']),
 'fit':dict(cmd=[BENCH/'test_fit.py'],limits=['clearance.camera_ground','clearance.interference_volume','clearance.propeller_diameter','clearance.esc_stack_envelope','assembly.battery_envelopes',
    'assembly.motor_hole_patterns','assembly.motor_max_diameter','assembly.motor_screw_engagement_min','assembly.motor_screw_engagement_max','assembly.motor_thread_depth','modules.hole_pattern','modules.front_cog_x','strength.material_around_module_holes']),
 'mass':dict(cmd=[BENCH/'test_mass.py'],limits=['mass.thrust_to_weight'],after='gcode'),
 'print':dict(cmd=[BENCH/'print/test_print.py'],limits=['print.min_wall_thickness'],after='gcode'),
 'strength':dict(cmd=[BENCH/'strength/test_strength.py'],limits=['strength.min_safety_factor','landing.design_load_factor','landing.min_survivable_drop_height','mass.max_battery_mass','modules.center_max_mass','modules.front_max_mass',
    'assembly.frame_screw_torque','assembly.motor_screw_torque']),
 'vibration':dict(cmd=[BENCH/'vibration/test_vibration.py'],limits=['vibration.min_mode_separation']),
}
# Tests still to write. The issue replaces its line here by a line in COMMON.
PENDING={}

def run(cmd,out,log,timeout,env):
    """Exit code, or a text that says why there is none. Kills the whole group after the timeout."""
    with open(log,'w') as f:
        try: p=subprocess.Popen([str(c) for c in cmd],cwd=out,stdout=f,stderr=subprocess.STDOUT,env=env,start_new_session=True)
        except OSError as e: return f'cannot start: {e}'
        try: return p.wait(timeout)
        except subprocess.TimeoutExpired: return f'stopped after {timeout:g} s'
        finally:
            try: os.killpg(p.pid,signal.SIGKILL)
            except ProcessLookupError: pass
            p.wait()
def fail(test,name,detail=''): return dict(test=test,name=name,ok=False,detail=detail,limit=None)
def tail(log): return ' / '.join(l.strip() for l in Path(log).read_text(errors='replace').splitlines()[-2:])[-300:]
def one(name,t,out,env,default):
    """Runs one test. Everything that is not a clean and complete result becomes a failure."""
    script=Path(t['cmd'][0]); log,res=out/'bench'/f'{name}.txt',out/'bench'/f'{name}.jsonl'; res.unlink(missing_ok=True)
    if not script.is_file(): return [fail(name,'missing test',f'{script} does not exist')]
    code=run([sys.executable,'-B',*t['cmd']],out,log,t.get('timeout',default),env|{'BENCH_RESULT':str(res)})
    rows=[]; done=False
    try:
        for l in res.read_text().splitlines() if res.exists() else []:
            r=json.loads(l)
            if r.get('done'): done=True
            else: rows.append(dict(test=name,**r))
    except (ValueError,TypeError) as e: rows.append(fail(name,'unreadable result',str(e)))
    if isinstance(code,str): rows.append(fail(name,'timeout' if 'stopped' in code else 'crash',code))
    elif not done: rows.append(fail(name,'crash',f'exit code {code}: {tail(log)}'))
    elif not rows: rows.append(fail(name,'empty test','no result'))
    elif code and all(r['ok'] is not False for r in rows): rows.append(fail(name,'crash',f'exit code {code} without a failed check'))
    return rows
def schedule(tests,out,env,jobs,timeout,say):
    """At most jobs tests at the same time. A test with after=X waits for the tests whose name starts with X."""
    ends={n:threading.Event() for n in tests}; slots=threading.Semaphore(jobs); rows={}
    def work(n):
        try:
            for m in tests:
                if tests[n].get('after') and m!=n and m.startswith(tests[n]['after']): ends[m].wait()
            with slots: s=time.time(); rows[n]=one(n,tests[n],out,env,timeout)
            say(f'{"failed" if any(r["ok"] is False for r in rows[n]) else "ok    "} {n} {time.time()-s:.0f} s')
        except Exception as e: rows[n]=[fail(n,'crash',f'runner: {e!r}')]
        finally: ends[n].set()
    with ThreadPoolExecutor(max(1,len(tests))) as pool: list(pool.map(work,tests))
    return [r for n in tests for r in rows[n]]

def judge(limits,tests,rows,pending):
    """One line per limit, in the order of limits.yaml. Returns (lines, extra failures)."""
    lines=[]; extra=[]
    claimed={l:n for n,t in tests.items() for l in t['limits']}; later={l:p['issue'] for p in pending.values() for l in p['limits']}
    for ident in {r['limit'] for r in rows if r.get('limit')}|set(claimed):
        if ident not in limits: extra.append(fail(claimed.get(ident,'?'),'unknown limit',ident))
    for i,l in limits.items():
        got=[r for r in rows if r.get('limit')==i]; bad=[r for r in got if r['ok'] is False]; line=dict(id=i,rule=l['rule'],status=l['status'])
        if bad: line.update(state='failed',why=f'{len(bad)} of {len(got)} checks: {bad[0]["name"]}, {bad[0]["detail"]}')
        elif l['status']=='a_definir': line.update(state='not judged',why='no value in limits.yaml (a_definir)'+(', found: '+'; '.join(f'{r["name"]}: {r["detail"].removesuffix(" -")}' for r in got) if got else ''))
        elif got and all(r['ok'] is None for r in got): line.update(state='not judged',why='; '.join(r['detail'] for r in got))
        elif got: line.update(state='ok',why=f'{len(got)} checks')
        elif i in claimed: line.update(state='failed',why=f'test {claimed[i]} gave no result'); extra.append(fail(claimed[i],'no result for a limit',i))
        elif i in later: line.update(state='not judged',why=f'test not written yet, issue {later[i]}')
        elif l['proof']=='real test': line.update(state='not judged',why='only a real test can prove it')
        else: line.update(state='not judged',why='no test for this limit in this design')
        lines.append(line)
    return lines,extra

def bench(adapter,out=None,jobs=6,timeout=600,common=COMMON,pending=PENDING,limits_file=None,say=print):
    """Returns the full report as a dictionary."""
    start=time.time(); adapter=Path(adapter).resolve(); out=Path(out or adapter.parent/'build'/('' if adapter.name=='adapter.py' else adapter.stem)).resolve()
    (out/'bench').mkdir(parents=True,exist_ok=True); rows=[]; tests={}; limits={}; drone=None
    for f in('report.json','report.md'): (out/f).unlink(missing_ok=True)
    cpus=sorted(os.sched_getaffinity(0)); jobs=max(1,min(jobs,len(cpus))); os.sched_setaffinity(0,cpus[-jobs:])     # hard limit, also for the threads of the tests
    try:
        limits_file=Path(limits_file or BENCH/'limits.yaml'); errors=validate_doc(yaml.safe_load(limits_file.read_text()))
        if errors: raise ValueError(f'limits.yaml: {errors[0]}')
        limits=load_limits(limits_file); a=load_adapter(adapter); drone=a.DRONE
        if not all(drone in l['value'] for l in limits.values() if l['value'] is not None): raise ValueError(f'no limits for {drone!r}')
        own={n:dict(t,cmd=[adapter.parent/t['cmd'][0],*t['cmd'][1:]]) for n,t in getattr(a,'TESTS',{}).items()}
        plates={f'gcode_{i}':dict(cmd=[PLATE,i,*getattr(a,'SLICER',[])],limits=[]) for i in a.PLATES}
        if not plates: raise ValueError('no print plate')
        next(iter(plates.values()))['limits']=GCODE
        for n in {**common,**plates}:
            if n in own: raise ValueError(f'test name {n} is used by the bench')
        tests={**common,**own,**plates}
        env=os.environ|dict(BENCH_ADAPTER=str(adapter),BENCH_DRONE=drone,BENCH_VERSION=getattr(a,'VERSION',''),BENCH_LIMITS_FILE=str(limits_file),PYTHONPATH=str(BENCH),OMP_NUM_THREADS='1',OPENBLAS_NUM_THREADS='1'); env.pop('BENCH_RESULT',None)
        for i,c in enumerate(a.BUILD):
            log=out/'bench'/f'build_{i}.txt'; code=run([sys.executable,'-B',adapter.parent/c[0],*c[1:]],out,log,timeout,env)
            if code!=0: raise RuntimeError(f'build step {c[0]}: {code if isinstance(code,str) else f"exit code {code}"}: {tail(log)}')
        for f in ['mods.json']+[f'plateau_{i}.stl' for i in a.PLATES]:
            if not (out/f).is_file() or (out/f).stat().st_mtime<start-1: raise RuntimeError(f'the build did not write {f}')
        say(f'ok     build {time.time()-start:.0f} s')
    except (Exception,SystemExit) as e:
        rows=[fail('build','design cannot be built or read',f'{type(e).__name__}: {e}')]
        lines=[dict(id=i,rule=l['rule'],status=l['status'],state='not judged',why='the tests did not run') for i,l in limits.items()]
    else:
        rows=schedule(tests,out,env,jobs,timeout,say); lines,extra=judge(limits,tests,rows,pending); rows+=extra
    later=[dict(test=n,issue=p['issue'],what=p.get('what',', '.join(p['limits']))) for n,p in pending.items()]
    r=dict(design=str(adapter),drone=drone,accepted=bool(rows) and all(x['ok'] is not False for x in rows),seconds=round(time.time()-start,1),checks=len(rows),
        failures=[x for x in rows if x['ok'] is False],not_judged=[l['id'] for l in lines if l['state']=='not judged'],pending_tests=later,limits=lines,results=rows)
    (out/'report.json').write_text(json.dumps(r,indent=1,ensure_ascii=False)); (out/'report.md').write_text(markdown(r)); r['out']=str(out)
    return r
def verdict(r):
    n=len(r['not_judged']); s='ACCEPTED' if r['accepted'] else 'REJECTED'
    return s+(f' - INCOMPLETE: {n} of {len(r["limits"])} limits not judged' if n else '')
def markdown(r):
    cell=lambda s:str(s).replace('|','/').replace('\n',' ')
    t=[f'# {verdict(r)}',f'Design: `{r["design"]}`, limits of `{r["drone"]}`, {r["checks"]} checks in {r["seconds"]:.0f} s. Calculation only: nothing is printed or measured.','']
    if r['failures']: t+=['## Reasons']+[f'- **{f["test"]}**: {f["name"]}: {f["detail"]}'+(f' (`{f["limit"]}`)' if f.get('limit') else '') for f in r['failures']]+['']
    t+=['## Limits','| Limit | Result | Detail |','|---|---|---|']+[f'| {l["id"]} | {l["state"]} | {cell(l["why"])} |' for l in r['limits']]
    info=[x for x in r['results'] if x['ok'] is None and not x.get('limit')]
    if info: t+=['','## Information (not judged)']+[f'- {x["name"]}: {x["detail"]}' for x in info]
    if r['pending_tests']: t+=['','## Tests not written yet']+[f'- {p["test"]} ({p["issue"]}): {p["what"]}' for p in r['pending_tests']]
    return '\n'.join(t)+'\n'
def main():
    p=argparse.ArgumentParser(description=__doc__,formatter_class=argparse.RawDescriptionHelpFormatter); p.add_argument('design'); p.add_argument('--out')
    p.add_argument('--jobs',type=int,default=6,help='CPU limit, 6 by default'); p.add_argument('--timeout',type=float,default=600,help='seconds for each test'); o=p.parse_args()
    f=Path(o.design); f=CHASSIS/o.design/'adapter.py' if (CHASSIS/o.design/'adapter.py').is_file() else f
    r=bench(f,o.out,o.jobs,o.timeout)
    for x in r['failures']: print(f'FAIL   {x["test"]}: {x["name"]}: {x["detail"]}'+(f' [{x["limit"]}]' if x.get('limit') else ''))
    for l in r['limits']:
        if l['state']=='not judged': print(f'NOT JUDGED {l["id"]}: {l["why"]}')
    for t in r['pending_tests']: print(f'NOT JUDGED test {t["test"]} ({t["issue"]}): {t["what"]}')
    print(f'{verdict(r)}\n{len(r["failures"])} failure(s), {r["checks"]} checks, {r["seconds"]:.0f} s. Report: {r["out"]}/report.md'); return 0 if r['accepted'] else 1
if __name__=='__main__': sys.exit(main())
