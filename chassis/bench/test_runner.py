"""Tests of the bench itself: python3 chassis/bench/test_runner.py [-k example]
Fake tests that crash, hang or lie, then real bad designs (examples/) that must be rejected for the right reason."""
import os,subprocess,sys,tempfile,time,unittest
from pathlib import Path
from unittest import mock
BENCH=Path(__file__).resolve().parent; sys.path.insert(0,str(BENCH))
if __name__=='__main__' and not os.environ.get('BENCH_PYTHON'):
    p=subprocess.run([str(BENCH.parent/'tools.sh'),'--path'],stdout=subprocess.PIPE,text=True,check=True).stdout.strip(); py=p.split(':')[0]+'/python3'
    os.environ.update(PATH=p+':'+os.environ['PATH'],BENCH_PYTHON=py); os.execv(py,[py,'-B',*sys.argv])
import run
from common import Report,load_limits,within

HEAD='from common import Report\nR=Report()\n'
GOOD=HEAD+"R.measure('print.max_flow',5,'flow')\nR.done()\n"
BUILD="open('plateau_1.stl','w').write('x'); open('mods.json','w').write('{}')\n"
ADAPTER="DRONE='petit-drone'\nBUILD=[['build.py']]\nPLATES={1:1}\ndef design(): pass\n"

class Fake(unittest.TestCase):
    """A design and tests made of a few lines, in a temporary folder of the project."""
    def setUp(self):
        base=BENCH/'build'; base.mkdir(exist_ok=True); t=tempfile.TemporaryDirectory(dir=base); self.addCleanup(t.cleanup); self.d=Path(t.name)
        for f,s in(('adapter.py',ADAPTER),('build.py',BUILD),('plate.py',GOOD)): (self.d/f).write_text(s)
    def go(self,test=GOOD,limits=('print.max_flow',),name='t.py',pending={},**k):
        if test is not None: (self.d/'t.py').write_text(test)
        with mock.patch.object(run,'PLATE',self.d/'plate.py'),mock.patch.object(run,'GCODE',['print.max_flow']):
            return run.bench(self.d/'adapter.py',common={'t':dict(cmd=[self.d/name],limits=list(limits))},pending=pending,say=lambda s:None,**k)
    def rejected(self,word,r):
        self.assertFalse(r['accepted']); self.assertIn('REJECTED',run.verdict(r)); why=' ; '.join(f'{f["test"]} {f["name"]} {f["detail"]}' for f in r['failures']); self.assertIn(word,why); return why
    def test_clean(self):
        r=self.go(); self.assertTrue(r['accepted'],r['failures']); self.assertIn('ACCEPTED - INCOMPLETE',run.verdict(r)); self.assertTrue((self.d/'build/report.md').read_text().startswith('# ACCEPTED - INCOMPLETE'))
    def test_exception(self): self.rejected('ValueError: boom',self.go(HEAD+"R.measure('print.max_flow',5,'flow')\nraise ValueError('boom')"))
    def test_segfault(self): self.rejected('exit code -11',self.go(HEAD+"R.measure('print.max_flow',5,'flow')\nimport os; os.kill(os.getpid(),11)"))
    def test_stops_early_with_code_0(self): self.rejected('t crash exit code 0',self.go(HEAD+"R.measure('print.max_flow',5,'flow')"))
    def test_code_1_without_failed_check(self): self.rejected('without a failed check',self.go(GOOD+'raise SystemExit(1)'))
    def test_no_result(self): self.rejected('empty test',self.go(HEAD+'R.done()',limits=()))
    def test_unreadable_result(self): self.rejected('unreadable',self.go("import os; open(os.environ['BENCH_RESULT'],'w').write('{oops')"))
    def test_missing(self): self.rejected('missing test',self.go(name='nothing.py'))
    def test_timeout_kills_the_children(self):
        s=time.time(); mark=self.d/'late'
        child="import sys,time; time.sleep(4); open(sys.argv[1],'w')"
        r=self.go(f"import subprocess,sys,time\nsubprocess.Popen([sys.executable,'-c',{child!r},{str(mark)!r}])\ntime.sleep(60)",timeout=2)
        self.rejected('timeout stopped after 2 s',r); self.assertLess(time.time()-s,20); time.sleep(4); self.assertFalse(mark.exists())
    def test_claimed_limit_without_result(self): self.rejected('no result for a limit print.bed_z',self.go(limits=('print.max_flow','print.bed_z')))
    def test_unknown_limit(self): self.rejected('unknown limit',self.go(limits=('print.max_flow','print.typo')))
    def test_over_the_limit(self): self.rejected('too fast',self.go(GOOD.replace("5,'flow'","99,'too fast'")))
    def test_nan(self): self.rejected('flow nan',self.go(GOOD.replace('5,',"float('nan'),")))
    def test_undefined_limit_is_never_a_pass(self):
        r=self.go(HEAD+"R.measure('vibration.min_mode_separation',99.0,'gap')\nR.done()",limits=['vibration.min_mode_separation'])
        l=next(l for l in r['limits'] if l['id']=='vibration.min_mode_separation'); self.assertEqual(l['state'],'not judged'); self.assertIn('99',l['why']); self.assertIn(l['id'],r['not_judged'])
    def test_safety_factor_of_2(self):
        for f,ok in((2.0,1),(1.99,0),(float('nan'),0)):
            with self.subTest(f): r=self.go(HEAD+f"R.measure('strength.min_safety_factor',float('{f}'),'weak case')\nR.done()",limits=['strength.min_safety_factor']); self.assertEqual(r['accepted'],bool(ok))
    def test_pending_test_is_not_judged(self):
        r=self.go(pending={'strength':dict(issue='#97',limits=['landing.design_load_factor'])})
        self.assertIn('landing.design_load_factor',r['not_judged']); self.assertIn('strength (#97)',(self.d/'build/report.md').read_text())
    def test_every_limit_has_a_line(self): self.assertEqual([l['id'] for l in self.go()['limits']],list(load_limits()))
    def test_limits_come_from_the_file(self):
        f=self.d/'limits.yaml'; t=(BENCH/'limits.yaml').read_text(); i=t.index('id: print.max_flow'); f.write_text(t[:i]+t[i:].replace('petit-drone: 12','petit-drone: 4',1))
        self.rejected('limit <= 4',self.go(limits_file=f))
    def test_broken_limits(self):
        f=self.d/'limits.yaml'; f.write_text('version: 1\nlimits: []\n'); self.rejected('limits.yaml',self.go(limits_file=f))
    def test_build_fails(self): (self.d/'build.py').write_text("raise RuntimeError('no CAD')"); self.rejected('no CAD',self.go())
    def test_old_files_do_not_count(self):
        self.go(); (self.d/'build.py').write_text(''); os.utime(self.d/'build/plateau_1.stl',(1,1)); os.utime(self.d/'build/mods.json',(1,1)); self.rejected('did not write',self.go())
    def test_bad_adapters(self):
        for text,word in(('DRONE=(','SyntaxError'),("DRONE='petit-drone'",'missing BUILD'),(ADAPTER.replace('petit-','other-'),'no limits for'),(ADAPTER.replace('{1:1}','{}'),'no print plate'),
                         (ADAPTER+"TESTS={'t':dict(cmd=['t.py'],limits=[])}",'used by the bench'),('raise SystemExit(0)','SystemExit')):
            with self.subTest(word): (self.d/'adapter.py').write_text(text); self.rejected(word,self.go())
    def test_motor_versions(self):
        for drone,version,ident,want in(('petit-drone','','motor_max_diameter',29),('petit-drone','25xx','motor_max_diameter',32),('petit-drone','typo','motor_max_diameter',29),('grand-drone','25xx','motor_max_diameter',36),
                                        ('grand-drone','28xx','motor_hole_patterns',[[19,19]]),('petit-drone','20xx','motor_screw_torque',.05)):
            with self.subTest((drone,version,ident)),mock.patch.dict(os.environ,BENCH_VERSION=version): self.assertEqual(Report(drone).limit('assembly.'+ident),want)
    def test_version_reaches_the_tests_and_does_not_stay(self):
        ask=HEAD+"import os\nR.check('version',os.environ['BENCH_VERSION']==%r)\nR.measure('print.max_flow',5,'flow')\nR.done()"
        (self.d/'adapter.py').write_text(ADAPTER+"VERSION='25xx'\n"); self.assertTrue(self.go(ask%'25xx')['accepted'])
        (self.d/'adapter.py').write_text(ADAPTER); self.assertTrue(self.go(ask%'')['accepted'])
    def test_unknown_version(self):
        (self.d/'adapter.py').write_text(ADAPTER+"VERSION='99xx'\n"); (self.d/'build.py').write_text(f"import sys; sys.path.insert(0,{str(BENCH.parent/'commun')!r}); import motors; motors.mount('petit-drone')\n"); self.rejected('unknown motor version',self.go())
    def test_comparisons(self):
        for v,c,l,ok in((12,'<=',12,1),(12.01,'<=',12,0),(2,'>=',2,1),(1.99,'>=',2,0),(70,'in',[70],1),(40,'in',[70],0),([1,2],'<=',[1,3],1),([1,4],'<=',[1,3],0),([1],'<=',[1,3],0),(float('inf'),'>=',2,0)):
            self.assertEqual(within(v,c,l),bool(ok),(v,c,l))

class Examples(unittest.TestCase):
    """The whole bench on real shapes. The set of failed limits must be exactly the expected one."""
    BREAKS={'strength.min_safety_factor','landing.design_load_factor','mass.max_battery_mass','modules.center_max_mass','modules.front_max_mass'}      # a loose piece: no strength result at all
    WANT=dict(good=set(),bad_too_large={'print.bed_xy'},bad_battery={'assembly.battery_envelopes'},bad_propellers={'clearance.interference_volume'},
        bad_floating={'print.no_floating_islands'}|BREAKS|{'assembly.frame_screw_torque','assembly.motor_screw_torque'},bad_hollow_columns={'strength.screw_column_fill'},
        bad_motor_pattern={'assembly.motor_hole_patterns'},bad_motor_diameter={'assembly.motor_max_diameter'},bad_motor_screw={'assembly.motor_hole_patterns'},
        bad_thin_arm=BREAKS,bad_vibration=set())
    def test_examples(self):
        low={}; sep={}
        for n,want in self.WANT.items():
            with self.subTest(n):
                r=run.bench(BENCH/'examples'/f'{n}.py',say=lambda s:None); print(f'{n}: {run.verdict(r)}, {r["seconds"]:.0f} s:',r['failures'][0]['name']+', '+r['failures'][0]['detail'] if want and r['failures'] else '',file=sys.stderr)
                self.assertEqual(r['accepted'],not want,r['failures']); self.assertEqual({l['id'] for l in r['limits'] if l['state']=='failed'},want)
                low[n]={x['name']:float(x['detail'].split()[0]) for x in r['results'] if x.get('limit')=='strength.min_safety_factor'}
                sep[n]={x['name']:float(x['detail'].split()[0]) for x in r['results'] if x.get('limit')=='vibration.min_mode_separation'}
        for k,v in low['good'].items():      # thin arms: weaker at every landing
            if 'landing' in k: self.assertLess(low['bad_thin_arm'][k],.5*v,k)
        self.assertTrue(sep['good'] and all(v>30 for v in sep['good'].values()),sep['good'])
        self.assertTrue(sep['bad_vibration'] and all(v==0 for v in sep['bad_vibration'].values()),sep['bad_vibration'])
    def test_vibration_limit_rejects_resonant(self):
        base=BENCH/'build'; base.mkdir(exist_ok=True)
        with tempfile.TemporaryDirectory(dir=base) as d:
            f=Path(d)/'limits.yaml'; t=(BENCH/'limits.yaml').read_text(); i=t.index('id: vibration.min_mode_separation')
            f.write_text(t[:i]+t[i:].replace('value: null','value: {grand-drone: 20, petit-drone: 20}',1).replace('status: a_definir','status: calcule',1))
            r_bad=run.bench(BENCH/'examples/bad_vibration.py',out=Path(d)/'bad',limits_file=f,say=lambda s:None)
            self.assertFalse(r_bad['accepted']); self.assertEqual({l['id'] for l in r_bad['limits'] if l['state']=='failed'},{'vibration.min_mode_separation'})
            r_good=run.bench(BENCH/'examples/good.py',out=Path(d)/'good',limits_file=f,say=lambda s:None)
            self.assertTrue(r_good['accepted'],r_good['failures'])
    def test_frame_without_camera_is_not_judged(self):
        base=BENCH/'build'; base.mkdir(exist_ok=True)
        with tempfile.TemporaryDirectory(dir=base) as d:
            r=run.bench(BENCH/'examples/good_no_camera.py',out=Path(d),say=lambda s:None)
            self.assertTrue(r['accepted'],r['failures']); self.assertIn('clearance.camera_ground',r['not_judged'])
class Strength(unittest.TestCase):
    def test_known_beams(self):
        p=subprocess.run([sys.executable,'-B',str(BENCH/'strength/verify.py'),'3'],capture_output=True,text=True); print(p.stdout,file=sys.stderr); self.assertEqual(p.returncode,0,p.stdout+p.stderr)
class Vibration(unittest.TestCase):
    def test_unit(self):
        p=subprocess.run([sys.executable,'-B',str(BENCH/'vibration/unit.py')],capture_output=True,text=True); self.assertEqual(p.returncode,0,p.stdout+p.stderr)
    def test_known_beams(self):
        p=subprocess.run([sys.executable,'-B',str(BENCH/'vibration/verify.py'),'3'],capture_output=True,text=True); print(p.stdout,file=sys.stderr); self.assertEqual(p.returncode,0,p.stdout+p.stderr)
if __name__=='__main__': unittest.main()
