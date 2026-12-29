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
        self.assertTrue(sep['good'] and all(v>25 for v in sep['good'].values()),sep['good'])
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
class Print(unittest.TestCase):
    def test_unit(self):
        p=subprocess.run([sys.executable,'-B',str(BENCH/'print/unit.py')],capture_output=True,text=True); self.assertEqual(p.returncode,0,p.stdout+p.stderr)
class Gcode(unittest.TestCase):
    def test_unit(self):
        p=subprocess.run([sys.executable,'-B',str(BENCH.parent/'commun/test_gcode_unit.py')],capture_output=True,text=True); self.assertEqual(p.returncode,0,p.stdout+p.stderr)
class Strength(unittest.TestCase):
    def test_unit(self):
        p=subprocess.run([sys.executable,'-B',str(BENCH/'strength/unit.py')],capture_output=True,text=True); print(p.stdout,file=sys.stderr); self.assertEqual(p.returncode,0,p.stdout+p.stderr)
    def test_known_beams(self):
        p=subprocess.run([sys.executable,'-B',str(BENCH/'strength/verify.py'),'3'],capture_output=True,text=True); print(p.stdout,file=sys.stderr); self.assertEqual(p.returncode,0,p.stdout+p.stderr)
class CheckHoles(unittest.TestCase):
    """Non-limit checks (limit=None) and multi-path limit branches missed by examples/ and tests/."""
    def _run(self, body, only, real_plate=False):
        base=BENCH/'build'; base.mkdir(exist_ok=True)
        with tempfile.TemporaryDirectory(dir=base) as d:
            d=Path(d)
            (d/'adapter.py').write_text(f'import sys\nsys.path.insert(0,{str(BENCH/"examples")!r})\n'+body)
            common={k:run.COMMON[k] for k in only}
            if real_plate:
                return run.bench(d/'adapter.py',out=d/'out',jobs=1,common=common,say=lambda s:None)
            stub=d/'stub_plate.py'; stub.write_text(GOOD)
            with mock.patch.object(run,'PLATE',stub),mock.patch.object(run,'GCODE',['print.max_flow']):
                return run.bench(d/'adapter.py',out=d/'out',jobs=1,common=common,say=lambda s:None)
    def _flat(self, patch='', shift='(112.5, 112.5, 0)', build_extra='', real_plate=False):
        return (
            "import json\nfrom flat import adapter as _a, frame as _f, BASE, POST, HOLE\n"
            f"_c = dict(BASE)\n"
            "def _build():\n"
            "    import cadquery as cq\n"
            f"    w = _f(_c)\n{build_extra}"
            f"    cq.exporters.export(w.translate({shift}), 'plateau_1.stl', tolerance=.02, angularTolerance=.1)\n"
            "    json.dump({1: [(112.5+x, 112.5+y, 6, POST, HOLE/2) for x in (-35,35) for y in (-35,35)]}, open('mods.json','w'))\n"
            "if __name__ == '__main__':\n"
            "    _build()\n"
            "else:\n"
            "    _b = _a()\n"
            "    _d0 = _b['design']\n"
            "    def _design():\n"
            "        import cadquery as cq\n"
            "        from common import Part\n"
            "        d = _d0()\n"
            f"{patch}\n"
            "        return d\n"
            "    DRONE='petit-drone'; PLATES={1:1}; BUILD=[['adapter.py']]; design=_design\n"
        )
    def _expect_fail(self, r, name_sub=None, limit=None):
        self.assertFalse(r['accepted'], f'unexpectedly accepted: {r}')
        matches=[f for f in r['failures'] if (name_sub is None or name_sub in f['name']) and (limit is None or f.get('limit')==limit)]
        self.assertTrue(matches, f'expected failure name~{name_sub!r} limit={limit!r}, got {r["failures"]}')
    def test_base_control_passes_parts_and_fit(self):
        r=self._run(self._flat(), ['parts','fit'])
        self.assertTrue(r['accepted'], r['failures'])
    def test_part_not_lying_on_bed(self):
        r=self._run(self._flat("        s=d.parts['frame'].shape.translate((0,0,0.5)); d.parts['frame'].shape=s"), ['parts'])
        self._expect_fail(r, 'lies on the bed')
    def test_part_multiple_solids(self):
        r=self._run(self._flat("        s=d.parts['frame'].shape.union(cq.Workplane('XY',origin=(150,0,0)).box(10,10,10,centered=(True,True,False))); d.parts['frame'].shape=s"), ['parts'])
        self._expect_fail(r, 'one closed solid')
    def test_plate_shifted_off_bed(self):
        r=self._run(self._flat(shift='(40.0, 112.5, 0)'), ['parts'])
        self._expect_fail(r, 'inside the bed', 'print.bed_xy')
    def test_part_module_interference(self):
        r=self._run(self._flat("        b=cq.Workplane('XY').box(20,20,4,centered=(True,True,False)); d.modules['bad']=Part(b,[b])"), ['fit'])
        self._expect_fail(r, 'frame / bad', 'clearance.interference_volume')
    def test_propeller_frame_interference(self):
        r=self._run(self._flat("        f=d.parts['frame'].shape.union(cq.Workplane('XY',origin=(100,80,5.8)).box(6,6,20,centered=(True,True,False))); d.parts['frame']=Part(f,[f])"), ['fit'])
        self._expect_fail(r, 'propeller', 'clearance.interference_volume')
    def test_propeller_battery_interference(self):
        r=self._run(self._flat("        d.battery=lambda l,w,h:cq.Workplane('XY').box(l,w,h,centered=(True,True,False)).translate((-80,-80,22))"), ['fit'])
        self._expect_fail(r, 'propellers / battery', 'clearance.interference_volume')
    def test_motor_physical_obstacle(self):
        r=self._run(self._flat("        f=d.parts['frame'].shape.union(cq.Workplane('XY',origin=(-80+13.5,-80,5.8)).circle(0.8).extrude(10)); d.parts['frame']=Part(f,[f])"), ['fit'])
        self._expect_fail(r, 'motor 1 of 29 mm fits', 'assembly.motor_max_diameter')
    def test_motor_floating_no_seat(self):
        r=self._run(self._flat("        d.motors=[(d.motors[0][0],d.motors[0][1],d.motors[0][2]+2.0)]+list(d.motors[1:])"), ['fit'])
        self._expect_fail(r, 'motor 1 sits on a part')
    def test_motor_screw_head_blocked_underneath(self):
        patch="        ring=cq.Workplane('XY',origin=(-80,-80,-8)).circle(6.2).circle(5.5).extrude(4)\n        d.modules['blk']=Part(ring,[ring])"
        r=self._run(self._flat(patch), ['fit'])
        self._expect_fail(r, 'motor 1: M3 holes', 'assembly.motor_hole_patterns')
    def test_module_hole_closed(self):
        patch="        plug=cq.Workplane('XY',origin=(-35,-35,0)).circle(1.7).extrude(POST)\n        f=d.parts['frame'].shape.union(plug); d.parts['frame']=Part(f,[f])"
        r=self._run(self._flat(patch), ['fit'])
        self._expect_fail(r, 'module holes are open')
    def test_single_solid_floating_island(self):
        tab="    w = w.union(cq.Workplane('XY',origin=(44.0,-1.5,4.0)).box(8.0,3.0,1.8,centered=(False,False,False))).union(cq.Workplane('XY',origin=(49.0,-1.5,2.0)).box(3.0,3.0,2.0,centered=(False,False,False)))\n"
        patch="        s=d.parts['frame'].shape.union(cq.Workplane('XY',origin=(44.0,-1.5,4.0)).box(8.0,3.0,1.8,centered=(False,False,False))).union(cq.Workplane('XY',origin=(49.0,-1.5,2.0)).box(3.0,3.0,2.0,centered=(False,False,False)))\n        d.parts['frame']=Part(s,[s])"
        r=self._run(self._flat(patch, build_extra=tab), ['parts'], real_plate=True)
        self.assertFalse(r['accepted'], r)
        failed_limits={l['id'] for l in r['limits'] if l['state']=='failed'}
        self.assertEqual(failed_limits, {'print.no_floating_islands'}, r['failures'])
    def test_disconnected_multipart_vibration(self):
        body = (
            "import json\n"
            "def _a():\n"
            "    import cadquery as cq\n"
            "    return cq.Workplane('XY').box(80,20,6,centered=(True,True,False))\n"
            "def _b():\n"
            "    import cadquery as cq\n"
            "    return cq.Workplane('XY').box(80,20,6,centered=(True,True,False))\n"
            "if __name__ == '__main__':\n"
            "    import cadquery as cq\n"
            "    p = _a().translate((112.5,80,0)).union(_b().translate((112.5,140,0)))\n"
            "    cq.exporters.export(p,'plateau_1.stl',tolerance=.02,angularTolerance=.1)\n"
            "    json.dump({'1':[]},open('mods.json','w'))\n"
            "else:\n"
            "    def design():\n"
            "        import cadquery as cq\n"
            "        from common import Design,Part\n"
            "        a,b=_a(),_b()\n"
            "        seats=[(-30,0,6),(30,0,6),(-30,60,6),(30,60,6)]\n"
            "        st=dict(parts=['a','b'],size=10.,motor_part='a',motors=seats[:2],foot_part='a',feet=[(x,y,0,4) for x,y,_ in seats[:2]],\n"
            "                motor_ring=(2.,5.),joints=[],\n"
            "                carried=dict(stack=dict(part='a',z=6,at=[(0,0)],size=(10,10),centre=(0,0,16)),\n"
            "                             battery=dict(part='a',z=6,at=[(0,0)],size=(10,10),centre=(0,0,20)),\n"
            "                             centre=dict(part='a',z=6,at=[(0,0)],size=(10,10),centre=(0,0,25)),\n"
            "                             front=dict(part='b',z=6,at=[(0,60)],size=(10,10),centre=(0,60,16))),\n"
            "                centre_with_front=150,clamps=[])\n"
            "        return Design(parts=dict(a=Part(a,[a]),b=Part(b,[b.translate((0,60,0))])),modules={},mounts=[],\n"
            "                      motors=seats,motor_height=16,propeller_z=(22,32),motor_screws=[(9.5,6)],propeller=127,\n"
            "                      battery=lambda l,w,h:cq.Workplane('XY').box(l,w,h),stack=(0,0,-20),front_module_x=0,\n"
            "                      thrust=(500,'test'),masses=dict(components=(200,'test')),columns={1:[]},loads={},structure=st)\n"
            "    DRONE='petit-drone'; PLATES={1:1}; BUILD=[['adapter.py']]\n"
        )
        r=self._run(body, ['vibration'])
        self._expect_fail(r, 'connected frame')
class Vibration(unittest.TestCase):
    def test_unit(self):
        p=subprocess.run([sys.executable,'-B',str(BENCH/'vibration/unit.py')],capture_output=True,text=True); self.assertEqual(p.returncode,0,p.stdout+p.stderr)
    def test_known_beams(self):
        p=subprocess.run([sys.executable,'-B',str(BENCH/'vibration/verify.py'),'3'],capture_output=True,text=True); print(p.stdout,file=sys.stderr); self.assertEqual(p.returncode,0,p.stdout+p.stderr)
if __name__=='__main__': unittest.main()
