"""Tests for chassis/bench/compare.py and chassis/ideas/ architectures.
Run: python3 -B chassis/bench/test_compare.py [-k ...]"""
import json,os,subprocess,sys,tempfile,unittest
from pathlib import Path
BENCH=Path(__file__).resolve().parent; CHASSIS=BENCH.parent; IDEAS=CHASSIS/'ideas'
sys.path.insert(0,str(BENCH))
if __name__=='__main__' and not os.environ.get('BENCH_PYTHON'):
    p=subprocess.run([str(CHASSIS/'tools.sh'),'--path'],stdout=subprocess.PIPE,text=True,check=True).stdout.strip(); py=p.split(':')[0]+'/python3'
    os.environ.update(PATH=p+':'+os.environ['PATH'],BENCH_PYTHON=py); os.execv(py,[py,'-B',*sys.argv])
from common import load_adapter,load_limits
import compare

def fake_row(arch,accepted=True,mass=150.0,tw=3.0,sf=2.5,time_s=7200,repair_g=25.0,repair_s=1200,modules=6):
    return dict(arch=arch,variant='v1',drone='petit-drone',accepted=accepted,
        verdict='ACCEPTED - INCOMPLETE' if accepted else 'REJECTED',seconds=10.0,failures=[] if accepted else ['fail'],
        not_judged=['strength.min_safety_factor','vibration.min_mode_separation'],
        printed_mass_g=mass,total_mass_g=mass+400.0,tw=tw,min_safety_factor=sf,worst_case='5 g landing',
        first_mode_hz=50.0,mode_separation_hz=120.0,print_time_s=time_s,plates=1,
        repair_part='arm',repair_mass_g=repair_g,repair_time_s=repair_s,repair_eur_est=repair_g*0.02,
        module_pairs=modules,module_spacings=[40,70],module_summary=f'{modules} pairs (40/70 mm)',
        assumptions=['PLA+ properties (hypothese)'])

class RankingAndRules(unittest.TestCase):
    def test_accepted_always_ranked_before_rejected(self):
        rows=[fake_row('light_bad',accepted=False,mass=80.0),fake_row('heavy_ok',accepted=True,mass=200.0),fake_row('mid_ok',accepted=True,mass=140.0)]
        ranked=compare.rank_rows(rows,sort_by='mass')
        self.assertEqual([r['arch'] for r in ranked],['mid_ok','heavy_ok','light_bad'])
    def test_sort_by_repair_and_print_time_and_tw(self):
        rows=[fake_row('a',mass=120,time_s=9000,repair_g=120,tw=3.2),fake_row('b',mass=160,time_s=6000,repair_g=25,tw=2.8)]
        self.assertEqual([r['arch'] for r in compare.rank_rows(rows,'mass')],['a','b'])
        self.assertEqual([r['arch'] for r in compare.rank_rows(rows,'print_time')],['b','a'])
        self.assertEqual([r['arch'] for r in compare.rank_rows(rows,'repair_mass')],['b','a'])
        self.assertEqual([r['arch'] for r in compare.rank_rows(rows,'tw')],['a','b'])
    def test_refuses_ranking_on_not_judged_limits(self):
        rows=[fake_row('a',sf=10.0),fake_row('b',sf=2.0)]
        for forbidden in ('safety','min_safety_factor','strength','vibration','mode_separation'):
            with self.subTest(forbidden):
                with self.assertRaises(ValueError): compare.rank_rows(rows,sort_by=forbidden)
    def test_table_contains_required_columns_and_caveats(self):
        rows=compare.rank_rows([fake_row('onepiece',mass=130,repair_g=130),fake_row('bolted',mass=155,repair_g=22)])
        md=compare.format_table(rows,[dict(arch='onepiece',variant='bad',ok=False,stage='analytical',reasons=['bed_xy > 225'])])
        for must in ('Mass','Safety','Print time','Repair','Modules','#155','not judged','hypothese','user chooses'):
            self.assertIn(must.lower(),md.lower(),f'missing {must!r} in table')
        self.assertIn('bed_xy > 225',md)
    def test_extract_metrics_from_report_and_gcode(self):
        with tempfile.TemporaryDirectory() as td:
            d=Path(td)
            (d/'plateau_1.gcode').write_text('; estimated printing time (normal mode) = 2h 30m 0s\n; total filament used [g] = 120.5\n')
            (d/'plateau_2.gcode').write_text('; estimated printing time (normal mode) = 4h 0m 0s\n; total filament used [g] = 80.0\n')
            report=dict(design='fake',drone='petit-drone',accepted=True,seconds=42.0,failures=[],
                not_judged=['strength.min_safety_factor','vibration.min_mode_separation'],limits=[{}]*35,
                results=[
                    dict(test='mass',name='thrust to weight at 650 g (not measured: thrust)',ok=True,detail='3.077 -, limit >= 2',limit='mass.thrust_to_weight'),
                    dict(test='strength',name='5 g landing on 1 foot',ok=None,detail='2.45 -',limit='strength.min_safety_factor'),
                    dict(test='strength',name='4 motors',ok=None,detail='6.10 -',limit='strength.min_safety_factor'),
                    dict(test='vibration',name='without modules',ok=None,detail='115.2 Hz',limit='vibration.min_mode_separation'),
                    dict(test='vibration',name='modes, without modules',ok=None,detail='f1=48.3 Hz (PLA+ 43.2-52.9 Hz), all: 48.3',limit=None),
                    dict(test='fit',name='body: hole pair -35x-35 / -35x35',ok=True,detail='70 mm, limit in [70, 40]',limit='modules.hole_pattern'),
                    dict(test='fit',name='body: hole pair 64x-20 / 64x20',ok=True,detail='40 mm, limit in [70, 40]',limit='modules.hole_pattern'),
                ])
            m=compare.extract_metrics(report,d,arch='bolted',variant='base',plates={1:1,2:1},repair_part='arm',repair_fraction=0.5,repair_plate=(2,4))
            self.assertAlmostEqual(m['printed_mass_g'],200.5,places=1)
            self.assertEqual(m['print_time_s'],23400)
            self.assertAlmostEqual(m['min_safety_factor'],2.45,places=2)
            self.assertAlmostEqual(m['tw'],3.077,places=2)
            self.assertAlmostEqual(m['first_mode_hz'],48.3,places=1)
            self.assertAlmostEqual(m['mode_separation_hz'],115.2,places=1)
            self.assertEqual(m['module_pairs'],2)
            self.assertAlmostEqual(m['repair_mass_g'],20.0,places=1)
            self.assertEqual(m['repair_time_s'],3600)
    def test_jobs_capped_at_three(self):
        self.assertEqual(compare.clamp_jobs(10),3)
        self.assertEqual(compare.clamp_jobs(0),1)
        self.assertEqual(compare.clamp_jobs(2),2)

class IdeasDiscoveryAndScreening(unittest.TestCase):
    def test_at_least_three_architectures_exist(self):
        found=compare.discover_ideas(IDEAS)
        names=[p.parent.name for p in found]
        self.assertGreaterEqual(len(found),3,f'need >=3 ideas, got {names}')
        for expected in ('onepiece','bolted','tubes'):
            self.assertIn(expected,names)
    def test_each_architecture_has_valid_adapter_and_variants(self):
        limits=load_limits()
        for path in compare.discover_ideas(IDEAS):
            with self.subTest(path.parent.name):
                mod=load_adapter(path)
                self.assertEqual(mod.DRONE,'petit-drone')
                self.assertTrue(hasattr(mod,'VARIANTS') and len(mod.VARIANTS)>=3)
                self.assertTrue(callable(getattr(mod,'quick_check',None)))
                self.assertTrue(hasattr(mod,'REPAIR_PART'))
                # Screening must reject at least one bad variant and keep at least one good variant
                ok_count=0; bad_count=0
                for v in mod.VARIANTS:
                    ok,reasons,est=mod.quick_check(v['params'],limits)
                    if ok:
                        ok_count+=1; self.assertGreater(est['mass_g'],0); self.assertGreater(est['tw'],2.0)
                    else:
                        bad_count+=1; self.assertTrue(reasons)
                self.assertGreaterEqual(ok_count,1,f'{path.parent.name}: no variant passed quick_check')
                self.assertGreaterEqual(bad_count,1,f'{path.parent.name}: no bad variant rejected by quick_check')
    def test_screen_variants_selects_top_without_running_full_bench(self):
        limits=load_limits()
        for path in compare.discover_ideas(IDEAS):
            with self.subTest(path.parent.name):
                selected,log=compare.screen_variants(path,limits,top=1,fast_cad=False)
                self.assertEqual(len(selected),1)
                self.assertGreater(len(log),1)
                self.assertTrue(any(not r['ok'] for r in log))

if __name__=='__main__': unittest.main()
