"""Tests of the print test: python3 chassis/bench/print/unit.py"""
import os,subprocess,sys,unittest
from pathlib import Path
BENCH=Path(__file__).resolve().parents[1]; sys.path[:0]=[str(BENCH/'print'),str(BENCH)]
if __name__=='__main__' and not os.environ.get('BENCH_PYTHON'):
    p=subprocess.run([str(BENCH.parent/'tools.sh'),'--path'],stdout=subprocess.PIPE,text=True,check=True).stdout.strip(); py=p.split(':')[0]+'/python3'
    os.environ.update(PATH=p+':'+os.environ['PATH'],BENCH_PYTHON=py); os.execv(py,[py,'-B',*sys.argv])
import trimesh
from trimesh.creation import box,annulus
import run
from walls import thinnest
from info import time_and_mass,lifting

def at(m,x=0,y=0,angle=0):
    """Puts a shape on the bed."""
    m.apply_transform(trimesh.transformations.rotation_matrix(angle,(0,0,1))); m.apply_translation((x,y,-m.bounds[0,2])); return m

class Walls(unittest.TestCase):
    def wall(self,m,want): self.assertAlmostEqual(thinnest(m)[0],want,delta=.02)
    def test_known_thickness(self):
        for w in(.2,.4,1.2,5): self.wall(at(box((20,w,8))),w)
    def test_turned(self): self.wall(at(box((20,.8,8)),angle=.6),.8)
    def test_tube(self): self.wall(at(annulus(10,10.6,8,sections=128)),.6)
    def test_thinnest_of_two(self): self.wall(trimesh.util.concatenate([at(box((20,3,8))),at(box((20,.3,8)),y=10)]),.3)
    def test_wedge_is_not_a_wall(self):
        w=trimesh.Trimesh([(x,y,z) for z in(0,8) for x,y in((0,0),(20,0),(20,20))],[(0,2,1),(3,4,5),(0,1,4),(0,4,3),(1,2,5),(1,5,4),(2,0,3),(2,3,5)])
        self.assertTrue(w.is_watertight); self.assertIsNone(thinnest(w)[0])
    def test_small_detail_is_ignored(self): self.wall(trimesh.util.concatenate([at(box((20,3,8))),at(box((.3,.3,8)),y=10)]),3)

class Info(unittest.TestCase):
    def test_time_and_mass(self):
        self.assertEqual(time_and_mass('; estimated printing time (normal mode) = 1d 1h 47m 5s\n; total filament used [g] = 23.45\n'),(92825,23.45))
        self.assertEqual(time_and_mass('; estimated first layer printing time (normal mode) = 5m\n'),(None,None))
    def test_lifting(self):
        score,f=lifting(at(box((200,200,4))),0); self.assertEqual(score,3); self.assertEqual((round(f['area']),round(f['length']),f['sharp']),(40000,283,4))
        score,f=lifting(at(annulus(0,30,4,sections=96)),5); self.assertEqual((score,f['sharp']),(0,0))

class Example(unittest.TestCase):
    def test_thin_wall_is_rejected(self):
        r=run.bench(BENCH/'examples/bad_thin_wall.py',say=lambda s:None)
        self.assertFalse(r['accepted']); self.assertEqual([(f['test'],f['name']) for f in r['failures']],[('print','frame: smallest wall')])
        self.assertIn('0.30 mm',r['failures'][0]['detail']); self.assertIn('ESTIMATE',(Path(r['out'])/'report.md').read_text())
if __name__=='__main__': unittest.main()
