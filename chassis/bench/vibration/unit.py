"""Fast unit tests for vibration helpers (no CAD meshing): python3 chassis/bench/vibration/unit.py"""
import sys,unittest
from pathlib import Path
sys.path[:0]=[str(Path(__file__).resolve().parent),str(Path(__file__).resolve().parents[1])]
import analysis

class Separation(unittest.TestCase):
    def test_point_distance(self):
        self.assertAlmostEqual(analysis.separation(50,[66,80]),16)
        self.assertAlmostEqual(analysis.separation(72,[66,80]),0)
        self.assertAlmostEqual(analysis.separation(95,[66,80]),15)
        self.assertAlmostEqual(analysis.separation(66,[66,80]),0)
        self.assertAlmostEqual(analysis.separation(80,[66,80]),0)
    def test_range_distance(self):
        self.assertAlmostEqual(analysis.range_separation((40,50),[66,80]),16)
        self.assertAlmostEqual(analysis.range_separation((63,77),[66,80]),0)
        self.assertAlmostEqual(analysis.range_separation((85,100),[66,80]),5)
        self.assertAlmostEqual(analysis.range_separation((60,85),[66,80]),0)
    def test_stiffness_range(self):
        lo,hi=analysis.stiffness_band(70,2500,(2000,3000))
        self.assertAlmostEqual(lo,70*(2000/2500)**.5,places=4)
        self.assertAlmostEqual(hi,70*(3000/2500)**.5,places=4)

class SoftwareFilter(unittest.TestCase):
    def test_parse_rpm_band(self):
        self.assertEqual(analysis.parse_rpm_band('suivi_rpm_43.28_117.32_hz'),(43.28,117.32))
        self.assertEqual(analysis.parse_rpm_band('suivi_rpm_135.94_371.51_hz'),(135.94,371.51))
        self.assertIsNone(analysis.parse_rpm_band('none'))
        self.assertIsNone(analysis.parse_rpm_band(None))
    def test_coverage_good(self):
        c=analysis.filter_coverage([45,68,193,211],[180,220],(135.94,371.51),45,None)
        self.assertTrue(c['hover_covered'])
        self.assertEqual(c['overlapping'],[193,211])
        self.assertTrue(c['overlap_covered'])
        self.assertIsNone(c['nyquist_ok'])
    def test_coverage_uncovered_hover(self):
        c=analysis.filter_coverage([70],[66,80],(90,150),68,8000)
        self.assertFalse(c['hover_covered'])
        self.assertEqual(c['overlapping'],[70])
        self.assertFalse(c['overlap_covered'])
        self.assertTrue(c['nyquist_ok'])
    def test_coverage_above_nyquist(self):
        c=analysis.filter_coverage([70],[66,80],(43,117),68,200)
        self.assertFalse(c['nyquist_ok'])
    def test_mode_error(self):
        e=analysis.compare_published([71.0],[70.0])
        self.assertAlmostEqual(e[0][2],1/70,places=6)

if __name__=='__main__': unittest.main()
