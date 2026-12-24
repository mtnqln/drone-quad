"""Slices one plate, then checks its gcode. Usage: test_plate.py NUMBER [PrusaSlicer options]"""
import subprocess,sys
from common import BENCH
common=BENCH.parent/'commun'
subprocess.run([sys.executable,'-B',common/'slice.py',sys.argv[1],'--',*sys.argv[2:]],check=True)
sys.exit(subprocess.run([sys.executable,'-B',common/'test_gcode.py',f'plateau_{sys.argv[1]}.gcode']).returncode)
