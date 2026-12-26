"""Defect: 229 mm wide, larger than the printer bed."""
from flat import adapter
globals().update(adapter(motor=[100,100],arm=40,thick=8))
