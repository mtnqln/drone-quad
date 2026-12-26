"""Defect: arms 6 mm wide and 4 mm thick instead of 40 and 5.8, they break at landing."""
from flat import adapter
globals().update(adapter(arm=6,thick=4))
