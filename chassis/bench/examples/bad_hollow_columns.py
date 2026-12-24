"""Defect: no solid zone around the screws, as in version 2.0 of the large drone."""
from flat import adapter
globals().update(adapter(hollow=True))
