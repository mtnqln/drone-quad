"""Vibration comparison helpers: hover band separation, PLA+ stiffness range, software filter coverage, published errors."""
import math,re

def separation(freq,band):
    """Distance in Hz from a frequency to the [lo, hi] motor band (0 if inside)."""
    lo,hi=band; return max(0.,lo-freq,freq-hi)

def range_separation(freq_range,band):
    """Smallest distance in Hz between [f_lo, f_hi] and [b_lo, b_hi] (0 if they overlap)."""
    fl,fh=freq_range; bl,bh=band; return max(0.,bl-fh,fl-bh)

def stiffness_band(freq,nominal=2500.,bounds=(2000.,3000.)):
    """Frequency scales as sqrt(E) when stiffness changes uniformly."""
    return freq*math.sqrt(bounds[0]/nominal),freq*math.sqrt(bounds[1]/nominal)

def parse_rpm_band(text):
    """Reads 'suivi_rpm_43.28_117.32_hz' from software.yaml -> (43.28, 117.32), or None."""
    if not isinstance(text,str): return None
    m=re.search(r'(\d+(?:\.\d+)?)_(\d+(?:\.\d+)?)_hz',text)
    return (float(m.group(1)),float(m.group(2))) if m else None

def filter_coverage(modes,hover_band,rpm_band,notch,loop_hz):
    """Compares modes and hover motor band with the software filter settings."""
    h_lo,h_hi=hover_band
    overlapping=[f for f in modes if h_lo<=f<=h_hi]
    hover_cov=bool(rpm_band and rpm_band[0]<=h_lo and rpm_band[1]>=h_hi)
    overlap_cov=bool(rpm_band and all(rpm_band[0]<=f<=rpm_band[1] for f in overlapping)) if overlapping else True
    nyquist_ok=None if not loop_hz else bool(rpm_band and rpm_band[1]<loop_hz/2)
    return dict(overlapping=overlapping,hover_covered=hover_cov,overlap_covered=overlap_cov,notch=notch,rpm_band=rpm_band,loop_hz=loop_hz,nyquist_ok=nyquist_ok)

def compare_published(found,published):
    """Returns [(found_hz, published_hz, relative_error)] for each published mode up to len(found)."""
    return [(f,p,(f-p)/p) for f,p in zip(found,published)]
