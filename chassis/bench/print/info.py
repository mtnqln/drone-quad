"""Print time and filament from the gcode of PrusaSlicer, and an estimate of the risk of lifting corners.
The time and filament patterns come from build/gcode_info.py, a draft of another agent."""
import re,numpy as np
from scipy.spatial import ConvexHull
from walls import outline
UNITS=dict(d=86400,h=3600,m=60,s=1)

def setting(text,key):
    """Value of a '; key = value' comment of the gcode, or None."""
    m=re.search(rf'^; {re.escape(key)} = (.+)$',text,re.M); return m and m[1].strip()
def time_and_mass(text):
    """(seconds, grams), None for what the gcode does not say."""
    t=setting(text,'estimated printing time (normal mode)'); g=setting(text,'total filament used [g]')
    p=re.findall(r'(\d+)\s*([dhms])',t or '')
    return (sum(int(n)*UNITS[u] for n,u in p) if p else None),(float(g) if g else None)

# Thresholds of the score: rough choices, not limits. Never a reason to reject.
LONG,SHARP,SMALL,NARROW=150,60,500,5    # mm, deg, mm2, mm of brim
def lifting(mesh,brim):
    """Score from 0 to 4, one point for each risk factor, and the factors."""
    a,b,n=outline(mesh,mesh.bounds[0,2]+.1)
    area=float((((a+b)/2*n).sum(1)*np.linalg.norm(b-a,axis=1)).sum()/2)
    p=np.vstack([a,b]); h=p[ConvexHull(p).vertices]
    length=float(np.linalg.norm(h[:,None]-h[None],axis=2).max())
    e=np.roll(h,-1,0)-h; e=e[np.linalg.norm(e,axis=1)>.01]; f=np.roll(e,-1,0)
    turn=np.degrees(np.arctan2(e[:,0]*f[:,1]-e[:,1]*f[:,0],(e*f).sum(1))); sharp=int((turn>=SHARP).sum())
    score=(length>=LONG)+(sharp>0)+(area<SMALL)+(brim<NARROW)
    return int(score),dict(length=length,area=area,sharp=sharp,brim=brim)
