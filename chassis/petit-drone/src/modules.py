"""Modules du petit drone. Chaque piece est dessinee dans son sens d'impression, z=0 sur le lit; monte_* passe au repere drone."""
import cadquery as cq, math
from frame import ETAGE,PI,ZERO,FC,P,exp,comp,trous
CAM=dict(pivot_x=95.0,pivot_z=9.0,ear_y=16.8,recul=7.0,trous=(21.0,12.5),axe=8.25,ep=4.0)   # berceau identique au grand drone
ET=dict(t=3.0,col=30.0)                                                                       # etage: epaisseur, entretoises
def box(x0,x1,y0,y1,h): return cq.Workplane('XY').box(x1-x0,y1-y0,h,centered=False).translate((x0,y0,0))
def barre(p,q,l,h):
    v=cq.Vector(q[0]-p[0],q[1]-p[1])
    return cq.Workplane('XY').slot2D(v.Length+l,l).extrude(h).rotate((0,0,0),(0,0,1),math.degrees(math.atan2(v.y,v.x))).translate(((p[0]+q[0])/2,(p[1]+q[1])/2,0))
def cam_socle():
    """Visse SOUS la plaque aux trous (64,+-20): deux pattes, une barre, deux oreilles (vers le bas une fois monte)."""
    c=CAM; px=c['pivot_x']; w=box(px-13,px-6,-25,25,c['ep'])
    for s in(-1,1):
        w=w.union(box(58,px-6,*sorted((s*15,s*25)),c['ep']))
    w=w.edges('|Z').edges('<X or >X').chamfer(2)
    for s in(-1,1):
        w=w.union(box(px-13,px+4.5,*sorted((s*c['ear_y'],s*(c['ear_y']+4))),c['pivot_z']+4.5).edges('|Y and >Z').fillet(4))
    w=trous(w,[(64,-20),(64,20)],3.4)
    return w.cut(cq.Workplane('XZ').center(px,c['pivot_z']).circle(1.7).extrude(60,both=True))
def cam_berceau():
    """Copie du grand drone. Face avant sur le lit. X=largeur, Y=hauteur (0=pivot). La nappe sort au-dessus, a l'arriere."""
    c=CAM; a,b=c['trous']; y0=2-c['axe']
    w=box(-16.5,16.5,-10,9.4,3)
    for s in(-1,1): w=w.union(box(*sorted((s*13.3,s*16.5)),-4.5,4.5,c['recul']+4.5).edges('|X and >Z').fillet(4))
    w=w.cut(cq.Workplane('XY').pushPoints([(s*a/2,y) for s in(-1,1) for y in(y0,y0+b)]).circle(1.1).extrude(9))
    w=w.cut(cq.Workplane('XY').rect(14,12).extrude(9).edges('|Z').fillet(2))
    return w.cut(cq.Workplane('YZ').center(0,c['recul']).circle(1.7).extrude(60,both=True))
def etage():
    """X sur 4 entretoises M3 (carre 70x70) et deux traverses: Pi 58x49, Pi Zero 58x23, FC 30.5."""
    w=box(-7,7,-7,7,ET['t'])
    for sx in(-1,1):
        w=w.union(barre((sx*29,-24.5),(sx*29,24.5),9,ET['t']))
        for sy in(-1,1): w=w.union(barre((0,0),(sx*35,sy*35),10,ET['t']))
    for pts,d in((ETAGE,3.4),(PI,3.0),(ZERO,3.0),(FC,3.4)): w=trous(w,pts,d)
    return w
def monte_socle(): return cam_socle().rotate((0,0,0),(1,0,0),180).translate((0,0,-P['plate_t']))
def monte_cam(o,tilt=0):
    """Repere berceau (largeur, hauteur, vers l'arriere) -> drone; tilt>0 = vers le bas."""
    c=CAM; o=o.translate((0,0,-c['recul'])).rotate((0,0,0),(0,0,1),-90).rotate((0,0,0),(0,1,0),-90)
    return o.rotate((0,0,0),(0,1,0),tilt).translate((c['pivot_x'],0,-P['plate_t']-c['pivot_z']))
def monte_etage(): return etage().translate((0,0,ET['col']))
def colonnes(r=2.75): return cq.Workplane('XY').pushPoints(ETAGE).circle(r).extrude(ET['col'])
if __name__=='__main__':
    M=dict(mod_cam_socle=cam_socle(),mod_cam_berceau=cam_berceau(),mod_etage=etage())
    for n,o in M.items():
        v=o.val(); b=v.BoundingBox()
        print(n,'solids',o.solids().size(),'valid',v.isValid(),'g plein %.1f'%(v.Volume()*1.24e-3),[round(q,1) for q in(b.xmin,b.xmax,b.ymin,b.ymax,b.zmin,b.zmax)])
        exp(o,n+'.stl'); cq.exporters.export(o,n+'.step')
    exp(comp([M['mod_etage'].translate((90,112.5,0)),M['mod_cam_socle'].translate((85,112.5,0)),M['mod_cam_berceau'].translate((90,175,0))]),'plateau_3.stl')
    exp(comp([monte_socle(),monte_cam(cam_berceau(),0),monte_etage(),colonnes()]),'modules_montes.stl')   # pour render.py
