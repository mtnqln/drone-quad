"""Modules d'exemple sur l'interface MOD (voir frame.py). Chaque piece est dessinee dans son sens d'impression, z=0 sur le lit."""
import cadquery as cq, math
from frame import MOD,MOD_PTS,PI,FC,P,exp
E,B=MOD['e']/2,MOD['bord']
CAM=dict(pivot_x=91.5,pivot_z=9.0,ear_y=16.8,recul=7.0,trous=(21.0,12.5),axe=8.25)  # axe: hauteur du pivot au-dessus du bas de la carte camera
JET=[(sx*43,sy*29) for sx in(-1,1) for sy in(-1,1)]  # Jetson Orin Nano devkit: 86x58 releve sur plan NVIDIA, non cote
def box(x0,x1,y0,y1,h): return cq.Workplane('XY').box(x1-x0,y1-y0,h,centered=False).translate((x0,y0,0))
def cam_socle():
    """Pose sur une plaque, bord avant (ou tout autre cote par rotation de 90 deg). Deux pattes, une barre, deux oreilles."""
    c=CAM; w=box(80,86,-E-5,E+5,4)
    for s in(-1,1): w=w.union(box(B-5,86,*sorted((s*(E-5),s*(E+5))),4))
    w=w.edges('|Z and >X').chamfer(6)   # s'ecarte du disque d'helice
    for s in(-1,1):
        y=(c['ear_y'],c['ear_y']+4) if s>0 else (-c['ear_y']-4,-c['ear_y'])
        ear=box(80,c['pivot_x']+4.5,*y,c['pivot_z']+4.5).edges('|Y and >Z').fillet(4)
        w=w.union(ear)
    w=w.cut(cq.Workplane('XY').pushPoints([(B,-E),(B,E)]).circle(MOD['d']/2).extrude(20))
    return w.cut(cq.Workplane('XZ').center(c['pivot_x'],c['pivot_z']).circle(1.7).extrude(60,both=True))
def cam_berceau():
    """Face avant sur le lit. X=largeur, Y=hauteur (0=pivot). La nappe sort au-dessus, a l'arriere."""
    c=CAM; a,b=c['trous']; y0=2-c['axe']
    w=box(-16.5,16.5,-10,9.4,3)
    for s in(-1,1):
        x=(13.3,16.5) if s>0 else (-16.5,-13.3)
        w=w.union(box(*x,-4.5,4.5,c['recul']+4.5).edges('|X and >Z').fillet(4))
    w=w.cut(cq.Workplane('XY').pushPoints([(s*a/2,y) for s in(-1,1) for y in(y0,y0+b)]).circle(1.1).extrude(9))
    w=w.cut(cq.Workplane('XY').rect(14,12).extrude(9).edges('|Z').fillet(2))
    return w.cut(cq.Workplane('YZ').center(0,c['recul']).circle(1.7).extrude(60,both=True))
def etage():
    """Plateau en X sur 4 colonnes M3 (carre 70x70): Pi 58x49, Jetson 86x58, FC 30.5. Cables par les 4 cotes ouverts."""
    w=box(-9,9,-9,9,4)
    for sx in(-1,1):
        for sy in(-1,1):
            f=lambda p:(sx*p[0],sy*p[1])
            for p,q,l in(((0,0),(E,E),10),((29,24.5),(E,E),9),((43,29),(E,E),9),((29,24.5),(43,29),9)):
                w=w.union(barre(f(p),f(q),l,4))
    for pts,d in((MOD_PTS[:4],MOD['d']),(PI,3.0),(JET,3.0),(FC,3.4)):
        w=w.cut(cq.Workplane('XY').pushPoints(pts).circle(d/2).extrude(20))
    return w
def barre(p,q,l,h):
    v=cq.Vector(q[0]-p[0],q[1]-p[1])
    return cq.Workplane('XY').slot2D(v.Length+l,l).extrude(h).rotate((0,0,0),(0,0,1),math.degrees(math.atan2(v.y,v.x))).translate(((p[0]+q[0])/2,(p[1]+q[1])/2,0))
def monte_socle(): return cam_socle().translate((0,0,P['plate_t']))
def monte_cam(o,tilt=0):
    """Passe du repere berceau (largeur, hauteur, vers l'arriere) au drone; tilt>0 = vers le bas."""
    c=CAM; o=o.translate((0,0,-c['recul'])).rotate((0,0,0),(0,0,1),-90).rotate((0,0,0),(0,1,0),-90)
    return o.rotate((0,0,0),(0,1,0),tilt).translate((c['pivot_x'],0,P['plate_t']+c['pivot_z']))
if __name__=='__main__':
    for n,o in dict(mod_cam_socle=cam_socle(),mod_cam_berceau=cam_berceau(),mod_etage=etage()).items():
        v=o.val(); b=v.BoundingBox()
        print(n,'solids',o.solids().size(),'valid',v.isValid(),'g plein %.1f'%(v.Volume()*1.24e-3),[round(q,1) for q in(b.xmin,b.xmax,b.ymin,b.ymax,b.zmin,b.zmax)])
        exp(o,n+'.stl'); cq.exporters.export(o,n+'.step')
    exp(cq.Workplane(obj=cq.Compound.makeCompound([etage().translate((70,60,0)).val(),cam_socle().translate((65,60,0)).val(),cam_berceau().translate((70,125,0)).val()])),'plateau_3.stl')
    v=cq.Compound.makeCompound([o.val() for o in(monte_socle(),monte_cam(cam_berceau(),10),etage().translate((0,0,2*P['plate_t']+P['arm_h']+30)))]+
        [cq.Workplane('XY',origin=(x,y,2*P['plate_t']+P['arm_h'])).circle(2.75).extrude(30).val() for x,y in MOD_PTS[:4]])
    exp(cq.Workplane(obj=v),'modules_montes.stl')   # pour render.py
