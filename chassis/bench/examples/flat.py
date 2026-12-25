"""Simple flat frame, one part. good.py passes, each bad_*.py has one defect. Also a short example of an adapter.
As a script, it is the build step: flat.py '{"motor":[80,80]}' writes plateau_1.stl and mods.json."""
import json,math,sys
BASE=dict(motor=[80,80],arm=28,thick=4.0,bay=42,floating=False,hollow=False,thin=False,chosen=[28,[16,19]],blocked=False,camera=18.0)      # motor: positions, chosen: diameter and hole pattern
POST,HOLE=18.0,3.4      # height of the 4 screw columns, module holes
POSTS=[(x,y) for x in(-35,35) for y in(-35,35)]
def frame(c):
    import cadquery as cq
    X,Y=c['motor']; T=c['thick']; w=cq.Workplane('XY').rect(90,90).extrude(T)
    for s in(-1,1):
        bar=cq.Workplane('XY').rect(2*math.hypot(X,Y),c['arm']).extrude(T).rotate((0,0,0),(0,0,1),s*math.degrees(math.atan2(Y,X))); w=w.union(bar)
        w=w.union(cq.Workplane('XY').box(50,2.4,10,centered=(True,True,False)).translate((0,s*(c['bay']/2+1.2),T)))      # walls of the battery bay
    w=w.union(cq.Workplane('XY').pushPoints([(x,y) for x in(-X,X) for y in(-Y,Y)]).circle(14.5).extrude(T)).union(cq.Workplane('XY').pushPoints(POSTS).circle(10).extrude(POST))
    w=w.cut(cq.Workplane('XY').pushPoints(POSTS).circle(HOLE/2).extrude(POST))
    for x in(-X,X):
        for y in(-Y,Y):
            for r in(8,9.5):
                for a in(0,180) if r==9.5 else (0,90,180,270): 
                    if not(c['blocked'] and x>0 and y>0 and a==90): w=w.cut(cq.Workplane('XY').center(x+r*math.cos(math.radians(a)),y+r*math.sin(math.radians(a))).circle(1.75).extrude(T))
    if c['floating']: w=w.union(cq.Workplane('XY',origin=(0,38,12)).rect(7,7).extrude(3))
    if c['thin']: w=w.union(cq.Workplane('XY',origin=(0,42,T)).rect(30,.3).extrude(8))
    return w
def adapter(**change):
    """All the names that an adapter must define."""
    c=BASE|change; X,Y=c['motor']; T=c['thick']
    def design():
        import cadquery as cq
        from common import Design,Part,Mount
        f=frame(c); seats=[(x,y,T) for x in(-X,X) for y in(-Y,Y)]; on=dict(part='frame',ring=(HOLE/2,2.9))
        structure=dict(parts=['frame'],size=6.,motor_part='frame',motors=seats,motor_ring=(4.5,11),foot_part='frame',feet=[(x,y,0,5) for x,y,_ in seats],
            carried=dict(stack=dict(on,z=0,at=POSTS,centre=(0,0,-13)),battery=dict(part='frame',z=T,at=[(0,0)],size=(72,36),centre=(0,0,T+15)),
                centre=dict(on,z=POST,at=POSTS,centre=(0,0,POST+10)),front=dict(part='frame',z=POST,at=POSTS[2:],size=(12,12),centre=(95,0,POST+10))),
            centre_with_front=150,clamps=[dict(name='post screws',part='frame',z=POST,at=POSTS,screw=3,head=5.5,limit='assembly.frame_screw_torque'),
                dict(name='motor screws',part='frame',z=0,at=[(x+a,y+b) for x,y,_ in seats for a,b in((8,0),(-8,0),(0,8),(0,-8))],screw=3,head=5.5,limit='assembly.motor_screw_torque')])
        return Design(parts=dict(frame=Part(f,[f])),modules={},mounts=[Mount('frame',[((x,-35),(x,35)) for x in(-35,35)],HOLE)],
            motors=seats,motor_height=16,propeller_z=(T+16,T+26),motor_screws=[(T+3.5,T)],motor=dict(diameter=c['chosen'][0],pattern=c['chosen'][1],screw=3,head=5.5),propeller=127,
            battery=lambda l,w,h:cq.Workplane('XY').box(l,w,h,centered=(True,True,False)).translate((0,0,T)),
            camera_z_min=c['camera'],stack=(0,0,-27),front_module_x=0,thrust=(500,'example'),masses=dict(components=(200,'example')),columns={1:[(112.5+x,112.5+y,6,POST,HOLE/2) for x,y in POSTS]},
            loads=dict(motor_thrust=(12,'N','example')),structure=structure)
    return dict(DRONE='petit-drone',BUILD=[['flat.py',json.dumps(c)]],PLATES={1:1},design=design)
if __name__=='__main__':
    import cadquery as cq
    c=json.loads(sys.argv[1]); cq.exporters.export(frame(c).translate((112.5,112.5,0)),'plateau_1.stl',tolerance=.02,angularTolerance=.1)
    json.dump({} if c['hollow'] else {1:[(112.5+x,112.5+y,6,POST,HOLE/2) for x,y in POSTS]},open('mods.json','w'))
