"""Simple flat frame, one part. good.py passes, each bad_*.py has one defect. Also a short example of an adapter.
As a script, it is the build step: flat.py '{"motor":[80,80]}' writes plateau_1.stl and mods.json."""
import json,math,sys
BASE=dict(motor=[80,80],bay=42,floating=False,hollow=False,thin=False,chosen=[28,[16,19]],blocked=False)      # motor: positions, chosen: diameter and hole pattern
T,POST,HOLE=4.0,18.0,3.4      # plate thickness, height of the 4 screw columns, module holes
POSTS=[(x,y) for x in(-35,35) for y in(-35,35)]
def frame(c):
    import cadquery as cq
    X,Y=c['motor']; w=cq.Workplane('XY').rect(90,90).extrude(T)
    for s in(-1,1):
        bar=cq.Workplane('XY').rect(2*math.hypot(X,Y),20).extrude(T).rotate((0,0,0),(0,0,1),s*math.degrees(math.atan2(Y,X))); w=w.union(bar)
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
    c=BASE|change; X,Y=c['motor']
    def design():
        import cadquery as cq
        from common import Design,Part,Mount
        f=frame(c)
        return Design(parts=dict(frame=Part(f,[f])),modules={},mounts=[Mount('frame',[((x,-35),(x,35)) for x in(-35,35)],HOLE)],
            motors=[(x,y,T) for x in(-X,X) for y in(-Y,Y)],motor_height=16,propeller_z=(20,30),motor_screws=[(7.5,T)],motor=dict(diameter=c['chosen'][0],pattern=c['chosen'][1],screw=3,head=5.5),propeller=127,
            battery=lambda l,w,h:cq.Workplane('XY').box(l,w,h,centered=(True,True,False)).translate((0,0,T)),
            stack=(0,0,-27),front_module_x=0,thrust=(500,'example'),masses=dict(components=(200,'example')),columns={1:[(112.5+x,112.5+y,6,POST,HOLE/2) for x,y in POSTS]})
    return dict(DRONE='petit-drone',BUILD=[['flat.py',json.dumps(c)]],PLATES={1:1},design=design)
if __name__=='__main__':
    import cadquery as cq
    c=json.loads(sys.argv[1]); cq.exporters.export(frame(c).translate((112.5,112.5,0)),'plateau_1.stl',tolerance=.02,angularTolerance=.1)
    json.dump({} if c['hollow'] else {1:[(112.5+x,112.5+y,6,POST,HOLE/2) for x,y in POSTS]},open('mods.json','w'))
