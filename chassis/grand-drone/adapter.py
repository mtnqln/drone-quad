"""Large drone for the test bench. Format: chassis/bench/README.md"""
DRONE='grand-drone'
BUILD=[['src/frame.py'],['src/modules.py']]
PLATES={1:1,2:1,3:0}
T='src/test_modules.py'
TESTS={'interf':dict(cmd=[T,'interf'],limits=['clearance.interference_volume']),
       'camera':dict(cmd=[T,'camera'],limits=['clearance.camera_ground']),
       'around':dict(cmd=[T,'reste'],limits=['strength.material_around_module_holes']),
       'stack':dict(cmd=[T,'pile'],limits=[])}
def design():
    import math, cadquery as cq, frame as f, modules as m
    from common import Design,Part,Mount,spec
    P=f.P; t=P['plate_t']; zt=t+P['arm_h']; r=P['R']/f.s2; e,b=f.MOD['e']/2,f.MOD['bord']
    pairs=[((s*e,-e),(s*e,e)) for s in(-1,1)]+[((s*b,-e),(s*b,e)) for s in(-1,1)]+[((-e,s*b),(e,s*b)) for s in(-1,1)]
    arm,bottom,top=f.arm(),f.bottom(),f.top(); S=lambda part,name:spec(DRONE,part,name)
    M=f.M; motor=f.motors.motor(DRONE,spec)
    bolt=[(x*math.cos(q)-y*math.sin(q),x*math.sin(q)+y*math.cos(q)) for q in(math.radians(45+90*k) for k in range(4)) for x in P['bolt_r'] for y in(-P['bolt_y'],P['bolt_y'])]
    foot=P['foot_x']/f.s2; seats=[(x,y,zt) for x in(-r,r) for y in(-r,r)]; hole=f.MOD['d']/2
    structure=dict(parts=['arm','bottom','top'],size=5.,motor_part='arm',motors=seats,motor_ring=(M['shaft']/2,max(max(q) for q in M['patterns'])/2+1.5),
        foot_part='arm',feet=[(x,y,zt-P['foot_h'],5) for x in(-foot,foot) for y in(-foot,foot)],
        joints=[(plate,'arm',x,y,z,P['bolt_d']/2,3.5) for plate,z in(('bottom',t),('top',zt)) for x,y in bolt],
        carried=dict(stack=dict(part='top',z=zt+t,at=f.FC,ring=(1.7,2.9),centre=(0,0,zt+t+13)),
            battery=dict(part='bottom',z=t,at=[(0,0)],size=(106,35),centre=(0,0,t+15)),
            centre=dict(part='top',z=zt+t,at=f.MOD_PTS[:4],ring=(hole,2.9),centre=(0,0,zt+t+44)),
            front=dict(part='bottom',z=t,at=[(b,-e),(b,e)],size=(10,10),centre=(100,0,t+m.CAM['pivot_z']))),
        centre_with_front=275-1.64*150,       # COMPTE_RENDU.md, combined load
        clamps=[dict(name='arm bolts, washer 7 mm',part='top',z=zt+t,at=bolt,screw=3,head=7,limit='assembly.frame_screw_torque'),
            dict(name=f'motor screws, head {M["head"]} mm',part='arm',z=zt-P['seat_t'],at=[(x+h*math.cos(c),y+h*math.sin(c)) for x,y,_ in seats for q in M['patterns'] for k in range(4) for h,c in[(q[k%2]/2,math.atan2(y,x)-math.radians(45+90*k))]],screw=M['screw'],head=M['head'],torque=M['torque'],limit='assembly.motor_screw_torque')])
    return Design(
        parts=dict(arm=Part(arm,[f.assembly_arm(arm,q) for q in range(4)]),bottom=Part(bottom,[bottom]),top=Part(top,[top.translate((0,0,zt))]),
            spacer=Part(f.spacer(),[])),            # only under a Pi or an Uno
        modules=dict(camera_base=Part(m.cam_socle(),[m.monte_socle()]),camera_cradle=Part(m.cam_berceau(),[m.monte_cam(m.cam_berceau())]),
            deck=Part(m.etage(),[m.etage().translate((0,0,zt+t+30))])),
        mounts=[Mount('bottom',pairs,f.MOD['d'],2.0),Mount('top',pairs,f.MOD['d'],2.0)],
        motors=[(x,y,zt) for x in(-r,r) for y in(-r,r)], motor_height=M['prop']-1, propeller_z=(zt+M['prop']-1,zt+M['prop']+9), motor=dict(diameter=motor['diameter'],pattern=motor['pattern'],screw=M['screw'],head=M['head']),
        motor_screws=[(M['lengths'][0],P['seat_t'])], propeller=S('electronique','helice.diametre')[0],
        battery=lambda l,w,h:cq.Workplane('XY').box(l,w,h,centered=(True,True,False)).translate((0,0,t)),
        stack=(0,0,zt+t), front_module_x=m.CAM['pivot_x'], thrust=motor['thrust'],
        masses=dict(motors=(4*motor['mass'][0],motor['mass'][1]),propellers=S('electronique','helice.masse_totale'),esc=S('electronique','esc.masse_totale'),
            boards_and_wires=S('electronique','divers.masse_cablage_et_cartes'),screws=S('chassis','masse.visserie')),
        loads=dict(motor_thrust=(12,'N','partage/interfaces/chassis.yaml moteur.poussee_max_verifiee')),structure=structure)
