"""Small drone for the test bench. Format: chassis/bench/README.md"""
DRONE='petit-drone'
BUILD=[['src/frame.py'],['src/modules.py'],['src/motor_test.py']]
PLATES={1:1,2:2,3:0}
SLICER=['--brim-width','5']      # wide brim: arm ends are 145 mm from the centre
T='src/test_modules.py'
TESTS={'interf':dict(cmd=[T,'interf'],limits=['clearance.interference_volume']),
       'camera':dict(cmd=[T,'camera'],limits=['clearance.camera_ground']),
       'around':dict(cmd=[T,'reste'],limits=['strength.material_around_module_holes']),
       'motor_test':dict(cmd=['src/test_motor_print.py'],limits=[])}
def design():
    import math, cadquery as cq, frame as f, modules as m
    from common import Design,Part,Mount,spec
    P=f.P; r=P['R']/f.s2; low=-P['plate_t']-P['rail_h']; guard=2.5; body=f.corps(); S=lambda part,name:spec(DRONE,part,name)
    pairs=lambda x,y:[((s*x,-y),(s*x,y)) for s in(-1,1)]; M=f.M; motor=f.motors.motor(DRONE,spec)
    foot=P['foot_x']/f.s2; seats=[(x,y,0) for x in(-r,r) for y in(-r,r)]; t=P['plate_t']
    structure=dict(parts=['body'],size=6.,motor_part='body',motors=seats,motor_ring=(M['shaft']/2,max(max(q) for q in M['patterns'])/2+1.5),
        foot_part='body',feet=[(x,y,-P['foot_h'],4) for x in(-foot,foot) for y in(-foot,foot)],
        carried=dict(stack=dict(part='body',z=0,at=f.FC,ring=(1.7,2.9),centre=(0,0,13)),
            battery=dict(part='body',z=0,at=[(0,0)],size=(20,40),centre=(0,0,low-15)),      # hangs on its strap
            centre=dict(part='body',z=0,at=f.ETAGE,ring=(1.7,2.9),centre=(0,0,43)),
            front=dict(part='body',z=-t,at=[p for p in f.BORD if p[0]>0],size=(12,10),centre=(m.CAM['pivot_x'],0,-t-m.CAM['pivot_z']))),
        centre_with_front=150,                # modules.front_max_mass in limits.yaml
        clamps=[dict(name='upper deck screws, head 5.5 mm',part='body',z=-P['arm_h'],at=f.ETAGE,screw=3,head=5.5,limit='assembly.frame_screw_torque'),
            dict(name=f'motor screws, head {M["head"]} mm',part='body',z=-P['seat_t'],at=[(x+h*math.cos(c),y+h*math.sin(c)) for x,y,_ in seats for q in M['patterns'] for k in range(4) for h,c in[(q[k%2]/2,math.atan2(y,x)-math.radians(45+90*k))]],screw=M['screw'],head=M['head'],torque=M['torque'],limit='assembly.motor_screw_torque')])
    return Design(
        parts=dict(body=Part(body,[f.drone(body)]),guard=Part(f.protection(),f.monte_protections())),
        modules=dict(camera_base=Part(m.cam_socle(),[m.monte_socle()]),camera_cradle=Part(m.cam_berceau(),[m.monte_cam(m.cam_berceau())]),deck=Part(m.etage(),[m.monte_etage()])),
        mounts=[Mount('body',pairs(*f.ETAGE[-1])+pairs(*f.BORD[-1]),3.4)],
        motors=[(x,y,guard) for x in(-r,r) for y in(-r,r)], motor_height=M['prop']-1, propeller_z=(guard+M['prop']-1,guard+M['prop']+9), motor=dict(diameter=motor['diameter'],pattern=motor['pattern'],screw=M['screw'],head=M['head']),
        motor_screws=[(M['lengths'][0],P['seat_t']+guard),(M['lengths'][1],P['seat_t'])], propeller=S('electronique','helice.diametre')[0],
        battery=lambda l,w,h:cq.Workplane('XY').box(l,w,h,centered=(True,True,False)).translate((0,0,low-h)),
        stack=(0,0,0), front_module_x=m.CAM['pivot_x'], thrust=motor['thrust'],
        masses=dict(motors=(4*motor['mass'][0],motor['mass'][1]),propellers=S('electronique','helice.masse_totale'),esc=S('electronique','esc.masse_totale'),
            boards_and_wires=S('electronique','divers.masse_cablage_et_cartes'),screws=S('chassis','masse.visserie')),
        loads=dict(motor_thrust=(12,'N','partage/interfaces/petit-drone/chassis.yaml moteur.poussee_max_verifiee')),structure=structure)
