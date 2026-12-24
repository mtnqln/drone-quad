"""Small drone for the test bench. Format: chassis/bench/README.md"""
DRONE='petit-drone'
BUILD=[['src/frame.py'],['src/modules.py']]
PLATES={1:1,2:2,3:0}
SLICER=['--brim-width','5']      # wide brim: arm ends are 145 mm from the centre
T='src/test_modules.py'
TESTS={'interf':dict(cmd=[T,'interf'],limits=['clearance.interference_volume']),
       'camera':dict(cmd=[T,'camera'],limits=['clearance.camera_ground']),
       'around':dict(cmd=[T,'reste'],limits=['strength.material_around_module_holes'])}
def design():
    import cadquery as cq, frame as f, modules as m
    from common import Design,Part,Mount,spec
    P=f.P; r=P['R']/f.s2; low=-P['plate_t']-P['rail_h']; guard=2.5; body=f.corps(); S=lambda part,name:spec(DRONE,part,name)
    pairs=lambda x,y:[((s*x,-y),(s*x,y)) for s in(-1,1)]; M=f.M; motor=f.motors.motor(DRONE,spec)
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
        loads=dict(motor_thrust=(12,'N','partage/interfaces/petit-drone/chassis.yaml moteur.poussee_max_verifiee')))
