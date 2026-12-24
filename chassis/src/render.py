import pyvista as pv
pv.start_xvfb() if hasattr(pv,'start_xvfb') else None
pl=pv.Plotter(shape=(2,2),off_screen=True,window_size=(1700,1400))
def add(f,c): pl.add_mesh(pv.read(f),color=c,smooth_shading=False,show_edges=False)
pl.subplot(0,0); add('assemblage.stl','#e8862e'); pl.view_isometric()
b=pv.Box((-53,53,-17.5,17.5,4,29)); pl.add_mesh(b,color='#3355bb')
pl.subplot(0,1); add('assemblage.stl','#e8862e'); pl.add_mesh(b,color='#3355bb'); pl.camera_position=[(-500,-450,-350),(0,0,20),(0,0,1)]
pl.subplot(1,0); add('plateau_1.stl','#999999'); pl.view_isometric()
pl.subplot(1,1); add('plateau_2.stl','#999999'); pl.view_isometric()
pl.screenshot('render.png')
