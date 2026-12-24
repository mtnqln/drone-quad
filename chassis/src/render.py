import pyvista as pv
pl=pv.Plotter(shape=(2,2),off_screen=True,window_size=(1700,1400))
def add(f,c): pl.add_mesh(pv.read(f),color=c,smooth_shading=False,show_edges=False)
b=pv.Box((-53,53,-17.5,17.5,4,29))
def drone(): add('assemblage.stl','#e8862e'); add('modules_montes.stl','#2a9d8f'); pl.add_mesh(b,color='#3355bb')
pl.subplot(0,0); drone(); pl.view_isometric(); pl.camera.zoom(1.3)
pl.subplot(0,1); drone(); pl.camera_position=[(520,-330,150),(20,0,35),(0,0,1)]
pl.subplot(1,0); add('plateau_1.stl','#999999'); pl.view_isometric()
pl.subplot(1,1); add('plateau_3.stl','#2a9d8f'); pl.view_isometric()
pl.screenshot('render.png')
