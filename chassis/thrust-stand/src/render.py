"""Picture of the stand, for docs/preview.png. Run from build/ after stand.py: python3 ../src/render.py"""
import cadquery as cq
import pyvista as pv
import stand as s

pl = pv.Plotter(shape=(1, 3), off_screen=True, window_size=(2100, 800))
h, seat = s.axis_height(), s.P['col'] / 2 + s.mount()['seat']


def add(o, color, **k):
    cq.exporters.export(o, 'render.stl', tolerance=.05, angularTolerance=.2)
    pl.add_mesh(pv.read('render.stl'), color=color, **k)


def rod(centre, direction, r, height, color, **k):
    pl.add_mesh(pv.Cylinder(center=centre, direction=direction, radius=r, height=height), color=color, **k)


def scene(prop=True):
    add(s.lever(), '#e8862e'); add(s.base(), '#2a9d8f'); add(s.plate_stand(s.plate(s.mount())), '#4477cc')
    rod((seat + 8, 0, h), (1, 0, 0), 14, 16, '#555555')
    if prop:
        rod((seat + 18, 0, h), (1, 0, 0), s.P['prop'] / 2, 2, '#999999', opacity=.3)
    rod((s.P['b'], 0, 47), (0, 0, 1), 1.5, 50, '#222222'); rod((s.P['b'], 0, 23.5), (0, 0, 1), 2.75, 3, '#222222')
    rod((0, 8, s.P['pivot']), (0, 1, 0), 1.5, 50, '#222222')
    pl.add_mesh(pv.Box((50, 250, -100, 100, 0, 22)), color='#cfd3d8'); pl.add_mesh(pv.Box((-90, 270, -130, 130, -18, 0)), color='#caa472')


pl.subplot(0, 0); scene(); pl.camera_position = [(560, -480, 330), (70, 0, 100), (0, 0, 1)]
pl.subplot(0, 1); scene(False); pl.camera_position = [(-230, -260, 250), (10, 0, 110), (0, 0, 1)]
pl.subplot(0, 2); pl.add_mesh(pv.read('plateau_1.stl'), color='#bbbbbb'); pl.camera_position = [(112, -160, 330), (112, 112, 0), (0, 0, 1)]
pl.screenshot('render.png')
