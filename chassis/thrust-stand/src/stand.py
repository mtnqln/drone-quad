"""Thrust stand: an L-shaped lever turns the horizontal thrust of a motor into the same force on a kitchen scale.
Source of truth of the shape: dictionary P. Run from build/:  python3 ../src/stand.py [--mount DRONE/FAMILY]
  plateau_1: lever, base and motor plate. plateau_2: the motor plate alone, for another hole pattern.
Position in the stand: x to the front (direction of the thrust), z up, z=0 on the board, lever in the plane y=0. Millimetres."""
import argparse, json, math, sys
from pathlib import Path
import cadquery as cq
sys.path.insert(0, str(Path(__file__).resolve().parents[2] / 'commun'))
import motors

P = dict(
    a=150., b=150.,            # pivot to motor axis, pivot to foot: same length, so the scale shows the thrust
    pivot=46.,                 # height of the pivot
    t=9., col=16., leg=14.,   # lever: thickness (y), depth of the column (x), depth of the leg (z)
    top=21.,                   # the column stops this far below the motor axis: free air behind the motor
    hub_r=7., hub_y=17.,       # hub of the pivot, from -t/2 to hub_y
    heel=25., stop_gap=2.5,    # tail of the lever, and its gap above the back wall: stops a backward swing
    bolt=3.3, screw=3.4, gap=.5,
    nut_w=5.8, nut_t=2.9, nut_r=3.3,       # slot of an M3 nut: across flats, thickness, half of the corners
    plate_t=7., plate_w=20., plate_low=57., plate_screws=(28., 50.), plate_bore=2.5,      # tongue of the motor plate
    vent=5., vent_r=11.5,
    post_t=4.5, floor=4., x0=-40., x1=22., width=54., wall=4., wood=4.5, wood_x=(-33., 15.), wood_y=21.,
    prop=254., mount='petit-drone/22xx')
BED = 225.
SLICER = ['--brim-width', '5', '--layer-height', '0.28', '--top-solid-layers', '4', '--bottom-solid-layers', '4']     # over n3pro_plaplus.ini: 0.28 saves an hour


def mount(name=None):
    drone, _, fam = (name or P['mount']).partition('/')
    table = motors.table()
    if fam not in table.get(drone, {}):
        raise ValueError(f'unknown mount {name!r}, choices: ' + ', '.join(f'{d}/{f}' for d in table for f in table[d]))
    return table[drone][fam]['mount']


def box(x0, x1, y0, y1, z0, z1):
    return cq.Workplane('XY').box(x1 - x0, y1 - y0, z1 - z0, centered=False).translate((x0, y0, z0))


def drop(d, length):
    """Hole along z from 0 to length, with a roof at 45 degrees towards +y: prints lying down without support."""
    r = d / 2
    k = r / math.sqrt(2)
    return cq.Workplane('XY').circle(r).extrude(length).union(cq.Workplane('XY').polyline([(-k, k), (k, k), (0, r * math.sqrt(2))]).close().extrude(length))


def axis_height():
    return P['pivot'] + P['a']


def screw_heights():
    return [axis_height() - s for s in P['plate_screws']]


def lever():
    p = P
    h, t, z = p['t'] / 2, p['t'], p['pivot']
    front, leg = p['col'] / 2, p['leg'] / 2
    o = box(-front, front, -h, h, z - leg, axis_height() - p['top']).union(box(-p['heel'], p['b'] + leg, -h, h, z - leg, z + leg))
    o = o.union(cq.Workplane('XZ', origin=(0, h, 0)).polyline([(front, z + leg), (front + 12, z + leg), (front, z + leg + 12)]).close().extrude(t))
    o = o.union(cq.Workplane('XZ', origin=(0, p['hub_y'], 0)).center(0, z).circle(p['hub_r']).extrude(p['hub_y'] + h))
    o = o.cut(cq.Workplane('XZ', origin=(0, p['hub_y'] + 1, 0)).center(0, z).circle(p['bolt'] / 2).extrude(p['hub_y'] + h + 2))
    # foot: vertical screw and its nut
    o = o.cut(drop(p['screw'], p['leg'] + 2).translate((p['b'], 0, z - leg - 1)))
    o = o.cut(box(p['b'] - p['nut_w'] / 2, p['b'] + p['nut_w'] / 2, -p['nut_r'], h + 1, z - p['nut_t'] / 2, z + p['nut_t'] / 2))
    # motor plate: two screws along x and their nuts
    along_x = drop(p['screw'], 11).rotate((0, 0, 0), (0, 1, 0), 90)       # z -> x, roof still towards +y
    for s in screw_heights():
        o = o.cut(along_x.translate((front - 10, 0, s)))
        o = o.cut(box(front - 4 - p['nut_t'], front - 4, -p['nut_r'], h + 1, s - p['nut_w'] / 2, s + p['nut_w'] / 2))
    return o


def slots(m):
    """[(x, y, length, angle)] of the motor holes in the plate: first distance of the patterns across, second one along the tongue."""
    out = []
    for k, ang in ((0, 0), (1, 90)):
        d = [pat[k] / 2 for pat in m['patterns']]
        c, l = (min(d) + max(d)) / 2, max(d) - min(d)
        out += [(s * c * (k == 0), s * c * (k == 1), l, ang) for s in (1, -1)]
    return out


def pad_radius(m):
    return m['pad'] / 2 + 2


def plate(m):
    """Motor plate as printed: back face on the bed, motor axis at 0,0, tongue towards -y."""
    p = P
    o = cq.Workplane('XY').circle(pad_radius(m)).extrude(m['seat'])
    step = m['pad'] / 2 + 1       # the thick tongue starts outside the motor
    o = o.union(box(-p['plate_w'] / 2, p['plate_w'] / 2, -p['plate_low'], -8, 0, m['seat']).cut(cq.Workplane('XY').circle(8).extrude(m['seat'])))
    o = o.union(box(-p['plate_w'] / 2, p['plate_w'] / 2, -p['plate_low'], 0, 0, p['plate_t']).cut(cq.Workplane('XY').circle(step).extrude(p['plate_t'])))
    o = o.cut(cq.Workplane('XY').circle(m['shaft'] / 2).extrude(m['seat']))
    for x, y, l, ang in slots(m):
        hole = cq.Workplane('XY').circle(m['hole'] / 2).extrude(m['seat']) if l < .01 else cq.Workplane('XY').slot2D(l + m['hole'], m['hole'], ang).extrude(m['seat'])
        o = o.cut(hole.translate((x, y, 0)))
    k = p['vent_r'] / math.sqrt(2)
    o = o.cut(cq.Workplane('XY').pushPoints([(k, k), (-k, k), (k, -k), (-k, -k)]).circle(p['vent'] / 2).extrude(m['seat']))
    for s in p['plate_screws']:
        o = o.cut(cq.Workplane('XY').center(0, -s).circle(p['screw'] / 2).extrude(p['plate_t']))
        o = o.cut(cq.Workplane('XY', origin=(0, -s, p['plate_t'] - p['plate_bore'])).circle(3.1).extrude(p['plate_bore'] + 1))
    return o


def centre_y():
    return (P['hub_y'] - P['t'] / 2) / 2


def wood_screws():
    return [(x, centre_y() + s * P['wood_y']) for x in P['wood_x'] for s in (-1, 1)]


def posts_y():
    """Inner faces of the two posts."""
    return -P['t'] / 2 - P['gap'], P['hub_y'] + P['gap']


def base():
    p = P
    z, c, (y0, y1) = p['pivot'], centre_y(), posts_y()
    wall = z - p['leg'] / 2 - p['stop_gap']
    o = box(p['x0'], p['x1'], c - p['width'] / 2, c + p['width'] / 2, 0, p['floor']).edges('|Z').fillet(5)
    side = cq.Workplane('XZ').polyline([(-p['heel'], 0), (19, 0), (19, 6), (8, 22), (7, z + 7), (-7, z + 7), (-p['heel'], wall)]).close().extrude(p['post_t'])      # from y=0 to -post_t
    for y in (y0, y1 + p['post_t']):
        o = o.union(side.translate((0, y, 0)))
    o = o.union(box(-p['heel'], -p['heel'] + p['wall'], y0 - 1, y1 + 1, 0, wall))
    o = o.cut(box(-16, 0, y0 + 2, y1 - 2, -1, p['floor'] + 1))
    o = o.cut(drop(p['bolt'], 80).rotate((0, 0, 0), (1, 0, 0), 90).translate((0, y1 + 30, z)))      # z -> -y, roof towards +z
    return o.cut(cq.Workplane('XY').pushPoints(wood_screws()).circle(p['wood'] / 2).extrude(p['floor']))


# print position <-> position in the stand
def lever_print(o):
    return o.translate((0, P['t'] / 2, -P['pivot'])).rotate((0, 0, 0), (1, 0, 0), 90)


def plate_stand(o):
    """Print x,y,z become y,z,x of the stand."""
    return o.rotate((0, 0, 0), (1, 1, 1), 120).translate((P['col'] / 2, 0, axis_height()))


def parts(name=None):
    """Printed parts, in print position at their own origin."""
    return dict(lever=lever_print(lever()), base=base(), motor_plate=plate(mount(name)))


PLACE = dict(lever=(40, 180, 0), base=(120, 90, 0), motor_plate=(180, 143, 0))       # on the bed of plate 1


def solid_zones(m):
    """[[x, y, radius, height, (hole radius)]] printed full of plastic, for each part in print position."""
    p = P
    z = [[0, 0, p['hub_r'], p['t'] / 2 + p['hub_y'], p['bolt'] / 2], [p['b'], 0, 6, p['t']]]
    z += [[p['col'] / 2 - 5, -(s - p['pivot']), 6, p['t']] for s in screw_heights()]
    return dict(lever=z, base=[], motor_plate=[[0, 0, 14, m['seat']]] + [[0, -s, 5.5, p['plate_t']] for s in p['plate_screws']])


def build(name=None):
    m, o = mount(name), parts(name)
    zones, mods = solid_zones(m), {}
    for i, names in {1: list(o), 2: ['motor_plate']}.items():
        at = PLACE if i == 1 else {'motor_plate': (BED / 2, BED / 2 + 20, 0)}
        whole = cq.Compound.makeCompound([o[n].translate(at[n]).val() for n in names])
        cq.exporters.export(cq.Workplane(obj=whole), f'plateau_{i}.stl', tolerance=.02, angularTolerance=.1)
        mods[i] = [[x + at[n][0], y + at[n][1], *r] for n in names for x, y, *r in zones[n]]
    Path('mods.json').write_text(json.dumps(mods))
    for n, s in o.items():
        cq.exporters.export(s, f'{n}.step')
    placed = cq.Compound.makeCompound([v for s in (lever(), base(), plate_stand(o['motor_plate'])) for v in s.vals()])
    cq.exporters.export(cq.Workplane(obj=placed), 'stand.step')
    cq.exporters.export(cq.Workplane(obj=placed), 'stand.stl')


if __name__ == '__main__':
    q = argparse.ArgumentParser()
    q.add_argument('--mount', default=P['mount'], help='DRONE/FAMILY of chassis/motors/mounts.yaml')
    build(q.parse_args().mount)
