"""Motor mounts and real motors from ../motors/. The version comes from BENCH_VERSION, set by the bench from VERSION in the adapter.
Empty: the published version. As a script: thrust and strength of every motor, compared with the 12 N already verified."""
import os, sys, yaml
from pathlib import Path

CHASSIS = Path(__file__).resolve().parents[1]
MOTORS_DIR = CHASSIS / 'motors'
VOLTS, MARGIN = 11.1, .88      # 3S battery. Margin: derived from the interface thrust margin
G = .00980665                  # N per gram
STATUSES = ('mesure', 'calcule', 'exigence', 'hypothese', 'a_definir')
MOUNT_NUM_FIELDS = ('screw', 'hole', 'head', 'bore', 'pad', 'shaft', 'seat', 'prop', 'torque')
MOUNT_FIELDS = ('patterns', 'lengths', *MOUNT_NUM_FIELDS)
MOTOR_FIELDS = {
    'name', 'drone', 'family', 'order', 'interface', 'diameter', 'pattern', 'mass',
    'prop', 'bench', 'full', 'source', 'status', 'note', 'thread_depth', 'shaft', 'bearings',
}
NULLABLE_FIELDS = ('diameter', 'pattern', 'mass', 'prop', 'thread_depth', 'shaft', 'bearings')
DESIGN_FIELDS = ('diameter', 'pattern', 'mass', 'thrust')


def _is_pos_num(x):
    return isinstance(x, (int, float)) and not isinstance(x, bool) and x > 0


def _read_yaml(path):
    try:
        doc = yaml.safe_load(path.read_text())
    except yaml.YAMLError as exc:
        raise ValueError(f'{path.name}: invalid YAML: {exc}') from exc
    if not isinstance(doc, dict):
        raise ValueError(f'{path.name}: root must be a mapping')
    return doc


def _validate_mount(drone, fam, m, where):
    if not isinstance(m, dict):
        raise ValueError(f'{where}: mount must be a mapping')
    miss = [k for k in MOUNT_FIELDS if k not in m]
    if miss:
        raise ValueError(f'{where}: missing mount field(s): {", ".join(miss)}')
    extra = set(m) - set(MOUNT_FIELDS)
    if extra:
        raise ValueError(f'{where}: unknown mount field(s): {", ".join(sorted(extra))}')
    pats = m['patterns']
    if not isinstance(pats, list) or not pats or not all(isinstance(p, list) and len(p) == 2 and all(_is_pos_num(x) for x in p) for p in pats):
        raise ValueError(f'{where}: invalid patterns (expected non-empty list of [a, b] positive numbers)')
    lens = m['lengths']
    if not isinstance(lens, list) or not lens or not all(_is_pos_num(x) for x in lens):
        raise ValueError(f'{where}: invalid lengths (expected non-empty list of positive numbers)')
    for k in MOUNT_NUM_FIELDS:
        if not _is_pos_num(m[k]):
            raise ValueError(f'{where}: {k} must be a positive number')


def _validate_motor(doc, path, mounts, seen_names):
    where = path.name
    extra = set(doc) - MOTOR_FIELDS
    if extra:
        raise ValueError(f'{where}: unknown field(s): {", ".join(sorted(extra))}')
    for k in ('name', 'drone', 'family', 'source'):
        if k not in doc or not isinstance(doc[k], str) or not doc[k].strip():
            raise ValueError(f'{where}: missing or invalid {k}')
    key = doc['name'].strip().lower()
    if key in seen_names:
        raise ValueError(f'{where}: duplicate motor name {doc["name"]!r}')
    seen_names.add(key)
    drone, fam = doc['drone'], doc['family']
    if drone not in mounts:
        raise ValueError(f'{where}: unknown drone {drone!r}')
    if fam not in mounts[drone]:
        raise ValueError(f'{where}: unknown family {fam!r} for {drone}')
    if 'order' in doc and (not isinstance(doc['order'], int) or isinstance(doc['order'], bool)):
        raise ValueError(f'{where}: order must be an integer')
    if 'interface' in doc and not isinstance(doc['interface'], bool):
        raise ValueError(f'{where}: interface must be a boolean')
    st = doc.get('status', {})
    if not isinstance(st, dict) or not all(isinstance(k, str) and v in STATUSES for k, v in st.items()):
        raise ValueError(f'{where}: status must map fields to one of {", ".join(STATUSES)}')
    for k in NULLABLE_FIELDS:
        if k in doc and doc[k] is None and st.get(k) != 'a_definir':
            raise ValueError(f'{where}: {k} is null without status.{k}: a_definir')
        if st.get(k) == 'a_definir' and k in doc and doc[k] is not None:
            raise ValueError(f'{where}: status.{k} is a_definir but {k} has a value')
    if not doc.get('interface'):
        for k in ('diameter', 'pattern', 'mass'):
            if k not in doc:
                raise ValueError(f'{where}: missing required field {k}')
    if doc.get('diameter') is not None and not _is_pos_num(doc['diameter']):
        raise ValueError(f'{where}: diameter must be a positive number')
    if doc.get('mass') is not None and not _is_pos_num(doc['mass']):
        raise ValueError(f'{where}: mass must be a positive number')
    if doc.get('prop') is not None and not _is_pos_num(doc['prop']):
        raise ValueError(f'{where}: prop must be a positive number')
    pat = doc.get('pattern')
    if pat is not None and (not isinstance(pat, list) or len(pat) != 2 or not all(_is_pos_num(x) for x in pat)):
        raise ValueError(f'{where}: pattern must be [a, b] positive numbers')
    if 'bench' in doc:
        b = doc['bench']
        if not (isinstance(b, list) and len(b) == 4 and _is_pos_num(b[0]) and _is_pos_num(b[1]) and b[1] <= 1 and _is_pos_num(b[2])):
            raise ValueError(f'{where}: bench must be [volts, throttle<=1, grams, propeller]')
    if 'full' in doc:
        f = doc['full']
        if not (isinstance(f, list) and len(f) == 2 and all(_is_pos_num(x) for x in f)):
            raise ValueError(f'{where}: full must be [volts, grams]')


def load(folder=None):
    """Load mounts.yaml and every motor YAML file in folder, preserving mount and motor order."""
    folder = Path(folder or MOTORS_DIR)
    if not folder.is_dir():
        raise ValueError(f'{folder}: motors folder not found')
    mounts_file = folder / 'mounts.yaml'
    if not mounts_file.is_file():
        raise ValueError(f'{mounts_file}: not found')
    mounts = _read_yaml(mounts_file)
    result = {}
    buckets = {}
    for drone, fams in mounts.items():
        if not isinstance(fams, dict) or not fams:
            raise ValueError(f'mounts.yaml: {drone} must map families to mount settings')
        result[drone] = {}
        for fam, m in fams.items():
            _validate_mount(drone, fam, m, f'mounts.yaml:{drone}/{fam}')
            result[drone][fam] = {'mount': m, 'motors': []}
            buckets[(drone, fam)] = []
    seen_names = set()
    for path in sorted(p for p in folder.glob('*.yaml') if p.name != 'mounts.yaml'):
        doc = _read_yaml(path)
        _validate_motor(doc, path, mounts, seen_names)
        entry = {k: v for k, v in doc.items() if k not in ('drone', 'family', 'order')}
        order = doc.get('order')
        buckets[(doc['drone'], doc['family'])].append((order is None, order or 0, path.name, entry))
    for (drone, fam), items in buckets.items():
        items.sort(key=lambda x: x[:3])
        result[drone][fam]['motors'] = [entry for *_, entry in items]
    return result


def table():
    return load(MOTORS_DIR)


def name(drone):
    return os.environ.get('BENCH_VERSION') or next(iter(table()[drone]))


def family(drone, version=None):
    t = table()[drone]
    v = version or name(drone)
    if v not in t:
        raise ValueError(f'{drone}: unknown motor version {v!r}, known: {", ".join(t)}')
    return t[v]


def mount(drone):
    return family(drone)['mount']


def thrust_3s(m):
    """Estimate, grams: nearest row of the maker's table, moved to 11.1 V (thrust follows the square of the voltage), minus the margin."""
    v, throttle, g, _ = m['bench']
    return round(g * (VOLTS / (v * throttle)) ** 2 * MARGIN)


def unmeasured(m):
    """Return [(field, status), ...] for design fields that are not marked mesure."""
    st = m.get('status') or {}
    out = []
    for k in DESIGN_FIELDS:
        if k == 'thrust':
            s = st.get('thrust', 'hypothese' if 'bench' in m else 'a_definir')
        else:
            default = 'a_definir' if not m.get('interface') and m.get(k) is None else 'hypothese'
            s = st.get(k, default)
        if s != 'mesure':
            out.append((k, s))
    return out


def can_accept(m):
    """True only when every required design field of the motor is measured."""
    return not unmeasured(m)


def require_measured(m):
    """Raise ValueError if any required design field of the motor is not measured."""
    bad = unmeasured(m)
    if bad:
        detail = ', '.join(f'{k} ({s})' for k, s in bad)
        raise ValueError(f'{m["name"]}: cannot accept a design with unmeasured values: {detail}')


def motor(drone, spec, m=None):
    """The motor used by the bench: {name, diameter, pattern, mass:(g, status)|None, thrust:(g, status)|None}. spec: function of bench/common.py."""
    active = m is None
    m = m or family(drone)['motors'][0]
    if m.get('interface'):
        S = lambda n: spec(drone, 'electronique', 'moteur.' + n)
        return dict(name=m['name'], diameter=S('diametre')[0], pattern=S('entraxes_fixation')[0], mass=S('masse'), thrust=S('poussee_max'))
    st = m.get('status') or {}
    mass = (m['mass'], st.get('mass', 'hypothese')) if m.get('mass') is not None else None
    thrust = (thrust_3s(m), st.get('thrust', 'hypothese')) if 'bench' in m else None
    if active:
        missing = [k for k, v in (('diameter', m.get('diameter')), ('pattern', m.get('pattern')), ('mass', mass)) if v is None]
        if missing:
            raise ValueError(f'{m["name"]}: cannot accept a design, not verified (a_definir): {", ".join(missing)}')
    return dict(name=m['name'], diameter=m['diameter'], pattern=m['pattern'], mass=mass, thrust=thrust)


def main():
    sys.path.insert(0, str(CHASSIS / 'bench'))
    from common import spec
    print('| Drone | Version | Motor | Mass g | Thrust on 3S, estimate | Most thrust in the maker table | Against the verified 12 N |\n|---|---|---|---|---|---|---|')
    for d, t in table().items():
        known = spec(d, 'chassis', 'moteur.poussee_max_verifiee')[0]
        for v, f in t.items():
            for m in f['motors']:
                r = motor(d, spec, m)
                s = r['thrust']
                full = m.get('full')
                newton = lambda g: f'{g:g} g, {g * G:.1f} N'
                incomplete = r['mass'] is None or r['diameter'] is None or r['pattern'] is None
                over = full and full[1] * G > known
                if incomplete:
                    ok = 'not verified, cannot accept a design'
                elif s and s[0] * G > known:
                    ok = 'too strong even on 3S'
                elif over:
                    ok = f'{"below on 3S, " if s else ""}NOT PROVEN at {full[0]:g} V'
                elif s:
                    ok = 'below'
                else:
                    ok = 'not verified, no thrust found'
                mass_txt = f'{r["mass"][0]:g}' if r['mass'] is not None else 'not verified'
                print(f'| {d} | {v} | {m["name"]} | {mass_txt} | {newton(s[0]) if s else "not verified"} | {newton(full[1]) + f" at {full[0]:g} V" if full else "not verified"} | {ok} |')


if __name__ == '__main__':
    main()
