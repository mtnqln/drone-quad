#!/usr/bin/env python3
"""Turns the table of a thrust test into a yes or a no. It changes no file. Exit code: 0 yes, 1 no, 2 the data cannot answer.
  python3 chassis/thrust-stand/thrust.py my_run.csv --motor chassis/motors/NAME.yaml
  python3 chassis/thrust-stand/thrust.py my_run.csv --drone grand-drone --motor-mass 55
Table: see table.csv. Thrust = (reading - reading at throttle 0) / lever ratio."""
import argparse, csv, math, re, sys
from pathlib import Path
import yaml
HERE = Path(__file__).resolve().parent
sys.path += [str(HERE.parent / 'commun'), str(HERE.parents[1] / 'outils')]
import spec
from motors import MARGIN, VOLTS      # same margin and 3S voltage as the bench

G = .00980665                 # N per gram
RATIO = 2                     # thrust to weight, mass.thrust_to_weight in bench/limits.yaml
SCALE_MAX = 5000              # g, usual kitchen scale
TARE_DRIFT = 10               # g between the first and the last line
PROP_MAX = 10                 # inches, largest propeller of the stand
NEEDED = ('throttle_pct', 'scale_g', 'voltage_v', 'propeller')
RANGE = {'throttle_pct': (0, 100), 'scale_g': (-SCALE_MAX, SCALE_MAX), 'voltage_v': (5, 27), 'current_a': (0, 100), 'base_temp_c': (-20, 200)}


class Refused(Exception):
    """The data cannot answer."""


def read(text):
    """Rows of the table as dictionaries of numbers. A French spreadsheet (; and decimal comma) is fine."""
    lines = [l for l in text.lstrip('\ufeff').splitlines() if l.strip() and not l.lstrip().startswith('#')]
    if len(lines) < 2:
        raise Refused('the table is empty')
    semi = ';' in lines[0]
    head, *body = csv.reader(lines, delimiter=';' if semi else ',')
    head = [h.strip().lower() for h in head]
    miss, odd = [k for k in NEEDED if k not in head], [h for h in head if h not in (*RANGE, 'propeller')]
    if miss or odd or len(set(head)) != len(head):
        raise Refused(f'column names: missing {miss}, unknown {odd}. Copy the first line of table.csv')
    rows = []
    for n, cells in enumerate(body, 1):
        if len(cells) != len(head):
            raise Refused(f'line {n}: {len(cells)} cells, {len(head)} expected')
        row = {}
        for k, c in zip(head, (c.strip() for c in cells)):
            if k == 'propeller':
                m = re.fullmatch(r'(\d+(?:[.,]\d+)?)x\d+(?:[.,]\d+)?(?:x\d)?', c)
                if not m:
                    raise Refused(f'line {n}: propeller {c!r}, write diameter x pitch in inches, such as 6x4.5')
                if float(m[1].replace(',', '.')) > PROP_MAX:
                    raise Refused(f'line {n}: propeller {c}, the stand takes {PROP_MAX} inches at most')
                row[k] = c.replace(',', '.')
                continue
            if not c:
                if k in NEEDED:
                    raise Refused(f'line {n}: {k} is empty')
                row[k] = None
                continue
            try:
                v = float(c.replace(',', '.') if semi else c)
            except ValueError:
                raise Refused(f'line {n}: {k} {c!r} is not a number') from None
            lo, hi = RANGE[k]
            if not (math.isfinite(v) and lo <= v <= hi):
                raise Refused(f'line {n}: {k} {c} is not possible, {lo} to {hi} expected')
            row[k] = v
        rows.append(row)
    if len({r['propeller'] for r in rows}) > 1:
        raise Refused('more than one propeller: make one table for each')
    return rows


def analyse(rows, ratio=1., sign=1, volts=None):
    """Tare, sign, lever ratio, and the voltage only if volts is given. Checks that the run makes sense."""
    if rows[0]['throttle_pct'] or rows[-1]['throttle_pct']:
        raise Refused('the first and the last line must be at throttle 0, they give the tare')
    idle = [r['scale_g'] for r in rows if not r['throttle_pct']]
    if max(idle) - min(idle) > TARE_DRIFT:
        raise Refused(f'the tare moved by {max(idle) - min(idle):g} g ({TARE_DRIFT} at most): something slipped or the scale restarted. Do the run again')
    tare = sum(idle) / len(idle)
    steps = {}
    for r in rows:
        if r['throttle_pct']:
            raw = (r['scale_g'] - tare) * sign / ratio
            k = (volts / r['voltage_v']) ** 2 if volts else 1
            if volts and abs(volts / r['voltage_v'] - 1) > .15:
                raise Refused(f'{r["voltage_v"]:g} V is too far from {volts:g} V to correct the thrust')
            steps.setdefault(r['throttle_pct'], []).append(dict(raw=raw, thrust=raw * k, volts=r['voltage_v'], amps=r.get('current_a'), temp=r.get('base_temp_c')))
    if len(steps) < 3:
        raise Refused('at least 3 different throttle steps are needed')
    out = []
    for throttle, same in sorted(steps.items()):
        v = [s['raw'] for s in same]
        if max(v) - min(v) > max(10, .1 * max(v)):
            raise Refused(f'the readings at {throttle:g} % do not agree: {min(v):.0f} and {max(v):.0f} g')
        mean = lambda k: None if any(s[k] is None for s in same) else sum(s[k] for s in same) / len(same)
        out.append(dict(throttle=throttle, **{k: mean(k) for k in ('raw', 'thrust', 'volts', 'amps', 'temp')}))
    if min(r['raw'] for r in out) < -TARE_DRIFT:
        raise Refused('the reading goes the wrong way: motor turning backwards, propeller upside down, or another kind of stand (--sign -1)')
    if out[-1]['raw'] < 20:
        raise Refused(f'no thrust: {out[-1]["raw"]:.0f} g at {out[-1]["throttle"]:g} %')
    for a, b in zip(out, out[1:]):
        if b['raw'] < a['raw'] - max(5, .03 * a['raw']):
            raise Refused(f'the thrust drops from {a["raw"]:.0f} to {b["raw"]:.0f} g between {a["throttle"]:g} and {b["throttle"]:g} %: weak battery, slipping propeller or wrong reading')
    return dict(tare=tare, rows=out, max=max(out, key=lambda r: r['thrust']), propeller=rows[0]['propeller'],
                hottest=max((r['base_temp_c'] for r in rows if r.get('base_temp_c') is not None), default=None))


def at_thrust(rows, grams):
    """(throttle, current) that give this thrust, between two measured steps. (None, None) outside."""
    points = [dict(throttle=0, thrust=0, amps=0), *rows]
    for a, b in zip(points, points[1:]):
        if a['thrust'] <= grams <= b['thrust'] and b['thrust'] > a['thrust']:
            k = (grams - a['thrust']) / (b['thrust'] - a['thrust'])
            mix = lambda n: None if a[n] is None or b[n] is None else a[n] + k * (b[n] - a[n])
            return mix('throttle'), mix('amps')
    return None, None


def need(mass):
    """Measured thrust needed from each of the 4 motors, g: RATIO x weight, after the margin of the bench."""
    return RATIO * mass / 4 / MARGIN


def enough(thrust, mass):
    return thrust >= need(mass) - 1e-9


def value(drone, part, group, name):
    v = spec.charger(part, drone)['specs'][group][name]
    if v['valeur'] is None:
        raise Refused(f'{drone}: {part} {group}.{name} has no value yet')
    return v['valeur'], v['statut']


def masses(drone, motor):
    """[(name, g, not measured)]: the drone alone, then with the heaviest battery and centre module, as in the bench."""
    names = dict(frame=('chassis', 'masse', 'chassis_imprime'), screws=('chassis', 'masse', 'visserie'), propellers=('electronique', 'helice', 'masse_totale'),
                 ESC=('electronique', 'esc', 'masse_totale'), wires=('electronique', 'divers', 'masse_cablage_et_cartes'))
    parts = {k: value(drone, *v) for k, v in names.items()}
    guess = [k for k, (_, s) in parts.items() if s != 'mesure']
    base = sum(v for v, _ in parts.values()) + 4 * motor
    battery, st = value(drone, 'electronique', 'batterie', 'masse')
    heavy, load = value(drone, 'chassis', 'batterie', 'masse_max_simulee')[0], value(drone, 'chassis', 'modules', 'masse_max_centre')[0]
    return [('alone', base + battery, guess + ['battery'] * (st != 'mesure')), (f'with a {load:g} g load and a {heavy:g} g battery', base + heavy + load, guess)]


def report(a):
    if not a.motor and not a.drone:
        raise Refused('give --motor FILE or --drone NAME')
    motor = {}
    if a.motor:
        try:
            motor = yaml.safe_load(Path(a.motor).read_text(encoding='utf-8'))
        except (OSError, yaml.YAMLError) as e:
            raise Refused(f'motor file {a.motor}: {e}') from None
        if not isinstance(motor, dict):
            raise Refused(f'motor file {a.motor}: not a motor')
    drone = a.drone or motor.get('drone')
    if drone not in spec.DRONES:
        raise Refused(f'unknown drone {drone!r}, choices: {", ".join(spec.DRONES)}')
    if not all(math.isfinite(v) and v > 0 for v in a.lever) or not .2 <= a.lever[0] / a.lever[1] <= 5:
        raise Refused('lever: two lengths in mm, motor axis to pivot, then foot to pivot')
    if a.volts is not None and not 5 <= a.volts <= 27:
        raise Refused(f'--volts {a.volts:g} is not possible')
    if a.motor_mass:
        grams, note = a.motor_mass, 'given by --motor-mass'
    elif motor and not motor.get('interface'):
        grams, note = motor.get('mass'), f'motor file, {(motor.get("status") or {}).get("mass", "hypothese")}'
        if grams is None:
            raise Refused('the motor file has no mass: weigh the motor and add --motor-mass GRAMS')
    else:
        grams, note = value(drone, 'electronique', 'moteur', 'masse')[0], 'planned motor of the interface: weigh yours and use --motor-mass'
    if not 1 <= grams <= 500:
        raise Refused(f'a motor of {grams:g} g is not possible')
    try:
        text = Path(a.table).read_text(encoding='utf-8')
    except (OSError, UnicodeDecodeError) as e:
        raise Refused(f'table: {e}') from None
    r = analyse(read(text), a.lever[0] / a.lever[1], a.sign, a.volts)
    top = r['max']
    print(f'Tare {r["tare"]:.0f} g, lever {a.lever[0]:g}/{a.lever[1]:g}, propeller {r["propeller"]}. Voltage: '
          + (f'thrust CORRECTED to {a.volts:g} V with the square of the voltage' if a.volts else 'no correction, thrust as measured'))
    print('throttle %   thrust g     V       A   base C')
    show = lambda v, f: format(v, f) if v is not None else '-'
    for s in r['rows']:
        print(f'{s["throttle"]:9g} {s["thrust"]:10.0f} {s["volts"]:6.2f} {show(s["amps"], "6.1f"):>7} {show(s["temp"], ".0f"):>7}')
    print(f'Highest thrust: {top["thrust"]:.0f} g ({top["thrust"] * G:.1f} N) at {top["throttle"]:g} % and {top["volts"]:.2f} V')
    if not a.volts and top['volts'] > VOLTS * 1.02:
        raise Refused(f'measured at {top["volts"]:.2f} V, more than the {VOLTS} V used for the drones: add --volts {VOLTS}')
    if a.volts and a.volts > VOLTS * 1.02:
        raise Refused(f'the verdict is for 3S: use --volts {VOLTS}')

    print(f'\n{drone}, motor of {grams:g} g ({note}). Rule: {RATIO} times the weight, with the {100 * (1 - MARGIN):.0f} % margin of the bench')
    verdict, full, weak = [], top['throttle'] >= 95, not a.volts and top['volts'] < VOLTS * .98
    for name, mass, guess in masses(drone, grams):
        throttle, amps = at_thrust(r['rows'], mass / 4)
        hover = f'hover {mass / 4:.0f} g per motor' + (f' at {throttle:.0f} %' + (f', {amps:.1f} A' if amps is not None else '') if throttle is not None else ', not reached')
        ok = True if enough(top['thrust'], mass) else False if full and not weak else None
        verdict.append(ok)
        print(f'  {({True: "YES", False: "NO ", None: "?  "})[ok]} {name}, {mass:.0f} g: {need(mass):.0f} g needed, {top["thrust"]:.0f} measured, ratio {4 * top["thrust"] * MARGIN / mass:.2f}; {hover}'
              + (f'. Not measured: {", ".join(guess)}' if guess else ''))
    if None in verdict:
        print('  ?   means: this run cannot prove a no. ' + (f'It stops at {top["throttle"]:g} %: go on to 100 %' if not full else f'Only {top["volts"]:.2f} V: charge the battery, or add --volts {VOLTS}'))
    limit = value(drone, 'chassis', 'moteur', 'poussee_max_verifiee')[0]
    if max(s['raw'] for s in r['rows']) * G > limit:
        verdict.append(False)
        print(f'  NO  too strong: the frame is only verified up to {limit:g} N per motor')
    room, inches = value(drone, 'chassis', 'helice', 'diametre_max')[0], float(r['propeller'].split('x')[0])
    if inches * 25.4 > room + .5:
        verdict.append(False)
        print(f'  NO  propeller: {inches:g} inches, {room:g} mm at most on {drone}. Measure again with one that fits')
    hot = value(drone, 'chassis', 'moteur', 'temperature_max_embase')[0]
    if r['hottest'] is None:
        print(f'  heat: not judged, no temperature in the table ({hot:g} C at most at the base)')
    elif r['hottest'] > hot:
        verdict.append(False)
        print(f'  NO  heat: {r["hottest"]:g} C at the base, {hot:g} at most for PLA+')
    else:
        print(f'  heat: {r["hottest"]:g} C at the base, below {hot:g}')

    best = max(r['rows'], key=lambda s: s['raw'])
    print('\n--- copy into the motor file (as measured, never corrected). Add thrust to the status already there')
    print(f'bench: [{best["volts"]:.4g}, {best["throttle"] / 100:.4}, {best["raw"]:.0f}, {r["propeller"]}]')
    print(f'full: [{best["volts"]:.4g}, {best["raw"]:.0f}]' if full else '# full: not measured, the run stops before 95 %')
    print('status:\n  thrust: mesure')
    print('---')
    return 1 if False in verdict else 2 if None in verdict else 0


def main(argv=None):
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument('table')
    p.add_argument('--motor', help='motor file: gives the drone and the mass')
    p.add_argument('--drone', help='grand-drone, petit-drone...')
    p.add_argument('--motor-mass', type=float, help='g, one motor')
    p.add_argument('--lever', type=float, nargs=2, default=(150., 150.), metavar=('MOTOR', 'FOOT'), help='mm from the pivot, measured on your print')
    p.add_argument('--sign', type=int, choices=(1, -1), default=1, help='-1: another stand, whose reading goes down')
    p.add_argument('--volts', type=float, help='correct the thrust to this voltage')
    try:
        return report(p.parse_args(argv))
    except Refused as e:
        print(f'NO ANSWER: {e}')
        return 2


if __name__ == '__main__':
    sys.exit(main())
