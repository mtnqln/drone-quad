#!/usr/bin/env python3
"""Read and validate the shared memory.
  python3 outils/spec.py get chassis              all specs of a part
  python3 outils/spec.py get chassis.batterie     a group or a single value
  python3 outils/spec.py get petit-drone/chassis  same for another drone (no prefix: large drone)
  python3 outils/spec.py demandes electronique    open requests addressed to a part
  python3 outils/spec.py check                    consistency across parts (exit code 1 on error)
"""
import ast, pathlib, re, sys
import yaml
RACINE = pathlib.Path(__file__).resolve().parent.parent
PARTIES = ("chassis", "electronique", "software")
STATUTS = ("mesure", "calcule", "hypothese", "exigence", "a_definir")

def find_drones(root):
    """Name -> subfolder of partage/interfaces. The files at the root are for grand-drone, each folder is one more drone."""
    return {"grand-drone": "", **{d.name: f"{d.name}/" for d in sorted((root / "partage/interfaces").iterdir()) if d.is_dir()}}
DRONES = find_drones(RACINE)

def charger(p, drone="grand-drone"):
    return yaml.safe_load((RACINE / f"partage/interfaces/{DRONES[drone]}{p}.yaml").read_text(encoding="utf-8"))

def demandes():
    for f in sorted((RACINE / "partage/demandes").glob("*.md")):
        if f.name.startswith("0000"): continue
        m = re.match(r"---\n(.*?)\n---\n", f.read_text(encoding="utf-8"), re.S)
        yield f, (yaml.safe_load(m.group(1)) if m else None)

def get(chemin):
    drone, _, suite = chemin.rpartition("/")
    drone = drone or "grand-drone"
    if drone not in DRONES: sys.exit(f"Unknown drone: {drone} (choices: {', '.join(DRONES)})")
    partie, *reste = suite.split(".")
    if partie not in PARTIES: sys.exit(f"Unknown part: {partie} (choices: {', '.join(PARTIES)})")
    n = charger(partie, drone)["specs"]
    for c in reste:
        if not isinstance(n, dict) or c not in n: sys.exit(f"Not found: {chemin}")
        n = n[c]
    print(yaml.safe_dump(n, allow_unicode=True, sort_keys=False, width=200).rstrip())

def params_cao(drone="grand-drone"):
    """Read dictionary P from frame.py without importing cadquery."""
    for n in ast.parse((RACINE / f"chassis/{drone}/src/frame.py").read_text(encoding="utf-8")).body:
        if isinstance(n, ast.Assign) and getattr(n.targets[0], "id", "") == "P":
            return {k.arg: ast.literal_eval(k.value) for k in n.value.keywords}
    raise ValueError(f"dictionary P not found in chassis/{drone}/src/frame.py")

def tient(objet, enveloppe):
    return all(e is None or o <= e for o, e in zip(objet, enveloppe))

def check_drone(drone):
    err, avert, d = [], [], {}
    fichiers = {f"{p}.yaml": f"partage/interfaces/{DRONES[drone]}{p}.yaml" for p in PARTIES}
    fichiers[f"chassis/{drone}/src/frame.py"] = f"chassis/{drone}/src/frame.py"
    manque = [f"{nom} is missing" for nom, f in fichiers.items() if not (RACINE / f).is_file()]
    if manque: return manque, avert
    for p in PARTIES:
        y = d[p] = charger(p, drone)
        if y.get("partie") != p: err.append(f"{p}.yaml: invalid 'partie' field")
        if not re.fullmatch(r"\d+\.\d+\.\d+", str(y.get("version"))): err.append(f"{p}.yaml: version X.Y.Z expected")
        for g, items in y["specs"].items():
            for k, s in items.items():
                nom = f"{p}.{g}.{k}"
                if not isinstance(s, dict) or not {"valeur", "unite", "statut", "source"} <= set(s):
                    err.append(f"{nom}: valeur, unite, statut and source are required"); continue
                if s["statut"] not in STATUTS: err.append(f"{nom}: unknown status '{s['statut']}'")
                if (s["valeur"] is None) != (s["statut"] == "a_definir"): err.append(f"{nom}: null valeur <=> statut a_definir")
                if s["statut"] == "a_definir": avert.append(f"{nom} is still a_definir")
                elif not s["source"]: err.append(f"{nom}: empty source")
    if not err:
        v = lambda c: d[c.split(".")[0]]["specs"][c.split(".")[1]][c.split(".")[2]]["valeur"]
        P = params_cao(drone)
        # Two frame types. With bat_h: the battery bay has its own height, arms and plate are at the same level.
        # Without bat_h: the bay is between the arms, so the arms take their height from the ground clearance.
        baie = P.get("bat_h", P["arm_h"])
        garde = P["foot_h"] - P["plate_t"] - (0 if "bat_h" in P else P["arm_h"])
        for c, attendu in {"chassis.geometrie.empattement": 2 * P["R"], "chassis.geometrie.rayon_moteur": P["R"],
                           "chassis.moteur.epaisseur_sous_tete": P["seat_t"], "chassis.moteur.diametre_max": 2 * P["pad_r"],
                           "chassis.batterie.baie_largeur_x_hauteur": [P["bay_w"], baie],
                           "chassis.geometrie.garde_au_sol": garde}.items():
            if v(c) != attendu: err.append(f"{c} = {v(c)} but frame.py gives {attendu}")
        if v("electronique.moteur.diametre") > v("chassis.moteur.diametre_max"): err.append("motor wider than its mount")
        if v("electronique.moteur.entraxes_fixation") != v("chassis.moteur.entraxes_fixation"): err.append("motor hole spacings differ from chassis holes")
        if v("electronique.helice.diametre") > v("chassis.helice.diametre_max"): err.append("propellers larger than verified maximum")
        if v("electronique.moteur.poussee_max") * 9.81e-3 > v("chassis.moteur.poussee_max_verifiee"): err.append("motor thrust above verified value")
        if not any(tient(v("electronique.batterie.dimensions_LxlxH"), e) for e in v("chassis.batterie.enveloppes_validees_LxlxH")): err.append("battery does not fit in any validated envelope")
        if v("electronique.batterie.masse") > v("chassis.batterie.masse_max_simulee"): err.append("battery heavier than simulated mass")
        esc = v("electronique.esc.dimensions_LxlxH")
        if esc and not tient(esc, v("chassis.esc.enveloppe_max_LxlxH")): err.append("ESC exceeds the space at the centre of the chassis")
        masse = (v("chassis.masse.chassis_imprime") + v("chassis.masse.visserie") + 4 * v("electronique.moteur.masse")
                 + v("electronique.helice.masse_totale") + v("electronique.esc.masse_totale") + v("electronique.batterie.masse")
                 + v("electronique.divers.masse_cablage_et_cartes"))
        ratio = 4 * v("electronique.moteur.poussee_max") / masse
        print(f"Estimated flight mass: {masse:.0f} g; thrust/weight: {ratio:.2f}")
        if ratio < 2: err.append(f"thrust/weight {ratio:.2f} < 2")
    return err, avert

def check():
    err, avert = [], []
    for drone in DRONES:
        print(f"[{drone}]")
        e, a = check_drone(drone)
        err += [f"{drone}: {m}" for m in e]; avert += [f"{drone}: {m}" for m in a]
    ids = set()
    for f, m in demandes():
        if not m or not {"id", "de", "a", "statut", "date", "bloquant"} <= set(m): err.append(f"{f.name}: incomplete header"); continue
        if m["de"] not in PARTIES or m["a"] not in PARTIES: err.append(f"{f.name}: unknown part")
        if m["statut"] not in ("ouverte", "repondue", "fermee"): err.append(f"{f.name}: unknown status")
        if m["id"] in ids: err.append(f"{f.name}: id {m['id']} already used")
        ids.add(m["id"])
        if m["statut"] == "ouverte": avert.append(f"request {m['id']} open: {m['de']} -> {m['a']}{' (blocking)' if m['bloquant'] else ''}")
    for a in avert: print("  info   ", a)
    for e in err: print("  ERROR  ", e)
    print("FAILED" if err else "OK"); return bool(err)

if __name__ == "__main__":
    a = sys.argv[1:]
    if len(a) == 2 and a[0] == "get": get(a[1])
    elif len(a) == 2 and a[0] == "demandes" and a[1] in PARTIES:
        for f, m in demandes():
            if m and m["a"] == a[1] and m["statut"] == "ouverte": print(f"{f.relative_to(RACINE)}{'  [blocking]' if m['bloquant'] else ''}")
    elif a == ["check"]: sys.exit(check())
    else: sys.exit(__doc__)
