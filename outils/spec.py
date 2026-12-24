#!/usr/bin/env python3
"""Lecture et controle de la memoire partagee.
  python3 outils/spec.py get chassis              toutes les specs d'une partie
  python3 outils/spec.py get chassis.batterie     un groupe ou une valeur
  python3 outils/spec.py get petit-drone/chassis  la même chose pour le petit drone (sans préfixe : grand drone)
  python3 outils/spec.py demandes electronique    demandes ouvertes adressees a une partie
  python3 outils/spec.py check                    coherence entre parties (code 1 si erreur)
"""
import ast, pathlib, re, sys
import yaml
RACINE = pathlib.Path(__file__).resolve().parent.parent
PARTIES = ("chassis", "electronique", "software")
DRONES = {"grand-drone": "", "petit-drone": "petit-drone/"}   # sous-dossier de partage/interfaces
STATUTS = ("mesure", "calcule", "hypothese", "exigence", "a_definir")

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
    if drone not in DRONES: sys.exit(f"Drone inconnu : {drone} (choix : {', '.join(DRONES)})")
    partie, *reste = suite.split(".")
    if partie not in PARTIES: sys.exit(f"Partie inconnue : {partie} (choix : {', '.join(PARTIES)})")
    n = charger(partie, drone)["specs"]
    for c in reste:
        if not isinstance(n, dict) or c not in n: sys.exit(f"Introuvable : {chemin}")
        n = n[c]
    print(yaml.safe_dump(n, allow_unicode=True, sort_keys=False, width=200).rstrip())

def params_cao(drone="grand-drone"):
    """Lit le dictionnaire P de frame.py sans importer cadquery."""
    for n in ast.parse((RACINE / f"chassis/{drone}/src/frame.py").read_text(encoding="utf-8")).body:
        if isinstance(n, ast.Assign) and getattr(n.targets[0], "id", "") == "P":
            return {k.arg: ast.literal_eval(k.value) for k in n.value.keywords}
    raise ValueError(f"dictionnaire P introuvable dans chassis/{drone}/src/frame.py")

def tient(objet, enveloppe):
    return all(e is None or o <= e for o, e in zip(objet, enveloppe))

def check_drone(drone):
    err, avert, d = [], [], {}
    for p in PARTIES:
        y = d[p] = charger(p, drone)
        if y.get("partie") != p: err.append(f"{p}.yaml : champ 'partie' incorrect")
        if not re.fullmatch(r"\d+\.\d+\.\d+", str(y.get("version"))): err.append(f"{p}.yaml : version X.Y.Z attendue")
        for g, items in y["specs"].items():
            for k, s in items.items():
                nom = f"{p}.{g}.{k}"
                if not isinstance(s, dict) or not {"valeur", "unite", "statut", "source"} <= set(s):
                    err.append(f"{nom} : valeur, unite, statut et source obligatoires"); continue
                if s["statut"] not in STATUTS: err.append(f"{nom} : statut inconnu '{s['statut']}'")
                if (s["valeur"] is None) != (s["statut"] == "a_definir"): err.append(f"{nom} : valeur null <=> statut a_definir")
                if s["statut"] == "a_definir": avert.append(f"{nom} reste à définir")
                elif not s["source"]: err.append(f"{nom} : source vide")
    if not err:
        v = lambda c: d[c.split(".")[0]]["specs"][c.split(".")[1]][c.split(".")[2]]["valeur"]
        P = params_cao(drone)
        garde = P["foot_h"] - P["plate_t"] - (P["arm_h"] if drone == "grand-drone" else 0)   # petit drone : bras et plaque au même niveau
        baie = P["arm_h"] if drone == "grand-drone" else P["bat_h"]
        for c, attendu in {"chassis.geometrie.empattement": 2 * P["R"], "chassis.geometrie.rayon_moteur": P["R"],
                           "chassis.moteur.epaisseur_sous_tete": P["seat_t"], "chassis.moteur.diametre_max": 2 * P["pad_r"],
                           "chassis.batterie.baie_largeur_x_hauteur": [P["bay_w"], baie],
                           "chassis.geometrie.garde_au_sol": garde}.items():
            if v(c) != attendu: err.append(f"{c} = {v(c)} mais frame.py donne {attendu}")
        if v("electronique.moteur.diametre") > v("chassis.moteur.diametre_max"): err.append("moteur plus large que son support")
        if v("electronique.moteur.entraxes_fixation") != v("chassis.moteur.entraxes_fixation"): err.append("entraxes moteur différents des trous du châssis")
        if v("electronique.helice.diametre") > v("chassis.helice.diametre_max"): err.append("hélices plus grandes que le maximum vérifié")
        if v("electronique.moteur.poussee_max") * 9.81e-3 > v("chassis.moteur.poussee_max_verifiee"): err.append("poussée moteur au-delà de la valeur vérifiée")
        if not any(tient(v("electronique.batterie.dimensions_LxlxH"), e) for e in v("chassis.batterie.enveloppes_validees_LxlxH")): err.append("la batterie n'entre dans aucune enveloppe validée")
        if v("electronique.batterie.masse") > v("chassis.batterie.masse_max_simulee"): err.append("batterie plus lourde que la masse simulée")
        esc = v("electronique.esc.dimensions_LxlxH")
        if esc and not tient(esc, v("chassis.esc.enveloppe_max_LxlxH")): err.append("l'ESC dépasse de l'espace au centre du châssis")
        masse = (v("chassis.masse.chassis_imprime") + v("chassis.masse.visserie") + 4 * v("electronique.moteur.masse")
                 + v("electronique.helice.masse_totale") + v("electronique.esc.masse_totale") + v("electronique.batterie.masse")
                 + v("electronique.divers.masse_cablage_et_cartes"))
        ratio = 4 * v("electronique.moteur.poussee_max") / masse
        print(f"Masse en vol estimée : {masse:.0f} g ; poussée/poids : {ratio:.2f}")
        if ratio < 2: err.append(f"poussée/poids {ratio:.2f} < 2")
    return err, avert

def check():
    err, avert = [], []
    for drone in DRONES:
        print(f"[{drone}]")
        e, a = check_drone(drone)
        err += [f"{drone} : {m}" for m in e]; avert += [f"{drone} : {m}" for m in a]
    ids = set()
    for f, m in demandes():
        if not m or not {"id", "de", "a", "statut", "date", "bloquant"} <= set(m): err.append(f"{f.name} : en-tête incomplet"); continue
        if m["de"] not in PARTIES or m["a"] not in PARTIES: err.append(f"{f.name} : partie inconnue")
        if m["statut"] not in ("ouverte", "repondue", "fermee"): err.append(f"{f.name} : statut inconnu")
        if m["id"] in ids: err.append(f"{f.name} : id {m['id']} déjà utilisé")
        ids.add(m["id"])
        if m["statut"] == "ouverte": avert.append(f"demande {m['id']} ouverte : {m['de']} -> {m['a']}{' (bloquante)' if m['bloquant'] else ''}")
    for a in avert: print("  info   ", a)
    for e in err: print("  ERREUR ", e)
    print("ÉCHEC" if err else "OK"); return bool(err)

if __name__ == "__main__":
    a = sys.argv[1:]
    if len(a) == 2 and a[0] == "get": get(a[1])
    elif len(a) == 2 and a[0] == "demandes" and a[1] in PARTIES:
        for f, m in demandes():
            if m and m["a"] == a[1] and m["statut"] == "ouverte": print(f"{f.relative_to(RACINE)}{'  [bloquante]' if m['bloquant'] else ''}")
    elif a == ["check"]: sys.exit(check())
    else: sys.exit(__doc__)
