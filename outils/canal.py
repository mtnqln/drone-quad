#!/usr/bin/env python3
"""Canal et verrous entre agents, en direct, sans commit.
  python3 outils/canal.py etat                               qui travaille sur quoi, messages non lus
  python3 outils/canal.py dire "je refais les pieds"         écrire dans le canal
  python3 outils/canal.py lire [--tout]                      lire les messages non lus (ou tous)
  python3 outils/canal.py prendre chassis/petit-drone "pieds plus courts"      verrou exclusif
  python3 outils/canal.py prendre partage README.md "docs" --attendre 10       attendre 10 min au plus
  python3 outils/canal.py prendre chassis "relecture" --partage                verrou partagé (lecture)
  python3 outils/canal.py rendre chassis/petit-drone         ou : rendre --tout
  python3 outils/canal.py verifier                           mes fichiers modifiés sont-ils verrouillés par un autre ?
Qui suis-je : --agent NOM ou variable AGENT (ex. claude-chassis, gemini-software). Un nom par agent.
Un verrou porte sur un chemin du repo et tout ce qu'il contient, ou sur une ressource libre écrite ":imprimante".
Il expire seul après 60 min (--duree N) : le reprendre le prolonge. Les données sont dans le .git commun à tous les
worktrees de cette machine ; un agent sur une autre machine ne les voit pas."""
import argparse, contextlib, fcntl, json, os, pathlib, posixpath, subprocess, sys, time

def git(*a): return subprocess.run(("git", *a), capture_output=True, text=True, check=True).stdout
def dossier():
    d = os.environ.get("CANAL_DIR") or pathlib.Path(git("rev-parse", "--path-format=absolute", "--git-common-dir").strip()) / "canal"
    d = pathlib.Path(d); d.mkdir(exist_ok=True); return d

@contextlib.contextmanager
def etat():
    """Section critique : un seul processus à la fois lit et écrit l'état."""
    d = dossier()
    with open(d / "mutex", "w") as m:
        fcntl.flock(m, fcntl.LOCK_EX)
        f = d / "etat.json"
        e = json.loads(f.read_text()) if f.exists() else {"verrous": [], "messages": [], "lus": {}, "n": 0}
        t = time.time()
        for v in [v for v in e["verrous"] if v["fin"] <= t]:
            e["verrous"].remove(v); noter(e, "canal", f"verrou de {v['agent']} expiré : {v['chemin']}")
        yield e
        tmp = d / "etat.tmp"; tmp.write_text(json.dumps(e, ensure_ascii=False)); os.replace(tmp, f)

def noter(e, agent, texte):
    e["n"] += 1; e["messages"].append({"n": e["n"], "t": time.time(), "agent": agent, "texte": texte}); del e["messages"][:-500]

def normal(c):
    if c.startswith(":"): return c
    racine = pathlib.Path(git("rev-parse", "--show-toplevel").strip())
    if os.path.isabs(c): c = os.path.relpath(c, racine)
    c = posixpath.normpath(c)
    if c.startswith(".."): sys.exit(f"Chemin hors du repo : {c}")
    return c

def couvre(a, b): return a == b or a == "." and not b.startswith(":") or b.startswith(a + "/")
def conflits(e, agent, chemins, partage=False):
    return [v for v in e["verrous"] if v["agent"] != agent and not (partage and v["partage"])
            and any(couvre(v["chemin"], c) or couvre(c, v["chemin"]) for c in chemins)]
def ligne(v):
    return f"{v['chemin']}  [{'partagé' if v['partage'] else 'exclusif'}]  {v['agent']} : {v['raison']}  (encore {max(0, v['fin'] - time.time()) / 60:.0f} min)"

def prendre(agent, chemins, raison, partage, duree, attendre):
    """Tout ou rien, donc pas d'interblocage entre deux agents qui prennent plusieurs chemins."""
    limite = time.time() + attendre * 60
    while True:
        with etat() as e:
            c = conflits(e, agent, chemins, partage)
            if not c:
                e["verrous"] = [v for v in e["verrous"] if not (v["agent"] == agent and v["chemin"] in chemins)]
                e["verrous"] += [dict(chemin=x, agent=agent, raison=raison, partage=partage, fin=time.time() + duree * 60) for x in chemins]
                noter(e, agent, f"prend {', '.join(chemins)} ({'partagé' if partage else 'exclusif'}) : {raison}"); return []
        if time.time() >= limite: return c
        time.sleep(min(2, max(.05, limite - time.time())))

def main():
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument("--agent", default=os.environ.get("AGENT"))
    s = p.add_subparsers(dest="cmd", required=True); q = {n: s.add_parser(n) for n in ("etat", "dire", "lire", "prendre", "rendre", "verifier")}
    for x in q.values(): x.add_argument("--agent", default=argparse.SUPPRESS)
    q["dire"].add_argument("texte"); q["lire"].add_argument("--tout", action="store_true")
    x = q["prendre"]; x.add_argument("chemins", nargs="+", help="chemins, puis la raison en dernier")
    x.add_argument("--partage", action="store_true"); x.add_argument("--duree", type=float, default=60); x.add_argument("--attendre", type=float, default=0)
    q["rendre"].add_argument("chemins", nargs="*"); q["rendre"].add_argument("--tout", action="store_true")
    a = p.parse_args(); moi = (a.agent or "").strip()
    if not moi and a.cmd != "etat": sys.exit("Donne ton nom : --agent NOM ou variable AGENT")
    if a.cmd == "prendre":
        if len(a.chemins) < 2: sys.exit("Usage : prendre CHEMIN... \"raison\"")
        if a.duree <= 0 or a.duree > 480: sys.exit("--duree entre 1 et 480 min")
        *ch, raison = a.chemins; ch = sorted({normal(c) for c in ch}); c = prendre(moi, ch, raison, a.partage, a.duree, a.attendre)
        if c: print("REFUSÉ, déjà pris :"); [print("  " + ligne(v)) for v in c]; return 1
        print("Pris :", ", ".join(ch)); return 0
    ch = [normal(c) for c in getattr(a, "chemins", [])]
    modifs = [l for l in git("-c", "core.quotepath=off", "status", "--porcelain", "-uall", "--no-renames", "-z").split("\0") if l] if a.cmd == "verifier" else []
    with etat() as e:
        if a.cmd == "dire": noter(e, moi, a.texte); return 0
        if a.cmd == "rendre":
            miens = [v for v in e["verrous"] if v["agent"] == moi and (a.tout or v["chemin"] in ch)]
            manque = set(ch) - {v["chemin"] for v in miens}
            for v in miens: e["verrous"].remove(v)
            if miens: noter(e, moi, "rend " + ", ".join(v["chemin"] for v in miens))
            print("Rendu :", ", ".join(v["chemin"] for v in miens) or "rien")
            if manque: print("Pas à toi ou déjà libre :", ", ".join(sorted(manque)))
            return bool(manque)
        if a.cmd == "verifier":
            c = conflits(e, moi, [l[3:] for l in modifs])
            # un verrou sur un fichier plus profond que le mien ne me concerne que si je touche ce fichier : status liste des fichiers
            print("Conflit avec :" if c else "OK, aucun fichier modifié n'est verrouillé par un autre."); [print("  " + ligne(v)) for v in c]; return bool(c)
        lu = e["lus"].get(moi, 0); non_lus = [m for m in e["messages"] if m["n"] > lu and m["agent"] != moi]
        if a.cmd == "etat":
            print("Verrous :" if e["verrous"] else "Aucun verrou."); [print("  " + ligne(v)) for v in e["verrous"]]
            if moi: print(f"{len(non_lus)} message(s) non lu(s)" + (" : python3 outils/canal.py lire" if non_lus else ""))
            return 0
        for m in (e["messages"] if a.tout else non_lus): print(time.strftime("%d/%m %H:%M", time.localtime(m["t"])), f"{m['agent']} : {m['texte']}")
        if not (e["messages"] if a.tout else non_lus): print("Rien de nouveau.")
        e["lus"][moi] = e["n"]; return 0

if __name__ == "__main__": sys.exit(main())
