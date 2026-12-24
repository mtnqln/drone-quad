"""python3 -B -m unittest discover -s outils"""
import json, os, pathlib, subprocess, sys, tempfile, time, unittest
OUTIL = pathlib.Path(__file__).with_name("canal.py").resolve()

class Canal(unittest.TestCase):
    def setUp(self):
        self.tmp = tempfile.TemporaryDirectory(); self.addCleanup(self.tmp.cleanup); self.r = pathlib.Path(self.tmp.name) / "r"
        self.git(self.r.parent, "init", "-q", "r"); self.git(self.r, "-c", "user.name=t", "-c", "user.email=t@t", "commit", "-q", "--allow-empty", "-m", "x")
        self.env = {k: v for k, v in os.environ.items() if k not in ("AGENT", "CANAL_DIR") and not k.startswith("GIT_")}
    def git(self, d, *a): subprocess.run(("git", *a), cwd=d, check=True, capture_output=True)
    def run_cmd(self, agent, *a, cwd=None): return subprocess.Popen((sys.executable, str(OUTIL), *a, *(("--agent", agent) if agent else ())), cwd=cwd or self.r, env=self.env, stdout=subprocess.PIPE, stderr=subprocess.PIPE, text=True)
    def c(self, agent, *a, cwd=None):
        p = self.run_cmd(agent, *a, cwd=cwd); o, e = p.communicate(timeout=30); self.assertNotIn("Traceback", e); return p.returncode, o + e
    def test_exclusive(self):
        self.assertEqual(self.c("A", "prendre", "chassis/petit", "feet")[0], 0)
        for ch in ("chassis/petit", "chassis", "chassis/petit/src/f.py", "."): self.assertEqual(self.c("B", "prendre", ch, "x")[0], 1, ch)
        for ch in ("chassis/petit-2", "software", ":imprimante"): self.assertEqual(self.c("B", "prendre", ch, "x")[0], 0, ch)
        self.assertEqual(self.c("B", "rendre", "chassis/petit")[0], 1)          # not theirs
        self.assertEqual(self.c("A", "rendre", "chassis/petit")[0], 0); self.assertEqual(self.c("B", "prendre", "chassis/petit", "x")[0], 0)
    def test_shared(self):
        for n in "AB": self.assertEqual(self.c(n, "prendre", "doc", "read", "--partage")[0], 0)
        self.assertEqual(self.c("C", "prendre", "doc", "write")[0], 1); self.assertEqual(self.c("A", "prendre", "doc", "write")[0], 1)
        self.c("B", "rendre", "--tout"); self.assertEqual(self.c("A", "prendre", "doc", "write")[0], 0)
        self.assertEqual(self.c("B", "prendre", "doc", "read", "--partage")[0], 1)
    def test_all_or_nothing(self):
        self.c("A", "prendre", "b", "x"); self.assertEqual(self.c("B", "prendre", "a", "b", "x")[0], 1)
        self.assertEqual(self.c("C", "prendre", "a", "x")[0], 0)
    def test_expiration(self):
        self.c("A", "prendre", "a", "x", "--duree", "0.01"); self.assertEqual(self.c("B", "prendre", "a", "x")[0], 1); time.sleep(.8)
        self.assertEqual(self.c("B", "prendre", "a", "x")[0], 0); self.assertIn("expired", self.c("C", "lire")[1])
    def test_wait(self):
        self.c("A", "prendre", "a", "x"); p = self.run_cmd("B", "prendre", "a", "y", "--attendre", "0.2"); time.sleep(.5); self.assertIsNone(p.poll())
        self.c("A", "rendre", "a"); p.communicate(timeout=15); self.assertEqual(p.returncode, 0)
    def test_race(self):
        """20 agents at once: only one wins, no message lost."""
        ps = [self.run_cmd(f"a{i}", "prendre", "x", "race") for i in range(20)] + [self.run_cmd(f"m{i}", "dire", f"msg{i}") for i in range(20)]
        for p in ps: p.communicate(timeout=60)
        self.assertEqual(sum(p.returncode == 0 for p in ps[:20]), 1)
        t = self.c("Z", "lire")[1]; self.assertTrue(all(f": msg{i}\n" in t for i in range(20)))
    def test_messages(self):
        self.c("A", "dire", "hello"); self.assertIn("1 unread message(s)", self.c("B", "etat")[1]); self.assertIn("A: hello", self.c("B", "lire")[1])
        self.assertIn("Nothing new", self.c("B", "lire")[1]); self.assertIn("Nothing new", self.c("A", "lire")[1]); self.assertIn("hello", self.c("B", "lire", "--tout")[1])
    def test_worktrees_and_check(self):
        w = self.r.parent / "w"; self.git(self.r, "worktree", "add", "-q", str(w), "-b", "other")
        self.c("A", "prendre", "é", "x"); self.assertIn("é  [exclusive]", self.c("B", "etat", cwd=w)[1])
        (w / "b").write_text("1"); self.assertEqual(self.c("B", "verifier", cwd=w)[0], 0)
        (w / "é").mkdir(); (w / "é/f").write_text("1"); self.assertEqual(self.c("B", "verifier", cwd=w)[0], 1); self.assertEqual(self.c("A", "verifier", cwd=w)[0], 0)
    def test_saved_format(self):
        self.assertEqual(self.c("A", "prendre", "doc", "keep format")[0], 0)
        self.assertEqual(self.c("A", "dire", "ping")[0], 0)
        self.assertEqual(self.c("B", "lire")[0], 0)
        state = json.loads((self.r / ".git" / "canal" / "etat.json").read_text())
        self.assertEqual(set(state), {"verrous", "messages", "lus", "n"})
        self.assertEqual(set(state["verrous"][0]), {"chemin", "agent", "raison", "partage", "fin"})
        self.assertEqual(set(state["messages"][0]), {"n", "t", "agent", "texte"})
        self.assertIn("B", state["lus"])
    def test_invalid_inputs(self):
        for a in (("prendre", "a"), ("prendre", "../x", "r"), ("prendre", "a", "r", "--duree", "0")): self.assertNotEqual(self.c("A", *a)[0], 0, a)
        self.assertNotEqual(self.c("", "dire", "x")[0], 0); self.assertEqual(self.c("", "etat")[0], 0)
if __name__ == "__main__": unittest.main()
