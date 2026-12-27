import contextlib, io, unittest
from datetime import datetime, timedelta, timezone

import tache

T = datetime(2026, 12, 27, 12, tzinfo=timezone.utc)


def h(hours):
    return T + timedelta(hours=hours)


def c(body, hours, who="OWNER"):
    return {"body": body, "createdAt": h(hours).isoformat().replace("+00:00", "Z"), "authorAssociation": who}


def take(agent, hours, branch="software/x", who="OWNER", over="none"):
    return c(f"LEASE-TAKE agent={agent} branch={branch} over={over}", hours, who)


class Hub:
    def __init__(self, comments=(), labels=("ready",), state="OPEN", pulls=(), push=None, race=None, at=1):
        self.i = {"number": 7, "title": "t", "state": state, "labels": [{"name": l} for l in labels],
                  "comments": list(comments), "updatedAt": c("", 0)["createdAt"]}
        self.p, self.push, self.race, self.at, self.set = list(pulls), push, race, at, []

    def issue(self, n): return self.i
    def issues(self): return [self.i]
    def pulls(self): return self.p
    def pushed(self, branch): return self.push
    def labels(self, n, add, remove): self.set.append((add, remove))

    def comment(self, n, body):
        if self.race:
            self.i["comments"].append(self.race)
        self.i["comments"].append(c(body, self.at))


class Lease(unittest.TestCase):
    def who(self, comments, hours, **kw):
        l = tache.lease(comments, h(hours), **kw)
        return l and (l["agent"], l["expired"])

    def test_limit_of_twelve_hours(self):
        self.assertEqual(self.who([take("a", 0)], 12), ("a", False))
        self.assertEqual(self.who([take("a", 0)], 12.01), ("a", True))

    def test_oldest_of_two_wins(self):
        self.assertEqual(self.who([take("a", 0), take("b", 0.001)], 1), ("a", False))

    def test_takeover_after_expiry_only(self):
        self.assertEqual(self.who([take("a", 0), take("b", 13, over="a")], 14), ("b", False))
        self.assertEqual(self.who([take("a", 0), take("b", 13, over="a"), take("d", 13, over="a")], 14), ("b", False))
        self.assertEqual(self.who([take("a", 0), take("b", 13)], 14), ("a", True))

    def test_renew_and_push_keep_it(self):
        self.assertEqual(self.who([take("a", 0), c("LEASE-RENEW agent=a", 11)], 22), ("a", False))
        self.assertEqual(self.who([take("a", 0)], 22, pushed=lambda b: h(11)), ("a", False))
        # A later push never rewrites who holds the issue.
        self.assertEqual(self.who([take("a", 0), take("b", 13, over="a")], 40, pushed=lambda b: h(30)), ("b", False))

    def test_ready_pull_request_never_expires(self):
        self.assertEqual(self.who([take("a", 0)], 99, ready=lambda b: True), ("a", False))
        both = [take("a", 0), take("b", 13, over="a")]
        self.assertEqual(self.who(both, 99, ready=lambda b: True), ("b", False))

    def test_only_the_holder_renews_or_releases(self):
        self.assertEqual(self.who([take("a", 0), c("LEASE-RELEASE agent=b", 1)], 2), ("a", False))
        self.assertIsNone(self.who([take("a", 0), c("LEASE-RELEASE agent=a", 1)], 2))
        self.assertEqual(self.who([take("a", 0), c("LEASE-RENEW agent=b", 11)], 13), ("a", True))

    def test_ignored_comments(self):
        for body in (take("a", 0, who="NONE"), c("Taken by a", 0), c("> LEASE-TAKE agent=a branch=software/x", 0),
                     c("LEASE-TAKE agent=a", 0)):
            self.assertIsNone(self.who([body], 1))


class Commands(unittest.TestCase):
    def run_it(self, hub, *args, hours=1):
        out = io.StringIO()
        with contextlib.redirect_stdout(out):
            tache.main(list(args), hub=hub, now=h(hours))
        return out.getvalue()

    def fails(self, hub, *args, hours=1, text=""):
        with self.assertRaises(SystemExit) as e:
            self.run_it(hub, *args, hours=hours)
        self.assertIn(text, str(e.exception))

    TAKE = ("take", "7", "--agent", "b", "--branch", "software/y")

    def test_take_free_issue(self):
        hub = Hub()
        self.assertIn("yours", self.run_it(hub, *self.TAKE))
        self.assertRegex(hub.i["comments"][-1]["body"], r"agent=b\.[0-9a-f]{4} branch=software/y over=none$")
        self.assertEqual(hub.set, [("in progress", "ready")])

    def test_refusals(self):
        self.fails(Hub([take("a", 0)]), *self.TAKE, text="taken by a")
        self.fails(Hub([take("b", 0)]), *self.TAKE, text="taken by b")
        self.fails(Hub(), "take", "7", "--agent", "b\n", "--branch", "software/y", text="agent name")
        self.fails(Hub(labels=("blocked",)), *self.TAKE, text="blocked")
        self.fails(Hub(state="CLOSED"), *self.TAKE, text="closed")
        self.fails(Hub(labels=("in progress",)), *self.TAKE, text="without lease")
        self.fails(Hub(), "take", "7", "--agent", "b", text="--branch")
        self.fails(Hub(), "take", "7", "--agent", "b", "--branch", "main", text="--branch")
        self.fails(Hub(), "take", "7", "--agent", "a b", "--branch", "software/y", text="agent name")

    def test_race_lost(self):
        hub = Hub(race=take("a", 1))
        self.fails(hub, *self.TAKE, text="a was first")
        self.assertEqual(hub.set, [])

    def test_expired_lease_keeps_the_branch(self):
        hub = Hub([take("a", 0)], labels=("in progress",), at=13)
        out = self.run_it(hub, "take", "7", "--agent", "b", hours=13)
        self.assertIn("branch software/x", out)
        self.assertIn("over=a", hub.i["comments"][-1]["body"])

    def test_release_and_renew(self):
        hub = Hub([take("b", 0)])
        self.run_it(hub, "renew", "7", "--agent", "b")
        self.run_it(hub, "release", "7", "--agent", "b", "stuck")
        self.assertEqual(hub.set, [("ready", "in progress")])
        self.fails(Hub([take("a", 0)]), "release", "7", "--agent", "b", "x", text="do not hold")

    def test_listing(self):
        sha = "a" * 40
        pull = {"number": 9, "title": "p", "isDraft": False, "headRefName": "software/x", "headRefOid": sha,
                "comments": [c(f"Adversarial review of {sha}: accept", 1)]}
        out = self.run_it(Hub([take("a", 0)], pulls=[pull]), "list", hours=50)
        self.assertIn("READY, accept", out)
        self.assertIn("[a, software/x", out)
        self.assertIn("expired, continue software/x", self.run_it(Hub([take("a", 0)]), "list", hours=50))
        pull["comments"] = [c(f"Adversarial review of {sha}: reject", 1)]
        self.assertIn("expired, continue", self.run_it(Hub([take("a", 0)], pulls=[pull]), "list", hours=50))
        pull["comments"] = [c(f"Adversarial review of {sha}: accept", 1)]
        pull["headRefOid"] = "b" * 40
        self.assertEqual(tache.verdict(pull), "accept of an older commit")


if __name__ == "__main__":
    unittest.main()
