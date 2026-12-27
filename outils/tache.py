#!/usr/bin/env python3
"""Task leases on GitHub issues: one agent per issue, on any computer and account.

A lease is a comment on the issue. It expires after 12 hours without a sign of
life: a renew, or a new commit on its branch. A pull request that is ready for
review never expires. Nothing runs on a schedule: the next command sees it.
"""
import argparse, json, re, subprocess, sys
from datetime import datetime, timedelta, timezone

TTL = timedelta(hours=12)
MARK = re.compile(r"^LEASE-(TAKE|RENEW|RELEASE) agent=(\S+)(?: branch=(\S+))?")
TRUSTED = {"OWNER", "MEMBER", "COLLABORATOR"}
NAME = re.compile(r"[A-Za-z0-9._-]+$")
BRANCH = re.compile(r"(chassis|electronique|software|partage)/[A-Za-z0-9._-]+$")


def when(text):
    return datetime.fromisoformat(text.replace("Z", "+00:00"))


def lease(comments, now, pushed=lambda branch: None, ready=lambda branch: False):
    """Replay the comments in the order of GitHub. Return the lease or None.

    The lease is {agent, branch, seen, expired}. pushed(branch) is the date of
    the last commit of the branch, ready(branch) tells if its PR awaits review.
    """
    held = None

    def seen(at):
        push = pushed(held["branch"])
        return max(held["seen"], push) if push and push <= at else held["seen"]

    for c in comments:
        m = MARK.match(c.get("body", ""))
        if not m or c.get("authorAssociation") not in TRUSTED:
            continue
        kind, agent, branch = m.groups()
        at = when(c["createdAt"])
        mine = held and held["agent"] == agent
        free = not held or (at - seen(at) > TTL and not ready(held["branch"]))
        if kind == "TAKE" and branch and (free or mine):
            held = {"agent": agent, "branch": branch, "seen": at}
        elif kind == "RENEW" and mine:
            held["seen"] = at
        elif kind == "RELEASE" and mine:
            held = None
    if not held:
        return None
    last = seen(now)
    return dict(held, seen=last, expired=now - last > TTL and not ready(held["branch"]))


def run(*args):
    r = subprocess.run(["gh", *args], capture_output=True, text=True)
    if r.returncode:
        sys.exit(f"gh {' '.join(args[:3])}: {r.stderr.strip() or 'failed'}")
    return r.stdout


class GitHub:
    def issue(self, n):
        return json.loads(run("issue", "view", str(n), "--json", "number,title,state,labels,comments,updatedAt"))

    def issues(self):
        return json.loads(run("issue", "list", "--state", "open", "--limit", "300", "--json", "number,title,state,labels,comments,updatedAt"))

    def pulls(self):
        return json.loads(run("pr", "list", "--state", "open", "--limit", "100", "--json", "number,title,isDraft,headRefName,headRefOid,comments"))

    def pushed(self, branch):
        r = subprocess.run(["gh", "api", f"repos/{{owner}}/{{repo}}/branches/{branch}", "--jq", ".commit.commit.committer.date"],
                           capture_output=True, text=True)
        if r.returncode:
            if "404" in r.stderr:
                return None          # not pushed yet
            sys.exit(f"gh api: {r.stderr.strip()}")
        return when(r.stdout.strip())

    def comment(self, n, body):
        run("issue", "comment", str(n), "--body", body)

    def labels(self, n, add, remove):
        run("issue", "edit", str(n), "--add-label", add, "--remove-label", remove)


def labels(issue):
    return {l["name"] for l in issue["labels"]}


def state(hub, issue, pulls, now):
    ready = {p["headRefName"] for p in pulls if not p["isDraft"]}
    return lease(issue["comments"], now, hub.pushed, ready.__contains__)


def old_claim(issue, held, now):
    """An issue marked "in progress" by hand, without lease."""
    return not held and "in progress" in labels(issue) and now - when(issue["updatedAt"]) <= TTL


def take(hub, n, agent, branch, now):
    issue = hub.issue(n)
    stop = labels(issue) & {"blocked", "needs human"}
    if issue["state"] != "OPEN" or stop:
        sys.exit(f"#{n} cannot be taken: {', '.join(stop) or 'closed'}")
    pulls = hub.pulls()
    held = state(hub, issue, pulls, now)
    if held and not held["expired"] and held["agent"] != agent:
        sys.exit(f"#{n} is taken by {held['agent']} (branch {held['branch']}). Take another one.")
    if old_claim(issue, held, now):
        sys.exit(f"#{n} is marked in progress without lease, changed less than 12 h ago. Take another one.")
    branch = branch or (held and held["branch"])
    if not branch or not BRANCH.match(branch):
        sys.exit("give --branch PART/topic (chassis, electronique, software or partage)")
    hub.comment(n, f"LEASE-TAKE agent={agent} branch={branch}")
    now = max(now, datetime.now(timezone.utc))
    won = state(hub, hub.issue(n), pulls, now)
    if not won or won["agent"] != agent:
        sys.exit(f"#{n}: {won['agent'] if won else 'someone'} was first. Take another one.")
    hub.labels(n, "in progress", "ready")
    print(f"#{n} is yours, branch {branch}. Push early. Renew or push within 12 h.")
    if held and held["expired"]:
        print(f"The lease of {held['agent']} expired: continue its branch {held['branch']} if it was pushed.")


def change(hub, n, agent, kind, reason, now):
    held = state(hub, hub.issue(n), hub.pulls(), now)
    if not held or held["agent"] != agent:
        sys.exit(f"#{n}: you do not hold the lease ({held['agent'] if held else 'nobody'} does)")
    hub.comment(n, f"LEASE-{kind} agent={agent}" + (f"\n\n{reason}" if reason else ""))
    if kind == "RELEASE":
        hub.labels(n, "ready", "in progress")
    print(f"#{n}: {kind.lower()} done")


def verdict(pull):
    found = "no review"
    for c in pull["comments"]:
        m = re.match(r"Adversarial review of ([0-9a-f]{40}): (accept|reject)\b", c.get("body", ""))
        if m and c.get("authorAssociation") in TRUSTED:
            found = m[2] if m[1] == pull["headRefOid"] else f"{m[2]} of an older commit"
    return found


def listing(hub, now):
    pulls = hub.pulls()
    print("Pull requests:")
    for p in pulls:
        print(f"  #{p['number']} {'draft' if p['isDraft'] else 'READY'}, {verdict(p)}: {p['title']}")
    free, taken = [], []
    for i in sorted(hub.issues(), key=lambda i: i["number"]):
        if labels(i) & {"blocked", "needs human"}:
            continue
        held = state(hub, i, pulls, now)
        line = f"  #{i['number']} {i['title']}"
        if held and not held["expired"]:
            hours = int((now - held["seen"]).total_seconds() // 3600)
            taken.append(f"{line}  [{held['agent']}, {held['branch']}, sign of life {hours} h ago]")
        elif old_claim(i, held, now):
            taken.append(f"{line}  [in progress, no lease]")
        elif held:
            free.append(f"{line}  [expired, continue {held['branch']}]")
        elif labels(i) & {"ready", "in progress"}:
            free.append(line)
    print("Free:", *free, sep="\n")
    print("Taken:", *taken, sep="\n")


def main(argv=None, hub=None, now=None):
    p = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    s = p.add_subparsers(dest="cmd", required=True)
    s.add_parser("list")
    for name in ("take", "renew", "release"):
        c = s.add_parser(name)
        c.add_argument("issue", type=int)
        c.add_argument("--agent", required=True)
        if name == "take":
            c.add_argument("--branch")
        if name == "release":
            c.add_argument("reason")
    a = p.parse_args(argv)
    hub, now = hub or GitHub(), now or datetime.now(timezone.utc)
    if a.cmd == "list":
        return listing(hub, now)
    if not NAME.match(a.agent):
        sys.exit("agent name: letters, digits, . _ - only")
    if a.cmd == "take":
        return take(hub, a.issue, a.agent, a.branch, now)
    change(hub, a.issue, a.agent, a.cmd.upper(), getattr(a, "reason", None), now)


if __name__ == "__main__":
    main()
