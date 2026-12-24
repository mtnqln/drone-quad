# 0004 - Two drones, big and small
- Date: 2026-12-24
- Status: accepted
- Parts affected: chassis, electronique, software

**Context.** The user wants a second, smaller drone, for indoors. Its components are different.
**Decision.** `grand-drone` (440 mm) and `petit-drone` (260 mm, one piece). In `partage/interfaces/`, the big drone files keep their path, the small drone files go in `petit-drone/`.
**Consequences.** The existing tools and tests keep working. `spec.py check` checks both. Issue 6 proposes the same separation for electronics and software.
