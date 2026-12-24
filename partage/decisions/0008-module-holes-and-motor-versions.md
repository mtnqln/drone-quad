# 0008 - Small drone module holes, and one mount version per motor size
- Date: 2026-12-24
- Status: accepted
- Parts affected: chassis, electronique

**Context.** Decision 0002 asks for module holes 70 mm apart. It was written before the small drone, whose front and rear holes are 40 mm apart. The motors are not bought yet and may change.
**Decision.** By the user:
1. The front and rear holes of the small drone stay 40 mm apart. Its center holes, and all holes of the large drone, stay at 70 mm. This completes decision 0002.
2. The motor mounts stay versatile: one printable version per motor size, for both drones. Each version must pass the whole chassis bench.

**Consequences.** Front and side modules do not swap between the two drones. The bench accepts 40 and 70 mm for the small drone. The motor versions are done in [issue 134](https://github.com/mtnqln/drone-quad/issues/134).
