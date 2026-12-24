# 0002 - One single attachment for all modules
- Date: 2026-12-24
- Status: accepted
- Parts affected: chassis, electronique, software

**Context.** The user wants to be able to add a camera, an AI chip, etc. without redoing the chassis.
**Decision.** 12 identical M3 holes on both plates, in pairs spaced 70 mm apart: 4 in the center for a deck on standoffs, 2 on each side. Rejected: a deck on the Pi holes (depends on the board) and printed rails (play and wear in PLA).
**Consequences.** The pattern no longer changes without a major version. Every module follows the masses in `chassis.modules`. V1 flies without a module.
