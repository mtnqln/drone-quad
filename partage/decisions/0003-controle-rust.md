# 0003 - Rust control core
- Date: 2026-12-24
- Status: accepted for simulation
- Parts affected: software, electronique, chassis

**Context.** Request 0002 proposed Betaflight. The project lead asks to replace it with a light and modular Rust layer.

**Decision.** The regulator, the filter and the supervision form a Rust library with no standard library and no allocation. The virtual bench on a computer provides the inputs. The Python model remains an independent reference.

**Consequences.** Compatibility with an existing firmware is no longer enough to qualify a board. No hardware target is validated. Requests 0006 and 0007 state the information to share. The tests do not prejudge either CPU load on a board or behavior in flight.
