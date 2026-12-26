# 0009 - Chassis safety factor of 2
- Date: 2026-12-26
- Status: accepted
- Parts affected: chassis

**Context.** Decision 0007 asks for a minimum safety factor agreed by a human. Until now the bench calculated the factors and did not judge them. It only refused a chassis that breaks before a 5 g landing.
**Decision.** By the user: in every calculated load case, the plastic must carry **at least 2 times** the expected load. The bench refuses a chassis below 2.

**Consequences.**
- Large drone: lowest factor 2.86, nothing changes.
- Small drone: the upper deck screws were at 1.98 with 0.2 N·m. Their maximum torque becomes **0.19 N·m**. No part changes, nothing to print again.
- The ideas `bolted` (1.22) and `tubes` (1.51) are refused until they are made stronger.
- The strength of the plastic is still a `hypothese`: 2 on paper is not yet 2 on the real part. Drops and motor heat are not covered.
