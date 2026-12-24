# 0007 - An automatic test bench accepts or rejects a chassis
- Date: 2026-12-24
- Status: accepted
- Parts affected: chassis

**Context.** Versions 2.1 and 1.1 were checked with scripts for each drone. The strength calculations were run once, with scripts that are not in the repository. A new shape would need all this work again.
**Decision.** The next chassis versions go through one common test bench. It takes any architecture described by the same small interface, runs all the tests alone, and answers **accepted** or **rejected** with the reasons and the numbers.
**Consequences.** The limits are written before the design and are the same for all candidates. A test that cannot run counts as a failure, never as a success. The bench must reject known bad designs, such as version 2.0 with its hollow bolts. It compares calculations: only a printed and measured part proves the real strength. The current versions can be printed without waiting for it.
