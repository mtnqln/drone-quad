# 0006 - Our own flight firmware, a Rust answer to Betaflight
- Date: 2026-12-24
- Status: accepted
- Parts affected: software

**Context.** Betaflight is the usual flight firmware. It is written in C, has a very large number of settings and is hard for a beginner. The user wants to rewrite that role in Rust, not only to fly these two drones.
**Decision.** The software part aims to replace Betaflight, with three rules, in this order:
1. **Safe.** The motors never start by surprise, every fault has a known reaction, and tests prove it. `unsafe` code stays in small hardware modules.
2. **Fast.** Low-level Rust, no operating system, no allocation. Every gain is measured, on the chip when possible.
3. **Simple.** Good values by default, few settings, clear words. A beginner can set up a drone without a forum.

It is a new design, not a translation: we keep the features that serve our drones and leave out the rest. The AI port stays separate and never drives the motors.
**Consequences.** Betaflight is a source for facts, such as pins and protocols. Its code is under the GPL v3 licence: never copy or translate it here unless the user chooses that licence for this project. One board is supported first. A comparison with Betaflight must use the same board and the same test, otherwise it is only an estimate.
