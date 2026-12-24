# 0005 - Rust flight reference
- Date: 2026-12-24
- Status: accepted for simulation
- Parts affected: software

The [Rust simulator](../../software/simu/README.md) becomes the reference for both drones.
This decision replaces only the sentence in [0003](0003-controle-rust.md)
that gave this role to the Python model.

The coupled kinematics and the descent throttle specific to each drone make
numerical equality with the old controller unsuitable. The Rust replay keeps
the safety scenarios and their thresholds. The Python files, the physics
traces and the interface checks remain available.
