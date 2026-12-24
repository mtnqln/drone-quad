# 0004 - Référence de vol Rust
- Date : 2026-12-24
- Statut : acceptée pour la simulation
- Parties touchées : software

Le [simulateur Rust](../../software/simu/README.md) devient la référence des deux drones.
Cette décision remplace uniquement la phrase de la [0003](0003-controle-rust.md)
qui donnait ce rôle au modèle Python.

La cinématique couplée et les gaz de descente propres à chaque drone rendent
l’égalité numérique avec l’ancien contrôleur inadaptée. Le rejeu Rust garde
les scénarios de sécurité et leurs seuils. Les fichiers Python, les traces
de physique et les contrôles d’interfaces restent disponibles.
