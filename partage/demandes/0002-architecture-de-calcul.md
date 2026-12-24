---
id: "0002"
de: electronique
a: software
statut: fermee
date: 2026-12-24
bloquant: true
---
## Besoin
Quelle architecture de calcul ? Le choix des cartes en dépend.
- Un Arduino Uno peut suffire à un vol simple, mais pas à de l'IA embarquée.
- Un Raspberry Pi convient à l'IA, mais Linux n'est pas temps réel : la stabilisation va plutôt sur un microcontrôleur dédié.
- Le châssis n'accepte aujourd'hui qu'UNE carte. En prévoir deux impose une demande à la partie chassis.

Renseigner `vol.pile_logicielle` et `ia.fonctions` dans `software.yaml`, puis répondre ici.

## Réponse
V1 proposée dans software.yaml 0.2.0 et software/README.md. Un seul
contrôleur Betaflight avec IMU, aucune IA embarquée. Pas de second support
à prévoir. Électronique, vérifier UART iBus, quatre sorties DShot et
montage amorti avec le châssis avant de fermer cette demande.
Ces hypothèses ne valident aucun achat.
Mise à jour : Betaflight est remplacé par Rust ([décision 0003](../decisions/0003-controle-rust.md)). L’UART i-BUS et les sorties DShot restent suivis dans la demande 0004, le montage amorti dans la 0008.
