# Port IA

Le port reçoit les commandes d'une IA et les transmet au noyau de vol.
L'IA peut être écrite en Python, en C ou en Rust : seul le format des messages compte.
L'IA demande, le noyau décide. Elle ne peut ni commander les moteurs, ni armer, ni annuler un arrêt.
Tout est testé en simulation. La liaison physique (UART, SPI...) reste à choisir.

## Envoyer une commande en Python

```python
import binascii, struct
def trame(type_, sequence, contenu=b"", validite_ms=100):
    corps = struct.pack("<BBIHB", 0x10, type_, sequence, validite_ms, len(contenu)) + contenu
    return b"\xaa\x55" + corps + struct.pack("<H", binascii.crc_hqx(corps, 0xFFFF))
trame(1, 1, struct.pack("<4f", 0.125, -0.125, 1.0, 0.5))   # roulis, tangage, lacet, gaz
```

| Type | Sens | Contenu |
|---|---|---|
| 1 | aide au pilotage | 4 flottants : roulis et tangage (rad), lacet (rad/s), gaz (0 à 1) |
| 2 | retrait de l'aide | vide |
| 3 | demande des capacités | vide |
| 131 | réponse au type 3 | version, puis types acceptés |
| 128 | état du drone | 28 octets, voir plus bas |

- Augmenter `sequence` à chaque message. Après 1 s sans message accepté, elle peut repartir de zéro.
- Une commande expire après `validite_ms`, 200 ms au plus. Il faut donc la renvoyer régulièrement.
- Message abîmé, inconnu, trop vieux ou déjà vu : ignoré et compté.

## Format, octet par octet

`AA 55`, version (1), type (1), séquence (4), validité en ms (2), longueur (1), contenu (0 à 32), CRC-16 (2).
Octet de poids faible d'abord. Le CRC (CCITT-FALSE) couvre tout sauf `AA 55` et lui-même. Exemples des types 1, 2 et 3 :

```text
aa551001010000006400100000003e000000be0000803f0000003f7cc5
aa5510020200000064000062e3
aa55100303000000640000d01c
```

État (128) : mode (0 repos, 1 pilotage, 2 descente, 3 coupure, 4 arrêt), source (0 aucune, 1 radio, 2 IA, 3 descente), dernier type accepté, dernière erreur, 3 angles (rad), 3 vitesses (rad/s).
Erreurs : 1 bruit, 2 coupure, 3 version ou taille, 4 CRC, 5 expirée, 6 séquence, 7 commande ou contenu.

## Ajouter une commande
Dans [`commandes.rs`](src/commandes.rs) : un cas dans `lire`, son numéro dans `CAPACITES`. Le type 250 des tests sert d'exemple. Le décodeur ne change pas. Une fonction que le noyau ne sait pas encore faire demande aussi du code dans le noyau.
Nouveau type : version mineure. Format ou sens modifié : version majeure.

## Côté drone
À chaque pas : `Port::pas(t, octets)` (8 octets au plus), puis `aide(t)` transmis à `Vol::pas`. Dater à la réception, avec l'horloge du drone. Appeler `fin()` si la liaison se coupe.
Le CRC détecte les erreurs, il n'identifie pas l'émetteur. Mesures : `cargo run --release -p port --example mesure`. Environ 3,7 % du temps de la puce à 8 kHz, estimé et non mesuré.
