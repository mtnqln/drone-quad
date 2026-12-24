---
id: "0008"
de: electronique
a: chassis
statut: fermee
date: 2026-12-24
bloquant: true
---
## Besoin
Grand drone, 440 mm. Le [kit GEPRC proposé](../../electronique/grand-drone/ACHATS.md) place l’ESC 4 en 1 sous le contrôleur au centre.
Le motif M3 de 30,5 × 30,5 mm est prévu. Quelle hauteur et quelle surface restent disponibles avec les silentblocs, les vis, la batterie et l’étage ?
Publier les limites et vérifier le passage des trois fils rallongés par bras, du XT60 et du condensateur.
L’encombrement réel du kit reste à confirmer par électronique.

## Réponse
**Oui, la pile passe au centre**, sans changer les pièces imprimées. Calcul rejoué par `chassis/grand-drone/build.sh`, rien n'est monté.
- **Enveloppe :** 62 x 62 mm et 27 mm de haut au plus, cartes, silentblocs, écrous et composants compris. Il reste 3 mm sous l'étage.
- **Vis :** M3x30 au plus, tête sous la plaque haute. Les trois batteries validées passent dessous avec leur sangle.
- **Fils moteurs :** 3 fils par bras (nappe de 8 x 3 mm) entre les boulons, puis à côté de l'entretoise. Trajet de 190 mm environ. Ajouter une marge, déduire les fils du moteur.
- **XT60 :** par la fenêtre arrière de la plaque haute, avec une batterie de 116 mm au plus. Non vérifié avec celle de 155 mm.
- **Condensateur :** Ø 13 x 28 mm au plus, couché à côté de la pile.
- **Petit drone :** même enveloppe et mêmes vis.
- **Raspberry Pi :** elle va sur l'étage quand la pile occupe le centre.

**À confirmer par l'électronique :** dimensions réelles de la pile montée, connecteurs et fils soudés compris, dans `esc.dimensions_LxlxH`. Chaleur : non calculée, 50 °C au plus au contact du PLA+.

The real size will be measured, see issue 26.
