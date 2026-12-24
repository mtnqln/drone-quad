# Vérification du châssis v2 (2026-12-24)
Contrôles par calcul, menés par trois agents indépendants. **Rien n'a été imprimé ni volé.** Leurs scripts jetables ne sont pas dans le repo.

| Contrôle | Résultat |
|---|---|
| Maillages et assemblage | étanches, aucune interférence, 16 perçages de bras alignés |
| Batteries 106x35x25, 116x36x30, 155x48x24 mm | entrent sans toucher les bras |
| Hélices de 10 pouces | 57 mm entre disques, 35 mm jusqu'au Pi |
| Bras à 12 N et couple moteur | 0.39 mm de flèche, sécurité 5.6 |
| Atterrissage dur (39 N par pied et 19.6 N latéral) | sécurité 3.4 |
| Plaques, atterrissage à 5 g sur 2 pieds | sécurité 4.7 |
| Premier mode du châssis | 68 Hz ±15 %, stationnaire à 65-78 Hz |
| Gcode, 300 couches x 2 | dans les limites, rien dans le vide |

| Batterie | Masse en vol | Poussée/poids | Autonomie estimée |
|---|---|---|---|
| 3S 2200 (170 g) | 1.09 kg | 2.9 | 9 à 11 min |
| 3S 5000 (376 g) | 1.30 kg | 2.5 | 16 à 20 min |

**Hypothèses :** 45 MPa dans le plan, 20 MPa entre couches, 800 g de poussée par moteur, masses de composants non pesées.
**Non vérifié :** adhérence et retrait réels, chocs, fatigue, fluage à chaud, cotes officielles des cartes, profondeur de filetage des moteurs, hauteur d'ESC.
