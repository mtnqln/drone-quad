# Liste d'achat (proposition du 2026-12-24)

Rien n'est commandé. Un humain vérifie, valide et achète. Prix indicatifs hors port ; « ~ » = estimation, aucun prix en euros relevé.

| Qté | Pièce | À vérifier avant d'acheter | Prix total |
|---|---|---|---|
| 4 | Moteur A2212 1000 KV | trous M3 en 16 x 19 mm, adaptateurs d'hélice fournis | ~30 € |
| 4 | ESC 30 A BLHeli_S 2-4S | DShot, 68 x 25 mm au plus | ~35 € |
| 2 jeux | Hélices 1045 (2 CW + 2 CCW), dont 1 de rechange | alésage compatible moteur | ~10 € |
| 1 | Contrôleur de vol [SpeedyBee F405 V5](https://www.nextfpv.com/products/speedybee-f405-v5-30x30-flight-controller), **seul, sans le stack ESC** | 30,5 x 30,5 mm, sortie 5 V | ~55 € |
| 1 | Radio FlySky FS-i6X + récepteur FS-iA6B | 4 piles AA en plus | ~65 € |
| 1 | [Batterie LiPo 3S 2200 mAh XT60](https://www.flashrc.com/fr/batteries-de-propulsion-avions-rc/25816-batterie-black-lithium-3s-111v-2200mah-45c-prise-xt60-a2pro.html) | 106 x 35 x 25 mm environ | 25 € |
| 1 | [Chargeur-équilibreur iMax B6](https://www.amazon.fr/%C3%A9quilibr%C3%A9-num%C3%A9rique-Accessoire-t%C3%A9l%C3%A9commande-%C3%89quilibreur/dp/B09KGVXZJD) | ce modèle demande une alimentation 12 V à part | 40 € |
| 1 | Câblage : XT60, fils silicone 14 AWG, gaine | | ~10 € |
| 1 | Visserie : 16 M3x50, 16 M3x8, écrous nylstop, rondelles | | ~12 € |
| 2 | Sangles 20 mm, colliers pour les ESC | | ~6 € |
| 1 | Sécurité : alarme de tension LiPo, sac ignifuge | | ~10 € |

**Total : environ 300 €**, hors port, alimentation 12 V et piles.

## Choix
- Pas de carte de distribution : les ESC se soudent en étoile sur le connecteur XT60, et le contrôleur de vol fournit le 5 V. Ne pas relier les fils rouges des BEC des ESC.
- La centrale inertielle est intégrée au contrôleur de vol.
- Pas de Raspberry Pi ni d'Arduino pour l'instant : le châssis n'accepte qu'une carte. Le contrôleur de vol dépend de la réponse à la [demande 0002](../partage/demandes/0002-architecture-de-calcul.md) : **attendre avant de l'acheter** si de l'IA embarquée est prévue.
- Avant de commander les moteurs : la profondeur des filetages est inconnue ([demande 0001](../partage/demandes/0001-moteurs-et-esc.md)). Mesurer à réception, ajouter des rondelles si besoin.
