# Compte rendu du petit drone

**Un seul bloc suffit.** Le corps de 260 mm s'imprime en une pièce : 130 g, environ 11 h 30, sans support. Les calculs ne montrent aucun défaut bloquant pour un vol sans chute. Rien n'est encore imprimé. Détail : [`VERIFICATION.md`](VERIFICATION.md).

## Choix techniques
| Choix | Raison |
|---|---|
| 260 mm, hélices de 5 pouces | à peu près le plus grand quad en un bloc sur un plateau de 225 mm |
| Bras prolongés en croix sous la batterie | la première version cassait à l'atterrissage (sécurité 1.0) ; celle-ci monte à 3.8 |
| Protections séparées, 4 pièces | elles cassent avant le corps et se remplacent en moins d'une heure d'impression |
| Fentes pour les moteurs | acceptent le 2205 (16x19) et le 2306 ou 2207 (16x16), sans perte de solidité calculée |
| Batterie sous la plaque | libère le dessus pour les cartes et baisse le centre de gravité |
| Bordure de 5 mm à l'impression | les bouts de bras sont loin du centre et peuvent se décoller |

**Un bloc ou plusieurs ?** Un bras cassé oblige à refaire les 11 h 30. Cinq blocs vissés éviteraient cela, mais ajouteraient environ 15 g et des jonctions. Si tu casses souvent un bras, il faudra passer à cette version.

## Modules
| Emplacement | Exemple fourni | Masse max |
|---|---|---|
| Étage, mêmes trous que le grand drone | Pi, Pi Zero ou contrôleur de vol | 250 g avec une caméra de 20 g |
| Avant, sous la plaque | Pi Camera 3 inclinable | 80 g, avec 150 g au plus sur l'étage |

## Limites
- **Chute :** environ 5 cm sur sol dur suffisent à casser le corps. Coller des patins en mousse sous les pieds.
- **Murs :** la protection casse vers 0.5 à 1 m/s de face. Elle évite que l'hélice touche un mur droit.
- **Doigts et rideaux :** les arceaux sont sous les pales, ils ne protègent pas des contacts par le dessus. Ne pas voler près de quelqu'un.
- **Vibrations :** résonances probables avec les moteurs (180 à 220 Hz). Équilibrer les hélices et monter le contrôleur sur amortisseurs.
- **Non vérifié :** masses et poussée réelles, adhérence, fatigue, chaleur, résistance de l'étage et du support caméra.

## Avant de tout imprimer
1. Imprimer le plateau 2 (2 protections, 1 h 50) et vérifier qu'un moteur s'y monte.
2. Imprimer le corps (plateau 1), en surveillant la première couche : une pièce ratée coûte 130 g.
3. Imprimer de nouveau le plateau 2, puis le plateau 3 si tu veux les modules.
