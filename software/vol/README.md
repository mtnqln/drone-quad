# Vol
Le noyau Rust stabilise les deux drones simulés.
Il filtre le gyroscope et estime les angles en simple précision.
Le pilote garde la priorité sur l’aide automatique.
Seuls les humains peuvent essayer le matériel, d’abord sans hélices.

## Rejeu à 400 Hz

Le noyau utilise `no_std`, sans allocation ni pilote matériel.
`gyro.rs` applique sur chaque axe un coupe-bande fixe (Q = 2) au premier
mode du châssis puis un passe-bas PT1 à 90 Hz.
`attitude.rs` additionne les incréments avec compensation de Kahan.
Entre 0,5 et 1,5 g, l’accéléromètre corrige roulis et tangage (2 s).
`cascade.rs` limite les intégrales et mélange les commandes Quad-X.

- `guard.rs` exige une radio et une IMU valides et des gaz au plus à 0,05
  au démarrage. La première trame reste sous contrôle radio.
- L’IA ne commande aucun moteur. Elle exige une demande explicite, des
  manches neutres et une consigne active, finie et âgée de 0 à 200 ms.
  Sinon la radio saine reprend la main. Limites IA de ±0,25 rad en
  inclinaison, ±1 rad/s en lacet et 0,15 à 0,75 pour les gaz.
- Une radio perdue, future, invalide, hors gaz [0, 1] ou de plus de 500 ms
  déclenche une descente simulée à gaz 0,25 puis la coupure après 3 s.
- En marche, une IMU invalide, un dépassement de 35 rad/s ou 160 m/s²
  par axe ou 20 gyros identiques provoquent l’arrêt immédiat.
  Un capteur immobile quantifié peut aussi le déclencher. Après arrêt
  ou coupure, le pilote doit désarmer avec une IMU saine.

## Banc indépendant à 1 kHz

Axes avant, gauche, haut. Le premier pas fixe le drone, la bande et le
suivi éventuel du régime mécanique. Le gyro et le régime doivent dater
du pas courant. La radio reste valable 50 ms. Tout défaut termine le test.
Une nouvelle instance est nécessaire pour recommencer ou changer de drone.
Le banc ne détecte pas un capteur figé qui renouvelle son horodatage.

`frames.rs` vérifie hors ligne 14 voies i-BUS et les mots aller DShot
de deux octets avec inversion explicite de la somme. Aucun étalonnage,
décodage du régime ESC ou comportement de panne en vol n’est validé.
