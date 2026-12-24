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
Le vol transforme les vitesses du corps en dérivées des angles ZYX au
point milieu, à 400 ou 500 Hz. Près de la verticale, si le cosinus du tangage
passe sous 0,0001 en valeur absolue, la conversion échoue et le vol s’arrête.
`cascade.rs` limite les intégrales et mélange les commandes Quad-X.

- `guard.rs` exige une radio et une IMU valides et des gaz au plus à 0,05
  au démarrage. La première trame reste sous contrôle radio.
- L’IA ne commande aucun moteur. Elle exige une demande explicite, des
  manches neutres et une consigne active, finie et âgée de 0 à 200 ms.
  Sinon la radio saine reprend la main. Limites IA de ±0,25 rad en
  inclinaison, ±1 rad/s en lacet et 0,15 à 0,75 pour les gaz.
- Une radio perdue, future, invalide, hors gaz [0, 1] ou de plus de 500 ms
  déclenche une descente simulée aux gaz du profil puis la coupure après 3 s.
- En marche, une IMU invalide, un dépassement de 35 rad/s ou 160 m/s²
  par axe ou 50 ms de gyro identique provoquent l’arrêt immédiat.
  Un capteur immobile quantifié peut aussi le déclencher. Après arrêt
  ou coupure, le pilote doit désarmer avec une IMU saine.

Le retard admissible de 2,5 ms correspond à un tour à 400 Hz et au
plus petit retard supplémentaire testé stable en simulation. C’est une
hypothèse pour une panne brève. Un top en avance, une date IMU future,
régressive ou modifiée à date égale, un âge IMU ou un retard supplémentaire
au-delà de cette limite verrouillent l’arrêt. Sans appel, le logiciel ne
peut pas couper avant le retour de la boucle. Un chien de garde matériel reste à étudier.
Le PID, les délais de sécurité et l’intégration utilisent le temps écoulé.
Une IMU inchangée conserve sa date. Le signal est maintenu entre observations
et la correction d’accélération ne compte chaque date qu’une fois.

## Tilt and gyro bias

In flight the accelerometer does not see gravity. Across the propellers it only sees air drag,
which follows the tilt with a delay (about 7 s for `grand-drone`, 3.5 s for `petit-drone`).
`observer.rs` predicts this drag from the tilt and compares it with the measurement.
The gap slowly corrects the tilt and the roll and pitch gyro bias (0.02 rad/s at most).
The correction is bounded, so a shock or a gust moves the estimate only a little.

With a bias of 0.01 rad/s on roll and pitch, the true tilt stays under 1.5 deg, then goes back to zero.

- `Profil::drag` is the linear drag divided by the mass. **It is an assumption, never measured.**
- If the real drag is half the assumed one, a tilt held for 20 s can be wrong by 12 deg on `grand-drone`.
- Not observable with a gyro and an accelerometer: the yaw bias, an accelerometer bias
  (0.2 m/s² looks like 1.2 deg on each axis), and any slow tilt if there is no drag at all.
  Position or speed measurements would be needed, for example optical flow.

## Banc indépendant à 1 kHz

Axes avant, gauche, haut. Le premier pas fixe le drone, la bande et le
suivi éventuel du régime mécanique. Le gyro et le régime doivent dater
du pas courant. La radio reste valable 50 ms. Tout défaut termine le test.
Une nouvelle instance est nécessaire pour recommencer ou changer de drone.
Le banc ne détecte pas un capteur figé qui renouvelle son horodatage.

`frames.rs` vérifie hors ligne 14 voies i-BUS et les mots aller DShot
de deux octets avec inversion explicite de la somme. Aucun étalonnage,
décodage du régime ESC ou comportement de panne en vol n’est validé.
