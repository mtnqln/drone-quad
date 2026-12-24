# Simulation
Le modèle simule les deux drones à six degrés de liberté.
Le rejeu Python décrit ci-dessous est archivé. Le [rejeu Rust](../simu/tests/rejeu.rs) assure désormais les contrôles de sécurité.
Seules les commandes Rust font avancer le modèle.
Lancer `./software/drone test` depuis la racine.

## Ancien rejeu à 400 Hz, résultats historiques

`modele.py` utilise RK4, des quaternions, un retard moteur et un sol.
Les masses, poussées, inerties et vibrations sont estimées ou calculées.
Pour le grand drone, `specs.py` lit 68 Hz dans `vibrations.premier_mode`
et 63 à 77 Hz dans `vibrations.plage_premier_mode` du châssis.
Le petit utilise 45 Hz et les facteurs de son profil.

- Les graines 201 à 203 croisent cinq fréquences par drone. Roulis et
  tangage doivent rester sous 0,05 rad en valeur absolue les 500 dernières ms.
- Les graines 210 à 216 injectent à 0,4 s une perte radio durable ou
  temporaire, une radio invalide, un gyro figé, un pic ou une IMU non finie.
  La graine 220 teste l’aide, la reprise pilote, la péremption, NaN et le retrait.
- État et source doivent coïncider à chaque pas. Le mixage tolère 2e-6
  par sortie normalisée et le gyro filtré 2e-6 rad/s par axe.
  Lors du pic persistant de 80 rad/s, Python continue d’intégrer après
  l’arrêt. Rust doit conserver les angles et couper les moteurs.
- Sur 19 040 pas par drone, le seuil de 6e-8 rad couvre le maximum mesuré
  de 4,60e-8 rad plus environ un pas de f32 à l’inclinaison initiale de 0,15 rad.
  Le maximum du grand est de 2,69e-8 rad.
- Sur 30 min sans correction, à [0,001, −0,001, 1] rad/s, la compensation
  réduit l’erreur maximale de 0,0411 à 0,0000904 rad face aux angles théoriques.

## Banc Rust à 1 kHz

Le modèle suit la vitesse par Euler à 1 ms. Deux paliers de 4 s imposent
[1, −0,5, 0,25] puis [−1, 0,5, 0] rad/s. Sur leurs 500 dernières ms,
l’erreur doit rester sous 0,01 rad/s. Les tests croisent cinq gains
de 6 à 14 et les fréquences entières de 63 à 80 Hz pour le grand.
Horloge irrégulière, gyro périmé, NaN ou régime manquant arrêtent le banc
dès le défaut à 1 001 ms. La radio expire à 1 051 ms après 50 ms de validité.

Ces simulations ne valident ni la charge du STM32 ni la sécurité en vol.
Les essais réels sont réservés aux humains, d’abord au banc sans hélices.
