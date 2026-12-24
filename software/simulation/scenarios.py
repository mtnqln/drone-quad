"""Scénarios reproductibles de simulation physique, capteurs et injection de pannes.

Fournit :
- `ResultatScenario` : structure traçable conservant graine, paramètres, provenance des
  entrées (`hypothese`/`calcule`/`exigence`), attendus, observés, écarts et verdict.
- `JournalSimulation` : séries temporelles complètes d'un vol simulé en boucle fermée.
- `simuler_boucle_fermee(...)` : exécute une boucle complète (dynamique 6-DOF + capteurs
  IMU + injection de pannes + contrôleur arbitraire).
- `executer_scenarios_physique(specs=None)` : suite de référence à graines fixes.
"""
from __future__ import annotations

from dataclasses import dataclass, field
import math
import sys
from typing import Callable

from software.contrats import (
    CommandeMoteurs,
    EtatDrone,
    EtatSecurite,
    MesureIMU,
    TrameRadio,
    TypePanne,
)
from software.specs import GRAVITE_M_S2, ModeleSpecs, charger_specs, drone_cli

from software.simulation.capteurs import (
    ConfigCapteurs,
    InjecteurPannes,
    PanneProgrammee,
    SimulateurCapteurs,
)
from software.simulation.modele import (
    DynamiqueQuadX,
    ParametresDynamique,
    poussee_equilibre_norm,
)

ControleurFn = Callable[[TrameRadio, MesureIMU, EtatDrone, float], CommandeMoteurs]
RadioFn = Callable[[float], TrameRadio]


def _pic_spectral_hz(signal: list[float], fs_hz: float, f_min_hz: float = 5.0) -> tuple[float, float]:
    """Détecte la fréquence dominante (>= f_min_hz) et son ratio pic/médiane par FFT."""
    n = len(signal)
    if n < 4:
        raise ValueError("Signal trop court pour l'analyse spectrale.")
    try:
        import numpy as np  # type: ignore[import-not-found]

        arr = np.asarray(signal, dtype=float)
        arr = arr - float(np.mean(arr))
        spectre = np.abs(np.fft.rfft(arr))
        freqs = np.fft.rfftfreq(n, d=1.0 / fs_hz)
        masque = freqs >= f_min_hz
        freqs_f = freqs[masque]
        spectre_f = spectre[masque]
        idx = int(np.argmax(spectre_f))
        mediane = float(np.median(spectre_f)) + 1e-12
        return float(freqs_f[idx]), float(spectre_f[idx]) / mediane
    except ImportError:
        moy = sum(signal) / n
        centre = [v - moy for v in signal]
        mags: list[tuple[float, float]] = []
        for k in range(1, n // 2 + 1):
            freq = k * fs_hz / n
            if freq < f_min_hz:
                continue
            angle_base = -2.0 * math.pi * k / n
            re = sum(x * math.cos(angle_base * i) for i, x in enumerate(centre))
            im = sum(x * math.sin(angle_base * i) for i, x in enumerate(centre))
            mags.append((freq, math.hypot(re, im)))
        freqs_list = [f for f, _ in mags]
        spec_list = [m for _, m in mags]
        idx_max = max(range(len(spec_list)), key=spec_list.__getitem__)
        trie = sorted(spec_list)
        mediane = trie[len(trie) // 2] + 1e-12
        return freqs_list[idx_max], spec_list[idx_max] / mediane


@dataclass(frozen=True)
class ResultatScenario:
    """Résultat traçable et reproductible d'un scénario de simulation."""

    nom: str
    graine: int
    parametres: dict[str, object]
    statuts_entrees: dict[str, str]
    attendu: dict[str, object]
    observe: dict[str, object]
    ecart: dict[str, float]
    reussi: bool
    notes: str = ""


@dataclass
class JournalSimulation:
    """Journal temporel complet d'une simulation en boucle fermée."""

    graine: int
    dt_s: float
    temps_s: list[float] = field(default_factory=list)
    etats: list[EtatDrone] = field(default_factory=list)
    mesures_imu: list[MesureIMU] = field(default_factory=list)
    trames_radio: list[TrameRadio] = field(default_factory=list)
    commandes: list[CommandeMoteurs] = field(default_factory=list)
    pannes_injectees: list[tuple[TypePanne, ...]] = field(default_factory=list)

    @property
    def nb_pas(self) -> int:
        return len(self.temps_s)

    @property
    def gyros_rad_s(self) -> list[tuple[float, float, float]]:
        return [m.gyro_rad_s for m in self.mesures_imu]

    @property
    def altitudes_m(self) -> list[float]:
        return [e.position_m[2] for e in self.etats]

    @property
    def attitudes_rad(self) -> list[tuple[float, float, float]]:
        return [e.attitude_rad for e in self.etats]

    @property
    def poussee_max_observee_N(self) -> float:
        if not self.etats:
            return 0.0
        return max(max(e.poussees_moteurs_N) for e in self.etats)


def simuler_boucle_fermee(
    specs: ModeleSpecs,
    controleur_fn: ControleurFn,
    duree_s: float,
    dt_s: float = 0.0025,
    graine: int = 42,
    injecteur: InjecteurPannes | None = None,
    etat_initial: EtatDrone | None = None,
    radio_fn: RadioFn | None = None,
    *,
    parametres_dynamique: ParametresDynamique | None = None,
    config_capteurs: ConfigCapteurs | None = None,
) -> JournalSimulation:
    """Exécute une boucle fermée complète : capteurs -> contrôleur -> dynamique 6-DOF.

    `controleur_fn(radio, imu, etat_vrai, t_s) -> CommandeMoteurs`
    """
    if not (math.isfinite(duree_s) and duree_s > 0.0):
        raise ValueError(f"duree_s invalide ({duree_s!r}) : doit être finie et > 0.")
    if not (math.isfinite(dt_s) and dt_s > 0.0):
        raise ValueError(f"dt_s invalide ({dt_s!r}) : doit être fini et > 0.")

    if injecteur is not None:
        injecteur.reinitialiser()

    dynamique = DynamiqueQuadX(
        specs=specs,
        parametres=parametres_dynamique,
        etat_initial=etat_initial,
    )
    capteurs = SimulateurCapteurs(
        specs=specs,
        config=config_capteurs,
        graine=graine,
        injecteur=injecteur,
    )

    m_eq = poussee_equilibre_norm(specs)
    nb_pas = max(1, int(round(duree_s / dt_s)))
    journal = JournalSimulation(graine=int(graine), dt_s=float(dt_s))

    for k in range(nb_pas):
        t_s = round(k * dt_s, 12)
        if radio_fn is not None:
            radio_brute = radio_fn(t_s)
        else:
            radio_brute = TrameRadio(
                timestamp_s=t_s,
                lien_ok=True,
                armement=True,
                mode_ia=False,
                gaz=m_eq,
                roulis_rad=0.0,
                tangage_rad=0.0,
                lacet_rad_s=0.0,
                rssi_pct=100.0,
            )

        radio = capteurs.filtrer_radio(radio_brute)
        etat_courant = dynamique.etat
        imu = capteurs.mesurer_imu(
            etat_courant,
            force_specifique_corps_m_s2=dynamique.force_specifique_corps_m_s2,
        )
        pannes = (
            injecteur.pannes_actives(t_s) if injecteur is not None else (TypePanne.AUCUNE,)
        )
        if not pannes:
            pannes = (TypePanne.AUCUNE,)

        cmd = controleur_fn(radio, imu, etat_courant, t_s)
        etat_suivant = dynamique.pas(cmd, dt_s)

        journal.temps_s.append(t_s)
        journal.trames_radio.append(radio)
        journal.mesures_imu.append(imu)
        journal.commandes.append(cmd)
        journal.etats.append(etat_suivant)
        journal.pannes_injectees.append(pannes)

    return journal


def _etat_stationnaire(specs: ModeleSpecs, altitude_m: float = 2.0) -> EtatDrone:
    f_eq = poussee_equilibre_norm(specs) * min(specs.poussee_max_moteur_N, specs.poussee_max_chassis_N)
    return EtatDrone(
        timestamp_s=0.0,
        position_m=(0.0, 0.0, altitude_m),
        vitesse_m_s=(0.0, 0.0, 0.0),
        attitude_rad=(0.0, 0.0, 0.0),
        vitesses_angulaires_rad_s=(0.0, 0.0, 0.0),
        poussees_moteurs_N=(f_eq, f_eq, f_eq, f_eq),
        au_sol=False,
    )


def _statuts_combines(
    params_dyn: ParametresDynamique,
    cfg_capteurs: ConfigCapteurs | None = None,
) -> dict[str, str]:
    statuts = params_dyn.dictionnaire_statuts()
    if cfg_capteurs is not None:
        statuts.update(cfg_capteurs.dictionnaire_statuts())
    return statuts


def executer_scenarios_physique(specs: ModeleSpecs | None = None) -> list[ResultatScenario]:
    """Exécute la suite reproductible des scénarios physiques et d'injection de pannes."""
    sp = charger_specs() if specs is None else specs
    params_nom = ParametresDynamique.depuis_specs(sp)
    cfg_nom = ConfigCapteurs.depuis_specs(sp)
    m_eq = poussee_equilibre_norm(sp)
    dt = 0.0025
    resultats: list[ResultatScenario] = []

    # 1. Repos au sol (moteurs coupés)
    def ctrl_coupe(radio: TrameRadio, imu: MesureIMU, etat: EtatDrone, t: float) -> CommandeMoteurs:
        return CommandeMoteurs(t, (0.0, 0.0, 0.0, 0.0), EtatSecurite.DESARME, "DESARME")

    j_sol = simuler_boucle_fermee(sp, ctrl_coupe, duree_s=1.0, dt_s=dt, graine=101)
    z_min = min(j_sol.altitudes_m)
    z_max = max(j_sol.altitudes_m)
    toujours_au_sol = all(e.au_sol for e in j_sol.etats)
    resultats.append(
        ResultatScenario(
            nom="repos_au_sol",
            graine=101,
            parametres={"duree_s": 1.0, "dt_s": dt, "moteurs": (0.0, 0.0, 0.0, 0.0)},
            statuts_entrees=_statuts_combines(params_nom, cfg_nom),
            attendu={"z_m": 0.0, "au_sol": True},
            observe={"z_min_m": z_min, "z_max_m": z_max, "au_sol": toujours_au_sol},
            ecart={"z_max_abs_m": max(abs(z_min), abs(z_max))},
            reussi=(z_min == 0.0 and z_max == 0.0 and toujours_au_sol),
        )
    )

    # 2. Vol stationnaire à poussée d'équilibre
    def ctrl_hover(radio: TrameRadio, imu: MesureIMU, etat: EtatDrone, t: float) -> CommandeMoteurs:
        return CommandeMoteurs(t, (m_eq, m_eq, m_eq, m_eq), EtatSecurite.ARME, "RADIO")

    j_hover = simuler_boucle_fermee(
        sp,
        ctrl_hover,
        duree_s=2.0,
        dt_s=dt,
        graine=102,
        etat_initial=_etat_stationnaire(sp, altitude_m=2.0),
    )
    z_fin = j_hover.etats[-1].position_m[2]
    derive_att = max(max(abs(a) for a in e.attitude_rad) for e in j_hover.etats)
    f_max_obs = j_hover.poussee_max_observee_N
    ecart_z = abs(z_fin - 2.0)
    resultats.append(
        ResultatScenario(
            nom="stationnaire_equilibre",
            graine=102,
            parametres={"duree_s": 2.0, "dt_s": dt, "m_eq": m_eq, "altitude_cible_m": 2.0},
            statuts_entrees=_statuts_combines(params_nom, cfg_nom),
            attendu={
                "altitude_m": 2.0,
                "derive_attitude_rad": 0.0,
                "poussee_max_limite_N": sp.poussee_max_chassis_N,
            },
            observe={
                "altitude_finale_m": z_fin,
                "derive_attitude_max_rad": derive_att,
                "poussee_max_observee_N": f_max_obs,
            },
            ecart={"altitude_m": ecart_z, "attitude_rad": derive_att},
            reussi=(ecart_z < 1e-4 and derive_att < 1e-6 and f_max_obs <= sp.poussee_max_chassis_N),
        )
    )

    # 3. Signes des couples Quad-X en repère FLU
    delta = 0.05
    vitesses_signes: dict[str, float] = {}
    for axe, cmd_m in (
        ("roulis_p", (m_eq - delta, m_eq - delta, m_eq + delta, m_eq + delta)),
        ("tangage_q", (m_eq + delta, m_eq - delta, m_eq + delta, m_eq - delta)),
        ("lacet_r", (m_eq + delta, m_eq - delta, m_eq - delta, m_eq + delta)),
    ):
        dyn = DynamiqueQuadX(sp, etat_initial=_etat_stationnaire(sp, altitude_m=2.0))
        for _ in range(20):
            dyn.pas(cmd_m, dt_s=dt)
        idx = {"roulis_p": 0, "tangage_q": 1, "lacet_r": 2}[axe]
        vitesses_signes[axe] = dyn.etat.vitesses_angulaires_rad_s[idx]

    signes_ok = all(v > 0.0 for v in vitesses_signes.values())
    resultats.append(
        ResultatScenario(
            nom="signes_couples_quad_x_flu",
            graine=103,
            parametres={"delta_commande": delta, "dt_s": dt, "nb_pas": 20},
            statuts_entrees=params_nom.dictionnaire_statuts(),
            attendu={"roulis_p_positif": True, "tangage_q_positif": True, "lacet_r_positif": True},
            observe=vitesses_signes,
            ecart={k: max(0.0, -v) for k, v in vitesses_signes.items()},
            reussi=signes_ok,
        )
    )

    # 4. Panne moteur partielle (50 % sur M1)
    params_panne = ParametresDynamique.depuis_specs(sp, facteurs_moteurs=(0.5, 1.0, 1.0, 1.0))
    j_panne = simuler_boucle_fermee(
        sp,
        ctrl_hover,
        duree_s=0.15,
        dt_s=dt,
        graine=104,
        etat_initial=_etat_stationnaire(sp, altitude_m=2.0),
        parametres_dynamique=params_panne,
    )
    p_fin, q_fin, r_fin = j_panne.etats[-1].vitesses_angulaires_rad_s
    panne_ok = p_fin > 0.2 and q_fin < -0.2 and r_fin < -0.01
    resultats.append(
        ResultatScenario(
            nom="panne_moteur_partielle_m1",
            graine=104,
            parametres={"facteurs_moteurs": (0.5, 1.0, 1.0, 1.0), "duree_s": 0.15, "dt_s": dt},
            statuts_entrees=_statuts_combines(params_panne, cfg_nom),
            attendu={"p_min_rad_s": 0.2, "q_max_rad_s": -0.2, "r_max_rad_s": -0.01},
            observe={"p_rad_s": p_fin, "q_rad_s": q_fin, "r_rad_s": r_fin},
            ecart={
                "p_deficit": max(0.0, 0.2 - p_fin),
                "q_deficit": max(0.0, q_fin + 0.2),
                "r_deficit": max(0.0, r_fin + 0.01),
            },
            reussi=panne_ok,
        )
    )

    # 5. Vibration structurale détectée par FFT
    gx_signal = [g[0] for g in j_hover.gyros_rad_s]
    f_pic, snr_pic = _pic_spectral_hz(gx_signal, fs_hz=1.0 / dt)
    ecart_freq = abs(f_pic - sp.premier_mode_vibration_hz)
    resultats.append(
        ResultatScenario(
            nom="vibration_structurale_fft",
            graine=102,
            parametres={
                "frequence_cible_hz": sp.premier_mode_vibration_hz,
                "fs_hz": 1.0 / dt,
                "nb_echantillons": len(gx_signal),
            },
            statuts_entrees=_statuts_combines(params_nom, cfg_nom),
            attendu={"frequence_pic_hz": sp.premier_mode_vibration_hz, "snr_min": 20.0},
            observe={"frequence_pic_hz": f_pic, "snr": snr_pic},
            ecart={"frequence_hz": ecart_freq},
            reussi=(ecart_freq <= 1.0 and snr_pic >= 20.0),
        )
    )

    # 6. Injection déterministe des 6 pannes capteurs / radio
    injecteur_complet = InjecteurPannes(
        (
            PanneProgrammee(TypePanne.PERTE_RADIO, debut_s=0.10, fin_s=0.15),
            PanneProgrammee(TypePanne.RADIO_INVALIDE, debut_s=0.20, fin_s=0.25),
            PanneProgrammee(TypePanne.GYRO_FIGE, debut_s=0.30, fin_s=0.35),
            PanneProgrammee(TypePanne.GYRO_PIC, debut_s=0.40, fin_s=0.45, amplitude=30.0),
            PanneProgrammee(TypePanne.GYRO_INVALIDE, debut_s=0.50, fin_s=0.55),
            PanneProgrammee(TypePanne.ACCEL_INVALIDE, debut_s=0.60, fin_s=0.65),
        )
    )
    j_pannes = simuler_boucle_fermee(
        sp,
        ctrl_hover,
        duree_s=0.75,
        dt_s=dt,
        graine=106,
        injecteur=injecteur_complet,
        etat_initial=_etat_stationnaire(sp, altitude_m=2.0),
    )
    nb_perte_radio = sum(
        1 for t, r in zip(j_pannes.temps_s, j_pannes.trames_radio)
        if 0.10 <= t < 0.15 and not r.lien_ok
    )
    nb_radio_inv = sum(
        1 for t, r in zip(j_pannes.temps_s, j_pannes.trames_radio)
        if 0.20 <= t < 0.25 and math.isnan(r.gaz)
    )
    gyros_figes = [
        m.gyro_rad_s for t, m in zip(j_pannes.temps_s, j_pannes.mesures_imu)
        if 0.30 <= t < 0.35
    ]
    nb_gyro_pic = sum(
        1 for t, m in zip(j_pannes.temps_s, j_pannes.mesures_imu)
        if 0.40 <= t < 0.45 and max(abs(v) for v in m.gyro_rad_s) > 20.0
    )
    nb_gyro_inv = sum(
        1 for t, m in zip(j_pannes.temps_s, j_pannes.mesures_imu)
        if 0.50 <= t < 0.55 and (not m.valide) and all(math.isnan(v) for v in m.gyro_rad_s)
    )
    nb_accel_inv = sum(
        1 for t, m in zip(j_pannes.temps_s, j_pannes.mesures_imu)
        if 0.60 <= t < 0.65 and (not m.valide) and all(math.isnan(v) for v in m.accel_m_s2)
    )
    attendu_fenetre = int(round(0.05 / dt))  # 20 échantillons par fenêtre de 50 ms
    fige_constant = len(gyros_figes) == attendu_fenetre and len(set(gyros_figes)) == 1
    toutes_pannes_ok = (
        nb_perte_radio == attendu_fenetre
        and nb_radio_inv == attendu_fenetre
        and fige_constant
        and nb_gyro_pic == attendu_fenetre
        and nb_gyro_inv == attendu_fenetre
        and nb_accel_inv == attendu_fenetre
    )
    resultats.append(
        ResultatScenario(
            nom="injection_pannes_radio_imu",
            graine=106,
            parametres={"duree_s": 0.75, "dt_s": dt, "echantillons_par_fenetre": attendu_fenetre},
            statuts_entrees=_statuts_combines(params_nom, cfg_nom),
            attendu={"echantillons_detectes_par_panne": attendu_fenetre, "gyro_fige_unique": 1},
            observe={
                "perte_radio": nb_perte_radio,
                "radio_invalide": nb_radio_inv,
                "gyro_fige_valeurs_uniques": len(set(gyros_figes)),
                "gyro_pic": nb_gyro_pic,
                "gyro_invalide": nb_gyro_inv,
                "accel_invalide": nb_accel_inv,
            },
            ecart={
                "perte_radio": float(abs(nb_perte_radio - attendu_fenetre)),
                "radio_invalide": float(abs(nb_radio_inv - attendu_fenetre)),
                "gyro_fige": float(abs(len(set(gyros_figes)) - 1)),
                "gyro_pic": float(abs(nb_gyro_pic - attendu_fenetre)),
                "gyro_invalide": float(abs(nb_gyro_inv - attendu_fenetre)),
                "accel_invalide": float(abs(nb_accel_inv - attendu_fenetre)),
            },
            reussi=toutes_pannes_ok,
        )
    )

    # 7. Reproductibilité bit-à-bit à graine fixe
    j_rep1 = simuler_boucle_fermee(
        sp, ctrl_hover, duree_s=0.5, dt_s=dt, graine=107, etat_initial=_etat_stationnaire(sp, 2.0)
    )
    j_rep2 = simuler_boucle_fermee(
        sp, ctrl_hover, duree_s=0.5, dt_s=dt, graine=107, etat_initial=_etat_stationnaire(sp, 2.0)
    )
    identique = (j_rep1.etats == j_rep2.etats) and (j_rep1.mesures_imu == j_rep2.mesures_imu)
    resultats.append(
        ResultatScenario(
            nom="reproductibilite_graine_fixe",
            graine=107,
            parametres={"duree_s": 0.5, "dt_s": dt},
            statuts_entrees=_statuts_combines(params_nom, cfg_nom),
            attendu={"identique_bit_a_bit": True},
            observe={"identique_bit_a_bit": identique},
            ecart={"differences": 0.0 if identique else 1.0},
            reussi=identique,
        )
    )

    return resultats


def _executer_cli() -> int:
    resultats = executer_scenarios_physique(charger_specs(drone_cli()))
    tous_ok = True
    print(f"{'Scénario':<30} {'Graine':>6} {'Statut':>8}  Observations clés")
    print("-" * 80)
    for r in resultats:
        statut = "OK" if r.reussi else "ECHEC"
        if not r.reussi:
            tous_ok = False
        print(f"{r.nom:<30} {r.graine:>6} {statut:>8}  {r.observe}")
    nb_ok = sum(1 for r in resultats if r.reussi)
    print("-" * 80)
    print(f"Total : {nb_ok}/{len(resultats)} scénarios réussis.")
    return 0 if tous_ok else 1


if __name__ == "__main__":
    sys.exit(_executer_cli())
