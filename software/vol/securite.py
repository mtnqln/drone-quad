"""Superviseur de sécurité et arbitrage pilote humain / IA.

Principes stricts :
- L'armement est refusé si gaz > gaz_max_armement, radio perdue/invalide ou IMU en défaut.
- Perte ou invalidité radio en vol -> FAILSAFE_DESCENTE contrôlée puis FAILSAFE_COUPURE.
- Défaut IMU en vol (invalide, NaN/Inf, gyro figé, pic gyro) -> ARRET_URGENCE immédiat.
- Priorité absolue et immédiate du pilote humain sur toute consigne IA.
- Toute consigne IA est vérifiée (fraîcheur, finitude) et bornée strictement ; en cas de
  défaut IA avec radio saine, repli sûr sur la radio sans coupure brutale.
"""
from __future__ import annotations

from dataclasses import dataclass
import math

from software.contrats import (
    ConsigneIA,
    EtatSecurite,
    MesureIMU,
    TrameRadio,
    TypePanne,
)
from software.specs import ModeleSpecs


def _clamp(val: float, borne_min: float, borne_max: float) -> float:
    if val < borne_min:
        return borne_min
    if val > borne_max:
        return borne_max
    return val


def _triplet_fini(valeurs: tuple[float, float, float]) -> bool:
    return len(valeurs) == 3 and all(math.isfinite(v) for v in valeurs)


@dataclass(frozen=True)
class ConfigSecurite:
    """Seuils de supervision sécurité et d'enveloppe IA."""

    # Armement & radio
    gaz_max_armement: float = 0.05
    timeout_radio_s: float = 0.5
    duree_descente_failsafe_s: float = 3.0
    gaz_failsafe_descente: float = 0.25
    radio_angle_max_rad: float = 0.65
    radio_lacet_max_rad_s: float = 4.5

    # Surveillance IMU
    seuil_pic_gyro_rad_s: float = 35.0
    seuil_accel_max_m_s2: float = 160.0
    nb_echantillons_gyro_fige: int = 20

    # Supervision IA (bornes strictes)
    timeout_ia_s: float = 0.2
    zone_morte_pilote_rad: float = 0.04
    zone_morte_pilote_lacet_rad_s: float = 0.08
    ia_angle_max_rad: float = 0.25
    ia_lacet_max_rad_s: float = 1.0
    ia_gaz_min: float = 0.15
    ia_gaz_max: float = 0.75

    @classmethod
    def depuis_specs(cls, specs: ModeleSpecs) -> ConfigSecurite:
        """Construit les seuils de sécurité à partir de partage/interfaces/software.yaml."""
        return cls(
            timeout_radio_s=specs.timeout_failsafe_radio_s,
            timeout_ia_s=specs.timeout_superviseur_ia_s,
        )


@dataclass(frozen=True)
class DecisionSecurite:
    """Décision produite par le superviseur à chaque cycle de la boucle de vol."""

    etat: EtatSecurite
    autorise_moteurs: bool
    source_consigne: str  # "DESARME", "RADIO", "IA_SUPERVISEE", "FAILSAFE"
    gaz: float
    roulis_rad: float
    tangage_rad: float
    lacet_rad_s: float
    pannes: tuple[TypePanne, ...] = (TypePanne.AUCUNE,)


class SuperviseurSecurite:
    """Machine à états de sécurité et superviseur de consignes IA."""

    def __init__(self, config: ConfigSecurite | None = None) -> None:
        self._config = config if config is not None else ConfigSecurite()
        self._etat = EtatSecurite.DESARME
        self._t_debut_failsafe: float | None = None
        self._derniere_panne_radio: TypePanne = TypePanne.PERTE_RADIO
        self._derniere_panne_urgence: tuple[TypePanne, ...] = (TypePanne.GYRO_INVALIDE,)
        self._dernier_gyro: tuple[float, float, float] | None = None
        self._compteur_gyro_fige: int = 0

    @property
    def config(self) -> ConfigSecurite:
        return self._config

    @property
    def etat(self) -> EtatSecurite:
        return self._etat

    def reinitialiser(self) -> None:
        self._etat = EtatSecurite.DESARME
        self._t_debut_failsafe = None
        self._derniere_panne_radio = TypePanne.PERTE_RADIO
        self._derniere_panne_urgence = (TypePanne.GYRO_INVALIDE,)
        self._dernier_gyro = None
        self._compteur_gyro_fige = 0

    def _verifier_imu(self, imu: MesureIMU | None, en_vol: bool) -> list[TypePanne]:
        pannes: list[TypePanne] = []
        if imu is None:
            return [TypePanne.GYRO_INVALIDE]
        if not math.isfinite(imu.timestamp_s):
            pannes.append(TypePanne.GYRO_INVALIDE)
        if not _triplet_fini(imu.gyro_rad_s):
            pannes.append(TypePanne.GYRO_INVALIDE)
        if not _triplet_fini(imu.accel_m_s2):
            pannes.append(TypePanne.ACCEL_INVALIDE)
        if not imu.valide and not pannes:
            pannes.append(TypePanne.GYRO_INVALIDE)
        if pannes:
            return pannes

        if max(abs(g) for g in imu.gyro_rad_s) > self._config.seuil_pic_gyro_rad_s:
            pannes.append(TypePanne.GYRO_PIC)
        if max(abs(a) for a in imu.accel_m_s2) > self._config.seuil_accel_max_m_s2:
            pannes.append(TypePanne.ACCEL_INVALIDE)

        if en_vol:
            if self._dernier_gyro is not None and imu.gyro_rad_s == self._dernier_gyro:
                self._compteur_gyro_fige += 1
            else:
                self._dernier_gyro = imu.gyro_rad_s
                self._compteur_gyro_fige = 1
            if self._compteur_gyro_fige >= self._config.nb_echantillons_gyro_fige:
                pannes.append(TypePanne.GYRO_FIGE)
        else:
            self._dernier_gyro = None
            self._compteur_gyro_fige = 0

        return pannes

    def _verifier_radio(self, t_s: float, radio: TrameRadio | None) -> TypePanne | None:
        if radio is None:
            return TypePanne.PERTE_RADIO
        champs = (
            radio.timestamp_s,
            radio.gaz,
            radio.roulis_rad,
            radio.tangage_rad,
            radio.lacet_rad_s,
            radio.rssi_pct,
        )
        if not all(math.isfinite(v) for v in champs):
            return TypePanne.RADIO_INVALIDE
        if radio.gaz < 0.0 or radio.gaz > 1.0:
            return TypePanne.RADIO_INVALIDE
        if not radio.lien_ok:
            return TypePanne.PERTE_RADIO
        if (t_s - radio.timestamp_s) > self._config.timeout_radio_s:
            return TypePanne.PERTE_RADIO
        return None

    def _manches_pilote_neutres(self, radio: TrameRadio) -> bool:
        return (
            abs(radio.roulis_rad) <= self._config.zone_morte_pilote_rad
            and abs(radio.tangage_rad) <= self._config.zone_morte_pilote_rad
            and abs(radio.lacet_rad_s) <= self._config.zone_morte_pilote_lacet_rad_s
        )

    def _decision_radio(
        self,
        radio: TrameRadio,
        pannes: tuple[TypePanne, ...] = (TypePanne.AUCUNE,),
    ) -> DecisionSecurite:
        return DecisionSecurite(
            etat=EtatSecurite.ARME,
            autorise_moteurs=True,
            source_consigne="RADIO",
            gaz=_clamp(radio.gaz, 0.0, 1.0),
            roulis_rad=_clamp(radio.roulis_rad, -self._config.radio_angle_max_rad, self._config.radio_angle_max_rad),
            tangage_rad=_clamp(radio.tangage_rad, -self._config.radio_angle_max_rad, self._config.radio_angle_max_rad),
            lacet_rad_s=_clamp(radio.lacet_rad_s, -self._config.radio_lacet_max_rad_s, self._config.radio_lacet_max_rad_s),
            pannes=pannes,
        )

    def _arbitrer_pilote_ou_ia(
        self,
        t_s: float,
        radio: TrameRadio,
        consigne_ia: ConsigneIA | None,
    ) -> DecisionSecurite:
        # Priorité absolue et immédiate au pilote humain
        if not radio.mode_ia or not self._manches_pilote_neutres(radio):
            return self._decision_radio(radio)

        # Mode IA demandé et manches pilote neutres : vérification stricte de la consigne IA
        if consigne_ia is None:
            return self._decision_radio(radio, pannes=(TypePanne.IA_TIMEOUT,))

        champs_ia = (
            consigne_ia.timestamp_s,
            consigne_ia.roulis_rad,
            consigne_ia.tangage_rad,
            consigne_ia.lacet_rad_s,
            consigne_ia.poussee_norm,
        )
        if not all(math.isfinite(v) for v in champs_ia):
            return self._decision_radio(radio, pannes=(TypePanne.IA_INVALIDE,))

        age_ia = t_s - consigne_ia.timestamp_s
        if age_ia < -1e-6:
            return self._decision_radio(radio, pannes=(TypePanne.IA_INVALIDE,))
        if age_ia > self._config.timeout_ia_s:
            return self._decision_radio(radio, pannes=(TypePanne.IA_TIMEOUT,))

        if not consigne_ia.actif:
            return self._decision_radio(radio)

        return DecisionSecurite(
            etat=EtatSecurite.ARME,
            autorise_moteurs=True,
            source_consigne="IA_SUPERVISEE",
            gaz=_clamp(consigne_ia.poussee_norm, self._config.ia_gaz_min, self._config.ia_gaz_max),
            roulis_rad=_clamp(consigne_ia.roulis_rad, -self._config.ia_angle_max_rad, self._config.ia_angle_max_rad),
            tangage_rad=_clamp(consigne_ia.tangage_rad, -self._config.ia_angle_max_rad, self._config.ia_angle_max_rad),
            lacet_rad_s=_clamp(consigne_ia.lacet_rad_s, -self._config.ia_lacet_max_rad_s, self._config.ia_lacet_max_rad_s),
            pannes=(TypePanne.AUCUNE,),
        )

    def evaluer(
        self,
        t_s: float,
        radio: TrameRadio | None,
        imu: MesureIMU | None,
        consigne_ia: ConsigneIA | None = None,
    ) -> DecisionSecurite:
        """Évalue l'état de sécurité et produit la consigne validée."""
        en_vol = self._etat in (EtatSecurite.ARME, EtatSecurite.FAILSAFE_DESCENTE)

        if not math.isfinite(t_s):
            if en_vol or self._etat == EtatSecurite.ARRET_URGENCE:
                self._etat = EtatSecurite.ARRET_URGENCE
                return DecisionSecurite(
                    etat=EtatSecurite.ARRET_URGENCE,
                    autorise_moteurs=False,
                    source_consigne="FAILSAFE",
                    gaz=0.0,
                    roulis_rad=0.0,
                    tangage_rad=0.0,
                    lacet_rad_s=0.0,
                    pannes=(TypePanne.GYRO_INVALIDE,),
                )
            return DecisionSecurite(
                etat=EtatSecurite.DESARME,
                autorise_moteurs=False,
                source_consigne="DESARME",
                gaz=0.0,
                roulis_rad=0.0,
                tangage_rad=0.0,
                lacet_rad_s=0.0,
                pannes=(TypePanne.GYRO_INVALIDE,),
            )

        pannes_imu = self._verifier_imu(imu, en_vol=en_vol)
        panne_radio = self._verifier_radio(t_s, radio)

        # Arrêt d'urgence verrouillé tant que le pilote n'a pas désarmé sur un matériel sain
        if self._etat == EtatSecurite.ARRET_URGENCE:
            if not pannes_imu and panne_radio is None and radio is not None and not radio.armement:
                self.reinitialiser()
                return DecisionSecurite(
                    etat=EtatSecurite.DESARME,
                    autorise_moteurs=False,
                    source_consigne="DESARME",
                    gaz=0.0,
                    roulis_rad=0.0,
                    tangage_rad=0.0,
                    lacet_rad_s=0.0,
                    pannes=(TypePanne.AUCUNE,),
                )
            pannes_courantes = tuple(pannes_imu) if pannes_imu else self._derniere_panne_urgence
            return DecisionSecurite(
                etat=EtatSecurite.ARRET_URGENCE,
                autorise_moteurs=False,
                source_consigne="FAILSAFE",
                gaz=0.0,
                roulis_rad=0.0,
                tangage_rad=0.0,
                lacet_rad_s=0.0,
                pannes=pannes_courantes,
            )

        # Tout défaut IMU en vol ou en coupure failsafe -> ARRET_URGENCE immédiat
        if pannes_imu:
            toutes = list(pannes_imu)
            if panne_radio is not None:
                toutes.append(panne_radio)
            pannes_tuple = tuple(dict.fromkeys(toutes))
            if self._etat != EtatSecurite.DESARME:
                self._etat = EtatSecurite.ARRET_URGENCE
                self._derniere_panne_urgence = pannes_tuple
                self._t_debut_failsafe = None
                return DecisionSecurite(
                    etat=EtatSecurite.ARRET_URGENCE,
                    autorise_moteurs=False,
                    source_consigne="FAILSAFE",
                    gaz=0.0,
                    roulis_rad=0.0,
                    tangage_rad=0.0,
                    lacet_rad_s=0.0,
                    pannes=pannes_tuple,
                )
            return DecisionSecurite(
                etat=EtatSecurite.DESARME,
                autorise_moteurs=False,
                source_consigne="DESARME",
                gaz=0.0,
                roulis_rad=0.0,
                tangage_rad=0.0,
                lacet_rad_s=0.0,
                pannes=pannes_tuple,
            )

        # État DESARME : armement autorisé uniquement si radio valide + gaz bas + IMU saine
        if self._etat == EtatSecurite.DESARME:
            if panne_radio is not None:
                return DecisionSecurite(
                    etat=EtatSecurite.DESARME,
                    autorise_moteurs=False,
                    source_consigne="DESARME",
                    gaz=0.0,
                    roulis_rad=0.0,
                    tangage_rad=0.0,
                    lacet_rad_s=0.0,
                    pannes=(panne_radio,),
                )
            assert radio is not None and imu is not None
            if radio.armement and radio.gaz <= self._config.gaz_max_armement:
                self._etat = EtatSecurite.ARME
                self._t_debut_failsafe = None
                self._dernier_gyro = imu.gyro_rad_s
                self._compteur_gyro_fige = 1
                return self._arbitrer_pilote_ou_ia(t_s, radio, consigne_ia)
            return DecisionSecurite(
                etat=EtatSecurite.DESARME,
                autorise_moteurs=False,
                source_consigne="DESARME",
                gaz=0.0,
                roulis_rad=0.0,
                tangage_rad=0.0,
                lacet_rad_s=0.0,
                pannes=(TypePanne.AUCUNE,),
            )

        # État FAILSAFE_COUPURE : moteurs coupés jusqu'à retour radio valide désarmé
        if self._etat == EtatSecurite.FAILSAFE_COUPURE:
            if panne_radio is None and radio is not None and not radio.armement:
                self.reinitialiser()
                return DecisionSecurite(
                    etat=EtatSecurite.DESARME,
                    autorise_moteurs=False,
                    source_consigne="DESARME",
                    gaz=0.0,
                    roulis_rad=0.0,
                    tangage_rad=0.0,
                    lacet_rad_s=0.0,
                    pannes=(TypePanne.AUCUNE,),
                )
            panne_active = panne_radio if panne_radio is not None else self._derniere_panne_radio
            return DecisionSecurite(
                etat=EtatSecurite.FAILSAFE_COUPURE,
                autorise_moteurs=False,
                source_consigne="FAILSAFE",
                gaz=0.0,
                roulis_rad=0.0,
                tangage_rad=0.0,
                lacet_rad_s=0.0,
                pannes=(panne_active,),
            )

        # États ARME ou FAILSAFE_DESCENTE
        if panne_radio is not None:
            if self._etat == EtatSecurite.ARME:
                self._etat = EtatSecurite.FAILSAFE_DESCENTE
                self._t_debut_failsafe = t_s
            self._derniere_panne_radio = panne_radio
            assert self._t_debut_failsafe is not None
            if (t_s - self._t_debut_failsafe) >= self._config.duree_descente_failsafe_s:
                self._etat = EtatSecurite.FAILSAFE_COUPURE
                return DecisionSecurite(
                    etat=EtatSecurite.FAILSAFE_COUPURE,
                    autorise_moteurs=False,
                    source_consigne="FAILSAFE",
                    gaz=0.0,
                    roulis_rad=0.0,
                    tangage_rad=0.0,
                    lacet_rad_s=0.0,
                    pannes=(panne_radio,),
                )
            return DecisionSecurite(
                etat=EtatSecurite.FAILSAFE_DESCENTE,
                autorise_moteurs=True,
                source_consigne="FAILSAFE",
                gaz=_clamp(self._config.gaz_failsafe_descente, 0.0, 1.0),
                roulis_rad=0.0,
                tangage_rad=0.0,
                lacet_rad_s=0.0,
                pannes=(panne_radio,),
            )

        # Radio saine en ARME ou reprise depuis FAILSAFE_DESCENTE
        assert radio is not None
        self._t_debut_failsafe = None
        if not radio.armement:
            self._etat = EtatSecurite.DESARME
            self._dernier_gyro = None
            self._compteur_gyro_fige = 0
            return DecisionSecurite(
                etat=EtatSecurite.DESARME,
                autorise_moteurs=False,
                source_consigne="DESARME",
                gaz=0.0,
                roulis_rad=0.0,
                tangage_rad=0.0,
                lacet_rad_s=0.0,
                pannes=(TypePanne.AUCUNE,),
            )

        self._etat = EtatSecurite.ARME
        return self._arbitrer_pilote_ou_ia(t_s, radio, consigne_ia)
