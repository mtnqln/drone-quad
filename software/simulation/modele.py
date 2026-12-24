"""Modèle physique 6-DOF d'un quadricoptère en X (repère corps FLU / monde ENU).

Toutes les grandeurs de masse, géométrie, inertie et limites structurales sont
issues de `software.specs.charger_specs()` et alignées sur `MOTEURS_QUAD_X`
(`software.contrats`). Les paramètres aérodynamiques non encore mesurés au banc
sont explicitement étiquetés comme hypothèses dans `provenance`.
"""
from __future__ import annotations

from dataclasses import dataclass, replace
import math

from software.contrats import CommandeMoteurs, EtatDrone, MOTEURS_QUAD_X
from software.specs import GRAVITE_M_S2, ModeleSpecs

_Vec3 = tuple[float, float, float]
_Vec4 = tuple[float, float, float, float]


def poussee_equilibre_norm(specs: ModeleSpecs) -> float:
    """Calcule la commande moteur normalisée [0, 1] d'équilibre stationnaire.

    m_i = (masse_totale * g) / (4 * poussee_max_moteur_N)
    """
    if specs.masse_totale_kg <= 0.0 or specs.poussee_max_moteur_N <= 0.0:
        raise ValueError("La masse totale et la poussée max moteur doivent être strictement positives.")
    poussee_eff_max = min(specs.poussee_max_moteur_N, specs.poussee_max_chassis_N)
    if poussee_eff_max <= 0.0:
        raise ValueError("La limite structurale de poussée doit être strictement positive.")
    return (specs.masse_totale_kg * GRAVITE_M_S2) / (4.0 * poussee_eff_max)


def _euler_vers_quaternion(roll: float, pitch: float, yaw: float) -> _Vec4:
    """Convertit des angles d'Euler ZYX (roll, pitch, yaw) en quaternion unitaire (w, x, y, z)."""
    cr, sr = math.cos(0.5 * roll), math.sin(0.5 * roll)
    cp, sp = math.cos(0.5 * pitch), math.sin(0.5 * pitch)
    cy, sy = math.cos(0.5 * yaw), math.sin(0.5 * yaw)
    return (
        cy * cp * cr + sy * sp * sr,
        cy * cp * sr - sy * sp * cr,
        cy * sp * cr + sy * cp * sr,
        sy * cp * cr - cy * sp * sr,
    )


def _normaliser_quaternion(q: _Vec4) -> _Vec4:
    norme = math.sqrt(q[0] * q[0] + q[1] * q[1] + q[2] * q[2] + q[3] * q[3])
    if norme <= 0.0 or not math.isfinite(norme):
        return (1.0, 0.0, 0.0, 0.0)
    inv = 1.0 / norme
    return (q[0] * inv, q[1] * inv, q[2] * inv, q[3] * inv)


def _quaternion_vers_euler(q: _Vec4) -> _Vec3:
    """Convertit un quaternion unitaire (w, x, y, z) en angles ZYX (roll, pitch, yaw)."""
    w, x, y, z = _normaliser_quaternion(q)
    sinr_cosp = 2.0 * (w * x + y * z)
    cosr_cosp = 1.0 - 2.0 * (x * x + y * y)
    roll = math.atan2(sinr_cosp, cosr_cosp)

    sinp = max(-1.0, min(1.0, 2.0 * (w * y - z * x)))
    pitch = math.asin(sinp)

    siny_cosp = 2.0 * (w * z + x * y)
    cosy_cosp = 1.0 - 2.0 * (y * y + z * z)
    yaw = math.atan2(siny_cosp, cosy_cosp)
    return (roll, pitch, yaw)


def _rot_corps_vers_monde(q: _Vec4, v: _Vec3) -> _Vec3:
    """Applique la rotation corps FLU -> monde ENU par quaternion unitaire."""
    w, qx, qy, qz = q
    vx, vy, vz = v
    tx = 2.0 * (qy * vz - qz * vy)
    ty = 2.0 * (qz * vx - qx * vz)
    tz = 2.0 * (qx * vy - qy * vx)
    return (
        vx + w * tx + (qy * tz - qz * ty),
        vy + w * ty + (qz * tx - qx * tz),
        vz + w * tz + (qx * ty - qy * tx),
    )


def _rot_monde_vers_corps(q: _Vec4, v: _Vec3) -> _Vec3:
    """Applique la rotation monde ENU -> corps FLU (quaternion conjugué)."""
    return _rot_corps_vers_monde((q[0], -q[1], -q[2], -q[3]), v)


def _derivee_quaternion(q: _Vec4, omega: _Vec3) -> _Vec4:
    """Calcule dq/dt = 0.5 * q (x) (0, p, q, r)."""
    w, x, y, z = q
    p, qr, r = omega
    return (
        0.5 * (-x * p - y * qr - z * r),
        0.5 * (w * p + y * r - z * qr),
        0.5 * (w * qr - x * r + z * p),
        0.5 * (w * r + x * qr - y * p),
    )


@dataclass(frozen=True)
class ParametresDynamique:
    """Paramètres physiques du modèle 6-DOF avec provenance explicite."""

    masse_kg: float
    inertie_kg_m2: _Vec3
    bras_levier_xy_m: float
    poussee_max_moteur_N: float
    poussee_max_chassis_N: float
    gravite_m_s2: float = GRAVITE_M_S2
    constante_temps_moteur_s: float = 0.025
    ratio_couple_poussee_m: float = 0.016
    trainee_lineaire_N_s_m: float = 0.15
    amortissement_angulaire_N_m_s_rad: float = 0.002
    facteurs_moteurs: _Vec4 = (1.0, 1.0, 1.0, 1.0)
    vent_monde_m_s: _Vec3 = (0.0, 0.0, 0.0)
    couple_perturbation_N_m: _Vec3 = (0.0, 0.0, 0.0)
    statuts_parametres: tuple[tuple[str, str], ...] = ()

    def __post_init__(self) -> None:
        if not (math.isfinite(self.masse_kg) and self.masse_kg > 0.0):
            raise ValueError("masse_kg doit être finie et strictement positive.")
        if len(self.inertie_kg_m2) != 3 or any(
            not math.isfinite(i) or i <= 0.0 for i in self.inertie_kg_m2
        ):
            raise ValueError("inertie_kg_m2 doit contenir 3 inerties finies > 0.")
        if not (math.isfinite(self.bras_levier_xy_m) and self.bras_levier_xy_m > 0.0):
            raise ValueError("bras_levier_xy_m doit être fini et > 0.")
        if not (math.isfinite(self.poussee_max_moteur_N) and self.poussee_max_moteur_N > 0.0):
            raise ValueError("poussee_max_moteur_N doit être finie et > 0.")
        if not (math.isfinite(self.poussee_max_chassis_N) and self.poussee_max_chassis_N > 0.0):
            raise ValueError("poussee_max_chassis_N doit être finie et > 0.")
        if not (math.isfinite(self.constante_temps_moteur_s) and self.constante_temps_moteur_s >= 0.0):
            raise ValueError("constante_temps_moteur_s doit être finie et >= 0.")
        if len(self.facteurs_moteurs) != 4 or any(
            not math.isfinite(f) or f < 0.0 for f in self.facteurs_moteurs
        ):
            raise ValueError("facteurs_moteurs doit contenir 4 facteurs finis >= 0.")

    @classmethod
    def depuis_specs(
        cls,
        specs: ModeleSpecs,
        *,
        poussee_max_moteur_N: float | None = None,
        constante_temps_moteur_s: float = 0.025,
        ratio_couple_poussee_m: float = 0.016,
        trainee_lineaire_N_s_m: float = 0.15,
        amortissement_angulaire_N_m_s_rad: float = 0.002,
        facteurs_moteurs: _Vec4 = (1.0, 1.0, 1.0, 1.0),
        vent_monde_m_s: _Vec3 = (0.0, 0.0, 0.0),
        couple_perturbation_N_m: _Vec3 = (0.0, 0.0, 0.0),
    ) -> ParametresDynamique:
        """Construit les paramètres dynamiques directement depuis `ModeleSpecs`."""
        statuts = (
            ("masse_totale_kg", specs.provenance.get("masse_totale_kg", ("hypothese", ""))[0]),
            ("inertie_kg_m2", specs.provenance.get("inertie_kg_m2", ("calcule", ""))[0]),
            ("rayon_moteur_m", specs.provenance.get("rayon_moteur_m", ("calcule", ""))[0]),
            ("poussee_max_moteur_N", specs.provenance.get("poussee_max_moteur_N", ("hypothese", ""))[0]),
            ("poussee_max_chassis_N", specs.provenance.get("poussee_max_chassis_N", ("calcule", ""))[0]),
            ("constante_temps_moteur_s", "hypothese"),
            ("ratio_couple_poussee_m", "hypothese"),
            ("trainee_lineaire_N_s_m", "hypothese"),
            ("amortissement_angulaire_N_m_s_rad", "hypothese"),
        )
        return cls(
            masse_kg=specs.masse_totale_kg,
            inertie_kg_m2=specs.inertie_kg_m2,
            bras_levier_xy_m=specs.bras_levier_xy_m,
            poussee_max_moteur_N=(
                specs.poussee_max_moteur_N
                if poussee_max_moteur_N is None
                else float(poussee_max_moteur_N)
            ),
            poussee_max_chassis_N=specs.poussee_max_chassis_N,
            constante_temps_moteur_s=constante_temps_moteur_s,
            ratio_couple_poussee_m=ratio_couple_poussee_m,
            trainee_lineaire_N_s_m=trainee_lineaire_N_s_m,
            amortissement_angulaire_N_m_s_rad=amortissement_angulaire_N_m_s_rad,
            facteurs_moteurs=facteurs_moteurs,
            vent_monde_m_s=vent_monde_m_s,
            couple_perturbation_N_m=couple_perturbation_N_m,
            statuts_parametres=statuts,
        )

    def dictionnaire_statuts(self) -> dict[str, str]:
        """Retourne un dictionnaire `{parametre: statut}` pour les rapports de scénarios."""
        return dict(self.statuts_parametres)


class DynamiqueQuadX:
    """Intégrateur 6-DOF (RK4 + quaternion) d'un quadricoptère en X Betaflight.

    Repères :
    - Monde ENU (+Z haut, sol en z = 0.0 m).
    - Corps FLU (+X avant, +Y gauche, +Z haut).
    """

    def __init__(
        self,
        specs: ModeleSpecs,
        parametres: ParametresDynamique | None = None,
        etat_initial: EtatDrone | None = None,
        facteurs_moteurs: _Vec4 | None = None,
    ) -> None:
        self.specs = specs
        params = (
            parametres
            if parametres is not None
            else ParametresDynamique.depuis_specs(specs)
        )
        if facteurs_moteurs is not None:
            params = replace(params, facteurs_moteurs=facteurs_moteurs)
        self.parametres = params
        self._etat = self._etat_par_defaut()
        self._force_specifique_corps_m_s2: _Vec3 = (0.0, 0.0, self.parametres.gravite_m_s2)
        self.reinitialiser(etat_initial)

    @staticmethod
    def _etat_par_defaut() -> EtatDrone:
        return EtatDrone(
            timestamp_s=0.0,
            position_m=(0.0, 0.0, 0.0),
            vitesse_m_s=(0.0, 0.0, 0.0),
            attitude_rad=(0.0, 0.0, 0.0),
            vitesses_angulaires_rad_s=(0.0, 0.0, 0.0),
            poussees_moteurs_N=(0.0, 0.0, 0.0, 0.0),
            au_sol=True,
        )

    @property
    def etat(self) -> EtatDrone:
        return self._etat

    @property
    def force_specifique_corps_m_s2(self) -> _Vec3:
        """Force spécifique vraie (accéléromètre idéal) en repère corps FLU."""
        return self._force_specifique_corps_m_s2

    def reinitialiser(self, etat_initial: EtatDrone | None = None) -> EtatDrone:
        etat = self._etat_par_defaut() if etat_initial is None else etat_initial
        limite = self.parametres.poussee_max_chassis_N
        poussees = tuple(max(0.0, min(limite, float(f))) for f in etat.poussees_moteurs_N)
        z = max(0.0, float(etat.position_m[2]))
        au_sol = bool(etat.au_sol and z <= 0.0)
        self._etat = EtatDrone(
            timestamp_s=float(etat.timestamp_s),
            position_m=(float(etat.position_m[0]), float(etat.position_m[1]), z),
            vitesse_m_s=(
                float(etat.vitesse_m_s[0]),
                float(etat.vitesse_m_s[1]),
                float(etat.vitesse_m_s[2]),
            ),
            attitude_rad=(
                float(etat.attitude_rad[0]),
                float(etat.attitude_rad[1]),
                float(etat.attitude_rad[2]),
            ),
            vitesses_angulaires_rad_s=(
                float(etat.vitesses_angulaires_rad_s[0]),
                float(etat.vitesses_angulaires_rad_s[1]),
                float(etat.vitesses_angulaires_rad_s[2]),
            ),
            poussees_moteurs_N=(poussees[0], poussees[1], poussees[2], poussees[3]),
            au_sol=au_sol,
        )
        self._force_specifique_corps_m_s2 = self._calculer_force_specifique(self._etat)
        return self._etat

    def _valider_entrees(
        self,
        commandes_moteurs: _Vec4 | CommandeMoteurs,
        dt_s: float,
    ) -> _Vec4:
        if not isinstance(dt_s, (int, float)) or not math.isfinite(dt_s) or dt_s <= 0.0:
            raise ValueError(f"dt_s invalide ({dt_s!r}) : doit être fini et strictement positif.")
        brut = (
            commandes_moteurs.moteurs
            if isinstance(commandes_moteurs, CommandeMoteurs)
            else commandes_moteurs
        )
        if not isinstance(brut, (tuple, list)) or len(brut) != 4:
            raise ValueError("commandes_moteurs doit contenir exactement 4 valeurs (M1..M4).")
        valeurs: list[float] = []
        for idx, val in enumerate(brut):
            if not isinstance(val, (int, float)) or not math.isfinite(val):
                raise ValueError(f"Commande moteur M{idx + 1} non finie : {val!r}")
            fval = float(val)
            if fval < 0.0 or fval > 1.0:
                raise ValueError(
                    f"Commande moteur M{idx + 1} hors bornes [0.0, 1.0] : {fval}"
                )
            valeurs.append(fval)
        return (valeurs[0], valeurs[1], valeurs[2], valeurs[3])

    def _poussees_cibles(self, commandes: _Vec4) -> _Vec4:
        p = self.parametres
        f_max_eff = min(p.poussee_max_moteur_N, p.poussee_max_chassis_N)
        cibles = []
        for cmd, facteur in zip(commandes, p.facteurs_moteurs):
            f_cible = cmd * f_max_eff * facteur
            cibles.append(max(0.0, min(p.poussee_max_chassis_N, f_cible)))
        return (cibles[0], cibles[1], cibles[2], cibles[3])

    def _poussees_a_instant(self, f0: _Vec4, f_cible: _Vec4, s: float) -> _Vec4:
        tau = self.parametres.constante_temps_moteur_s
        limite = self.parametres.poussee_max_chassis_N
        if tau <= 0.0:
            return f_cible
        facteur = 1.0 - math.exp(-s / tau)
        res = []
        for fi, fc in zip(f0, f_cible):
            val = fi + facteur * (fc - fi)
            res.append(max(0.0, min(limite, val)))
        return (res[0], res[1], res[2], res[3])

    def _couples_corps(self, poussees: _Vec4, omega: _Vec3) -> _Vec3:
        p = self.parametres
        bras = p.bras_levier_xy_m
        k_yaw = p.ratio_couple_poussee_m
        tau_x = bras * sum(m.signe_roulis * f for m, f in zip(MOTEURS_QUAD_X, poussees))
        tau_y = bras * sum(m.signe_tangage * f for m, f in zip(MOTEURS_QUAD_X, poussees))
        tau_z = k_yaw * sum(m.signe_lacet * f for m, f in zip(MOTEURS_QUAD_X, poussees))

        c_ang = p.amortissement_angulaire_N_m_s_rad
        px, py, pz = p.couple_perturbation_N_m
        return (
            tau_x - c_ang * omega[0] + px,
            tau_y - c_ang * omega[1] + py,
            tau_z - c_ang * omega[2] + pz,
        )

    def _acceleration_monde(self, q: _Vec4, vel: _Vec3, poussees: _Vec4) -> _Vec3:
        p = self.parametres
        f_tot = poussees[0] + poussees[1] + poussees[2] + poussees[3]
        f_monde = _rot_corps_vers_monde(q, (0.0, 0.0, f_tot))
        c_lin = p.trainee_lineaire_N_s_m
        wx, wy, wz = p.vent_monde_m_s
        inv_m = 1.0 / p.masse_kg
        return (
            (f_monde[0] - c_lin * (vel[0] - wx)) * inv_m,
            (f_monde[1] - c_lin * (vel[1] - wy)) * inv_m,
            (f_monde[2] - c_lin * (vel[2] - wz)) * inv_m - p.gravite_m_s2,
        )

    def _acceleration_angulaire(self, omega: _Vec3, poussees: _Vec4) -> _Vec3:
        ixx, iyy, izz = self.parametres.inertie_kg_m2
        tx, ty, tz = self._couples_corps(poussees, omega)
        p_rate, q_rate, r_rate = omega
        return (
            (tx - (izz - iyy) * q_rate * r_rate) / ixx,
            (ty - (ixx - izz) * r_rate * p_rate) / iyy,
            (tz - (iyy - ixx) * p_rate * q_rate) / izz,
        )

    def _calculer_force_specifique(self, etat: EtatDrone) -> _Vec3:
        g = self.parametres.gravite_m_s2
        q = _euler_vers_quaternion(*etat.attitude_rad)
        if etat.au_sol:
            return _rot_monde_vers_corps(q, (0.0, 0.0, g))
        a_monde = self._acceleration_monde(q, etat.vitesse_m_s, etat.poussees_moteurs_N)
        return _rot_monde_vers_corps(q, (a_monde[0], a_monde[1], a_monde[2] + g))

    def _derivees(
        self,
        vel: _Vec3,
        q: _Vec4,
        omega: _Vec3,
        poussees: _Vec4,
    ) -> tuple[_Vec3, _Vec3, _Vec4, _Vec3]:
        q_norm = _normaliser_quaternion(q)
        dpos = vel
        dvel = self._acceleration_monde(q_norm, vel, poussees)
        dq = _derivee_quaternion(q_norm, omega)
        domega = self._acceleration_angulaire(omega, poussees)
        return (dpos, dvel, dq, domega)

    def pas(
        self,
        commandes_moteurs: _Vec4 | CommandeMoteurs,
        dt_s: float,
    ) -> EtatDrone:
        """Avance la simulation d'un pas `dt_s` (secondes) par intégration RK4."""
        commandes = self._valider_entrees(commandes_moteurs, dt_s)
        dt = float(dt_s)
        e = self._etat
        f0 = e.poussees_moteurs_N
        f_cible = self._poussees_cibles(commandes)
        f_mid = self._poussees_a_instant(f0, f_cible, 0.5 * dt)
        f_fin = self._poussees_a_instant(f0, f_cible, dt)

        t_suiv = round(e.timestamp_s + dt, 12)
        q0 = _euler_vers_quaternion(*e.attitude_rad)
        poids_N = self.parametres.masse_kg * self.parametres.gravite_m_s2

        # Contact sol statique : si posé au sol et poussée verticale <= poids, reste au sol
        f_z_fin = _rot_corps_vers_monde(q0, (0.0, 0.0, sum(f_fin)))[2]
        if e.au_sol and e.position_m[2] <= 0.0 and e.vitesse_m_s[2] <= 0.0 and f_z_fin <= poids_N:
            self._etat = EtatDrone(
                timestamp_s=t_suiv,
                position_m=(e.position_m[0], e.position_m[1], 0.0),
                vitesse_m_s=(0.0, 0.0, 0.0),
                attitude_rad=(0.0, 0.0, e.attitude_rad[2]),
                vitesses_angulaires_rad_s=(0.0, 0.0, 0.0),
                poussees_moteurs_N=f_fin,
                au_sol=True,
            )
            self._force_specifique_corps_m_s2 = (0.0, 0.0, self.parametres.gravite_m_s2)
            return self._etat

        # Intégration RK4 sur (pos, vel, q, omega)
        pos0 = e.position_m
        vel0 = e.vitesse_m_s
        om0 = e.vitesses_angulaires_rad_s

        k1_p, k1_v, k1_q, k1_o = self._derivees(vel0, q0, om0, f0)

        vel1 = (vel0[0] + 0.5 * dt * k1_v[0], vel0[1] + 0.5 * dt * k1_v[1], vel0[2] + 0.5 * dt * k1_v[2])
        q1 = (q0[0] + 0.5 * dt * k1_q[0], q0[1] + 0.5 * dt * k1_q[1], q0[2] + 0.5 * dt * k1_q[2], q0[3] + 0.5 * dt * k1_q[3])
        om1 = (om0[0] + 0.5 * dt * k1_o[0], om0[1] + 0.5 * dt * k1_o[1], om0[2] + 0.5 * dt * k1_o[2])
        k2_p, k2_v, k2_q, k2_o = self._derivees(vel1, q1, om1, f_mid)

        vel2 = (vel0[0] + 0.5 * dt * k2_v[0], vel0[1] + 0.5 * dt * k2_v[1], vel0[2] + 0.5 * dt * k2_v[2])
        q2 = (q0[0] + 0.5 * dt * k2_q[0], q0[1] + 0.5 * dt * k2_q[1], q0[2] + 0.5 * dt * k2_q[2], q0[3] + 0.5 * dt * k2_q[3])
        om2 = (om0[0] + 0.5 * dt * k2_o[0], om0[1] + 0.5 * dt * k2_o[1], om0[2] + 0.5 * dt * k2_o[2])
        k3_p, k3_v, k3_q, k3_o = self._derivees(vel2, q2, om2, f_mid)

        vel3 = (vel0[0] + dt * k3_v[0], vel0[1] + dt * k3_v[1], vel0[2] + dt * k3_v[2])
        q3 = (q0[0] + dt * k3_q[0], q0[1] + dt * k3_q[1], q0[2] + dt * k3_q[2], q0[3] + dt * k3_q[3])
        om3 = (om0[0] + dt * k3_o[0], om0[1] + dt * k3_o[1], om0[2] + dt * k3_o[2])
        k4_p, k4_v, k4_q, k4_o = self._derivees(vel3, q3, om3, f_fin)

        s6 = dt / 6.0
        pos_n = (
            pos0[0] + s6 * (k1_p[0] + 2.0 * k2_p[0] + 2.0 * k3_p[0] + k4_p[0]),
            pos0[1] + s6 * (k1_p[1] + 2.0 * k2_p[1] + 2.0 * k3_p[1] + k4_p[1]),
            pos0[2] + s6 * (k1_p[2] + 2.0 * k2_p[2] + 2.0 * k3_p[2] + k4_p[2]),
        )
        vel_n = (
            vel0[0] + s6 * (k1_v[0] + 2.0 * k2_v[0] + 2.0 * k3_v[0] + k4_v[0]),
            vel0[1] + s6 * (k1_v[1] + 2.0 * k2_v[1] + 2.0 * k3_v[1] + k4_v[1]),
            vel0[2] + s6 * (k1_v[2] + 2.0 * k2_v[2] + 2.0 * k3_v[2] + k4_v[2]),
        )
        q_n = _normaliser_quaternion(
            (
                q0[0] + s6 * (k1_q[0] + 2.0 * k2_q[0] + 2.0 * k3_q[0] + k4_q[0]),
                q0[1] + s6 * (k1_q[1] + 2.0 * k2_q[1] + 2.0 * k3_q[1] + k4_q[1]),
                q0[2] + s6 * (k1_q[2] + 2.0 * k2_q[2] + 2.0 * k3_q[2] + k4_q[2]),
                q0[3] + s6 * (k1_q[3] + 2.0 * k2_q[3] + 2.0 * k3_q[3] + k4_q[3]),
            )
        )
        om_n = (
            om0[0] + s6 * (k1_o[0] + 2.0 * k2_o[0] + 2.0 * k3_o[0] + k4_o[0]),
            om0[1] + s6 * (k1_o[1] + 2.0 * k2_o[1] + 2.0 * k3_o[1] + k4_o[1]),
            om0[2] + s6 * (k1_o[2] + 2.0 * k2_o[2] + 2.0 * k3_o[2] + k4_o[2]),
        )
        att_n = _quaternion_vers_euler(q_n)

        # Contrainte de non-pénétration du sol (z >= 0.0)
        if pos_n[2] <= 0.0:
            self._etat = EtatDrone(
                timestamp_s=t_suiv,
                position_m=(pos_n[0], pos_n[1], 0.0),
                vitesse_m_s=(0.0, 0.0, 0.0),
                attitude_rad=(0.0, 0.0, att_n[2]),
                vitesses_angulaires_rad_s=(0.0, 0.0, 0.0),
                poussees_moteurs_N=f_fin,
                au_sol=True,
            )
            self._force_specifique_corps_m_s2 = (0.0, 0.0, self.parametres.gravite_m_s2)
            return self._etat

        self._etat = EtatDrone(
            timestamp_s=t_suiv,
            position_m=pos_n,
            vitesse_m_s=vel_n,
            attitude_rad=att_n,
            vitesses_angulaires_rad_s=om_n,
            poussees_moteurs_N=f_fin,
            au_sol=False,
        )
        self._force_specifique_corps_m_s2 = self._calculer_force_specifique(self._etat)
        return self._etat
