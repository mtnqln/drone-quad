"""Génération et validation du profil CLI Betaflight V1 depuis partage/interfaces/.

Toute valeur matérielle ou physique (cible carte, protocole ESC, bus récepteur,
fréquence coupe-bande, tension batterie) provient de software.specs.ModeleSpecs.
Aucun armement ni commande moteur réelle n'est exécuté par ce module.
"""
from __future__ import annotations

import re

from software.specs import ModeleSpecs, charger_specs


def _cible_betaflight(controleur_vol: str) -> str:
    """Convertit le nom du contrôleur (ex. 'SpeedyBee F405 V5') en cible Betaflight."""
    return "".join(c for c in controleur_vol.upper() if c.isalnum())


def _protocole_dshot_betaflight(protocole_esc: str) -> str:
    """Déduit la directive Betaflight motor_pwm_protocol depuis specs.protocole_esc."""
    normalise = protocole_esc.strip().upper()
    if normalise == "DSHOT":
        return "DSHOT300"
    if "DSHOT" in normalise:
        return normalise
    return normalise


def _fournisseur_rx_betaflight(bus_recepteur: str) -> str:
    """Déduit la directive Betaflight serialrx_provider depuis specs.bus_recepteur."""
    normalise = bus_recepteur.upper().replace("-", "").replace(" ", "")
    if "IBUS" in normalise:
        return "IBUS"
    if "SBUS" in normalise:
        return "SBUS"
    if "CRSF" in normalise:
        return "CRSF"
    return normalise


def generer_config_betaflight_v1(specs: ModeleSpecs | None = None) -> str:
    """Génère le profil CLI Betaflight V1 tracé sur les specs partagées."""
    s = specs if specs is not None else charger_specs()
    cible = _cible_betaflight(s.controleur_vol)
    protocole_esc = _protocole_dshot_betaflight(s.protocole_esc)
    rx_provider = _fournisseur_rx_betaflight(s.bus_recepteur)

    notch_hz = int(round(s.filtre_coupe_bande_hz))
    # Couvre la bande basse de tolérance (±15 % autour du 1er mode propre châssis)
    notch_cutoff_hz = max(1, int(round(notch_hz * 0.80)))
    failsafe_delay_tenths = max(1, int(round(s.timeout_failsafe_radio_s * 10.0)))

    statut_notch, source_notch = s.provenance.get("filtre_coupe_bande_hz", ("hypothese", "software.yaml"))
    statut_vib, source_vib = s.provenance.get("premier_mode_vibration_hz", ("calcule", "chassis.yaml"))
    statut_masse, source_masse = s.provenance.get("masse_totale_kg", ("hypothese", "partage/interfaces"))

    lignes = [
        "# ============================================================================",
        f"# Profil Betaflight V1 - Projet drone-quad ({s.pile_logicielle})",
        f"# Cible contrôleur de vol : {cible} (source: {s.controleur_vol}, statut: hypothese)",
        "# ============================================================================",
        "# AVERTISSEMENT SÉCURITÉ :",
        "# - ESSAI AU BANC SANS HÉLICES OBLIGATOIRE avant toute mise sous tension moteur.",
        "# - ARMEMENT DES MOTEURS ET VOL RÉSERVÉS EXCLUSIVEMENT AUX HUMAINS.",
        "# - Paramètres matériels en statut hypothese/calcule : ne pas voler sans",
        "#   vérification au banc (sens moteurs, ordre ESC, failsafe radio, Blackbox).",
        "# ============================================================================",
        f"# Données sources : masse_totale={s.masse_totale_kg:.3f} kg ({statut_masse}, {source_masse}),",
        f"# empattement={s.empattement_m * 1000.0:.0f} mm, batterie 3S={s.tension_nominale_V:.1f} V,",
        f"# 1er mode châssis={s.premier_mode_vibration_hz:.0f} Hz ({statut_vib}, {source_vib}),",
        f"# IA active en V1 : {'oui' if s.ia_active_v1 else 'non (séparation stricte V1)'}.",
        "",
        f"# board_name {cible}",
        "defaults nosave",
        "",
        "# Géométrie Quad-X (bras 45/135/225/315 deg, +X = avant)",
        "mixer QUADX",
        "",
        f"# Sorties ESC ({s.protocole_esc}, statut: hypothese - confirmer UART/sorties avec electronique)",
        f"set motor_pwm_protocol = {protocole_esc}",
        "set dshot_idle_value = 550",
        "set motor_stop = OFF",
        "",
        f"# Récepteur radio ({s.bus_recepteur}, statut: hypothese - confirmer numéro UART avec electronique)",
        "feature RX_SERIAL",
        f"set serialrx_provider = {rx_provider}",
        "",
        f"# Filtrage gyroscope : coupe-bande initial {notch_hz} Hz ({statut_notch}, source: {source_notch})",
        "# + coupe-bande dynamique FFT (demande 0003 : couvre la plage 63–80 Hz en stationnaire).",
        "# Activer 'set dshot_bidir = ON' et le filtre RPM uniquement si electronique confirme",
        "# Bluejay/DShot bidirectionnel dans la demande 0004.",
        f"set gyro_notch1_hz = {notch_hz}",
        f"set gyro_notch1_cutoff = {notch_cutoff_hz}",
        "set dyn_notch_count = 3",
        "set dyn_notch_min_hz = 60",
        "set dyn_notch_max_hz = 250",
        "set gyro_lpf1_static_hz = 90",
        "",
        f"# Sécurité armement & Failsafe radio (perte lien > {s.timeout_failsafe_radio_s:.1f} s -> descente contrôlée puis coupure)",
        "set small_angle = 25",
        f"set failsafe_delay = {failsafe_delay_tenths}",
        "set failsafe_off_delay = 30",
        "set failsafe_throttle = 1150",
        "set failsafe_throttle_low_delay = 100",
        "set failsafe_procedure = AUTO-LAND",
        "",
        "# Alimentation 3S (tension nominale issue de electronique.yaml)",
        f"set vbat_min_cell_voltage = 350",
        f"set vbat_warning_cell_voltage = 365",
        "",
        "# Ne décommenter 'save' qu'après relecture humaine et vérification SANS HÉLICES :",
        "# save",
    ]
    return "\n".join(lignes) + "\n"


def _extraire_parametre_set(texte: str, nom: str) -> str | None:
    motif = re.compile(rf"^\s*set\s+{re.escape(nom)}\s*=\s*(\S+)", re.IGNORECASE | re.MULTILINE)
    m = motif.search(texte)
    return m.group(1).strip() if m else None


def valider_config_betaflight_v1(texte: str, specs: ModeleSpecs | None = None) -> list[str]:
    """Valide une configuration CLI Betaflight V1 vis-à-vis des specs partagées et de la sécurité."""
    s = specs if specs is not None else charger_specs()
    erreurs: list[str] = []

    cible_attendue = _cible_betaflight(s.controleur_vol)
    if cible_attendue not in texte.upper():
        erreurs.append(f"Cible contrôleur de vol manquante : attendu '{cible_attendue}'")

    if not re.search(r"^\s*mixer\s+QUADX\b", texte, re.IGNORECASE | re.MULTILINE):
        erreurs.append("Mixeur Quad-X manquant ('mixer QUADX')")

    protocole = _extraire_parametre_set(texte, "motor_pwm_protocol")
    protocole_attendu = s.protocole_esc.strip().upper()
    if protocole is None:
        erreurs.append("Protocole ESC manquant ('set motor_pwm_protocol = ...')")
    elif protocole_attendu not in protocole.upper():
        erreurs.append(
            f"Protocole ESC incohérent : trouvé '{protocole}', attendu contenant '{protocole_attendu}'"
        )

    rx_attendu = _fournisseur_rx_betaflight(s.bus_recepteur)
    rx = _extraire_parametre_set(texte, "serialrx_provider")
    if rx is None:
        erreurs.append("Protocole récepteur radio manquant ('set serialrx_provider = ...')")
    elif rx.upper() != rx_attendu:
        erreurs.append(f"Protocole récepteur incohérent : trouvé '{rx}', attendu '{rx_attendu}'")

    if not re.search(r"^\s*feature\s+RX_SERIAL\b", texte, re.IGNORECASE | re.MULTILINE):
        erreurs.append("Directive 'feature RX_SERIAL' manquante pour récepteur série")

    notch_attendu = int(round(s.filtre_coupe_bande_hz))
    notch_val = _extraire_parametre_set(texte, "gyro_notch1_hz")
    notch_cut_val = _extraire_parametre_set(texte, "gyro_notch1_cutoff")
    if notch_val is None:
        erreurs.append(f"Filtre coupe-bande manquant ('set gyro_notch1_hz = {notch_attendu}')")
    else:
        try:
            hz = int(notch_val)
            if hz != notch_attendu:
                erreurs.append(f"Fréquence coupe-bande incohérente : trouvé {hz} Hz, attendu {notch_attendu} Hz")
        except ValueError:
            erreurs.append(f"Fréquence coupe-bande invalide : '{notch_val}'")

    if notch_cut_val is None:
        erreurs.append("Fréquence de coupure coupe-bande manquante ('set gyro_notch1_cutoff = ...')")
    else:
        try:
            cut = int(notch_cut_val)
            if cut <= 0 or cut >= notch_attendu:
                erreurs.append(
                    f"gyro_notch1_cutoff doit être dans ]0, {notch_attendu}[ (trouvé: {cut})"
                )
        except ValueError:
            erreurs.append(f"gyro_notch1_cutoff invalide : '{notch_cut_val}'")

    dyn_min = _extraire_parametre_set(texte, "dyn_notch_min_hz")
    dyn_max = _extraire_parametre_set(texte, "dyn_notch_max_hz")
    if dyn_min is None or dyn_max is None:
        erreurs.append("Filtre coupe-bande dynamique manquant ('dyn_notch_min_hz'/'dyn_notch_max_hz', demande 0003)")
    else:
        try:
            if int(dyn_min) > 63 or int(dyn_max) < 80:
                erreurs.append(f"Plage dyn_notch [{dyn_min}, {dyn_max}] Hz ne couvre pas 63-80 Hz")
        except ValueError:
            erreurs.append("Paramètres dyn_notch_min_hz/dyn_notch_max_hz invalides")

    fs_delay = _extraire_parametre_set(texte, "failsafe_delay")
    fs_proc = _extraire_parametre_set(texte, "failsafe_procedure")
    if fs_delay is None:
        erreurs.append("Délai failsafe manquant ('set failsafe_delay = ...')")
    if fs_proc is None or fs_proc.upper() not in ("DROP", "AUTO-LAND", "GPS-RESCUE"):
        erreurs.append("Procédure failsafe manquante ou invalide ('set failsafe_procedure = ...')")

    texte_maj = texte.upper()
    if "SANS HÉLICES" not in texte_maj and "SANS HELICES" not in texte_maj:
        erreurs.append("Avertissement obligatoire manquant : essai au banc SANS HÉLICES")
    if "HUMAIN" not in texte_maj:
        erreurs.append("Avertissement obligatoire manquant : armement réservé aux humains")

    return erreurs
