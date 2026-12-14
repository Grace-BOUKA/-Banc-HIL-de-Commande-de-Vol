import math
from typing import Dict, List, Tuple


def evaluer_scenario(
    scenario: str,
    log_t: List[float],
    log_theta_r: List[float],
    log_x1: List[float],
    log_u_cmd: List[float],
    ok_count: int,
    crc_err_count: int,
    timeout_count: int,
    seuil_temps_rep_s: float = 0.6,
    seuil_depassement_pct: float = 5.0,
    seuil_erreur_statique_rad: float = 0.01,
) -> Dict[str, Tuple[bool, str]]:
    """Évalue les exigences sur les logs d'un scénario et retourne (PASS/FAIL, détail)."""
    resultats: Dict[str, Tuple[bool, str]] = {}

    # Vérifie qu'il y a assez de points temporels et de logs pour calculer les indicateurs
    if len(log_t) < 2 or not log_theta_r or not log_x1:
        return {"DONNEES": (False, "Logs insuffisants pour l'évaluation")}

    # --- Exigence d'intégrité de la communication série (ENF2) ---
    total_trames = ok_count + crc_err_count + timeout_count
    ok_com = (crc_err_count <= 3) and (total_trames > 0)
    resultats["ENF2 (Intégrité CRC-8)"] = (
        ok_com,
        f"CRC_ERR={crc_err_count}, TIMEOUT={timeout_count}, OK={ok_count}/{total_trames}",
    )

    # --- Exigence de bornes physiques de commande et d'angle (ENF3 / butée) ---
    # Récupère la valeur absolue maximale finie observée sur u_cmd et x1
    u_max_obs = max((abs(u) for u in log_u_cmd if math.isfinite(u)), default=0.0)
    x1_max_obs = max((abs(x) for x in log_x1 if math.isfinite(x)), default=0.0)
    # Contrôle le respect des limites physiques (<= 5 V et <= 1.5 rad)
    ok_bornes = (u_max_obs <= 5.0) and (x1_max_obs <= 1.5)
    resultats["ENF3 (Bornes |u|<=5V, |x1|<=1.5rad)"] = (
        ok_bornes,
        f"|u_cmd|_max={u_max_obs:.3f} V, |x1|_max={x1_max_obs:.3f} rad",
    )

    # --- Évaluation spécifique au scénario en échelon ("step") ---
    if scenario == "step":
        r0 = log_theta_r[0]         # Valeur initiale de la consigne
        r_final = log_theta_r[-1]   # Valeur finale de la consigne en fin de log
        amp = r_final - r0          # Amplitude de l'échelon
        t_step = log_t[0]           # Instant estimé du début de l'échelon
        idx_step = 0                # Indice correspondant dans les logs

        # Détecte le premier échantillon où la consigne s'écarte significativement de r0
        for i in range(1, len(log_theta_r)):
            if abs(log_theta_r[i] - r0) > 1e-6:
                t_step = log_t[i]
                idx_step = i
                r_final = log_theta_r[-1]
                amp = r_final - r0
                break

        # Calcule dépassement, temps de réponse et erreur statique si l'échelon a une amplitude non nulle
        if abs(amp) >= 1e-6:
            # Extrait la réponse angulaire x1 à partir de l'instant de l'échelon
            x1_post_step = log_x1[idx_step:] if idx_step < len(log_x1) else log_x1

            # Dépassement absolu (en rad) puis relatif (en %) par rapport à l'amplitude
            dep_rad = (
                max(0.0, max(x1_post_step) - r_final)
                if amp > 0
                else max(0.0, r_final - min(x1_post_step))
            )
            dep_pct = (dep_rad / abs(amp)) * 100.0
            resultats["REQ-PERF-01 (Dépassement < 5%)"] = (
                dep_pct < seuil_depassement_pct,
                f"dépassement={dep_pct:.2f}%",
            )

            # Définit la bande de tolérance à +-2% de l'amplitude de l'échelon
            bande = max(0.02 * abs(amp), 1e-4)

            # Estime le pas d'échantillonnage moyen à partir de log_t
            dt_estime = (
                (log_t[-1] - log_t[0]) / (len(log_t) - 1)
                if len(log_t) > 1
                else 0.01
            )

            # Nombre d'échantillons consécutifs requis pour valider un maintien dans la bande (0.20 s)
            nb_pas_maintien = max(1, int(round(0.20 / max(dt_estime, 1e-4))))
            t_rep = None

            # Cherche le premier instant après l'échelon où x1 reste dans la bande pendant nb_pas_maintien pas
            for idx in range(idx_step, len(log_t)):
                fin_fenetre = min(len(log_x1), idx + nb_pas_maintien)
                if fin_fenetre - idx < nb_pas_maintien:
                    break
                if all(abs(log_x1[j] - r_final) <= bande for j in range(idx, fin_fenetre)):
                    t_rep = log_t[idx] - t_step
                    break

            # Compare t_rep directement au seuil de 0.6 s (sans marge additionnelle)
            if t_rep is not None:
                resultats[f"REQ-PERF-02 (Temps réponse < {seuil_temps_rep_s:.1f}s)"] = (
                    t_rep < seuil_temps_rep_s,
                    f"t_rep={t_rep:.3f} s (seuil < {seuil_temps_rep_s:.2f} s)",
                )
            else:
                resultats[f"REQ-PERF-02 (Temps réponse < {seuil_temps_rep_s:.1f}s)"] = (
                    False,
                    "Hors bande +-2% en fin d'essai",
                )

            # Calcule l'erreur statique moyenne sur les 10% derniers échantillons de l'essai
            n_fin = max(1, len(log_x1) // 10)
            err_stat = abs(sum(log_x1[-n_fin:]) / n_fin - r_final)
            resultats["REQ-PERF-03 (Erreur statique)"] = (
                err_stat <= seuil_erreur_statique_rad,
                f"err_stat={err_stat:.4f} rad",
            )
    else:
        # --- Pour les autres scénarios ("sine", "ramp", "fault_timeout") : écart quadratique moyen (RMSE) ---
        rmse = math.sqrt(
            sum((r - x) ** 2 for r, x in zip(log_theta_r, log_x1)) / len(log_x1)
        )
        resultats[f"REQ-TRACK ({scenario})"] = (
            rmse < 0.25,
            f"RMSE(theta_r, x1)={rmse:.4f} rad",
        )

    return resultats