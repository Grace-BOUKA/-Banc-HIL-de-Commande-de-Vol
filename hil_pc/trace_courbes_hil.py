import matplotlib.pyplot as plt
from datetime import datetime
from matplotlib.backends.backend_pdf import PdfPages


def tracer_hil(log_theta_r, log_x1, log_x2, log_u_cmd, log_t=None, dt=0.01):
    """Trace l'entrée theta_r, les états x1 et x2, et la commande u_cmd."""
    n = len(log_u_cmd)
    if n == 0:
        print("Aucun log à tracer.")
        return

    t = log_t if log_t is not None else [i * dt for i in range(n)]

    fig, axes = plt.subplots(3, 1, figsize=(10, 7), sharex=True)

    # 1. Consigne (entrée) et état x1 (theta)
    axes[0].plot(t, log_theta_r, "--", label="theta_r (entrée)")
    axes[0].plot(t, log_x1, label="x1 (theta)")
    axes[0].set_ylabel("Angle (rad)")
    axes[0].grid(True, linestyle=":", alpha=0.7)
    axes[0].legend(loc="best")

    # 2. État x2 (theta_dot)
    axes[1].plot(t, log_x2, color="green", label="x2 (theta_dot)")
    axes[1].set_ylabel("Vitesse (rad/s)")
    axes[1].grid(True, linestyle=":", alpha=0.7)
    axes[1].legend(loc="best")

    # 3. Commande u_cmd
    axes[2].plot(t, log_u_cmd, color="red", label="u_cmd")
    axes[2].set_xlabel("Temps (s)")
    axes[2].set_ylabel("Commande (V)")
    axes[2].grid(True, linestyle=":", alpha=0.7)
    axes[2].legend(loc="best")

    plt.tight_layout()
    plt.show()
    
    



def generer_rapport_pdf(
    nom_fichier_pdf,
    scenario,
    resultats,
    log_theta_r,
    log_x1,
    log_x2,
    log_u_cmd,
    log_t=None,
    dt=0.01,
    stats_com=None,
):
    """Génère un rapport PDF complet (verdicts EF5 + courbes HIL)."""
    n = len(log_u_cmd)
    if n == 0:
        print("Aucun log à exporter en PDF.")
        return

    t = log_t if log_t is not None else [i * dt for i in range(n)]
    horodatage = datetime.now().strftime("%Y-%m-%d %H:%M:%S")

    with PdfPages(nom_fichier_pdf) as pdf:
        # --- Page 1 : Tableau des résultats de vérification ---
        fig_resume, ax_txt = plt.subplots(figsize=(10, 7))
        ax_txt.axis("off")

        verdict_global = "PASS" if all(ok for ok, _ in resultats.values()) else "FAIL"
        titre = f"Rapport de Vérification HIL — Scénario : {scenario} [{verdict_global}]"
        ax_txt.text(0.02, 0.95, titre, fontsize=14, fontweight="bold", va="top")
        ax_txt.text(0.02, 0.90, f"Date d'exécution : {horodatage} | Pas dt = {dt*1000:.0f} ms", fontsize=10, va="top")

        if stats_com:
            ax_txt.text(
                0.02,
                0.86,
                f"Trames : OK={stats_com.get('ok', 0)} | CRC_ERR={stats_com.get('crc_err', 0)} | TIMEOUT={stats_com.get('timeout', 0)}",
                fontsize=10,
                va="top",
            )

        lignes_table = []
        couleurs_cellules = []
        for exigence, (ok, detail) in resultats.items():
            statut = "PASS" if ok else "FAIL"
            lignes_table.append([exigence, statut, detail])
            couleurs_cellules.append(["#F7F9FC", "#D4EDDA" if ok else "#F8D7DA", "#F7F9FC"])

        table = ax_txt.table(
            cellText=lignes_table,
            colLabels=["Exigence", "Statut", "Mesure / Détail"],
            cellColours=couleurs_cellules,
            colWidths=[0.36, 0.12, 0.52],
            loc="center",
            bbox=[0.02, 0.15, 0.96, 0.65],
        )
        table.auto_set_font_size(False)
        table.set_fontsize(9.5)
        pdf.savefig(fig_resume)
        plt.close(fig_resume)

        # --- Page 2 : Courbes temporelles ---
        fig, axes = plt.subplots(3, 1, figsize=(10, 7), sharex=True)

        axes[0].plot(t, log_theta_r, "--", label="theta_r (entrée)")
        axes[0].plot(t, log_x1, label="x1 (theta)")
        axes[0].set_ylabel("Angle (rad)")
        axes[0].set_title(f"Réponse temporelle HIL — Scénario : {scenario}")
        axes[0].grid(True, linestyle=":", alpha=0.7)
        axes[0].legend(loc="best")

        axes[1].plot(t, log_x2, color="green", label="x2 (theta_dot)")
        axes[1].set_ylabel("Vitesse (rad/s)")
        axes[1].grid(True, linestyle=":", alpha=0.7)
        axes[1].legend(loc="best")

        axes[2].plot(t, log_u_cmd, color="red", label="u_cmd")
        axes[2].set_xlabel("Temps (s)")
        axes[2].set_ylabel("Commande (V)")
        axes[2].grid(True, linestyle=":", alpha=0.7)
        axes[2].legend(loc="best")

        plt.tight_layout()
        pdf.savefig(fig)
        plt.close(fig)

    print(f"Rapport PDF généré : {nom_fichier_pdf}")