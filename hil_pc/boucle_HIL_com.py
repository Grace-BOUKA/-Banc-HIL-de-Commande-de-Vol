import os
import math
import struct
import time
from typing import Optional, Tuple
import serial

from trace_courbes_hil import *

# --- Paramètres de la liaison série et du cadencement ---
PORT = "COM3"        # Port série de la STM32
BAUDRATE = 115200    # Débit UART aligné avec la STM32
DT = 0.01            # Pas d'échantillonnage : 10 ms (100 Hz)
TIMEOUT = 0.05       # Délai maximal d'attente de réponse : 50 ms
POLL_TIMEOUT = 0.003 # Pas de scrutation série court (3 ms) dans la fenêtre TIMEOUT


# --- Sécurité de commande au démarrage / resynchronisation ---
U_CMD_MAX_V = 5.0        # Limite physique absolue de commande (V)
CYCLES_STABILISATION = 3 # Nombre de cycles initiaux sécurisés lors d'un démarrage en cours d'exécution

# --- Scénario de test EF5 : "step", "sine", "ramp", "fault_timeout" ---
SCENARIO = "fault_timeout"
DOSSIER_RAPPORTS = "Rapports-test_hil"  # Répertoire de destination des rapports PDF

# --- Modèle dynamique de la gouverne (ordre 2 : x = [theta (rad), theta_dot (rad/s)]) via MATLAB ---
A2: Tuple[Tuple[float, float], Tuple[float, float]] = (
    (0.0, 1.0),
    (-977.1875, -7.9250),
)
B2: Tuple[float, float] = (0.0, 300.0)
THETA_MAX_RAD = 1.5  # Butée de sécurité alignée avec HIL_IsSafe()

# --- Amplitude de consigne Theta_r  (angle de rotation en rad)
CONSIGNE = 0.5



# --- Constantes du protocole HIL avec CRC ---
SOF_1 = 0xAA
SOF_2 = 0x55
CRC8_POLY = 0x07

# Trame TX (17 octets) : SOF_1, SOF_2, seq, fault_flags, theta_r, x1, x2, crc8
TX_PAYLOAD_STRUCT = struct.Struct("<BBfff")
TX_FRAME_STRUCT = struct.Struct("<BBBBfffB")

# Trame RX (13 octets) : SOF_1, SOF_2, seq, status, tick_ms (uint32), u_cmd (float32), crc8
RX_PAYLOAD_STRUCT = struct.Struct("<BBIf")
RX_FRAME_LEN = 13

N = 50   # Affichage console toutes les N itérations de 10 ms


def crc8(data: bytes, poly: int = CRC8_POLY, init_val: int = 0x00) -> int:
    """Calcule un CRC-8 sur la charge utile."""
    crc = init_val & 0xFF
    for byte in data:
        crc ^= byte
        for _ in range(8):
            crc = ((crc << 1) ^ poly) & 0xFF if (crc & 0x80) else (crc << 1) & 0xFF
    return crc


def generer_consigne(t: float, CONSIGNE: float, scenario: str = "step", t_step: float = 1.0) -> float:
    """Génère la consigne d'angle theta_r (en rad) à l'instant t selon le scénario."""
    if scenario == "step":
        return 0.0 if t < t_step else float(CONSIGNE)
    if scenario == "sine":
        return float(CONSIGNE * math.sin(2.0 * math.pi * 0.5 * t))
    if scenario == "ramp":
        return float(min(CONSIGNE, max(0.0, CONSIGNE * (t / 2.0))))
    return float(CONSIGNE)


def securiser_u_cmd(u_val: float, max_abs_v: float = U_CMD_MAX_V) -> Tuple[float, bool]:
    """Vérifie qu'une commande float32 est finie et dans la plage physique [-max_abs_v, +max_abs_v]."""
    u_f = float(u_val)
    if not math.isfinite(u_f):
        return 0.0, False
    if u_f > max_abs_v:
        return max_abs_v, False
    if u_f < -max_abs_v:
        return -max_abs_v, False
    return u_f, True


def derivee_etat(x0: float, x1: float, u_cmd: float) -> Tuple[float, float]:
    """Calcule dx/dt = A2 * x + B2 * u_cmd."""
    dx0 = A2[0][0] * x0 + A2[0][1] * x1 + B2[0] * u_cmd
    dx1 = A2[1][0] * x0 + A2[1][1] * x1 + B2[1] * u_cmd
    return dx0, dx1


def RK4_modele_dynamique(etat_x: Tuple[float, float], u_cmd: float, dt: float = DT) -> Tuple[float, float]:
    """Intègre d'un pas dt le modèle d'ordre 2 par Runge-Kutta d'ordre 4 (RK4)."""
    x0, x1 = float(etat_x[0]), float(etat_x[1])
    u, _ = securiser_u_cmd(u_cmd)

    k1_0, k1_1 = derivee_etat(x0, x1, u)
    k2_0, k2_1 = derivee_etat(x0 + 0.5 * dt * k1_0, x1 + 0.5 * dt * k1_1, u)
    k3_0, k3_1 = derivee_etat(x0 + 0.5 * dt * k2_0, x1 + 0.5 * dt * k2_1, u)
    k4_0, k4_1 = derivee_etat(x0 + dt * k3_0, x1 + dt * k3_1, u)

    x0_next = x0 + (dt / 6.0) * (k1_0 + 2.0 * k2_0 + 2.0 * k3_0 + k4_0)
    x1_next = x1 + (dt / 6.0) * (k1_1 + 2.0 * k2_1 + 2.0 * k3_1 + k4_1)

    if not math.isfinite(x0_next) or not math.isfinite(x1_next):
        return (0.0, 0.0)

    # Limitation sur la butée angulaire pour rester cohérent avec les bornes de sûreté HIL
    if x0_next > THETA_MAX_RAD:
        x0_next = THETA_MAX_RAD
        if x1_next > 0.0:
            x1_next = 0.0
    elif x0_next < -THETA_MAX_RAD:
        x0_next = -THETA_MAX_RAD
        if x1_next < 0.0:
            x1_next = 0.0

    return (x0_next, x1_next)


def construire_trame_tx(seq: int, theta_r: float, etat_x: Tuple[float, float], fault_flags: int = 0) -> bytes:
    """Construit la trame binaire de 17 octets PC -> STM32."""
    # Masque seq et fault_flags sur 1 octet (0..255)
    seq_b = seq & 0xFF
    flags_b = fault_flags & 0xFF
    # Convertit l'état [theta, theta_dot] en float pour l'encodage float32
    x1, x2 = float(etat_x[0]), float(etat_x[1])
    # Emballe les 14 octets de charge utile (seq, flags, theta_r, x1, x2) en little-endian
    payload = TX_PAYLOAD_STRUCT.pack(seq_b, flags_b, float(theta_r), x1, x2)
    # Calcule le CRC-8 sur la charge utile et assemble la trame complète de 17 octets
    checksum = crc8(payload)
    return TX_FRAME_STRUCT.pack(SOF_1, SOF_2, seq_b, flags_b, float(theta_r), x1, x2, checksum)


def lire_trames_rx(
    ser: serial.Serial,
    rx_acc: bytearray,
    timeout_s: float,
) -> Tuple[str, Optional[Tuple[int, int, int, float]]]:
    """Lit les octets disponibles, synchronise sur 0xAA 0x55 et vérifie le CRC-8 (13 octets)."""
    deadline = time.perf_counter() + timeout_s
    crc_error_seen = False

    while time.perf_counter() < deadline:
        # 1. Parcourt le buffer persistant pour extraire une trame complète de 13 octets
        while len(rx_acc) >= RX_FRAME_LEN:
            if rx_acc[0] != SOF_1:
                del rx_acc[0]
                continue
            if rx_acc[1] != SOF_2:
                del rx_acc[0]
                continue

            trame = bytes(rx_acc[:RX_FRAME_LEN])
            payload = trame[2:12]
            if crc8(payload) == trame[12]:
                # Trame valide : consomme les 13 octets et décode (seq, status, tick_ms, u_cmd)
                del rx_acc[:RX_FRAME_LEN]
                seq, status, tick_ms, u_cmd = RX_PAYLOAD_STRUCT.unpack(payload)
                return "OK", (seq, status, tick_ms, u_cmd)

            # En-tête 0xAA 0x55 présent sur 13 octets mais CRC invalide : vraie erreur CRC-8
            crc_error_seen = True
            del rx_acc[0]

        # Nettoie les octets de tête qui ne peuvent pas démarrer un en-tête valide
        while len(rx_acc) >= 1 and rx_acc[0] != SOF_1:
            del rx_acc[0]
        if len(rx_acc) >= 2 and rx_acc[1] != SOF_2:
            del rx_acc[0]

        # 2. Lit les octets reçus en attente sur le port série avec un timeout court
        reste = deadline - time.perf_counter()
        if reste <= 0.0:
            break
        n_dispo = ser.in_waiting
        ser.timeout = min(POLL_TIMEOUT, max(0.001, reste))
        chunk = ser.read(n_dispo if n_dispo > 0 else RX_FRAME_LEN)
        if chunk:
            rx_acc.extend(chunk)

    return ("CRC_ERR", None) if crc_error_seen else ("TIMEOUT", None)


def main() -> None:
    ok_count = 0
    ok_consecutifs = 0
    crc_err_count = 0
    timeout_count = 0
    afficher_courbes = 0

    # ---> Initialisation des logs des variables pour le tracé des courbes
    log_t, log_theta_r, log_x1, log_x2, log_u_cmd = [], [], [], [], []

    try:
        with serial.Serial(PORT, baudrate=BAUDRATE, timeout=POLL_TIMEOUT) as ser:
            time.sleep(0.2)             # Laisse la liaison série se stabiliser
            ser.reset_input_buffer()    # Purge les octets résiduels en réception
            ser.reset_output_buffer()   # Purge les octets résiduels en émission

            print(f"Boucle HIL démarrée sur {PORT} à {BAUDRATE} bauds (Ctrl+C pour arrêter le flux).")
            t0 = time.perf_counter()
            t_prochain = t0
            t_etabli: Optional[float] = None
            iteration = 0
            seq = 0
            etat_x: Tuple[float, float] = (0.0, 0.0)  # [theta (rad), theta_dot (rad/s)]
            rx_acc = bytearray()                        # Buffer persistant de réception série
            u_cmd_appliquee = 0.0

            while True:
                t_prochain += DT
                t_relatif = time.perf_counter() - t0

                # 1. Génération de la consigne et envoi de la trame PC -> STM32 (17 octets)
                # Arme la consigne uniquement une fois la liaison établie et stable (CYCLES_STABILISATION trames OK)
                if t_etabli is None:
                    theta_r = 0.0
                else:
                    theta_r = generer_consigne(max(0.0, t_relatif - t_etabli), CONSIGNE, SCENARIO)
                trame_tx = construire_trame_tx(seq=seq, theta_r=theta_r, etat_x=etat_x, fault_flags=0)
                ser.write(trame_tx)

                # 2. Réception et contrôle de la trame STM32 -> PC (13 octets)
                etat_rx, donnees = lire_trames_rx(ser, rx_acc, TIMEOUT)

                # 3. Mise à jour de la dynamique gouverne et affichage périodique
                if etat_rx == "OK" and donnees is not None:  # ===========> Mode nominale
                    ok_count += 1
                    ok_consecutifs += 1
                    if t_etabli is None and ok_consecutifs >= CYCLES_STABILISATION:
                        t_etabli = t_relatif

                    seq_rx, status_rx, tick_ms, u_cmd = donnees
                    u_safe, u_valide = securiser_u_cmd(u_cmd)

                    # Sas de sécurité si le script démarre alors que le contrôleur est déjà actif / en mode repli
                    if iteration < CYCLES_STABILISATION or (status_rx != 0x00 and not u_valide):
                        u_cmd_appliquee = 0.0
                        etat_x = (0.0, 0.0)
                    else:
                        u_cmd_appliquee = u_safe
                        etat_x = RK4_modele_dynamique(etat_x=etat_x, u_cmd=u_cmd_appliquee, dt=DT)

                    if iteration % N == 0:  # ---> Affichage par cycle de 500ms
                        print(
                            f"[{iteration:05d}] t={t_relatif:6.2f}s | tick={tick_ms}ms | "
                            f"seq={seq}->{seq_rx} | st=0x{status_rx:02X} | "
                            f"theta_r={theta_r:+.3f} | theta={etat_x[0]:+.3f} | u_cmd={u_cmd_appliquee:+.3f}"
                        )
                else:  # ==============> (Mode de repli)
                    # En l'absence de trame valide, applique une commande nulle sur le pas courant
                    ok_consecutifs = 0
                    u_cmd_appliquee = 0.0
                    etat_x = RK4_modele_dynamique(etat_x=etat_x, u_cmd=u_cmd_appliquee, dt=DT)
                    if etat_rx == "CRC_ERR":
                        crc_err_count += 1
                    else:
                        timeout_count += 1

                    if iteration % N == 0:  # ---> Affichage par cycle de 500ms
                        if etat_rx == "CRC_ERR":
                            print(f"[{iteration:05d}] t={t_relatif:6.2f}s | Erreur CRC-8 sur la trame reçue.")
                        else:
                            print(f"[{iteration:05d}] t={t_relatif:6.2f}s | Timeout ({TIMEOUT*1000:.0f} ms).")

                seq = (seq + 1) & 0xFF
                iteration += 1

                # Remplissage des logs (Mise à jour)
                log_t.append(t_relatif)
                log_theta_r.append(theta_r)
                log_x1.append(etat_x[0])
                log_x2.append(etat_x[1])
                log_u_cmd.append(u_cmd_appliquee if etat_rx == "OK" else 0.0)

                # 4. Régulation de la cadence à 100 Hz (10 ms)
                reste = t_prochain - time.perf_counter()
                if reste > 0:
                    time.sleep(reste)
                else:
                    t_prochain = time.perf_counter()

    except KeyboardInterrupt:
        afficher_courbes = 1
        print(
            f"\nArrêt propre de la boucle HIL (Ctrl+C) | "
            f"OK={ok_count}, CRC_ERR={crc_err_count}, TIMEOUT={timeout_count}."
        )

    except serial.SerialException as exc:
        print(f"Erreur sur le port série {PORT} : {exc}")

    if afficher_courbes == 1:
        from verification_hil import evaluer_scenario

        resultats = evaluer_scenario(
            scenario=SCENARIO,
            log_t=log_t,
            log_theta_r=log_theta_r,
            log_x1=log_x1,
            log_u_cmd=log_u_cmd,
            ok_count=ok_count,
            crc_err_count=crc_err_count,
            timeout_count=timeout_count,
        )
        print(f"\n=== Résultats de vérification — Scénario : {SCENARIO} ===")
        for exigence, (ok, detail) in resultats.items():
            statut = "PASS" if ok else "FAIL"
            print(f"[{statut}] {exigence} -> {detail}")

        # ----> Rapport (Graphes des variables)
        tracer_hil(log_theta_r, log_x1, log_x2, log_u_cmd, log_t=log_t, dt=DT)
        
        rapport = input("\r\n=====> Voulez-vous generer un rapport de test? (O/N): ").strip().upper()

        if rapport == "O":
            # Crée le répertoire cible s'il n'existe pas encore
            os.makedirs(DOSSIER_RAPPORTS, exist_ok=True)

            # ----> Génération du rapport PDF complet (verdicts + graphes) dans le dossier cible
            nom_fichier = f"rapport_HIL_{SCENARIO}_{time.strftime('%Y%m%d_%H%M%S')}.pdf"
            nom_pdf = os.path.join(DOSSIER_RAPPORTS, nom_fichier)
            generer_rapport_pdf(
                nom_fichier_pdf=nom_pdf,
                scenario=SCENARIO,
                resultats=resultats,
                log_theta_r=log_theta_r,
                log_x1=log_x1,
                log_x2=log_x2,
                log_u_cmd=log_u_cmd,
                log_t=log_t,
                dt=DT,
                stats_com={"ok": ok_count, "crc_err": crc_err_count, "timeout": timeout_count},
            )


if __name__ == "__main__":
    main()