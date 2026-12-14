#include "hil_link.h"
#include <math.h>
#include <string.h>

/* ============================================================================
 * VARIABLES PRIVÉES (MACHINE À ÉTATS DE RÉCEPTION)
 * ============================================================================ */
static uint8_t rx_buf[HIL_RX_LEN];  /* Tampon d'accumulation d'une trame entrante */
static uint8_t rx_idx = 0U;         /* Index de l'octet attendu dans rx_buf */

/* ============================================================================
 * 1. CONTRÔLE D'INTÉGRITÉ (CRC-8)
 * ============================================================================ */
/* Calcule un CRC-8 sur 'len' octets avec le polynôme standard 0x07 (init 0x00) */
uint8_t HIL_Crc8(const uint8_t *data, uint16_t len)
{
    uint8_t crc = 0x00U;
    for (uint16_t i = 0U; i < len; i++) {
        crc ^= data[i];
        for (uint8_t b = 0U; b < 8U; b++) {
            crc = (crc & 0x80U) ? (uint8_t)(((crc << 1U) ^ 0x07U) & 0xFFU)
                                : (uint8_t)((crc << 1U) & 0xFFU);
        }
    }
    return crc;
}

/* ============================================================================
 * 2. RÉCEPTION ET DÉCODAGE DE TRAME (PC -> STM32, 17 OCTETS)
 * ============================================================================ */
/* Synchronise la réception octet par octet sur l'en-tête SOF (0xAA 0x55),
 * accumule une trame de 17 octets, vérifie le CRC-8 sur les 14 octets utiles
 * (rx_buf[2..15]) et met à jour la structure HIL_Link_t si la trame est valide. */
void HIL_PushByte(HIL_Link_t *link, uint8_t byte, uint32_t now_ms)
{
    /* État 0 : attente du premier octet de synchronisation SOF_1 (0xAA) */
    if (rx_idx == 0U) {
        if (byte == 0xAAU) {
            rx_buf[rx_idx++] = byte;
        }
    }
    /* État 1 : attente du second octet de synchronisation SOF_2 (0x55) */
    else if (rx_idx == 1U) {
        if (byte == 0x55U) {
            rx_buf[rx_idx++] = byte;
        } else {
            /* Si un nouvel octet 0xAA arrive, on le conserve comme début potentiel de trame ;
             * sinon on réinitialise la recherche d'en-tête */
            rx_idx = (byte == 0xAAU) ? 1U : 0U;
        }
    }
    /* États 2..16 : accumulation des octets de charge utile (2..15) et du CRC-8 (16) */
    else {
        rx_buf[rx_idx++] = byte;
        if (rx_idx == HIL_RX_LEN) {
            /* Contrôle d'intégrité : CRC-8 calculé sur [seq, flags, theta_r, x0, x1] (14 octets) */
            if (HIL_Crc8(&rx_buf[2], 14U) == rx_buf[16]) {
                /* Trame valide : extraction des champs (little-endian natif sur Cortex-M) */
                link->seq         = rx_buf[2];
                link->fault_flags = rx_buf[3];
                memcpy(&link->theta_r,   &rx_buf[4],  sizeof(float));
                memcpy(&link->etat_x[0], &rx_buf[8],  sizeof(float));
                memcpy(&link->etat_x[1], &rx_buf[12], sizeof(float));
                /* Mémorise l'instant (en ms) de réception valide pour la surveillance du timeout (50 ms) */
                link->last_rx_ms  = now_ms;
            }
            /* Réinitialise l'index de réception pour attendre la trame suivante (que le CRC soit OK ou KO) */
            rx_idx = 0U;
        }
    }
}

/* ============================================================================
 * 3. SURVEILLANCE DE SÛRETÉ (TIMEOUT, DÉFAUTS INJECTÉS, BORNES PHYSIQUES)
 * ============================================================================ */
/* Retourne 1 si la liaison et les données sont sûres, 0 sinon (déclenche le mode repli) */
uint8_t HIL_IsSafe(const HIL_Link_t *link, uint32_t now_ms)
{
    if (link->last_rx_ms == 0U || (now_ms - link->last_rx_ms) > 50U) {
        return 0U; /* Timeout liaison (> 50 ms) ou aucune trame valide reçue */
    }
    if ((link->fault_flags & 0x02U) != 0U) {
        return 0U; /* Perte de signal injectée par le banc PC */
    }
    if (isnan(link->theta_r) || isnan(link->etat_x[0]) || isnan(link->etat_x[1])) {
        return 0U; /* Protection contre les valeurs flottantes invalides (NaN) */
    }
    if (fabsf(link->theta_r) > 1.5f || fabsf(link->etat_x[0]) > 1.5f || fabsf(link->etat_x[1]) > 20.0f) {
        return 0U; /* Dépassement de plage physique admissible */
    }
    return 1U;
}

/* ============================================================================
 * 4. CONSTRUCTION DE TRAME DE RÉPONSE (STM32 -> PC, 13 OCTETS)
 * ============================================================================ */
/* Construit la trame binaire de réponse STM32 -> PC (13 octets au total) :
 * [0..1] = SOF (0xAA, 0x55)
 * [2]    = seq (uint8_t)
 * [3]    = status (uint8_t : nominal, saturation, dégradé)
 * [4..7] = tick_ms (uint32_t)
 * [8..11]= u_cmd (float32)
 * [12]   = crc8 (uint8_t calculé sur les octets [2..11], soit 10 octets) */
uint8_t HIL_BuildTxFrame(uint8_t seq, uint8_t status, uint32_t tick_ms, float u_cmd, uint8_t out_buf[HIL_TX_LEN])
{
    /* En-tête de début de trame */
    out_buf[0]  = 0xAAU;
    out_buf[1]  = 0x55U;
    /* Compteur de séquence (écho) et statut courant du calculateur */
    out_buf[2]  = seq;
    out_buf[3]  = status;
    /* Horodatage tick système (4 octets) et commande calculée u_cmd (4 octets) */
    memcpy(&out_buf[4], &tick_ms, sizeof(uint32_t));
    memcpy(&out_buf[8], &u_cmd,   sizeof(float));
    /* Calcul et placement du CRC-8 en dernier octet de la trame */
    out_buf[12] = HIL_Crc8(&out_buf[2], 10U);
    return HIL_TX_LEN;
}