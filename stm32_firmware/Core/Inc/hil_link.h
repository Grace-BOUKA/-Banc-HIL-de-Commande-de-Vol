#ifndef HIL_LINK_H
#define HIL_LINK_H

#include <stdint.h>

/* ============================================================================
 * 1. CONSTANTES DU PROTOCOLE BINAIRE HIL
 * ============================================================================ */
#define HIL_RX_LEN          17U     /* Taille trame PC -> STM32 (en octets) */
#define HIL_TX_LEN          13U     /* Taille trame STM32 -> PC (en octets) */

/* Codes de statut interne renvoyés au PC */
#define HIL_STATUS_NOMINAL  0x00U   /* Fonctionnement normal */
#define HIL_STATUS_SAT      0x01U   /* Commande en saturation actionneur (+/- 5V) */
#define HIL_STATUS_DEGRADED 0x02U   /* Mode repli sécuritaire (timeout, défaut, NaN) */

/* ============================================================================
 * 2. TYPES ET STRUCTURES DE DONNÉES
 * ============================================================================ */
/* Support physique utilisé (prépare la migration future de l'UART vers le bus CAN) */
typedef enum {
    HIL_LINK_UART = 0,
    HIL_LINK_CAN  = 1
} HIL_LinkMode_t;

/* Contexte partagé de la liaison HIL */
typedef struct {
    HIL_LinkMode_t mode;
    uint8_t  seq;           /* Numéro de séquence reçu du PC (0..255) */
    uint8_t  fault_flags;   /* Drapeaux d'injection de défauts (bit 1 = perte de signal) */
    float    theta_r;       /* Consigne d'angle désirée (rad) */
    float    etat_x[2];     /* Vecteur d'état : [0] = theta (rad), [1] = theta_dot (rad/s) */
    uint32_t last_rx_ms;    /* Horodatage FreeRTOS (ms) de la dernière trame valide reçue */
} HIL_Link_t;

/* ============================================================================
 * 3. PROTOTYPES DES FONCTIONS
 * ============================================================================ */
uint8_t HIL_Crc8(const uint8_t *data, uint16_t len);
void    HIL_PushByte(HIL_Link_t *link, uint8_t byte, uint32_t now_ms);
uint8_t HIL_IsSafe(const HIL_Link_t *link, uint32_t now_ms);
uint8_t HIL_BuildTxFrame(uint8_t seq, uint8_t status, uint32_t tick_ms, float u_cmd, uint8_t out_buf[HIL_TX_LEN]);

#endif /* HIL_LINK_H */