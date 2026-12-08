# Banc de Validation HIL (Hardware-In-the-Loop) — Commande de Gouverne Avionique

Ce dépôt présente la conception, l'implémentation embarquée temps réel et la validation **Hardware-in-the-Loop (HIL)** d'un calculateur d'asservissement en position angulaire d'une gouverne aéronautique sur cible **STM32 Nucleo-L476RG**.

Le contrôleur, conçu sous MATLAB/Simulink et généré automatiquement en C (*Embedded Coder*), s'exécute à **$100\text{ Hz}$ ($T_s = 10\text{ ms}$)** sur cible **STM32L476RGTx** sous **FreeRTOS**, tandis qu'un simulateur dynamique **Runge-Kutta d'ordre 4 (RK4)** sous Python émule le comportement physique de la gouverne en boucle fermée via une liaison série sécurisée (**UART + CRC-8**).

---

## 1. Architecture & Synoptique du Système

```text
+---------------------------------------------------------------------------------------------------+
|                           1. CONCEPTION & GÉNÉRATION DE CODE (MATLAB-SIMULINK)                  |
|                                                                                                   |
|  [1. Modélisation Physique] ---> [2. Synthèse Commande] ---> [3. Simulation & Discrétisation]     |
|   Équations d'état ordre 2        Retour d'état + Intégrale   Pas fixe Ts = 10 ms (100 Hz)        |
|   (x1 = theta, x2 = theta_dot)    Saturation & Anti-windup    Précision single (float32)          |
|                                                                          |                        |
|                                                                          v                        |
|                                                              [4. Génération de Code C]            |
|                                                               Embedded Coder (ERT)                |
|                                                               Controlleur_HIL.c / .h              |
+---------------------------------------------------------------------------------------------------+
                                                                           |
                                      v Intégration embarquée
+---------------------------------------------------------------------------------------------------+
|                           2. CIBLE EMBARQUÉE TEMPS RÉEL (STM32L476RG + FREERTOS)                  |
|                                                                                                   |
|  [5. Exécution Temps Réel (100 Hz)] <----------------------> [6. Couche Communication UART]       |
|   - Cadencement matériel TIM2 (10 ms)                         - UART 115200 bauds (IT RX/TX)      |
|   - Tâche FreeRTOS Controller_HIL                             - Protocole binaire 0xAA 0x55       |
|   - Contrôle sûreté HIL_IsSafe() & mode repli (u_cmd = 0)    - Vérification intégrité CRC-8      |
|   - Surveillance WCET (< 2 ms)                                - Trames 17 octets RX / 13 octets TX|
+---------------------------------------------------------------------------------------------------+
                                      ^                                    |
                                      | Trame TX PC -> STM32 (17 octets)   | Trame RX STM32 -> PC (13 octets)
                                      | [SOF, seq, flags, theta_r, x1, x2] | [SOF, seq, status, tick, u_cmd]
                                      |                                    v
+---------------------------------------------------------------------------------------------------+
|                           3. SUPERVISEUR & BANC D'ESSAIS PC (PYTHON)                              |
|                                                                                                   |
|  [7. Superviseur PC, Plante RK4 & Reporting Automatisé]                                           |
|   - Intégration numérique RK4 de la gouverne (dt = 10 ms)                                         |
|   - Génération de scénarios : step, sine, ramp, fault_timeout                                     |
|   - Sas de stabilisation initiale & mode repli sur perte de trame (> 50 ms)                       |
|   - Vérification automatique des exigences (PASS / FAIL) & export des rapports PDF horodatés      |
+---------------------------------------------------------------------------------------------------+
```

### Détail des 7 étapes d'ingénierie

1. **Élaboration du modèle physique (`modelisation_HIL.m`)** : Modélisation linéaire autour du point d'équilibre de la gouverne aérodynamique (modèle d'état d'ordre 2 avec $x_1 = \theta$ en $\text{rad}$ et $x_2 = \dot{\theta}$ en $\text{rad/s}$, ainsi que dynamique associée de l'actionneur).
2. **Synthèse de la loi de commande (`modelisation_HIL.m`)** : Calcul des gains de retour d'état avec action intégrale ($K_p$, $K_i$), limitation de l'effort de commande ($u_{\text{cmd}} \in [-100, +100]$) et mécanisme d'**anti-windup** ($K_{aw}$) pour éviter l'emballement de l'intégrateur.
3. **Simulation boucle fermée et discrétisation (`modele_gouverne_HIL.slx`, `modele_gouverne_HIL_discret.slx`)** : Validation fonctionnelle en simulation pure (**MIL**), passage en temps discret à pas fixe $T_s = 0.01\text{ s}$ ($100\text{ Hz}$) et typage des signaux du contrôleur en `single` (`float32`).
4. **Génération automatique de code C (`Controlleur_HIL.c/.h`)** : Production du code embarqué déterministe (`Controlleur_HIL_initialize()`, `Controlleur_HIL_step()`) sans allocation dynamique de mémoire (`malloc` interdit).
5. **Implémentation temps réel sur STM32 (`main.c`, `freertos.c`)** : Orchestration sous **FreeRTOS** synchronisée par le timer matériel `TIM2` à $100\text{ Hz}$, vérification des bornes de sûreté (`HIL_IsSafe`), basculement automatique en **mode repli** ($u_{\text{cmd}} = 0.0\text{f}$) en cas de perte de communication ($> 50\text{ ms}$) ou d'anomalie capteur, et surveillance du temps d'exécution (`WCET < 2 ms`).
6. **Couche de communication matérielle & PC (`hil_link.c/.h`, `boucle_HIL_com.py`)** : Échange bidirectionnel sur liaison **UART** à $115\,200\text{ bauds}$ avec synchronisation par en-tête (`0xAA 0x55`), numéro de séquence, mot d'état et contrôle d'intégrité **CRC-8** (polynôme `0x07`).
   * **PC $\rightarrow$ STM32 ($17\text{ octets}$)** : Consigne ($\theta_{\text{ref}}$), angle mesuré simulé ($\theta_{\text{mes}}$), vitesse angulaire ($\dot{\theta}_{\text{mes}}$), masque d'injection de défauts.
   * **STM32 $\rightarrow$ PC ($13\text{ octets}$)** : Commande calculée ($u_{\text{cmd}}$), état interne / drapeaux de sûreté, compteur de cycle.
7. **Superviseur PC, simulateur RK4 & reporting (`boucle_HIL_com.py`, `verification_hil.py`, `trace_courbes_hil.py`)** : Intégration numérique de la dynamique de la gouverne par méthode **Runge-Kutta d'ordre 4 (RK4)** synchronisée sur la boucle HIL, exécution des campagnes de tests automatisées, tracé des courbes temporelles et génération automatique des rapports PDF.

---

## 2. Structure du Dépôt

```text
Projet_HIL_avionique/
├── README.md                                       # Documentation principale du projet
├── docs/                                           # Documentation d'ingénierie et sûreté de fonctionnement
│   ├── Cahier_de_charges.pdf                       # Cahier des charges initial et feuille de route (4 phases)
│   ├── architecture_et_bilan_realisation.pdf       # Spécification technique détaillée et bilan as-built
│   ├── matrice_exigences.pdf                       # Classification des performances et matrice de vérification
│   └── AMDEC_hil.pdf                               # Analyse des Modes de Défaillance, de leurs Effets et Criticité
├── matlab_simulink/                                # Modèles MBD, synthèse et preuves de validation MIL
│   ├── modelisation_HIL.m                          # Paramètres physiques, discrétisation et calcul des gains
│   ├── modele_gouverne_HIL.slx                     # Modèle Simulink continu (MIL)
│   ├── modele_gouverne_HIL_discret.slx             # Modèle Simulink discret prêt pour Embedded Coder
│   └── resultats_mil/                              # Captures des essais de référence MIL sous Simulink
│       ├── mil_schema.png                          # Schéma-bloc Simulink complet (Plante + Correcteur)
│       ├── mil_step.png                            # Réponse MIL à un échelon de consigne
│       └── mil_sine.png                            # Suivi MIL d'une consigne sinusoïdale
├── stm32_firmware/                                 # Code source embarqué STM32CubeIDE / FreeRTOS
│   └── Core/
│       ├── Inc/                                    # En-têtes HAL, FreeRTOS, protocole hil_link.h et Controlleur_HIL.h
│       ├── Src/                                    # Code C généré (Controlleur_HIL.c), driver UART (hil_link.c), main.c
│       └── Startup/                                # Fichier de démarrage startup_stm32l476rgtx.s
├── hil_pc/                                         # Banc de test temps réel et reporting automatisé (Python)
│   ├── boucle_HIL_com.py                           # Simulateur physique RK4, communication UART/CRC-8 et scénarios
│   ├── verification_hil.py                         # Moteur de vérification des exigences (PASS / FAIL) et export PDF
│   ├── trace_courbes_hil.py                        # Génération des graphiques temporels matplotlib
│   └── requirements_txt.txt                        # Dépendances Python tierces et notes d'environnement
└── rapports_hil/                                   # Rapports de validation HIL générés automatiquement (PDF)
    ├── rapport_HIL_step_20261214_135212.pdf        # Campagne nominale : réponse indicielle (échelon)
    ├── rapport_HIL_sine_20261214_144402.pdf        # Campagne nominale : poursuite sinusoïdale
    ├── rapport_HIL_ramp_20261214_144521.pdf        # Campagne nominale : suivi de rampe
    └── rapport_HIL_fault_timeout_20261214_144634.pdf # Test d'injection de panne : perte de lien & mode repli
```

---

## 3. Validation MIL (Simulink) vs HIL (STM32 Réel)

Avant le déploiement sur microcontrôleur, le comportement de la loi de commande a été validé en simulation pure (**MIL**) sous Simulink afin d'établir les courbes de référence :

- **Architecture du modèle Simulink (`mil_schema.png`) :**
  ![Schéma Simulink MIL](matlab_simulink/resultats_mil/mil_schema.png)

- **Réponse indicielle MIL (`mil_step.png`) :**
  ![Réponse MIL Échelon](matlab_simulink/resultats_mil/mil_step.png)

- **Poursuite sinusoïdale MIL (`mil_sine.png`) :**
  ![Réponse MIL Sinusoïde](matlab_simulink/resultats_mil/mil_sine.png)

---

## 4. Prérequis & Installation

### Matériel & Logiciels
- **Cible embarquée** : Carte **STM32 Nucleo-L476RG** connectée en USB (port série virtuel ST-Link, pilotes ST-Link installés).
- **Environnement PC** : Python 3.9+ (Windows, Linux ou macOS).
- **Environnement MBD (optionnel pour modification du modèle)** : MATLAB / Simulink + Embedded Coder + STM32CubeIDE.

### Installation des dépendances Python
Les modules `struct`, `time`, `math`, `os`, `sys`, `argparse`, `datetime`, `glob` et `re` font partie de la bibliothèque standard Python. Seules les bibliothèques tierces suivantes doivent être installées :

```bash
cd hil_pc
pip install -r requirements_txt.txt
```

> **Configuration du port série selon l'OS :** Par défaut, `boucle_HIL_com.py` utilise `COM3` à `115200` bauds. Sur une autre machine, vérifiez le port attribué à la Nucleo-L476RG et adaptez le paramètre du port série au lancement.

---

## 5. Exécution des Campagnes de Validation HIL

1. **Flasher la cible** : Compiler et téléverser le firmware (`stm32_firmware/`) sur la carte **Nucleo-L476RG** via STM32CubeIDE.
2. **Lancer un scénario de test HIL** depuis `hil_pc/` :
   ```bash
   python boucle_HIL_com.py
   ```
   *(Scénarios disponibles : `step`, `sine`, `ramp`, `fault_timeout`)*
3. **Consulter le rapport généré** : À la fin de l'acquisition (ou après interruption propre avec `Ctrl+C`), `verification_hil.py` évalue automatiquement les critères de performance et de sûreté et exporte le rapport horodaté dans `rapports_hil/`.

---

## 6. Synthèse des Résultats de Validation

| Scénario de Test | Critères Vérifiés | Résultat Mesuré | Verdict | Rapport PDF |
| :--- | :--- | :--- | :---: | :--- |
| **Échelon (`step`)** | Temps de réponse $< 0.60\text{ s}$, dépassement $< 5\%$, erreur statique $< 0.1^\circ$ | $t_r = 0.56\text{ s}$, dépassement $= 0.0\%$, erreur $= 0.000^\circ$ | **PASS** | [Voir le rapport](rapports_hil/rapport_HIL_step_20261214_135212.pdf) |
| **Sinusoïde (`sine`)** | Stabilité en poursuite, intégrité des trames `CRC-8`, absence de saturation prolongée | $0$ perte de trame, suivi fluide sans décrochage | **PASS** | [Voir le rapport](rapports_hil/rapport_HIL_sine_20261214_144402.pdf) |
| **Rampe (`ramp`)** | Erreur de traînage bornée, respect de l'enveloppe physique $[-25^\circ, +25^\circ]$ | Erreur de traînage $= 0.072^\circ$, enveloppe respectée | **PASS** | [Voir le rapport](rapports_hil/rapport_HIL_ramp_20261214_144521.pdf) |
| **Perte de lien (`fault_timeout`)** | Détection timeout UART $> 50\text{ ms}$, passage immédiat en mode repli ($u_{\text{cmd}} = 0$) | Basculement repli confirmé et drapeau d'alerte levé | **PASS** | [Voir le rapport](rapports_hil/rapport_HIL_fault_timeout_20261214_144634.pdf) |

---

## 7. Documentation Technique Complète

- [Cahier des Charges & Feuille de Route](docs/Cahier_de_charges.pdf)
- [Spécification d'Architecture & Bilan de Réalisation](docs/architecture_et_bilan_realisation.pdf)
- [Classification des Performances & Matrice des Exigences](docs/matrice_exigences.pdf)
- [Analyse AMDEC du Banc HIL](docs/AMDEC_hil.pdf)
````[cite: 3, 4]