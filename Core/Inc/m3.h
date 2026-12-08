/*
 * m3.h - Point d'intégration de la Mission 3 (état et affichage)
 *
 * Regroupe les auto-tests (selftest), le choix du mode (mode) et l'IHM
 * (écran, LED, bouton B1) derrière 3 fonctions appelées par la boucle à
 * 100 Hz. Aucun type HAL ici : m3.c se teste sur PC (tests/test_m3.c).
 *
 * Ordre d'un cycle de 10 ms (à câbler dans main.c avec la Mission 2) :
 *   1. Mission 1 : lire les 3 capteurs              -> SelftestInput_t in[3]
 *   2. m3_selftest(in, valid)                       -> valid[i] pour le vote
 *   3. Mission 2 : exclusion verrouillée et vote    -> excluded_mask, angle voté
 *   4. if (m3_update(excluded_mask, att, voted, HAL_GetTick()))
 *          Mission 2 : réintégrer les capteurs (appui long, EF-01)
 *
 * Au démarrage : m3_init(masque restauré des registres RTC, EF-02).
 */
#ifndef M3_H
#define M3_H

#include <stdint.h>
#include <stdbool.h>
#include "voter.h"      /* attitude_t, fault_t, VOTER_N_SENSORS */
#include "selftest.h"

/* Initialise l'écran et les modules. restored_mask : capteurs déjà exclus
 * avant un redémarrage watchdog (affichés « RESTAURE », alerte levée). */
void m3_init(uint8_t restored_mask);

/* Étape 2 : auto-tests du cycle. valid[i] = true si le capteur i est sain
 * ce cycle ; la Mission 2 exclut (et verrouille) un capteur non valide. */
void m3_selftest(const SelftestInput_t in[VOTER_N_SENSORS], bool valid[VOTER_N_SENSORS]);

/* Étape 4 : mode, alerte, écran, LED et bouton B1.
 * excluded_mask : bit i = capteur i exclu par la Mission 2.
 * att[i]        : angle du capteur i (sert au contrôle de désaccord).
 * voted         : angle voté par la Mission 2 (affiché si le mode le permet).
 * Renvoie true sur un appui long : la Mission 2 doit réintégrer les capteurs. */
bool m3_update(uint8_t excluded_mask, const attitude_t att[VOTER_N_SENSORS],
               attitude_t voted, uint32_t now_ms);

/* Pour les traces UART (EF-09) : sortie du dernier cycle */
voter_status_t m3_status(void);
bool           m3_alert(void);
fault_t        m3_fault(int sensor);

/* Conversion des causes d'auto-test vers le type affiché par hmi.c */
fault_t m3_fault_from_selftest(SelftestCause_t c);

#endif /* M3_H */
