/*
 * hmi.h - MISSION 3 : état et affichage (EF-01, EF-05, EF-06)
 *
 * Dépend seulement des types de voter.h (contrat avec la Mission 2),
 * pas de voter.c : ce module se teste seul avec hmi_demo.c.
 *
 * Écran 20x4 :
 *   R:+012.3  T:-004.5      roulis / tangage, ou ANGLE INVALIDE
 *   MODE: NOMINAL           NOMINAL / DEGRADE / NON GARANTI / DESACCORD / INVALIDE
 *   C0:OK  C1:EX  C2:OK     OK, ou EX = exclu
 *   ALERTE C1 ECART         ou rappel des actions du bouton
 * LED LD2 : éteinte = normal, fixe = alerte, clignotante = angle non fiable.
 * Bouton B1 : appui court = acquitter (EF-05), appui long ≥ 2 s = réintégrer (EF-01).
 */
#ifndef HMI_H
#define HMI_H

#include <stdint.h>
#include "voter.h"

#define HMI_DEBOUNCE_MS   30u
#define HMI_LONG_PRESS_MS 2000u

typedef enum { BTN_NONE = 0, BTN_SHORT, BTN_LONG } btn_event_t;

void        hmi_init(void);
void        hmi_splash(const char *line2, const char *line3);
/* À chaque cycle : prépare l'écran, envoie une ligne, pilote la LED. */
void        hmi_update(const voter_t *v, const voter_out_t *o, uint32_t now_ms);
/* À chaque cycle : BTN_SHORT au relâchement, BTN_LONG dès 2 s d'appui (une fois). */
btn_event_t hmi_poll_button(uint32_t now_ms);

/* Textes affichés (aussi utiles pour les traces) */
const char *hmi_status_text(voter_status_t s);
const char *hmi_fault_text(fault_t f);

#endif /* HMI_H */
