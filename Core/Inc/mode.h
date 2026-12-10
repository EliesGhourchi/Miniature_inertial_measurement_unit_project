/*
 * mode.h - Choix du mode de fonctionnement et alerte (Mission 3)
 *
 * Module indépendant du matériel (aucun type HAL) : testé sur PC avec
 * tests/test_mode.c, puis intégré tel quel dans la boucle à 100 Hz.
 * Il ne calcule pas l'angle voté (médiane, moyenne : Mission 2) ; il décide
 * du mode, de l'affichage ou du masquage de l'angle, et de l'alerte.
 *
 * Mode selon le nombre de capteurs utilisables (section 8, EF-06) :
 *   3 -> NOMINAL ; 2 cohérents -> DEGRADE ; 2 en désaccord -> DESACCORD
 *   (angle masqué) ; 1 -> NON GARANTI ; 0 -> INVALIDE (angle masqué).
 *
 * Règles :
 * - Écart entre 2 capteurs = max(|d roulis|, |d tangage|), avec le roulis
 *   ramené dans [-180 ; 180] (179° et -179° sont à 2° l'un de l'autre).
 * - Entrée en DESACCORD : écart > disagree_on_deg pendant confirm_cycles
 *   cycles consécutifs (ENF-02, ENF-03). Sortie : écart < disagree_off_deg
 *   pendant confirm_cycles cycles (hystérésis, pas d'oscillation au seuil).
 * - Un écart non calculable (NaN) compte comme un désaccord : en cas de
 *   doute, l'angle est masqué.
 * - Le DESACCORD n'exclut aucun capteur : avec 2 capteurs, le fautif n'est
 *   pas identifiable. Il est remis à zéro dès que le nombre de capteurs
 *   utilisables n'est plus 2.
 * - Alerte (EF-05) : levée à chaque capteur qui devient inutilisable, à
 *   l'entrée en DESACCORD et en INVALIDE, et au démarrage si un capteur est
 *   déjà exclu (exclusions restaurées après watchdog, EF-02). Elle reste
 *   levée jusqu'à mode_ack() (appui court sur B1), qui ne change pas le mode.
 *   Une réintégration (appui long) ne lève pas d'alerte.
 */
#ifndef MODE_H
#define MODE_H

#include <stdint.h>
#include <stdbool.h>
#include "voter.h"   /* voter_status_t, VOTER_N_SENSORS : types seulement */

typedef struct {
    float    disagree_on_deg;   /* degrés : seuil d'entrée en DESACCORD (ENF-02) */
    float    disagree_off_deg;  /* degrés : seuil de sortie, < disagree_on_deg   */
    uint16_t confirm_cycles;    /* cycles de 10 ms (ENF-03)                       */
} ModeConfig_t;

/* Seuil de sortie 4° : proposition, à valider (section 8, « À décider ») */
#define MODE_CONFIG_DEFAULT { 5.0f, 4.0f, 10u }

/* Entrée par capteur et par cycle.
 * usable = ni exclu (Mission 2), ni en panne d'auto-test ce cycle (selftest). */
typedef struct {
    bool  usable;
    float roll;    /* degrés */
    float pitch;   /* degrés */
} ModeSensor_t;

typedef struct {
    ModeConfig_t config;
    bool         disagree;          /* DESACCORD confirmé            */
    uint16_t     on_count;          /* cycles consécutifs au-dessus  */
    uint16_t     off_count;         /* cycles consécutifs en dessous */
    uint8_t      last_usable_mask;  /* bit i = capteur i utilisable  */
    voter_status_t last_status;
    bool         alert;
    bool         started;
} ModeState_t;

typedef struct {
    voter_status_t status;
    bool           displayable;     /* false : angle masqué          */
    bool           alert;           /* LED + message jusqu'à l'acquittement */
    uint8_t        usable_mask;
} ModeOutput_t;

void         mode_init(ModeState_t *state, const ModeConfig_t *config);
ModeOutput_t mode_step(ModeState_t *state, const ModeSensor_t sensors[VOTER_N_SENSORS]);
void         mode_ack(ModeState_t *state);   /* appui court sur B1 */

#endif /* MODE_H */
