/*
 * voter.h — Surveillance et vote de 3 capteurs d'attitude redondants
 * SAE Calculateur d'attitude redondant — ISIMA
 *
 * Module 100 % portable (C99, pas d'allocation, pas d'E/S) :
 * compilé et testé sur PC, puis intégré tel quel sur la Nucleo-F411.
 *
 * Principe :
 *   1. Auto-tests par capteur : communication, plage physique, valeur figée.
 *   2. Surveillance croisée : chaque capteur est comparé à la médiane.
 *      Un écart > seuil pendant N cycles consécutifs => exclusion.
 *   3. Vote : médiane (3 capteurs), moyenne (2 cohérents),
 *      valeur seule non garantie (1), invalide (0 ou 2 incohérents).
 *   4. Une exclusion est verrouillée : seule une action humaine
 *      (voter_reintegrate_all) la lève. Le masque d'exclusion est
 *      sauvegardé par l'appelant (registres de backup RTC) pour survivre
 *      à un redémarrage watchdog.
 */
#ifndef VOTER_H
#define VOTER_H

#include <stdbool.h>
#include <stdint.h>

#define VOTER_N_SENSORS 3

typedef struct {
    float roll;  /* roulis, degrés  [-180 ; 180] */
    float pitch; /* tangage, degrés [-90 ; 90]   */
} attitude_t;

/* Entrée d'un cycle pour UN capteur : angles déjà filtrés par SON propre
 * filtre complémentaire (un filtre par voie => voies indépendantes). */
typedef struct {
    bool       comm_ok; /* lecture I2C réussie ce cycle */
    attitude_t att;
} sensor_sample_t;

typedef enum {
    VOTER_NOMINAL,     /* 3 capteurs valides : médiane                  */
    VOTER_DEGRADED,    /* 2 capteurs cohérents : moyenne, surveillé      */
    VOTER_UNMONITORED, /* 1 capteur : affiché mais NON GARANTI           */
    VOTER_DISAGREE,    /* 2 capteurs incohérents : impossible d'isoler   */
    VOTER_INVALID      /* aucun capteur exploitable                      */
} voter_status_t;

typedef enum {
    FAULT_NONE = 0,
    FAULT_COMM,       /* capteur muet (débranché, bus I2C bloqué)  */
    FAULT_RANGE,      /* valeur hors plage physique ou NaN         */
    FAULT_FROZEN,     /* valeur strictement identique trop longtemps */
    FAULT_MISCOMPARE, /* écart à la médiane confirmé               */
    FAULT_RESTORED    /* exclusion restaurée après redémarrage     */
} fault_t;

/* Paramètres = futures valeurs de l'ENF-01 du cahier des charges. */
typedef struct {
    float    miscompare_deg;   /* seuil d'écart à la médiane (deg)        */
    uint16_t confirm_cycles;   /* cycles consécutifs avant exclusion      */
    uint16_t freeze_cycles;    /* cycles identiques avant "valeur figée"  */
    uint16_t comm_fail_cycles; /* échecs I2C consécutifs avant exclusion  */
} voter_cfg_t;

typedef struct {
    voter_cfg_t cfg;
    uint8_t     excluded_mask; /* bit i = capteur i exclu (verrouillé) */
    fault_t     cause[VOTER_N_SENSORS];
    uint16_t    miscmp_cnt[VOTER_N_SENSORS];
    uint16_t    freeze_cnt[VOTER_N_SENSORS];
    uint16_t    comm_cnt[VOTER_N_SENSORS];
    attitude_t  last[VOTER_N_SENSORS];
    uint16_t    disagree_cnt;
    bool        alert; /* maintenue jusqu'à acquittement (EF-05) */
} voter_t;

typedef struct {
    attitude_t     att;
    voter_status_t status;
    bool           displayable; /* false => afficher "INVALIDE", pas d'angle */
} voter_out_t;

void        voter_init(voter_t *v, const voter_cfg_t *cfg, uint8_t restored_mask);
voter_out_t voter_step(voter_t *v, const sensor_sample_t s[VOTER_N_SENSORS]);
void        voter_ack_alert(voter_t *v);       /* appui court bouton B1 */
void        voter_reintegrate_all(voter_t *v); /* appui long bouton B1 (EF-01) */
uint8_t     voter_excluded_mask(const voter_t *v);

const char *voter_status_str(voter_status_t s);
const char *voter_fault_str(fault_t f);

#endif /* VOTER_H */
