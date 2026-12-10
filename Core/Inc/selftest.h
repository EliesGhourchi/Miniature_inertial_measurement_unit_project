/*
 * selftest.h - Auto-tests de chaque capteur seul (Mission 3, CBIT)
 *
 * Module indépendant du matériel (aucun type HAL) : compilé et testé sur PC
 * avec gcc, puis intégré tel quel dans la boucle à 100 Hz.
 * Un état SelftestState_t par capteur ; selftest_check() une fois par cycle.
 *
 * Règles :
 * - Priorité si plusieurs pannes sont présentes : COMM > PLAGE > FIGE.
 * - Lecture I2C en échec : les valeurs brutes du cycle sont invalides ; le
 *   compteur de cycles figés et last_raw restent inchangés ce cycle-là.
 * - Les compteurs sont bloqués à leur seuil (pas de retour à 0 par débordement).
 * - Valeur figée : le compteur compte les répétitions. Avec le seuil de 50,
 *   la panne apparaît à la 51e valeur identique (1 valeur + 50 répétitions,
 *   soit 500 ms, ENF-04).
 * - Un seuil à 0 (réglages oubliés) est remplacé par la valeur par défaut.
 * - Pas de verrouillage : la panne est renvoyée tant qu'elle dure. Le
 *   verrouillage de l'exclusion appartient à la Mission 2.
 */
#ifndef SELFTEST_H
#define SELFTEST_H

#include <stdint.h>
#include <stdbool.h>

#define SELFTEST_N_RAW 6

typedef enum {
    SELFTEST_OK = 0,
    SELFTEST_COMM,      /* échecs I2C consécutifs (ENF-05, EF-07) */
    SELFTEST_FIGE,      /* valeurs brutes identiques (ENF-04)     */
    SELFTEST_PLAGE      /* NaN, infini ou angle impossible        */
} SelftestCause_t;

typedef struct {
    uint16_t max_i2c_errors;     /* cycles de 10 ms, échecs consécutifs  */
    uint16_t max_frozen_cycles;  /* cycles de 10 ms, valeurs identiques  */
    float    max_roll_deg;       /* degrés, valeur absolue               */
    float    max_pitch_deg;      /* degrés, valeur absolue               */
} SelftestConfig_t;

/* Valeurs du cahier des charges : ENF-05 (3), ENF-04 (50), section 8 */
#define SELFTEST_CONFIG_DEFAULT { 3u, 50u, 180.0f, 90.0f }

/* Données de la Mission 1 (IMU_Sample de imu_types.h, pilote bmi160) :
 * raw[0..2] = ax, ay, az (g), raw[3..5] = gx, gy, gz (°/s), copiés tels quels ;
 * roll, pitch en degrés, sortie du filtre complémentaire (attitude.c).
 * La valeur figée est comparée bit à bit (memcmp) : deux float issus des
 * mêmes octets du capteur sont identiques, et un NaN répété compte aussi. */
typedef struct {
    bool    i2c_ok;                 /* true si la lecture du cycle a réussi */
    float   raw[SELFTEST_N_RAW];
    float   roll;
    float   pitch;
} SelftestInput_t;

typedef struct {
    SelftestConfig_t config;
    uint16_t         i2c_error_count;
    uint16_t         frozen_cycle_count;
    float            last_raw[SELFTEST_N_RAW];
    bool             first_sample_received;
} SelftestState_t;

void            selftest_init(SelftestState_t *state, const SelftestConfig_t *config);
SelftestCause_t selftest_check(SelftestState_t *state, const SelftestInput_t *input);

#endif /* SELFTEST_H */
