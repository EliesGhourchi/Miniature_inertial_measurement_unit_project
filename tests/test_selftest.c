/*
 * test_selftest.c - Banc PC des auto-tests (Mission 3)
 *
 * Scénarios S1 à S4 et S9 de la section 8 du cahier des charges, plus les
 * cas limites des règles écrites dans selftest.h.
 *
 * À placer dans tests/ à la racine du dépôt, PAS dans Core/ : ce fichier a
 * son propre main(), STM32CubeIDE refuserait de lier le projet.
 *
 * Compilation et lancement (WSL, depuis la racine du dépôt) :
 *   gcc -std=c99 -Wall -Wextra -I Core/Inc tests/test_selftest.c Core/Src/selftest.c -lm -o tests/test_selftest
 *   ./tests/test_selftest
 */
#include "selftest.h"
#include <math.h>
#include <stdio.h>

/* ---- Mini cadre de test ---------------------------------------------- */
static int n_ok, n_fail;

#define CHECK(cond, ...)                                                   \
    do {                                                                   \
        if (cond) { n_ok++; }                                              \
        else { n_fail++; printf("    ECHEC ligne %d : ", __LINE__);        \
               printf(__VA_ARGS__); printf("\n"); }                        \
    } while (0)

static const char *cause_str(SelftestCause_t c)
{
    switch (c) {
    case SELFTEST_OK:    return "OK";
    case SELFTEST_COMM:  return "COMM";
    case SELFTEST_FIGE:  return "FIGE";
    case SELFTEST_PLAGE: return "PLAGE";
    default:             return "?";
    }
}

/* ---- Générateur d'entrées -------------------------------------------- */
static const SelftestConfig_t CFG = SELFTEST_CONFIG_DEFAULT;
static int16_t tick;    /* fait varier les valeurs brutes : capteur sain */

static SelftestInput_t sain(void)
{
    SelftestInput_t in = { true, { 0, 0, 16384, 0, 0, 0 }, 1.0f, -2.0f };
    tick++;
    in.raw[0] = tick;               /* bruit du dernier bit */
    in.raw[4] = (int16_t)(-tick);
    return in;
}

static SelftestInput_t fige(void)   /* toujours les mêmes valeurs brutes */
{
    SelftestInput_t in = { true, { 12, -7, 16380, 3, -1, 5 }, 1.0f, -2.0f };
    return in;
}

static SelftestInput_t echec_i2c(void)
{
    SelftestInput_t in = { false, { 0 }, 0.0f, 0.0f };
    return in;
}

static void demarrer(SelftestState_t *s)
{
    selftest_init(s, &CFG);
    SelftestInput_t in = sain();
    selftest_check(s, &in);         /* première mesure reçue */
}

/* ---- Scénarios du cahier des charges ---------------------------------- */

/* S1 (ENF-05, EF-07) : échecs non consécutifs, aucune panne */
static void s1_echecs_non_consecutifs(void)
{
    SelftestState_t s; demarrer(&s);
    SelftestInput_t in;
    SelftestCause_t c;
    for (int k = 0; k < 2; k++) { in = echec_i2c(); c = selftest_check(&s, &in);
        CHECK(c == SELFTEST_OK, "S1 1er groupe, échec %d : %s au lieu de OK", k + 1, cause_str(c)); }
    in = sain(); c = selftest_check(&s, &in);
    CHECK(c == SELFTEST_OK, "S1 lecture réussie : %s au lieu de OK", cause_str(c));
    for (int k = 0; k < 2; k++) { in = echec_i2c(); c = selftest_check(&s, &in);
        CHECK(c == SELFTEST_OK, "S1 2e groupe, échec %d : %s au lieu de OK (compteur non remis à 0 ?)", k + 1, cause_str(c)); }
}

/* S2 (ENF-05) : 3 échecs consécutifs -> COMM au 3e, puis retour à OK */
static void s2_trois_echecs(void)
{
    SelftestState_t s; demarrer(&s);
    SelftestInput_t in;
    SelftestCause_t c;
    for (int k = 1; k <= 3; k++) {
        in = echec_i2c(); c = selftest_check(&s, &in);
        SelftestCause_t attendu = (k < 3) ? SELFTEST_OK : SELFTEST_COMM;
        CHECK(c == attendu, "S2 échec %d : %s au lieu de %s", k, cause_str(c), cause_str(attendu));
    }
    for (int k = 4; k <= 300; k++) {   /* compteur bloqué au seuil : COMM sans interruption */
        in = echec_i2c(); c = selftest_check(&s, &in);
        if (c != SELFTEST_COMM) { CHECK(0, "S2 échec %d : %s au lieu de COMM", k, cause_str(c)); break; }
    }
    in = sain(); c = selftest_check(&s, &in);
    CHECK(c == SELFTEST_OK, "S2 reprise : %s au lieu de OK (pas de verrouillage ici)", cause_str(c));
}

/* S3 (ENF-04) : 1 valeur + 50 répétitions = 500 ms -> FIGE ; 49 répétitions -> rien */
static void s3_valeur_figee(void)
{
    SelftestState_t s; demarrer(&s);
    SelftestInput_t in = fige();
    SelftestCause_t c = selftest_check(&s, &in);   /* 1re valeur figée */
    CHECK(c == SELFTEST_OK, "S3 1re valeur : %s au lieu de OK", cause_str(c));
    for (int rep = 1; rep <= 50; rep++) {
        c = selftest_check(&s, &in);
        SelftestCause_t attendu = (rep < 50) ? SELFTEST_OK : SELFTEST_FIGE;
        if (c != attendu) { CHECK(0, "S3 répétition %d : %s au lieu de %s", rep, cause_str(c), cause_str(attendu)); return; }
    }
    CHECK(1, "S3");
    in = sain(); c = selftest_check(&s, &in);
    CHECK(c == SELFTEST_OK, "S3 une valeur change : %s au lieu de OK", cause_str(c));
}

/* S4 (section 8) : hors plage ou NaN -> PLAGE dès le premier cycle */
static void s4_hors_plage(void)
{
    struct { float roll, pitch; SelftestCause_t attendu; const char *nom; } cas[] = {
        { NAN,       0.0f,     SELFTEST_PLAGE, "roulis NaN"        },
        { 0.0f,      NAN,      SELFTEST_PLAGE, "tangage NaN"       },
        { INFINITY,  0.0f,     SELFTEST_PLAGE, "roulis +infini"    },
        { 0.0f,     -INFINITY, SELFTEST_PLAGE, "tangage -infini"   },
        { 0.0f,      95.0f,    SELFTEST_PLAGE, "tangage 95°"       },
        { -180.5f,   0.0f,     SELFTEST_PLAGE, "roulis -180,5°"    },
        { 180.0f,   -90.0f,    SELFTEST_OK,    "bornes exactes"    },
    };
    for (unsigned k = 0; k < sizeof cas / sizeof cas[0]; k++) {
        SelftestState_t s; selftest_init(&s, &CFG);   /* tout premier cycle */
        SelftestInput_t in = sain();
        in.roll = cas[k].roll; in.pitch = cas[k].pitch;
        SelftestCause_t c = selftest_check(&s, &in);
        CHECK(c == cas[k].attendu, "S4 %s : %s au lieu de %s", cas[k].nom, cause_str(c), cause_str(cas[k].attendu));
    }
}

/* S9 : 300 cycles figés -> FIGE sans interruption (pas de débordement) */
static void s9_figee_longue(void)
{
    SelftestState_t s; demarrer(&s);
    SelftestInput_t in = fige();
    selftest_check(&s, &in);
    for (int rep = 1; rep <= 300; rep++) {
        SelftestCause_t c = selftest_check(&s, &in);
        if (rep >= 50 && c != SELFTEST_FIGE) {
            CHECK(0, "S9 répétition %d : %s au lieu de FIGE (compteur non bloqué au seuil ?)", rep, cause_str(c));
            return;
        }
    }
    CHECK(1, "S9");
}

/* ---- Règles de selftest.h --------------------------------------------- */

/* Priorité COMM > PLAGE : sur échec I2C, l'angle du cycle est ignoré */
static void r1_priorite_comm(void)
{
    SelftestState_t s; demarrer(&s);
    SelftestCause_t c = SELFTEST_OK;
    for (int k = 0; k < 3; k++) {
        SelftestInput_t in = echec_i2c(); in.roll = NAN;
        c = selftest_check(&s, &in);
    }
    CHECK(c == SELFTEST_COMM, "R1 COMM > PLAGE : %s au lieu de COMM", cause_str(c));
}

/* Priorité PLAGE > FIGE, et le compteur figé avance pendant la panne PLAGE */
static void r2_priorite_plage(void)
{
    SelftestState_t s; demarrer(&s);
    SelftestInput_t in = fige(); in.pitch = 95.0f;
    SelftestCause_t c = SELFTEST_OK;
    for (int k = 0; k <= 50; k++) c = selftest_check(&s, &in);
    CHECK(c == SELFTEST_PLAGE, "R2 figé + hors plage : %s au lieu de PLAGE", cause_str(c));
    in.pitch = -2.0f;                           /* même valeurs brutes, angle revenu */
    c = selftest_check(&s, &in);
    CHECK(c == SELFTEST_FIGE, "R2 angle revenu : %s au lieu de FIGE (compteur figé arrêté pendant PLAGE ?)", cause_str(c));
}

/* Un échec I2C ne remet pas à 0 le compteur figé et ne l'avance pas */
static void r3_echec_i2c_et_figee(void)
{
    SelftestState_t s; demarrer(&s);
    SelftestInput_t in = fige();
    selftest_check(&s, &in);
    for (int rep = 1; rep <= 40; rep++) selftest_check(&s, &in);   /* 40 répétitions */
    for (int k = 0; k < 2; k++) { SelftestInput_t e = echec_i2c(); selftest_check(&s, &e); }
    SelftestCause_t c = SELFTEST_OK;
    for (int rep = 41; rep <= 49; rep++) {
        c = selftest_check(&s, &in);
        if (c != SELFTEST_OK) { CHECK(0, "R3 répétition %d : %s au lieu de OK (échecs I2C comptés comme figés ?)", rep, cause_str(c)); return; }
    }
    c = selftest_check(&s, &in);                                    /* 50e répétition */
    CHECK(c == SELFTEST_FIGE, "R3 50e répétition : %s au lieu de FIGE (compteur remis à 0 par l'échec I2C ?)", cause_str(c));
}

/* Première mesure : pas de comparaison avec last_raw = {0} */
static void r4_premiere_mesure(void)
{
    SelftestState_t s; selftest_init(&s, &CFG);
    SelftestInput_t in = { true, { 0, 0, 0, 0, 0, 0 }, 0.0f, 0.0f };
    SelftestCause_t c = SELFTEST_OK;
    for (int k = 0; k < 50; k++) c = selftest_check(&s, &in);      /* 1 valeur + 49 répétitions */
    CHECK(c == SELFTEST_OK, "R4 zéros dès le démarrage : %s au lieu de OK (1re mesure comparée à last_raw ?)", cause_str(c));
}

/* Pointeurs NULL : on déclare le capteur en panne, jamais sain */
static void r5_null(void)
{
    SelftestState_t s; selftest_init(&s, &CFG);
    SelftestInput_t in = sain();
    CHECK(selftest_check(NULL, &in) == SELFTEST_COMM, "R5 état NULL");
    CHECK(selftest_check(&s, NULL)  == SELFTEST_COMM, "R5 entrée NULL");
}

/* Seuils à 0 (structure de réglages oubliée) : remplacés par les valeurs par défaut */
static void r6_seuils_a_zero(void)
{
    const SelftestConfig_t zero = { 0u, 0u, 180.0f, 90.0f };
    SelftestState_t s; selftest_init(&s, &zero);
    SelftestCause_t c = SELFTEST_OK;
    for (int k = 0; k < 10 && c == SELFTEST_OK; k++) { SelftestInput_t in = sain(); c = selftest_check(&s, &in); }
    CHECK(c == SELFTEST_OK, "R6 capteur sain avec seuils à 0 : %s au lieu de OK", cause_str(c));
    SelftestInput_t e = echec_i2c();
    c = selftest_check(&s, &e);
    CHECK(c == SELFTEST_OK, "R6 1 seul échec I2C avec seuil à 0 : %s au lieu de OK", cause_str(c));
}

/* NaN identique répété : figé (comparaison bit à bit), et PLAGE n'est pas en cause */
static void r7_nan_fige(void)
{
    SelftestState_t s; demarrer(&s);
    SelftestInput_t in = fige(); in.raw[2] = NAN;
    SelftestCause_t c = SELFTEST_OK;
    for (int k = 0; k <= 50; k++) c = selftest_check(&s, &in);
    CHECK(c == SELFTEST_FIGE, "R7 NaN répété 51 fois : %s au lieu de FIGE", cause_str(c));
}

/* ---- Lancement ---------------------------------------------------------- */
int main(void)
{
    struct { void (*f)(void); const char *nom; } tests[] = {
        { s1_echecs_non_consecutifs, "S1  échecs I2C non consécutifs"        },
        { s2_trois_echecs,           "S2  3 échecs I2C consécutifs"          },
        { s3_valeur_figee,           "S3  valeur figée 500 ms"               },
        { s4_hors_plage,             "S4  hors plage / NaN / infini"         },
        { s9_figee_longue,           "S9  figée 300 cycles"                  },
        { r1_priorite_comm,          "R1  priorité COMM > PLAGE"             },
        { r2_priorite_plage,         "R2  priorité PLAGE > FIGE"             },
        { r3_echec_i2c_et_figee,     "R3  échec I2C pendant une valeur figée"},
        { r4_premiere_mesure,        "R4  première mesure"                   },
        { r5_null,                   "R5  pointeurs NULL"                    },
        { r6_seuils_a_zero,          "R6  seuils à 0"                        },
        { r7_nan_fige,               "R7  NaN répété = valeur figée"         },
    };
    int scen_fail = 0;
    for (unsigned k = 0; k < sizeof tests / sizeof tests[0]; k++) {
        int avant = n_fail;
        tests[k].f();
        int ok = (n_fail == avant);
        if (!ok) scen_fail++;
        printf("[%s] %s\n", ok ? " OK  " : "ECHEC", tests[k].nom);
    }
    printf("\n%u scénarios, %d en échec (%d vérifications, %d en échec)\n",
           (unsigned)(sizeof tests / sizeof tests[0]), scen_fail, n_ok + n_fail, n_fail);
    return n_fail ? 1 : 0;
}
