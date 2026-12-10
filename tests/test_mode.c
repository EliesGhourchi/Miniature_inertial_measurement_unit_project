/*
 * test_mode.c - Banc PC du choix du mode et de l'alerte (Mission 3)
 *
 * Scénarios S5 à S8 de la section 8 du cahier des charges, plus les règles
 * écrites dans mode.h. À placer dans tests/ (hors de Core/ : main() propre).
 *
 * Compilation et lancement (WSL, depuis la racine du dépôt) :
 *   gcc -std=c99 -Wall -Wextra -I Core/Inc tests/test_mode.c Core/Src/mode.c -lm -o tests/test_mode
 *   ./tests/test_mode
 */
#include "mode.h"
#include <math.h>
#include <stdio.h>

static int n_ok, n_fail;

#define CHECK(cond, ...)                                                   \
    do {                                                                   \
        if (cond) { n_ok++; }                                              \
        else { n_fail++; printf("    ECHEC ligne %d : ", __LINE__);        \
               printf(__VA_ARGS__); printf("\n"); }                        \
    } while (0)

static const char *st(voter_status_t s)
{
    switch (s) {
    case VOTER_NOMINAL:     return "NOMINAL";
    case VOTER_DEGRADED:    return "DEGRADE";
    case VOTER_UNMONITORED: return "NON GARANTI";
    case VOTER_DISAGREE:    return "DESACCORD";
    case VOTER_INVALID:     return "INVALIDE";
    default:                return "?";
    }
}

static const ModeConfig_t CFG = MODE_CONFIG_DEFAULT;

/* Générateur pseudo-aléatoire reproductible (LCG), bruit uniforme [-a ; a] */
static uint32_t rng = 12345u;
static float bruit(float a)
{
    rng = rng * 1664525u + 1013904223u;
    return a * (2.0f * (float)(rng >> 8) / 16777215.0f - 1.0f);
}

/* Capteurs : C1, C2, C3 ; u = utilisable ; angles autour de (10°, -5°) */
static ModeOutput_t pas(ModeState_t *s, bool u1, bool u2, bool u3, float ecart_c3)
{
    ModeSensor_t c[3] = {
        { u1, 10.0f, -5.0f },
        { u2, 10.0f, -5.0f },
        { u3, 10.0f + ecart_c3, -5.0f },
    };
    return mode_step(s, c);
}

/* Avance n cycles avec C1 exclu et un écart C2-C3 donné ; renvoie le dernier */
static ModeOutput_t deux(ModeState_t *s, int n, float ecart)
{
    ModeOutput_t o = { VOTER_INVALID, false, false, 0u };
    for (int k = 0; k < n; k++) o = pas(s, false, true, true, ecart);
    return o;
}

/* ---- Scénarios du cahier des charges ---------------------------------- */

/* S5 (EF-06) : C1 exclu, écart 6° : DEGRADE pendant 9 cycles, DESACCORD au 10e */
static void s5_desaccord(void)
{
    ModeState_t s; mode_init(&s, &CFG);
    ModeOutput_t o = deux(&s, 1, 0.0f);
    CHECK(o.status == VOTER_DEGRADED && o.displayable, "S5 C1 exclu : %s", st(o.status));
    for (int k = 1; k <= 9; k++) {
        o = deux(&s, 1, 6.0f);
        if (o.status != VOTER_DEGRADED) { CHECK(0, "S5 cycle %d à 6° : %s au lieu de DEGRADE", k, st(o.status)); return; }
    }
    o = deux(&s, 1, 6.0f);
    CHECK(o.status == VOTER_DISAGREE, "S5 10e cycle à 6° : %s au lieu de DESACCORD", st(o.status));
    CHECK(!o.displayable, "S5 DESACCORD : angle non masqué");
    CHECK(o.alert, "S5 DESACCORD : pas d'alerte");
}

/* S6 (EF-06) : hystérésis. 4,5° maintient le DESACCORD, 3,5° le lève après 10 cycles */
static void s6_hysteresis(void)
{
    ModeState_t s; mode_init(&s, &CFG);
    ModeOutput_t o = deux(&s, 10, 6.0f);
    CHECK(o.status == VOTER_DISAGREE, "S6 départ : %s au lieu de DESACCORD", st(o.status));
    o = deux(&s, 200, 4.5f);
    CHECK(o.status == VOTER_DISAGREE, "S6 200 cycles à 4,5° : %s au lieu de DESACCORD", st(o.status));
    o = deux(&s, 9, 3.5f);
    CHECK(o.status == VOTER_DISAGREE, "S6 9 cycles à 3,5° : %s au lieu de DESACCORD", st(o.status));
    o = deux(&s, 1, 3.5f);
    CHECK(o.status == VOTER_DEGRADED && o.displayable, "S6 10e cycle à 3,5° : %s au lieu de DEGRADE", st(o.status));
    o = deux(&s, 9, 5.5f);
    CHECK(o.status == VOTER_DEGRADED, "S6 retour au-dessus de 5° pendant 9 cycles : %s au lieu de DEGRADE", st(o.status));
}

/* S7 (EF-05) : alerte dès la panne, maintenue, acquittée par l'appui court sans changer le mode */
static void s7_alerte(void)
{
    ModeState_t s; mode_init(&s, &CFG);
    ModeOutput_t o = pas(&s, true, true, true, 0.0f);
    CHECK(!o.alert, "S7 3 capteurs sains : alerte levée");
    o = pas(&s, true, false, true, 0.0f);                     /* C2 exclu */
    CHECK(o.alert, "S7 C2 exclu : pas d'alerte au cycle de la panne");
    for (int k = 0; k < 500; k++) o = pas(&s, true, false, true, 0.0f);
    CHECK(o.alert, "S7 alerte disparue sans acquittement");
    voter_status_t avant = o.status;
    mode_ack(&s);
    o = pas(&s, true, false, true, 0.0f);
    CHECK(!o.alert, "S7 alerte encore levée après l'appui court");
    CHECK(o.status == avant, "S7 l'appui court a changé le mode : %s -> %s", st(avant), st(o.status));
}

/* S8 (ENF-07) : 10 min de bruit 0,3° et de chocs brefs sur 2 capteurs : jamais de DESACCORD */
static void s8_fausse_alarme(void)
{
    ModeState_t s; mode_init(&s, &CFG);
    int desaccords = 0;
    for (int k = 0; k < 60000; k++) {
        float choc = (k % 1500 < 3) ? 6.0f : 0.0f;            /* choc de 30 ms toutes les 15 s */
        ModeSensor_t c[3] = {
            { false, 0.0f, 0.0f },
            { true, 20.0f + bruit(0.3f), -8.0f + bruit(0.3f) },
            { true, 20.0f + bruit(0.3f) + choc, -8.0f + bruit(0.3f) },
        };
        ModeOutput_t o = mode_step(&s, c);
        if (o.status == VOTER_DISAGREE) desaccords++;
    }
    CHECK(desaccords == 0, "S8 %d cycles en DESACCORD sur 60 000 sans panne", desaccords);
}

/* ---- Règles de mode.h --------------------------------------------------- */

/* R1 : tableau du mode selon le nombre de capteurs */
static void r1_tableau(void)
{
    struct { bool u1, u2, u3; voter_status_t attendu; bool affiche; } cas[] = {
        { true,  true,  true,  VOTER_NOMINAL,     true  },
        { true,  false, true,  VOTER_DEGRADED,    true  },
        { false, false, true,  VOTER_UNMONITORED, true  },
        { false, false, false, VOTER_INVALID,     false },
    };
    for (unsigned k = 0; k < 4; k++) {
        ModeState_t s; mode_init(&s, &CFG);
        ModeOutput_t o = pas(&s, cas[k].u1, cas[k].u2, cas[k].u3, 0.0f);
        CHECK(o.status == cas[k].attendu && o.displayable == cas[k].affiche,
              "R1 cas %u : %s (affiché %d) au lieu de %s (affiché %d)",
              k, st(o.status), o.displayable, st(cas[k].attendu), cas[k].affiche);
    }
}

/* R2 : roulis 179° et -179° = 2° d'écart, pas 358° */
static void r2_roulis_180(void)
{
    ModeState_t s; mode_init(&s, &CFG);
    ModeOutput_t o = { VOTER_INVALID, false, false, 0u };
    for (int k = 0; k < 50; k++) {
        ModeSensor_t c[3] = { { false, 0, 0 }, { true, 179.0f, 0.0f }, { true, -179.0f, 0.0f } };
        o = mode_step(&s, c);
    }
    CHECK(o.status == VOTER_DEGRADED, "R2 179° / -179° : %s au lieu de DEGRADE", st(o.status));
}

/* R3 : écart NaN = désaccord (angle masqué en cas de doute) */
static void r3_nan(void)
{
    ModeState_t s; mode_init(&s, &CFG);
    ModeOutput_t o = { VOTER_INVALID, false, false, 0u };
    for (int k = 0; k < 10; k++) {
        ModeSensor_t c[3] = { { false, 0, 0 }, { true, NAN, 0.0f }, { true, 1.0f, 0.0f } };
        o = mode_step(&s, c);
    }
    CHECK(o.status == VOTER_DISAGREE && !o.displayable, "R3 écart NaN : %s au lieu de DESACCORD", st(o.status));
}

/* R4 : un cycle sous le seuil remet la confirmation à zéro */
static void r4_confirmation(void)
{
    ModeState_t s; mode_init(&s, &CFG);
    deux(&s, 9, 6.0f);
    deux(&s, 1, 4.9f);
    ModeOutput_t o = deux(&s, 9, 6.0f);
    CHECK(o.status == VOTER_DEGRADED, "R4 9 + 9 cycles coupés : %s au lieu de DEGRADE", st(o.status));
    o = deux(&s, 1, 6.0f);
    CHECK(o.status == VOTER_DISAGREE, "R4 10e cycle consécutif : %s au lieu de DESACCORD", st(o.status));
}

/* R5 : alerte au démarrage si un capteur est déjà exclu (EF-02, watchdog) */
static void r5_demarrage(void)
{
    ModeState_t s; mode_init(&s, &CFG);
    ModeOutput_t o = pas(&s, true, false, true, 0.0f);
    CHECK(o.alert, "R5 démarrage avec C2 exclu : pas d'alerte");
    mode_init(&s, &CFG);
    o = pas(&s, true, true, true, 0.0f);
    CHECK(!o.alert, "R5 démarrage avec 3 capteurs : alerte levée");
}

/* R6 : réintégration sans alerte ; nouvelle panne après acquittement = nouvelle alerte ; INVALIDE alerte */
static void r6_alertes(void)
{
    ModeState_t s; mode_init(&s, &CFG);
    pas(&s, true, false, true, 0.0f);
    mode_ack(&s);
    ModeOutput_t o = pas(&s, true, true, true, 0.0f);         /* appui long : C2 réintégré */
    CHECK(!o.alert && o.status == VOTER_NOMINAL, "R6 réintégration : alerte %d, %s", o.alert, st(o.status));
    o = pas(&s, false, true, true, 0.0f);
    CHECK(o.alert, "R6 nouvelle exclusion après acquittement : pas d'alerte");
    mode_ack(&s);
    pas(&s, false, false, true, 0.0f);
    mode_ack(&s);
    o = pas(&s, false, false, false, 0.0f);
    CHECK(o.status == VOTER_INVALID && o.alert, "R6 passage en INVALIDE : %s, alerte %d", st(o.status), o.alert);
}

/* R7 : DESACCORD remis à zéro quand on ne compte plus 2 capteurs */
static void r7_sortie_de_deux(void)
{
    ModeState_t s; mode_init(&s, &CFG);
    deux(&s, 10, 6.0f);
    ModeOutput_t o = pas(&s, false, false, true, 6.0f);       /* il en reste 1 */
    CHECK(o.status == VOTER_UNMONITORED, "R7 1 capteur : %s au lieu de NON GARANTI", st(o.status));
    o = deux(&s, 1, 6.0f);                                    /* C2 réintégré, toujours 6° */
    CHECK(o.status == VOTER_DEGRADED, "R7 retour à 2 capteurs : %s au lieu de DEGRADE (reconfirmation)", st(o.status));
}

/* R8 : pointeurs NULL et seuil à 0 */
static void r8_defensif(void)
{
    ModeSensor_t c[3] = { { true, 0, 0 }, { true, 0, 0 }, { true, 0, 0 } };
    ModeOutput_t o = mode_step(NULL, c);
    CHECK(o.status == VOTER_INVALID && !o.displayable && o.alert, "R8 état NULL : %s", st(o.status));
    const ModeConfig_t zero = { 5.0f, 4.0f, 0u };
    ModeState_t s; mode_init(&s, &zero);
    o = deux(&s, 1, 6.0f);
    CHECK(o.status == VOTER_DEGRADED, "R8 confirmation à 0 : %s dès le 1er cycle au lieu de DEGRADE", st(o.status));
}

int main(void)
{
    struct { void (*f)(void); const char *nom; } tests[] = {
        { s5_desaccord,      "S5  DESACCORD confirmé en 10 cycles"     },
        { s6_hysteresis,     "S6  hystérésis 5° / 4°"                  },
        { s7_alerte,         "S7  alerte et appui court"               },
        { s8_fausse_alarme,  "S8  10 min sans fausse alarme"           },
        { r1_tableau,        "R1  mode selon le nombre de capteurs"    },
        { r2_roulis_180,     "R2  roulis autour de ±180°"              },
        { r3_nan,            "R3  écart NaN"                           },
        { r4_confirmation,   "R4  confirmation interrompue"            },
        { r5_demarrage,      "R5  alerte au démarrage (EF-02)"         },
        { r6_alertes,        "R6  réintégration et nouvelles alertes"  },
        { r7_sortie_de_deux, "R7  sortie du cas à 2 capteurs"          },
        { r8_defensif,       "R8  NULL et seuil à 0"                   },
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
