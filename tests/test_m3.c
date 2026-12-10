/*
 * test_m3.c - Banc PC du point d'intégration de la Mission 3
 *
 * hmi_init, hmi_update et hmi_poll_button sont remplacés par des doublures
 * qui enregistrent ce que l'écran recevrait (pas de HAL sur PC).
 * À placer dans tests/. Compilation (WSL, racine du dépôt) :
 *   gcc -std=c99 -Wall -Wextra -I Core/Inc tests/test_m3.c Core/Src/m3.c Core/Src/mode.c Core/Src/selftest.c -lm -o tests/test_m3
 *   ./tests/test_m3
 */
#include "m3.h"
#include "hmi.h"
#include <stdio.h>

/* ---- Doublures de hmi.c --------------------------------------------- */
static voter_t     ecran_v;
static voter_out_t ecran_o;
static btn_event_t prochain_bouton = BTN_NONE;
void hmi_init(void) { }
void hmi_update(const voter_t *v, const voter_out_t *o, uint32_t now_ms) { (void)now_ms; ecran_v = *v; ecran_o = *o; }
btn_event_t hmi_poll_button(uint32_t now_ms) { (void)now_ms; btn_event_t b = prochain_bouton; prochain_bouton = BTN_NONE; return b; }

/* ---- Mini cadre de test --------------------------------------------- */
static int n_ok, n_fail;
#define CHECK(cond, ...)                                                   \
    do {                                                                   \
        if (cond) { n_ok++; }                                              \
        else { n_fail++; printf("    ECHEC ligne %d : ", __LINE__);        \
               printf(__VA_ARGS__); printf("\n"); }                        \
    } while (0)

static int16_t tick;
static uint32_t t_ms;
static const attitude_t ATT[3] = { { 10.0f, -5.0f }, { 10.2f, -5.1f }, { 9.9f, -4.9f } };
static const attitude_t VOTE   = { 10.0f, -5.0f };

/* Un cycle complet : capteur i sain sauf si muet[i] ; Mission 2 simulée par excl */
static bool cycle(const bool muet[3], uint8_t excl, bool valid_out[3])
{
    SelftestInput_t in[3];
    for (int i = 0; i < 3; i++) {
        tick++;
        SelftestInput_t x = { !muet[i], { tick, 0, 16384, 0, (int16_t)-tick, 0 }, ATT[i].roll, ATT[i].pitch };
        in[i] = x;
    }
    bool v[3];
    m3_selftest(in, v);
    if (valid_out) for (int i = 0; i < 3; i++) valid_out[i] = v[i];
    t_ms += 10u;
    return m3_update(excl, ATT, VOTE, t_ms);
}

static const bool SAINS[3] = { false, false, false };

/* I1 : 3 capteurs sains -> NOMINAL, angle voté affiché, pas d'alerte */
static void i1_nominal(void)
{
    m3_init(0u);
    cycle(SAINS, 0u, NULL);
    CHECK(ecran_o.status == VOTER_NOMINAL && ecran_o.displayable, "I1 mode %d", ecran_o.status);
    CHECK(ecran_o.att.roll == VOTE.roll && ecran_o.att.pitch == VOTE.pitch, "I1 angle voté non transmis");
    CHECK(!ecran_v.alert && ecran_v.excluded_mask == 0u, "I1 alerte %d, masque %u", ecran_v.alert, ecran_v.excluded_mask);
}

/* I2 : C1 muet -> non valide au 3e cycle ; même avant l'exclusion par la
 * Mission 2, il est retiré du mode, affiché EX MUET, alerte levée */
static void i2_capteur_muet(void)
{
    m3_init(0u);
    const bool muet1[3] = { false, true, false };
    bool v[3] = { true, true, true };
    cycle(muet1, 0u, v); cycle(muet1, 0u, v);
    CHECK(v[1], "I2 C1 invalide avant 3 échecs");
    cycle(muet1, 0u, v);
    CHECK(!v[1] && v[0] && v[2], "I2 validité après 3 échecs : %d %d %d", v[0], v[1], v[2]);
    CHECK(ecran_o.status == VOTER_DEGRADED, "I2 mode %d au lieu de DEGRADE", ecran_o.status);
    CHECK(ecran_v.excluded_mask == 0x2u && ecran_v.cause[1] == FAULT_COMM, "I2 écran : masque %u, cause %d", ecran_v.excluded_mask, ecran_v.cause[1]);
    CHECK(ecran_v.alert, "I2 pas d'alerte");
    cycle(SAINS, 0x2u, NULL);                    /* rebranché, mais verrouillé par la Mission 2 */
    CHECK(ecran_v.excluded_mask == 0x2u && ecran_v.cause[1] == FAULT_COMM, "I2 rebranché : doit rester EX MUET");
}

/* I3 : exclusion par la Mission 2 sans panne d'auto-test -> cause ECART */
static void i3_ecart(void)
{
    m3_init(0u);
    cycle(SAINS, 0x4u, NULL);
    CHECK(ecran_v.cause[2] == FAULT_MISCOMPARE, "I3 cause %d au lieu de ECART", ecran_v.cause[2]);
}

/* I4 : redémarrage watchdog avec C0 exclu -> RESTAURE et alerte (EF-02) */
static void i4_restaure(void)
{
    m3_init(0x1u);
    cycle(SAINS, 0x1u, NULL);
    CHECK(ecran_v.cause[0] == FAULT_RESTORED && ecran_v.alert, "I4 cause %d, alerte %d", ecran_v.cause[0], ecran_v.alert);
}

/* I5 : appui court acquitte sans changer le mode ; appui long demande la réintégration */
static void i5_bouton(void)
{
    m3_init(0u);
    const bool muet1[3] = { false, true, false };
    for (int k = 0; k < 3; k++) cycle(muet1, 0u, NULL);
    voter_status_t avant = ecran_o.status;
    prochain_bouton = BTN_SHORT;
    bool r = cycle(muet1, 0x2u, NULL);
    CHECK(!r && !ecran_v.alert && ecran_o.status == avant, "I5 court : réintégration %d, alerte %d, mode %d", r, ecran_v.alert, ecran_o.status);
    prochain_bouton = BTN_LONG;
    r = cycle(SAINS, 0x2u, NULL);
    CHECK(r, "I5 long : réintégration non demandée");
    cycle(SAINS, 0x0u, NULL);                    /* la Mission 2 a réintégré */
    CHECK(ecran_o.status == VOTER_NOMINAL && ecran_v.excluded_mask == 0u && !ecran_v.alert,
          "I5 après réintégration : mode %d, masque %u, alerte %d", ecran_o.status, ecran_v.excluded_mask, ecran_v.alert);
}

/* I6 : conversion des causes */
static void i6_conversion(void)
{
    CHECK(m3_fault_from_selftest(SELFTEST_OK)    == FAULT_NONE,   "I6 OK");
    CHECK(m3_fault_from_selftest(SELFTEST_COMM)  == FAULT_COMM,   "I6 COMM");
    CHECK(m3_fault_from_selftest(SELFTEST_FIGE)  == FAULT_FROZEN, "I6 FIGE");
    CHECK(m3_fault_from_selftest(SELFTEST_PLAGE) == FAULT_RANGE,  "I6 PLAGE");
}

int main(void)
{
    struct { void (*f)(void); const char *nom; } tests[] = {
        { i1_nominal,      "I1  3 capteurs sains"                    },
        { i2_capteur_muet, "I2  capteur muet, puis rebranché"        },
        { i3_ecart,        "I3  exclusion par la Mission 2 (ECART)"  },
        { i4_restaure,     "I4  redémarrage watchdog (EF-02)"        },
        { i5_bouton,       "I5  appui court et appui long"           },
        { i6_conversion,   "I6  conversion des causes"               },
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
