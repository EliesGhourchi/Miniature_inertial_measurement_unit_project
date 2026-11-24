/*
 * hmi_demo.c - voir hmi_demo.h
 */
#include "hmi_demo.h"
#include "hmi.h"
#include "main.h"
#include <math.h>
#include <string.h>

#define STEP_MS 4000u

typedef struct {
    voter_status_t status;
    bool           displayable;
    uint8_t        mask;
    fault_t        cause1;
} scene_t;

/* Les situations de la section 8 et d'EF-06 du cahier des charges */
static const scene_t scenes[] = {
    { VOTER_NOMINAL,     true,  0x0, FAULT_NONE },       /* 3 capteurs valides     */
    { VOTER_NOMINAL,     true,  0x2, FAULT_MISCOMPARE }, /* C1 exclu : écart       */
    { VOTER_DEGRADED,    true,  0x2, FAULT_FROZEN },     /* C1 exclu : figé        */
    { VOTER_DISAGREE,    false, 0x2, FAULT_COMM },       /* 2 restants incohérents */
    { VOTER_UNMONITORED, true,  0x6, FAULT_RANGE },      /* 1 seul capteur         */
    { VOTER_INVALID,     false, 0x7, FAULT_COMM },       /* aucun capteur          */
};
#define N_SCENES (sizeof scenes / sizeof scenes[0])

static voter_t  v;
static uint32_t t_next_cycle, t_scene;
static unsigned scene;

static void load_scene(unsigned k)
{
    memset(&v, 0, sizeof v);
    v.excluded_mask = scenes[k].mask;
    for (int i = 0; i < VOTER_N_SENSORS; i++)
        if ((v.excluded_mask >> i) & 1u) v.cause[i] = FAULT_COMM;
    if (v.excluded_mask & 0x2u) v.cause[1] = scenes[k].cause1;
    v.alert = (scenes[k].mask != 0u) || !scenes[k].displayable;
}

void hmi_demo_init(void)
{
    hmi_init();
    hmi_splash("Test affichage", "B1: court / long");
    HAL_Delay(2000);
    scene = 0;
    load_scene(scene);
    t_scene = t_next_cycle = HAL_GetTick();
}

void hmi_demo_loop(void)
{
    uint32_t now = HAL_GetTick();
    if ((int32_t)(now - t_next_cycle) < 0) return;
    t_next_cycle += 10u;                          /* cycle de 10 ms, comme l'application */

    /* Situation suivante toutes les 4 s */
    if (now - t_scene >= STEP_MS) {
        t_scene = now;
        scene = (scene + 1u) % N_SCENES;
        load_scene(scene);
    }

    /* Bouton : même comportement que dans l'application */
    btn_event_t b = hmi_poll_button(now);
    if (b == BTN_SHORT) { v.alert = false; }       /* EF-05 */
    if (b == BTN_LONG)  { scene = 0; load_scene(0); t_scene = now; } /* EF-01 */

    /* Angles qui bougent lentement, pour vérifier l'affichage des signes */
    float t = (float)now / 1000.0f;
    voter_out_t o;
    o.att.roll    = 45.0f * sinf(0.6f * t);
    o.att.pitch   = 20.0f * sinf(0.4f * t);
    o.status      = scenes[scene].status;
    o.displayable = scenes[scene].displayable;

    hmi_update(&v, &o, now);
}
