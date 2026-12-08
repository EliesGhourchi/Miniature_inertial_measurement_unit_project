/*
 * mode.c - voir mode.h
 */
#include "mode.h"
#include <math.h>
#include <stddef.h>

/* Ramène un écart d'angle dans [-180 ; 180] (fmodf : pas de boucle infinie) */
static float wrap180(float a)
{
    a = fmodf(a + 180.0f, 360.0f);
    if (a < 0.0f) a += 360.0f;
    return a - 180.0f;
}

/* Écart entre deux capteurs ; NaN si l'un des angles n'est pas un nombre */
static float deviation(const ModeSensor_t *a, const ModeSensor_t *b)
{
    float dr = a->roll - b->roll;
    float dp = a->pitch - b->pitch;
    if (!isfinite(dr) || !isfinite(dp)) return NAN;
    dr = fabsf(wrap180(dr));
    dp = fabsf(dp);
    return (dr > dp) ? dr : dp;
}

void mode_init(ModeState_t *state, const ModeConfig_t *config)
{
    if (state == NULL || config == NULL) return;
    state->config = *config;
    if (state->config.confirm_cycles == 0u) state->config.confirm_cycles = 10u;
    if (!(state->config.disagree_off_deg < state->config.disagree_on_deg))
        state->config.disagree_off_deg = state->config.disagree_on_deg;   /* pas d'hystérésis inversée */
    state->disagree         = false;
    state->on_count         = 0;
    state->off_count        = 0;
    state->last_usable_mask = 0x7u;
    state->last_status      = VOTER_NOMINAL;
    state->alert            = false;
    state->started          = false;
}

ModeOutput_t mode_step(ModeState_t *state, const ModeSensor_t sensors[VOTER_N_SENSORS])
{
    ModeOutput_t out = { VOTER_INVALID, false, true, 0u };
    if (state == NULL || sensors == NULL) return out;   /* en cas de doute : INVALIDE + alerte */

    /* 1. Capteurs utilisables */
    uint8_t mask = 0u;
    const ModeSensor_t *two[2] = { NULL, NULL };
    int n = 0;
    for (int i = 0; i < VOTER_N_SENSORS; i++) {
        if (sensors[i].usable) {
            mask |= (uint8_t)(1u << i);
            if (n < 2) two[n] = &sensors[i];
            n++;
        }
    }

    /* 2. Désaccord avec 2 capteurs : confirmation et hystérésis */
    if (n == 2) {
        float d = deviation(two[0], two[1]);
        bool above = !(d <= state->config.disagree_on_deg);   /* NaN : au-dessus */
        bool below = (d < state->config.disagree_off_deg);    /* NaN : jamais en dessous */
        if (!state->disagree) {
            state->off_count = 0;
            state->on_count = above ? (uint16_t)(state->on_count + 1u) : 0u;
            if (state->on_count >= state->config.confirm_cycles) {
                state->disagree = true;
                state->on_count = 0;
            }
        } else {
            state->on_count = 0;
            state->off_count = below ? (uint16_t)(state->off_count + 1u) : 0u;
            if (state->off_count >= state->config.confirm_cycles) {
                state->disagree = false;
                state->off_count = 0;
            }
        }
    } else {
        state->disagree = false;
        state->on_count = 0;
        state->off_count = 0;
    }

    /* 3. Mode */
    switch (n) {
    case 3:  out.status = VOTER_NOMINAL; break;
    case 2:  out.status = state->disagree ? VOTER_DISAGREE : VOTER_DEGRADED; break;
    case 1:  out.status = VOTER_UNMONITORED; break;
    default: out.status = VOTER_INVALID; break;
    }
    out.displayable = (out.status != VOTER_DISAGREE && out.status != VOTER_INVALID);

    /* 4. Alerte (EF-05, EF-02) */
    uint8_t lost = (uint8_t)(state->last_usable_mask & (uint8_t)~mask);
    bool entered_disagree = (out.status == VOTER_DISAGREE && (!state->started || state->last_status != VOTER_DISAGREE));
    bool entered_invalid  = (out.status == VOTER_INVALID  && (!state->started || state->last_status != VOTER_INVALID));
    if (lost != 0u || entered_disagree || entered_invalid) state->alert = true;

    state->last_usable_mask = mask;
    state->last_status      = out.status;
    state->started          = true;

    out.alert       = state->alert;
    out.usable_mask = mask;
    return out;
}

void mode_ack(ModeState_t *state)
{
    if (state != NULL) state->alert = false;
}
