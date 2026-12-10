#include "selftest.h"
#include <math.h>
#include <string.h>

/* Comparaison bit à bit : == sur des float rendrait un NaN toujours « différent » */
static bool is_raw_identical(const float a[SELFTEST_N_RAW], const float b[SELFTEST_N_RAW]) {
    return memcmp(a, b, sizeof(float) * SELFTEST_N_RAW) == 0;
}

void selftest_init(SelftestState_t *state, const SelftestConfig_t *config) {
    if (state == NULL || config == NULL) {
        return;
    }

    state->config = *config;
    /* Seuil à 0 (réglages oubliés) : valeur par défaut, sinon panne permanente */
    if (state->config.max_i2c_errors == 0u)    state->config.max_i2c_errors    = 3u;
    if (state->config.max_frozen_cycles == 0u) state->config.max_frozen_cycles = 50u;
    state->i2c_error_count = 0;
    state->frozen_cycle_count = 0;
    memset(state->last_raw, 0, sizeof(state->last_raw));
    state->first_sample_received = false;
}

SelftestCause_t selftest_check(SelftestState_t *state, const SelftestInput_t *input) {
    if (state == NULL || input == NULL) {
        return SELFTEST_COMM;
    }

    /* 1. Communication I2C */
    if (!input->i2c_ok) {
        if (state->i2c_error_count < state->config.max_i2c_errors) {
            state->i2c_error_count++;
        }
        if (state->i2c_error_count >= state->config.max_i2c_errors) {
            return SELFTEST_COMM;
        }
        return SELFTEST_OK;
    }

    /* 2. Lecture réussie : remise à zéro du compteur I2C */
    state->i2c_error_count = 0;

    /* 3. Contrôle de plage (NaN / Inf inclus via !isfinite) */
    bool out_of_range = (!isfinite(input->roll) ||
                         !isfinite(input->pitch) ||
                         fabsf(input->roll) > state->config.max_roll_deg ||
                         fabsf(input->pitch) > state->config.max_pitch_deg);

    /* 4. Contrôle de valeur figée (exécuté même en cas de panne PLAGE) */
    if (!state->first_sample_received) {
        state->first_sample_received = true;
    } else {
        if (is_raw_identical(input->raw, state->last_raw)) {
            if (state->frozen_cycle_count < state->config.max_frozen_cycles) {
                state->frozen_cycle_count++;
            }
        } else {
            state->frozen_cycle_count = 0;
        }
    }
    memcpy(state->last_raw, input->raw, sizeof(state->last_raw));

    /* 5. Résultat selon l'ordre de priorité : PLAGE > FIGE > OK */
    if (out_of_range) {
        return SELFTEST_PLAGE;
    }

    if (state->frozen_cycle_count >= state->config.max_frozen_cycles) {
        return SELFTEST_FIGE;
    }

    return SELFTEST_OK;
}
