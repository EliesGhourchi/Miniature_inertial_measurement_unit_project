/*
 * m3.c - voir m3.h
 */
#include "m3.h"
#include "mode.h"
#include "hmi.h"
#include <string.h>

static SelftestState_t st_state[VOTER_N_SENSORS];
static ModeState_t     mode_state;
static bool            valid_now[VOTER_N_SENSORS];
static fault_t         last_fault[VOTER_N_SENSORS];  /* dernière panne d'auto-test vue */
static voter_t         view;                          /* ce que hmi_update affiche */
static voter_out_t     out;

fault_t m3_fault_from_selftest(SelftestCause_t c)
{
    switch (c) {
    case SELFTEST_COMM:  return FAULT_COMM;
    case SELFTEST_FIGE:  return FAULT_FROZEN;
    case SELFTEST_PLAGE: return FAULT_RANGE;
    default:             return FAULT_NONE;
    }
}

void m3_init(uint8_t restored_mask)
{
    static const SelftestConfig_t st_cfg   = SELFTEST_CONFIG_DEFAULT;
    static const ModeConfig_t     mode_cfg = MODE_CONFIG_DEFAULT;

    for (int i = 0; i < VOTER_N_SENSORS; i++) {
        selftest_init(&st_state[i], &st_cfg);
        valid_now[i]  = true;
        last_fault[i] = ((restored_mask >> i) & 1u) ? FAULT_RESTORED : FAULT_NONE;
    }
    mode_init(&mode_state, &mode_cfg);
    memset(&view, 0, sizeof view);
    memset(&out, 0, sizeof out);
    out.status = VOTER_NOMINAL;
    hmi_init();
}

void m3_selftest(const SelftestInput_t in[VOTER_N_SENSORS], bool valid[VOTER_N_SENSORS])
{
    for (int i = 0; i < VOTER_N_SENSORS; i++) {
        SelftestCause_t c = selftest_check(&st_state[i], &in[i]);
        valid_now[i] = (c == SELFTEST_OK);
        if (c != SELFTEST_OK) last_fault[i] = m3_fault_from_selftest(c);
        if (valid != NULL) valid[i] = valid_now[i];
    }
}

bool m3_update(uint8_t excluded_mask, const attitude_t att[VOTER_N_SENSORS],
               attitude_t voted, uint32_t now_ms)
{
    /* Bouton B1 : court = acquitter (EF-05) ; long = réintégrer (EF-01) */
    btn_event_t b = hmi_poll_button(now_ms);
    if (b == BTN_SHORT) mode_ack(&mode_state);
    bool reintegrate = (b == BTN_LONG);
    if (reintegrate) {
        for (int i = 0; i < VOTER_N_SENSORS; i++) last_fault[i] = FAULT_NONE;
    }

    /* Capteur utilisable = ni exclu par la Mission 2, ni en panne ce cycle */
    ModeSensor_t s[VOTER_N_SENSORS];
    uint8_t unusable = 0u;
    for (int i = 0; i < VOTER_N_SENSORS; i++) {
        bool excluded = ((excluded_mask >> i) & 1u) != 0u;
        s[i].usable = !excluded && valid_now[i];
        s[i].roll   = att[i].roll;
        s[i].pitch  = att[i].pitch;
        if (!s[i].usable) unusable |= (uint8_t)(1u << i);
    }
    ModeOutput_t m = mode_step(&mode_state, s);

    /* Vue pour hmi_update : capteurs EX et cause affichée */
    view.excluded_mask = unusable;
    view.alert         = m.alert;
    for (int i = 0; i < VOTER_N_SENSORS; i++) {
        if (!((unusable >> i) & 1u))       view.cause[i] = FAULT_NONE;
        else if (last_fault[i] != FAULT_NONE) view.cause[i] = last_fault[i];
        else                                view.cause[i] = FAULT_MISCOMPARE; /* exclu par la Mission 2 */
    }
    out.att         = voted;
    out.status      = m.status;
    out.displayable = m.displayable;

    hmi_update(&view, &out, now_ms);
    return reintegrate;
}

voter_status_t m3_status(void) { return out.status; }
bool           m3_alert(void)  { return view.alert; }
fault_t        m3_fault(int sensor)
{
    return (sensor >= 0 && sensor < VOTER_N_SENSORS) ? view.cause[sensor] : FAULT_NONE;
}
