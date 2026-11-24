/*
 * hmi.c - voir hmi.h
 */
#include "hmi.h"
#include "lcd.h"
#include "main.h"
#include <stdio.h>
#include <string.h>

const char *hmi_status_text(voter_status_t s)
{
    switch (s) {
    case VOTER_NOMINAL:     return "NOMINAL";
    case VOTER_DEGRADED:    return "DEGRADE";
    case VOTER_UNMONITORED: return "NON GARANTI";
    case VOTER_DISAGREE:    return "DESACCORD";
    default:                return "INVALIDE";
    }
}

const char *hmi_fault_text(fault_t f)
{
    switch (f) {
    case FAULT_COMM:       return "MUET";
    case FAULT_RANGE:      return "HORS PLAGE";
    case FAULT_FROZEN:     return "FIGE";
    case FAULT_MISCOMPARE: return "ECART";
    case FAULT_RESTORED:   return "RESTAURE";
    default:               return "";
    }
}

/* Angle en dixièmes, sans printf flottant (absent de newlib-nano par défaut). */
static void fmt_angle(char *dst, size_t len, float a)
{
    int t = (int)(a * 10.0f + (a >= 0.0f ? 0.5f : -0.5f));
    char sign = (t < 0) ? '-' : '+';
    if (t < 0) t = -t;
    if (t > 9999) t = 9999;
    snprintf(dst, len, "%c%03d.%d", sign, t / 10, t % 10);
}

void hmi_init(void)
{
    lcd_init();
}

void hmi_splash(const char *line2, const char *line3)
{
    lcd_print(0, "Calculateur attitude");
    lcd_print(1, "SAE ISIMA");
    lcd_print(2, line2);
    lcd_print(3, line3);
    lcd_flush_all();
}

void hmi_update(const voter_t *v, const voter_out_t *o, uint32_t now_ms)
{
    char l[48], r[12], p[12];   /* lcd_print tronque à 20 colonnes */

    /* Ligne 0 : angles */
    if (o->displayable) {
        fmt_angle(r, sizeof r, o->att.roll);
        fmt_angle(p, sizeof p, o->att.pitch);
        snprintf(l, sizeof l, "R:%s  T:%s", r, p);
    } else {
        snprintf(l, sizeof l, "ANGLE INVALIDE");
    }
    lcd_print(0, l);

    /* Ligne 1 : mode */
    snprintf(l, sizeof l, "MODE: %s", hmi_status_text(o->status));
    lcd_print(1, l);

    /* Ligne 2 : état des 3 capteurs */
    const char *st[VOTER_N_SENSORS];
    for (int i = 0; i < VOTER_N_SENSORS; i++)
        st[i] = ((v->excluded_mask >> i) & 1u) ? "EX" : "OK";
    snprintf(l, sizeof l, "C0:%s  C1:%s  C2:%s", st[0], st[1], st[2]);
    lcd_print(2, l);

    /* Ligne 3 : alerte maintenue jusqu'à l'acquittement (EF-05) */
    if (v->alert) {
        int first = -1;
        for (int i = 0; i < VOTER_N_SENSORS; i++)
            if ((v->excluded_mask >> i) & 1u) { first = i; break; }
        if (first >= 0) snprintf(l, sizeof l, "ALERTE C%d %s", first, hmi_fault_text(v->cause[first]));
        else            snprintf(l, sizeof l, "ALERTE %s", hmi_status_text(o->status));
    } else {
        snprintf(l, sizeof l, "B1:acquit 2s:reinteg");
    }
    lcd_print(3, l);

    /* LED LD2 */
    GPIO_PinState led = GPIO_PIN_RESET;
    if (!o->displayable) led = ((now_ms / 250u) & 1u) ? GPIO_PIN_SET : GPIO_PIN_RESET;
    else if (v->alert)   led = GPIO_PIN_SET;
    HAL_GPIO_WritePin(LD2_GPIO_Port, LD2_Pin, led);

    lcd_service();
}

btn_event_t hmi_poll_button(uint32_t now_ms)
{
    static uint8_t  stable, last_raw, long_sent;
    static uint32_t t_change, t_press;

    uint8_t raw = (HAL_GPIO_ReadPin(B1_GPIO_Port, B1_Pin) == GPIO_PIN_RESET); /* B1 actif bas */
    if (raw != last_raw) { last_raw = raw; t_change = now_ms; }
    if (now_ms - t_change < HMI_DEBOUNCE_MS) return BTN_NONE;

    if (raw && !stable) {
        stable = 1; t_press = now_ms; long_sent = 0;
    } else if (!raw && stable) {
        stable = 0;
        if (!long_sent) return BTN_SHORT;
    } else if (raw && !long_sent && now_ms - t_press >= HMI_LONG_PRESS_MS) {
        long_sent = 1;
        return BTN_LONG;
    }
    return BTN_NONE;
}
