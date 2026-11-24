/*
 * lcd.h - Écran HD44780 20x4 (Midas MC42004A6WK-BNMLW-V2), mode 4 bits,
 *         écriture seule (broche R/W reliée à la masse).
 *
 * Module autonome : n'utilise que les GPIO et HAL_GetTick(). Il configure
 * lui-même ses broches, rien à ajouter dans le .ioc pour qu'il fonctionne.
 *
 * Fonctionnement en tâche de fond : lcd_print() écrit dans une copie en
 * mémoire, lcd_service() envoie UNE ligne modifiée par appel (≈ 1 ms).
 * Appelé à chaque cycle de 10 ms, l'écran entier est rafraîchi à 25 Hz
 * sans jamais bloquer la boucle (ENF-08).
 *
 * Deux brochages au choix (LCD_PINOUT ci-dessous) :
 *   LCD_PINOUT_ARDUINO (défaut) : connecteurs Arduino, femelles, pour des
 *     fils mâle-mâle : RS = D8 (PA9), E = D9 (PC7), D4 = D4 (PB5),
 *     D5 = D10 (PB6), D6 = D2 (PA10), D7 = D11 (PA7).
 *     Aucun conflit avec les bus I2C prévus (D3, D5, D6, D7, D14, D15).
 *   LCD_PINOUT_MORPHO : connecteur morpho, picots mâles, fils femelle-mâle :
 *     RS = PC6, E = PC8, D4 = PB12, D5 = PB13, D6 = PB14, D7 = PB15.
 * Si les broches reçoivent une étiquette dans le .ioc (LCD_RS, LCD_E,
 * LCD_D4..LCD_D7), les définitions générées dans main.h sont prioritaires.
 */
#ifndef LCD_H
#define LCD_H

#include <stdint.h>

#define LCD_COLS 20
#define LCD_ROWS 4

#define LCD_PINOUT_ARDUINO 1
#define LCD_PINOUT_MORPHO  2
#ifndef LCD_PINOUT
#define LCD_PINOUT LCD_PINOUT_ARDUINO
#endif

/* 0 = sorties push-pull 3,3 V (à essayer d'abord)
 * 1 = collecteur ouvert + résistance 10 kΩ de chaque signal vers 5 V
 *     (si l'écran affiche des caractères incohérents) */
#ifndef LCD_OPEN_DRAIN
#define LCD_OPEN_DRAIN 0
#endif

void lcd_init(void);                           /* bloquant ≈ 60 ms, au démarrage */
void lcd_print(uint8_t row, const char *text); /* complète la ligne avec des espaces */
void lcd_service(void);                        /* envoie une ligne modifiée, ≈ 1 ms */
void lcd_flush_all(void);                      /* envoie tout, ≈ 4 ms */

/* Appelée pendant les attentes de lcd_init(). Vide par défaut ; à redéfinir
 * pour rafraîchir le chien de garde quand l'IWDG sera activé. */
void lcd_watchdog_kick(void);

#endif /* LCD_H */
