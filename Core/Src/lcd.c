/*
 * lcd.c - voir lcd.h
 * Séquences et temps : fiche technique HD44780 (Hitachi), figure 24.
 */
#include "lcd.h"
#include "main.h"
#include <string.h>

/* ---- Broches : étiquettes du .ioc si elles existent, sinon LCD_PINOUT ---- */
#if LCD_PINOUT == LCD_PINOUT_MORPHO
#define DEF_RS_PIN GPIO_PIN_6
#define DEF_RS_PORT GPIOC
#define DEF_E_PIN  GPIO_PIN_8
#define DEF_E_PORT  GPIOC
#define DEF_D4_PIN GPIO_PIN_12
#define DEF_D4_PORT GPIOB
#define DEF_D5_PIN GPIO_PIN_13
#define DEF_D5_PORT GPIOB
#define DEF_D6_PIN GPIO_PIN_14
#define DEF_D6_PORT GPIOB
#define DEF_D7_PIN GPIO_PIN_15
#define DEF_D7_PORT GPIOB
#else /* LCD_PINOUT_ARDUINO */
#define DEF_RS_PIN GPIO_PIN_9   /* D8  */
#define DEF_RS_PORT GPIOA
#define DEF_E_PIN  GPIO_PIN_7   /* D9  */
#define DEF_E_PORT  GPIOC
#define DEF_D4_PIN GPIO_PIN_5   /* D4  */
#define DEF_D4_PORT GPIOB
#define DEF_D5_PIN GPIO_PIN_6   /* D10 */
#define DEF_D5_PORT GPIOB
#define DEF_D6_PIN GPIO_PIN_10  /* D2  */
#define DEF_D6_PORT GPIOA
#define DEF_D7_PIN GPIO_PIN_7   /* D11 */
#define DEF_D7_PORT GPIOA
#endif

#ifndef LCD_RS_Pin
#define LCD_RS_Pin        DEF_RS_PIN
#define LCD_RS_GPIO_Port  DEF_RS_PORT
#endif
#ifndef LCD_E_Pin
#define LCD_E_Pin         DEF_E_PIN
#define LCD_E_GPIO_Port   DEF_E_PORT
#endif
#ifndef LCD_D4_Pin
#define LCD_D4_Pin        DEF_D4_PIN
#define LCD_D4_GPIO_Port  DEF_D4_PORT
#endif
#ifndef LCD_D5_Pin
#define LCD_D5_Pin        DEF_D5_PIN
#define LCD_D5_GPIO_Port  DEF_D5_PORT
#endif
#ifndef LCD_D6_Pin
#define LCD_D6_Pin        DEF_D6_PIN
#define LCD_D6_GPIO_Port  DEF_D6_PORT
#endif
#ifndef LCD_D7_Pin
#define LCD_D7_Pin        DEF_D7_PIN
#define LCD_D7_GPIO_Port  DEF_D7_PORT
#endif

static const uint8_t row_addr[LCD_ROWS] = { 0x00, 0x40, 0x14, 0x54 };
static char    shadow[LCD_ROWS][LCD_COLS];
static uint8_t dirty[LCD_ROWS];
static uint8_t next_row;

__attribute__((weak)) void lcd_watchdog_kick(void) { }

/* ---- Temporisations ------------------------------------------------- */
static void delay_us(uint32_t us)
{
    uint32_t t0 = DWT->CYCCNT;
    uint32_t n  = us * (SystemCoreClock / 1000000u);
    while (DWT->CYCCNT - t0 < n) { }
}

static void delay_ms(uint32_t ms)
{
    uint32_t t0 = HAL_GetTick();
    while (HAL_GetTick() - t0 < ms + 1u) lcd_watchdog_kick(); /* +1 : au moins ms entières */
}

/* ---- Bus 4 bits ------------------------------------------------------ */
static void pin(GPIO_TypeDef *port, uint16_t p, uint32_t level)
{
    HAL_GPIO_WritePin(port, p, level ? GPIO_PIN_SET : GPIO_PIN_RESET);
}

static void write4(uint8_t nib)
{
    pin(LCD_D4_GPIO_Port, LCD_D4_Pin, nib & 0x1u);
    pin(LCD_D5_GPIO_Port, LCD_D5_Pin, nib & 0x2u);
    pin(LCD_D6_GPIO_Port, LCD_D6_Pin, nib & 0x4u);
    pin(LCD_D7_GPIO_Port, LCD_D7_Pin, nib & 0x8u);
    delay_us(1);                         /* établissement des données ≥ 80 ns */
    pin(LCD_E_GPIO_Port, LCD_E_Pin, 1);
    delay_us(1);                         /* impulsion E ≥ 450 ns */
    pin(LCD_E_GPIO_Port, LCD_E_Pin, 0);
    delay_us(1);
}

static void send(uint8_t value, uint32_t is_data)
{
    pin(LCD_RS_GPIO_Port, LCD_RS_Pin, is_data);
    write4((uint8_t)(value >> 4));
    write4((uint8_t)(value & 0x0Fu));
    delay_us(45);                        /* exécution d'une commande : 37 µs */
}

static void config_pin(GPIO_TypeDef *port, uint16_t p)
{
    GPIO_InitTypeDef g = { 0 };
    g.Pin   = p;
    g.Mode  = LCD_OPEN_DRAIN ? GPIO_MODE_OUTPUT_OD : GPIO_MODE_OUTPUT_PP;
    g.Pull  = GPIO_NOPULL;
    g.Speed = GPIO_SPEED_FREQ_LOW;
    HAL_GPIO_WritePin(port, p, GPIO_PIN_RESET);
    HAL_GPIO_Init(port, &g);
}

/* ---- API ------------------------------------------------------------- */
void lcd_init(void)
{
    /* Compteur de cycles pour les attentes en microsecondes */
    CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;
    DWT->CYCCNT = 0;
    DWT->CTRL  |= DWT_CTRL_CYCCNTENA_Msk;

    __HAL_RCC_GPIOA_CLK_ENABLE();
    __HAL_RCC_GPIOB_CLK_ENABLE();
    __HAL_RCC_GPIOC_CLK_ENABLE();
    config_pin(LCD_RS_GPIO_Port, LCD_RS_Pin);
    config_pin(LCD_E_GPIO_Port,  LCD_E_Pin);
    config_pin(LCD_D4_GPIO_Port, LCD_D4_Pin);
    config_pin(LCD_D5_GPIO_Port, LCD_D5_Pin);
    config_pin(LCD_D6_GPIO_Port, LCD_D6_Pin);
    config_pin(LCD_D7_GPIO_Port, LCD_D7_Pin);

    delay_ms(50);                        /* > 40 ms après la mise sous tension */
    write4(0x3); delay_ms(5);            /* passage forcé en 8 bits, 3 fois */
    write4(0x3); delay_us(150);
    write4(0x3); delay_us(150);
    write4(0x2); delay_us(150);          /* puis 4 bits */

    send(0x28, 0);                       /* 4 bits, 2 lignes logiques, 5x8 */
    send(0x0C, 0);                       /* affichage allumé, sans curseur */
    send(0x06, 0);                       /* incrément, pas de décalage */
    send(0x01, 0); delay_ms(2);          /* effacement : 1,52 ms */

    memset(shadow, ' ', sizeof shadow);
    memset(dirty, 1, sizeof dirty);
    next_row = 0;
}

void lcd_print(uint8_t row, const char *text)
{
    if (row >= LCD_ROWS || text == NULL) return;
    char line[LCD_COLS];
    size_t n = strlen(text);
    if (n > LCD_COLS) n = LCD_COLS;
    memset(line, ' ', LCD_COLS);
    memcpy(line, text, n);
    if (memcmp(line, shadow[row], LCD_COLS) != 0) {
        memcpy(shadow[row], line, LCD_COLS);
        dirty[row] = 1;
    }
}

static void flush_row(uint8_t r)
{
    send((uint8_t)(0x80u | row_addr[r]), 0);
    for (int c = 0; c < LCD_COLS; c++) send((uint8_t)shadow[r][c], 1);
    dirty[r] = 0;
}

void lcd_service(void)
{
    for (int k = 0; k < LCD_ROWS; k++) {
        uint8_t r = next_row;
        next_row = (uint8_t)((next_row + 1u) % LCD_ROWS);
        if (dirty[r]) { flush_row(r); return; }
    }
}

void lcd_flush_all(void)
{
    for (uint8_t r = 0; r < LCD_ROWS; r++) if (dirty[r]) flush_row(r);
}
