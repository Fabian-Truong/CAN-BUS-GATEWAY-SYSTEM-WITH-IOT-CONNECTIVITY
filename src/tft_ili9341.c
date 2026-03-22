/*
 * Display Block - ILI9341 TFT LCD Display Module
 * Role: Display Block (from system block diagram)
 * 
 * Interfaces: SPI2 (PB13 CLK, PB15 MOSI, PB14 MISO, PB12 CS, PB10 DC, PB11 RST)
 * Features:
 *   - Project title header
 *   - Dynamic status indicators (OK/ERROR) for each ECU
 *   - Real-time sensor values (Speed, RPM, Temperature)
 *   - Green/Red color coding for status
 */

#include "stm32f1xx.h"
#include "tft_ili9341.h"
#include <stdio.h>
#include <string.h>

/* ================= PIN ================= */
#define TFT_CS_PORT  GPIOB
#define TFT_CS_PIN   12
#define TFT_DC_PORT  GPIOB
#define TFT_DC_PIN   10
#define TFT_RST_PORT GPIOB
#define TFT_RST_PIN  11

/* ================= SCREEN ================= */
#define TFT_W 320
#define TFT_H 240

/* ================= COLOR (RGB565) ================= */
#define COLOR_WHITE 0xFFFF
#define COLOR_BLACK 0x0000
#define COLOR_BLUE  0x001F
#define COLOR_RED   0xF800
#define COLOR_GREEN 0x07E0

#define COL_W (TFT_W/3)

#define COL1_X (COL_W/2)
#define COL2_X (COL_W + COL_W/2)
#define COL3_X (COL_W*2 + COL_W/2)

/* ================= ROW ================= */
#define ROW0_Y 0
#define ROW0_H 50

#define ROW1_Y (ROW0_Y + ROW0_H)
#define ROW1_H 30

#define ROW2_Y (ROW1_Y + ROW1_H)
#define ROW2_H 30

#define ROW3_Y (ROW2_Y + ROW2_H)
#define ROW3_H (TFT_H - ROW0_H - ROW1_H - ROW2_H)

/* ================= COLORS ================= */
#define BG_COLOR COLOR_WHITE
#define LINE_COLOR COLOR_BLACK

/* ================= FONT ================= */
#define FONT_W 5
#define FONT_H 7
#define FONT_SP 1

typedef struct {
    char c;
    uint8_t data[5];
} glyph5x7_t;

static const glyph5x7_t font5x7[] = {
    {'0',{0x3E,0x51,0x49,0x45,0x3E}},
    {'1',{0x00,0x42,0x7F,0x40,0x00}},
    {'2',{0x42,0x61,0x51,0x49,0x46}},
    {'3',{0x21,0x41,0x45,0x4B,0x31}},
    {'4',{0x18,0x14,0x12,0x7F,0x10}},
    {'5',{0x27,0x45,0x45,0x45,0x39}},
    {'6',{0x3C,0x4A,0x49,0x49,0x30}},
    {'7',{0x01,0x71,0x09,0x05,0x03}},
    {'8',{0x36,0x49,0x49,0x49,0x36}},
    {'9',{0x06,0x49,0x49,0x29,0x1E}},
    {'A',{0x7E,0x11,0x11,0x11,0x7E}},
    {'B',{0x7F,0x49,0x49,0x49,0x36}},
    {'C',{0x3E,0x41,0x41,0x41,0x22}},
    {'D',{0x7F,0x41,0x41,0x22,0x1C}},
    {'E',{0x7F,0x49,0x49,0x49,0x41}},
    {'G',{0x3E,0x41,0x41,0x49,0x3A}},
    {'I',{0x00,0x41,0x7F,0x41,0x00}},
    {'K',{0x7F,0x08,0x14,0x22,0x41}},
    {'M',{0x7F,0x02,0x04,0x02,0x7F}},
    {'N',{0x7F,0x04,0x08,0x10,0x7F}},
    {'O',{0x3E,0x41,0x41,0x41,0x3E}},
    {'P',{0x7F,0x09,0x09,0x09,0x06}},
    {'R',{0x7F,0x09,0x19,0x29,0x46}},
    {'S',{0x46,0x49,0x49,0x49,0x31}},
    {'T',{0x01,0x01,0x7F,0x01,0x01}},
    {'U',{0x3F,0x40,0x40,0x40,0x3F}},
    {'.',{0x00,0x00,0x60,0x60,0x00}},
    {' ',{0x00,0x00,0x00,0x00,0x00}},
};

/* ================= GPIO ================= */
static void tft_cs_low(void){ TFT_CS_PORT->BRR = (1U << TFT_CS_PIN); }
static void tft_cs_high(void){ TFT_CS_PORT->BSRR = (1U << TFT_CS_PIN); }
static void tft_dc_cmd(void){ TFT_DC_PORT->BRR = (1U << TFT_DC_PIN); }
static void tft_dc_data(void){ TFT_DC_PORT->BSRR = (1U << TFT_DC_PIN); }
static void tft_rst_low(void){ TFT_RST_PORT->BRR = (1U << TFT_RST_PIN); }
static void tft_rst_high(void){ TFT_RST_PORT->BSRR = (1U << TFT_RST_PIN); }

/* ================= SPI ================= */
static void spi2_init(void)
{
    RCC->APB2ENR |= RCC_APB2ENR_IOPBEN;
    RCC->APB1ENR |= RCC_APB1ENR_SPI2EN;

    GPIOB->CRH &= ~(GPIO_CRH_MODE10 | GPIO_CRH_CNF10 |
                    GPIO_CRH_MODE11 | GPIO_CRH_CNF11 |
                    GPIO_CRH_MODE12 | GPIO_CRH_CNF12 |
                    GPIO_CRH_MODE13 | GPIO_CRH_CNF13 |
                    GPIO_CRH_MODE14 | GPIO_CRH_CNF14 |
                    GPIO_CRH_MODE15 | GPIO_CRH_CNF15);

    GPIOB->CRH |= (GPIO_CRH_MODE13_1 | GPIO_CRH_CNF13_1) |
                  (GPIO_CRH_CNF14_0) |
                  (GPIO_CRH_MODE15_1 | GPIO_CRH_CNF15_1) |
                  (GPIO_CRH_MODE12_1) |
                  (GPIO_CRH_MODE11_1) |
                  (GPIO_CRH_MODE10_1);

    SPI2->CR1 = SPI_CR1_MSTR | SPI_CR1_BR_1 |
                SPI_CR1_SSM  | SPI_CR1_SSI;
    SPI2->CR1 |= SPI_CR1_SPE;

    tft_cs_high();
    tft_dc_data();
    tft_rst_high();
}

static void spi2_write(uint8_t v)
{
    while(!(SPI2->SR & SPI_SR_TXE));
    SPI2->DR = v;
    while(!(SPI2->SR & SPI_SR_RXNE));
    (void)SPI2->DR;
}

/* ================= ILI9341 CORE ================= */
static void ili_cmd(uint8_t c)
{
    tft_cs_low();
    tft_dc_cmd();
    spi2_write(c);
    tft_cs_high();
}

static void ili_data(uint8_t d)
{
    tft_cs_low();
    tft_dc_data();
    spi2_write(d);
    tft_cs_high();
}

static void ili_data16(uint16_t d)
{
    ili_data(d >> 8);
    ili_data(d);
}

static void ili_fill(uint16_t x, uint16_t y,
                     uint16_t w, uint16_t h,
                     uint16_t color)
{
    ili_cmd(0x2A);
    ili_data16(x);
    ili_data16(x + w - 1);

    ili_cmd(0x2B);
    ili_data16(y);
    ili_data16(y + h - 1);

    ili_cmd(0x2C);
    tft_cs_low();
    tft_dc_data();
    for(uint32_t i=0;i<(uint32_t)w*h;i++)
    {
        spi2_write(color >> 8);
        spi2_write(color);
    }
    tft_cs_high();
}

static void ili_init(void)
{
    tft_rst_low();
    for(volatile int i=0;i<500000;i++);
    tft_rst_high();
    for(volatile int i=0;i<500000;i++);

    ili_cmd(0x01);
    for(volatile int i=0;i<500000;i++);

    ili_cmd(0x36); ili_data(0x28);  /* Landscape, BGR */
    ili_cmd(0x3A); ili_data(0x55);
    ili_cmd(0x11);
    for(volatile int i=0;i<500000;i++);
    ili_cmd(0x29);
}

/* ================= DRAW BITMAP ================= */
static void ili_draw_bitmap(uint16_t x, uint16_t y,
                            uint16_t w, uint16_t h,
                            const uint16_t *bitmap)
{
    ili_cmd(0x2A);
    ili_data16(x);
    ili_data16(x + w - 1);

    ili_cmd(0x2B);
    ili_data16(y);
    ili_data16(y + h - 1);

    ili_cmd(0x2C);
    tft_cs_low();
    tft_dc_data();
    for(uint32_t i = 0; i < (uint32_t)w * h; i++)
    {
        uint16_t color = bitmap[i];
        spi2_write(color >> 8);
        spi2_write(color);
    }
    tft_cs_high();
}

/* ================= FONT RENDER ================= */
static const uint8_t* glyph(char c)
{
    for(uint32_t i=0;i<sizeof(font5x7)/sizeof(font5x7[0]);i++)
        if(font5x7[i].c == c) return font5x7[i].data;
    return font5x7[sizeof(font5x7)/sizeof(font5x7[0])-1].data;
}

static void draw_char(uint16_t x, uint16_t y,
                      char c, uint16_t fg, uint16_t bg, uint8_t s)
{
    const uint8_t *g = glyph(c);
    
    /* Draw background first as a single block */
    ili_fill(x, y, FONT_W * s, FONT_H * s, bg);
    
    /* Draw foreground pixels only */
    for(uint8_t col=0; col<FONT_W; col++)
        for(uint8_t row=0; row<FONT_H; row++)
            if(g[col] & (1<<row))
                ili_fill(x+col*s, y+row*s, s, s, fg);
}

static void ili_draw_string(uint16_t x, uint16_t y,
                           const char *s, uint16_t fg, uint16_t bg, uint8_t sc)
{
    while(*s)
    {
        draw_char(x,y,*s++,fg,bg,sc);
        x += (FONT_W+FONT_SP)*sc;
    }
}

/* ================= COLORS ================= */
#define BG_COLOR COLOR_WHITE
#define LINE_COLOR COLOR_BLACK

/* ================= TEXT CENTER ================= */
static void draw_center(uint16_t x, uint16_t y,
                        const char *s, uint16_t color, uint8_t size)
{
    uint16_t w = strlen(s) * 6 * size;
    ili_draw_string(x - w/2, y, s, color, BG_COLOR, size);
}

/* ================= AUTO-FIT TEXT ================= */
static void draw_text_fit_center(uint16_t cx, uint16_t y,
                                 const char *s, uint16_t color, uint8_t maxSize)
{
    uint8_t size = maxSize;
    while(size > 1 && (strlen(s) * 6 * size) > (TFT_W - 10)) size--;
    draw_center(cx, y, s, color, size);
}

/* ================= GRID ================= */
static void draw_grid(void)
{
    ili_fill(0,0,TFT_W,TFT_H,BG_COLOR);

    /* vertical lines starting from ROW1 */
    ili_fill(COL_W,   ROW1_Y, 1, TFT_H - ROW0_H, LINE_COLOR);
    ili_fill(COL_W*2, ROW1_Y, 1, TFT_H - ROW0_H, LINE_COLOR);

    /* horizontal lines */
    ili_fill(0, ROW0_H, TFT_W, 1, LINE_COLOR);  /* header separator */
    ili_fill(0, ROW1_Y+ROW1_H, TFT_W, 1, LINE_COLOR);
    ili_fill(0, ROW2_Y+ROW2_H, TFT_W, 1, LINE_COLOR);
}

/* ================= INIT ================= */
void tft_init(void)
{
    spi2_init();
    ili_init();
}

/* ================= STATIC UI ================= */
void tft_draw_static(void)
{
    draw_grid();

    /* ===== ROW 0 : PROJECT TITLE ===== */
    draw_center(TFT_W/2, ROW0_Y+15, "CAN BUS MONITOR", COLOR_BLACK, 3);

    /* ===== ROW 1 : CAN HEADER (Font size 2) ===== */
    draw_center(COL1_X, ROW1_Y+10, "CAN ID1", COLOR_BLACK, 2);
    draw_center(COL2_X, ROW1_Y+10, "CAN ID2", COLOR_BLACK, 2);
    draw_center(COL3_X, ROW1_Y+10, "CAN ID3", COLOR_BLACK, 2);

    /* ===== ROW 2 : STATUS (Font size 2) ===== */
    draw_center(COL1_X, ROW2_Y+10, "OK", COLOR_GREEN, 2);
    draw_center(COL2_X, ROW2_Y+10, "OK", COLOR_GREEN, 2);
    draw_center(COL3_X, ROW2_Y+10, "OK", COLOR_GREEN, 2);

    /* ===== ROW 3 : LABEL (Font size 2) ===== */
    draw_center(COL1_X, ROW3_Y+15, "SPEED", COLOR_BLUE, 2);
    draw_center(COL2_X, ROW3_Y+15, "RPM",   COLOR_BLUE, 2);
    draw_center(COL3_X, ROW3_Y+15, "TEMP",  COLOR_BLUE, 2);

    /* ===== ROW 3 : VALUE (Font size 4 - Large) ===== */
    draw_center(COL1_X, ROW3_Y+65, "487", COLOR_RED, 3);
    draw_center(COL2_X, ROW3_Y+65, "718", COLOR_RED, 3);
    draw_center(COL3_X, ROW3_Y+65, "35.0",  COLOR_RED, 3);
}
/* ================= UPDATE VALUES ================= */
static void u16toa(uint16_t v, char *b)
{
    char t[6]; int i=0;
    if(!v){b[0]='0';b[1]=0;return;}
    while(v){t[i++]=(v%10)+'0';v/=10;}
    int j=0; while(i--) b[j++]=t[i];
    b[j]=0;
}

/* Format temperature with decimal: e.g., v=310 -> "31.0" */
static void temp_format(uint16_t v, char *b)
{
    uint16_t whole = v / 10;
    uint16_t frac = v % 10;
    u16toa(whole, b);
    int len = 0;
    while(b[len]) len++;
    b[len] = '.';
    b[len+1] = '0' + frac;
    b[len+2] = 0;
}

/* Format speed (km/h) to 1 decimal: speed = raw/4095 * 240 */
static void speed_format(uint16_t raw, char *b)
{
    uint32_t t = (uint32_t)raw * 2400;           /* tenths of km/h scaled by 4095 */
    uint16_t tenths = (uint16_t)((t + 2047) / 4095); /* rounded to nearest 0.1 */
    uint16_t whole = tenths / 10;
    uint16_t frac  = tenths % 10;
    u16toa(whole, b);
    int len = 0; while(b[len]) len++;
    b[len] = '.';
    b[len+1] = '0' + frac;
    b[len+2] = 0;
}

/* Format RPM as integer: rpm = raw/4095 * 8000 */
static void rpm_format(uint16_t raw, char *b)
{
    uint32_t t = (uint32_t)raw * 8000;
    uint16_t rpm = (uint16_t)((t + 2047) / 4095); /* rounded to integer */
    u16toa(rpm, b);
}

/* Format temperature as integer °C to match Firebase */
static void temp_format_int(uint16_t v, char *b)
{
    uint16_t whole = v / 10; /* floor, matching ESP32 atoi() from "xx.x" */
    u16toa(whole, b);
}

void tft_update_values(uint16_t id1, uint16_t v1,
                       uint16_t id2, uint16_t v2,
                       uint16_t id3, uint16_t v3)
{
    char buf[8];
    static uint16_t prev1 = 0xFFFF;
    static uint16_t prev2 = 0xFFFF;
    static uint16_t prev3 = 0xFFFF;

    const uint16_t val_y = ROW3_Y + 65;
    const uint8_t  size  = 3;
    const uint16_t box_w = 100;  /* Fits up to 5 chars at size-3 (max ~90px) */
    const uint16_t box_h = 28;   /* Height for size-3 text */

    /* Column 1: erase + redraw if changed */
    if(v1 != prev1)
    {
        ili_fill(COL1_X - box_w/2, val_y - 2, box_w, box_h, BG_COLOR);
        speed_format(v1, buf);
        draw_center(COL1_X, val_y, buf, COLOR_RED, size);
        prev1 = v1;
    }

    /* Column 2: erase + redraw if changed */
    if(v2 != prev2)
    {
        ili_fill(COL2_X - box_w/2, val_y - 2, box_w, box_h, BG_COLOR);
        rpm_format(v2, buf);
        draw_center(COL2_X, val_y, buf, COLOR_RED, size);
        prev2 = v2;
    }

    /* Column 3 (Temperature): erase + redraw if changed */
    if(v3 != prev3)
    {
        ili_fill(COL3_X - box_w/2, val_y - 2, box_w, box_h, BG_COLOR);
        temp_format(v3, buf);
        draw_center(COL3_X, val_y, buf, COLOR_RED, size);
        prev3 = v3;
    }
}
 
 
/* ================= UPDATE STATUS ================= */
void tft_update_status(uint8_t s1, uint8_t s2, uint8_t s3)
{
    const uint16_t stat_y = ROW2_Y + 10;
    const uint8_t size = 2;
    const uint16_t box_w = 60;
    const uint16_t box_h = 18;
    
    static uint8_t prev_s1 = 0xFF;
    static uint8_t prev_s2 = 0xFF;
    static uint8_t prev_s3 = 0xFF;
    
    /* Status 1 */
    if(s1 != prev_s1) {
        ili_fill(COL1_X - box_w/2, stat_y - 2, box_w, box_h, BG_COLOR);
        if(s1) draw_center(COL1_X, stat_y, "OK", COLOR_GREEN, size);
        else draw_center(COL1_X, stat_y, "ERROR", COLOR_RED, size);
        prev_s1 = s1;
    }
    
    /* Status 2 */
    if(s2 != prev_s2) {
        ili_fill(COL2_X - box_w/2, stat_y - 2, box_w, box_h, BG_COLOR);
        if(s2) draw_center(COL2_X, stat_y, "OK", COLOR_GREEN, size);
        else draw_center(COL2_X, stat_y, "ERROR", COLOR_RED, size);
        prev_s2 = s2;
    }
    
    /* Status 3 */
    if(s3 != prev_s3) {
        ili_fill(COL3_X - box_w/2, stat_y - 2, box_w, box_h, BG_COLOR);
        if(s3) draw_center(COL3_X, stat_y, "OK", COLOR_GREEN, size);
        else draw_center(COL3_X, stat_y, "ERROR", COLOR_RED, size);
        prev_s3 = s3;
    }
}
