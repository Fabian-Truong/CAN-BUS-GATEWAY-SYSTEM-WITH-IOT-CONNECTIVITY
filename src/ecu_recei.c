/*
 * Gateway (MCU) - Central Control Unit
 * Role: Gateway (MCU) from system block diagram
 * 
 * Receives CAN frames from ECU Sensor Nodes (ID: 0x123, 0x124, 0x125)
 * Routes data to:
 *   - Display Block (TFT ILI9341 LCD for real-time monitoring)
 *   - IoT Gateway (ESP32 via UART for cloud sync)
 * 
 * System Architecture:
 *   ECU Nodes <-[CAN]-> Gateway (MCU) <-[UART]-> IoT Gateway (ESP32)
 *                           |
 *                         [LCD]
 *                      Display Block
 */

#include "stm32f1xx.h"
#include "tft_ili9341.h"

/* ==== Select MCP2515 crystal frequency (set to 8 or 16) ==== */
#ifndef MCP_XTAL_MHZ
#define MCP_XTAL_MHZ 8  /* 8MHz crystal */
#endif

/* ==== Timeout for ECU status (5 seconds) ==== */
#define ECU_TIMEOUT_MS 5000

/* ==== UART2 (PA2 TX) ==== */
static void uart_putc(char c){ while(!(USART2->SR & USART_SR_TXE)); USART2->DR = c; }
static void uart_puts(const char*s){ while(*s) uart_putc(*s++); }
static void uart_putu(uint8_t v){ if(v>=10) uart_putc('0'+v/10); uart_putc('0'+v%10); }
static void uart_putu_dec(uint16_t v){ if(!v){ uart_putc('0'); return; } char b[5]; uint8_t i=0; while(v){ b[i++]=(char)('0'+(v%10)); v/=10; } while(i){ uart_putc(b[--i]); } }
static void uart_putx(uint8_t v)
{
    if((v >> 4) < 10) uart_putc('0' + (v >> 4));
    else uart_putc('A' - 10 + (v >> 4));
    if((v & 0x0F) < 10) uart_putc('0' + (v & 0x0F));
    else uart_putc('A' - 10 + (v & 0x0F));
}
/* Send processed sensor data to ESP32 */
static void uart_send_frame(uint16_t id, uint8_t dlc, const uint8_t *data)
{
    if(dlc < 2) return; /* Need at least 2 bytes */
    
    uint16_t value = (uint16_t)data[0] | ((uint16_t)data[1] << 8);
    
    if(id == 0x123) {
        /* Potentiometer 1 */
        uart_puts("S1: ");
        uart_putu_dec(value);
        uart_puts(" (");
        uart_putu_dec((value * 100) / 4095);
        uart_puts("%)\r\n");
    }
    else if(id == 0x124) {
        /* Potentiometer 2 */
        uart_puts("S2: ");
        uart_putu_dec(value);
        uart_puts(" (");
        uart_putu_dec((value * 100) / 4095);
        uart_puts("%)\r\n");
    }
    else if(id == 0x125) {
        /* DHT11: value from CAN = temperature*10, data[1]=humidity */
        uart_puts("Temp: ");
        uart_putu_dec(value / 10);
        uart_puts(".");
        uart_putu_dec(value % 10);
        uart_puts("C, Humi: ");
        uart_putu(data[1]);
        uart_puts("%\r\n");
    }
}

static void uart2_init(void)
{
    RCC->APB2ENR |= RCC_APB2ENR_IOPAEN | RCC_APB2ENR_AFIOEN;
    RCC->APB1ENR |= RCC_APB1ENR_USART2EN;

    GPIOA->CRL &= ~(GPIO_CRL_MODE2 | GPIO_CRL_CNF2);
    GPIOA->CRL |= GPIO_CRL_MODE2_1 | GPIO_CRL_CNF2_1; /* PA2 AF push-pull */

    USART2->BRR = 8000000 / 9600;
    USART2->CR1 |= USART_CR1_TE | USART_CR1_UE;
}

/* ==== SPI1 + MCP2515 RX ==== */
#define MCP_CS_PORT GPIOA
#define MCP_CS_PIN  4

static void cs_low(void){ MCP_CS_PORT->BRR = (1U << MCP_CS_PIN); }
static void cs_high(void){ MCP_CS_PORT->BSRR = (1U << MCP_CS_PIN); }

static void spi1_init(void)
{
    RCC->APB2ENR |= RCC_APB2ENR_IOPAEN | RCC_APB2ENR_SPI1EN;

    /* PA5 SCK, PA6 MISO, PA7 MOSI, PA4 CS */
    GPIOA->CRL &= ~(GPIO_CRL_MODE5 | GPIO_CRL_CNF5 | GPIO_CRL_MODE6 | GPIO_CRL_CNF6 | GPIO_CRL_MODE7 | GPIO_CRL_CNF7 | GPIO_CRL_MODE4 | GPIO_CRL_CNF4);
    GPIOA->CRL |= (GPIO_CRL_MODE5_1 | GPIO_CRL_CNF5_1) |  /* SCK AF PP */
                  (GPIO_CRL_CNF6_0) |                    /* MISO floating input */
                  (GPIO_CRL_MODE7_1 | GPIO_CRL_CNF7_1) |  /* MOSI AF PP */
                  (GPIO_CRL_MODE4_1);                     /* CS output */

    SPI1->CR1 = SPI_CR1_MSTR | SPI_CR1_BR_1 | SPI_CR1_SSM | SPI_CR1_SSI; /* ~1MHz */
    SPI1->CR1 |= SPI_CR1_SPE;
    cs_high();
}

static uint8_t spi1_txrx(uint8_t v)
{
    while (!(SPI1->SR & SPI_SR_TXE));
    SPI1->DR = v;
    while (!(SPI1->SR & SPI_SR_RXNE));
    return (uint8_t)SPI1->DR;
}



/* MCP2515 commands/regs */
#define MCP_CMD_RESET        0xC0
#define MCP_CMD_READ         0x03
#define MCP_CMD_WRITE        0x02
#define MCP_CMD_BITMOD       0x05
#define MCP_CMD_READ_STATUS  0xA0
#define MCP_CMD_RTS_TXB0     0x81
#define MCP_MODE_CONFIG      0x80
#define MCP_MODE_NORMAL      0x00

#define REG_CANCTRL  0x0F
#define REG_CANSTAT  0x0E
#define REG_CANINTE  0x2B
#define REG_CANINTF  0x2C
/* RX buffers base addresses */
#define RXB0_BASE    0x61
#define RXB1_BASE    0x71
#define REG_RXB0CTRL 0x60
#define REG_RXB1CTRL 0x70
#define REG_EFLG     0x2D  /* Error flags */

static void mcp_reset(void)
{
    cs_low(); spi1_txrx(MCP_CMD_RESET); cs_high();
    for(volatile uint32_t i=0;i<10000;i++);
}

static void mcp_write(uint8_t addr, uint8_t data)
{
    cs_low(); spi1_txrx(MCP_CMD_WRITE); spi1_txrx(addr); spi1_txrx(data); cs_high();
}

static uint8_t mcp_read(uint8_t addr)
{
    uint8_t v; cs_low(); spi1_txrx(MCP_CMD_READ); spi1_txrx(addr); v = spi1_txrx(0xFF); cs_high(); return v;
}

static void mcp_bitmod(uint8_t addr, uint8_t mask, uint8_t data)
{
    cs_low(); spi1_txrx(MCP_CMD_BITMOD); spi1_txrx(addr); spi1_txrx(mask); spi1_txrx(data); cs_high();
}

static void mcp_set_mode(uint8_t mode)
{
    uint8_t target_stat = (mode & 0xE0);
    mcp_bitmod(REG_CANCTRL, 0xE0, mode);
    for(volatile uint32_t i=0;i<100000;i++);  /* longer wait */
    
    uint32_t retry = 0;
    while (((mcp_read(REG_CANSTAT) & 0xE0) != target_stat) && (retry++ < 100))
    {
        for(volatile uint32_t i=0;i<1000;i++);
    }
    if(retry >= 100) uart_puts("[WARN] mcp_set_mode timeout\r\n");
}

static void mcp_config_500k(void)
{
    if (MCP_XTAL_MHZ == 16)
    {
        /* 500 kbps @ 16MHz */
        mcp_write(0x2A, 0x00);
        mcp_write(0x29, 0xD1);
        mcp_write(0x28, 0x01);
    }
    else
    {
        /* 125 kbps @ 8MHz: CNF1=0x01, CNF2=0xB8, CNF3=0x05 */
        mcp_write(0x2A, 0x01);
        mcp_write(0x29, 0xB8);
        mcp_write(0x28, 0x05);
    }

    /* Accept all frames in RXB0/RXB1 */
    mcp_write(REG_RXB0CTRL, 0x60);
    mcp_write(REG_RXB1CTRL, 0x60);

    /* Enable RX interrupts (optional, we're polling CANINTF) */
    mcp_write(REG_CANINTE, 0x03);
}

static uint8_t mcp_rx_available(void)
{
    uint8_t intf = mcp_read(REG_CANINTF);
    return intf & 0x03; /* RX0IF or RX1IF */
}

static uint8_t mcp_read_frame(uint8_t rxbuf_base, uint16_t *id, uint8_t *dlc, uint8_t *data)
{
    uint8_t sidh = mcp_read(rxbuf_base + 0); /* SIDH */
    uint8_t sidl = mcp_read(rxbuf_base + 1); /* SIDL */
    uint8_t eid8 = mcp_read(rxbuf_base + 2);
    uint8_t eid0 = mcp_read(rxbuf_base + 3);
    uint8_t len  = mcp_read(rxbuf_base + 4) & 0x0F; /* DLC */

    (void)eid8; (void)eid0; /* not using extended id here */
    
    /* Comment out debug for speed
    uart_puts("[RX-FULL] BASE=0x");
    uart_putx((uint8_t)(rxbuf_base >> 4));
    uart_putx((uint8_t)rxbuf_base);
    uart_puts(" SIDH=0x");
    uart_putx(sidh);
    uart_puts(" SIDL=0x");
    uart_putx(sidl);
    uart_puts(" EID8=0x");
    uart_putx(eid8);
    uart_puts(" EID0=0x");
    uart_putx(eid0);
    uart_puts(" DLC=");
    uart_putu(len);
    
    uint8_t d0 = 0, d1 = 0;
    if(len > 0) d0 = mcp_read(rxbuf_base + 5);
    if(len > 1) d1 = mcp_read(rxbuf_base + 6);
    uart_puts(" D0=0x");
    uart_putx(d0);
    uart_puts(" D1=0x");
    uart_putx(d1);
    uart_puts("\r\n");
    */
    
    /* Standard 11-bit ID: ID = (SIDH << 3) | (SIDL >> 5) */
    *id  = ((uint16_t)sidh << 3) | (sidl >> 5);
    *dlc = len;
    for(uint8_t i=0;i<len;i++) data[i] = mcp_read(rxbuf_base + 5 + i);
    return 1;
}

static void mcp_print_status(void)
{
    uint8_t eflg = mcp_read(REG_EFLG);
    uint8_t intf = mcp_read(REG_CANINTF);
    uint8_t ctrl = mcp_read(REG_CANCTRL);
    uint8_t stat = mcp_read(REG_CANSTAT);

    uart_puts("[DIAG] EFLG=0x");
    uart_putx(eflg);
    uart_puts(" INTF=0x");
    uart_putx(intf);
    uart_puts(" STAT=0x");
    uart_putx(stat);
    uart_puts(" CTRL=0x");
    uart_putx(ctrl);
    uart_puts("\r\n");
}

/* ==== SysTick Timer for timeout tracking ==== */
static volatile uint32_t g_ticks = 0;

void SysTick_Handler(void)
{
    g_ticks++;
}

static void systick_init(void)
{
    SysTick->LOAD = 8000 - 1;  /* 1ms @ 8MHz */
    SysTick->VAL = 0;
    SysTick->CTRL = SysTick_CTRL_CLKSOURCE_Msk | SysTick_CTRL_TICKINT_Msk | SysTick_CTRL_ENABLE_Msk;
}

static uint32_t millis(void)
{
    return g_ticks;
}

/* ==== MAIN ==== */
int main(void)
{
    uart2_init();
    systick_init();
    
    /* Wait 3 seconds for user to open serial monitor */
    uart_puts("\r\n\r\n=== WAITING 3 SEC ===\r\n");
    for(volatile uint32_t i=0;i<5000000;i++);
    uart_puts("=== STARTING NOW ===\r\n\r\n");
    
    spi1_init();

    mcp_reset();
    for(volatile uint32_t i=0;i<100000;i++);
    
    mcp_set_mode(MCP_MODE_CONFIG);
    uint8_t stat = mcp_read(REG_CANSTAT);
    uart_puts("[INIT] After CONFIG mode: STAT=0x");
    uart_putx(stat);
    uart_puts("\r\n");
    
    mcp_config_500k();
    
    /* Verify CNF registers */
    uint8_t cnf1 = mcp_read(0x2A);
    uint8_t cnf2 = mcp_read(0x29);
    uint8_t cnf3 = mcp_read(0x28);
    uart_puts("[INIT] CNF: CNF1=0x");
    uart_putx(cnf1);
    uart_puts(" CNF2=0x");
    uart_putx(cnf2);
    uart_puts(" CNF3=0x");
    uart_putx(cnf3);
    uart_puts("\r\n");
    
    /* Test loopback mode to verify chip works */
    uart_puts("[TEST] Entering loopback mode...\r\n");
    mcp_write(REG_EFLG, 0x00);
    mcp_write(REG_CANCTRL, 0x40);  /* Loopback mode */
    for(volatile uint32_t i=0;i<100000;i++);
    
    uint8_t stat_loop = mcp_read(REG_CANSTAT);
    uart_puts("[TEST] After loopback set: STAT=0x");
    uart_putx(stat_loop);
    uart_puts("\r\n");
    
    /* Try sending a test frame in loopback */
    cs_low();
    spi1_txrx(MCP_CMD_WRITE);
    spi1_txrx(0x31); /* TXB0SIDH */
    spi1_txrx(0x44); /* SIDH for ID=0x222 */
    spi1_txrx(0x40); /* SIDL */
    spi1_txrx(0x00); /* EID8 */
    spi1_txrx(0x00); /* EID0 */
    spi1_txrx(0x02); /* DLC=2 */
    spi1_txrx(0xBB); /* Data 0 */
    spi1_txrx(0xCC); /* Data 1 */
    cs_high();
    
    /* Trigger TX */
    cs_low();
    spi1_txrx(MCP_CMD_RTS_TXB0);
    cs_high();
    
    /* Wait for TX complete */
    for(volatile uint32_t i=0;i<50000;i++);
    
    uint8_t txctrl_loop = mcp_read(0x30);
    uint8_t intf_loop = mcp_read(REG_CANINTF);
    uart_puts("[TEST] Loopback TX: TXCTRL=0x");
    uart_putx(txctrl_loop);
    uart_puts(" INTF=0x");
    uart_putx(intf_loop);
    if(intf_loop & 0x01) uart_puts(" RX0IF=1 (frame received!)");
    uart_puts("\r\n");
    
    /* Clear all error flags before switching to NORMAL */
    mcp_write(REG_EFLG, 0x00);
    
    mcp_set_mode(MCP_MODE_NORMAL);
    stat_loop = mcp_read(REG_CANSTAT);
    uint8_t ctrl_after = mcp_read(REG_CANCTRL);
    uint8_t rxb0ctrl = mcp_read(REG_RXB0CTRL);
    uint8_t rxb1ctrl = mcp_read(REG_RXB1CTRL);
    uint8_t eflg = mcp_read(REG_EFLG);
    uint8_t tec = mcp_read(0x1C);
    uint8_t rec = mcp_read(0x1D);
    
    uart_puts("[INIT] After NORMAL mode: STAT=0x");
    uart_putx(stat_loop);
    uart_puts(" CTRL=0x");
    uart_putx(ctrl_after);
    uart_puts(" RXB0=0x");
    uart_putx(rxb0ctrl);
    uart_puts(" RXB1=0x");
    uart_putx(rxb1ctrl);
    uart_puts(" EFLG=0x");
    uart_putx(eflg);
    uart_puts(" TEC=");
    uart_putu(tec);
    uart_puts(" REC=");
    uart_putu(rec);
    uart_puts("\r\n");

    uart_puts("\r\nMCP2515 RX READY\r\n");
    
    /* Initialize TFT LCD */
    uart_puts("Initializing TFT LCD...\r\n");
    tft_init();
    uart_puts("TFT LCD Ready\r\n");

    /* Draw static labels and initial zero values */
    tft_draw_static();
    tft_update_values(0x123, 0, 0x124, 0, 0x125, 0);

    uint32_t loop_cnt = 0;
    uint16_t val1 = 0, val2 = 0, val3 = 0;
    uint16_t last_val1 = 0xFFFF, last_val2 = 0xFFFF, last_val3 = 0xFFFF;
    uint32_t last_time1 = 0, last_time2 = 0, last_time3 = 0;
    uint8_t status1 = 1, status2 = 1, status3 = 1;
    uint32_t last_status_check = 0;
    
    while(1)
    {
        /* Print diagnostics every ~1000 iterations */
        // Comment out to avoid sending debug to ESP32
        // if((loop_cnt++ & 0x3FF) == 0) mcp_print_status();

        uint8_t avail = mcp_rx_available();
        if(avail)
        {
            uint16_t id; uint8_t dlc; uint8_t buf[8];
            if(avail & 0x01)
            {
                mcp_read_frame(RXB0_BASE, &id, &dlc, buf);
                /* Clear RX0IF flag - write directly, not bitmod */
                mcp_write(REG_CANINTF, 0x00);  /* Clear all flags */
                /* Also write to RXB0CTRL to release buffer */
                mcp_bitmod(REG_RXB0CTRL, 0x04, 0x00);  /* Clear BUKT if set */
            }
            else
            {
                mcp_read_frame(RXB1_BASE, &id, &dlc, buf);
                mcp_write(REG_CANINTF, 0x00);  /* Clear all flags */
            }

            uart_puts("[RX] ID=");
            uart_putu_dec(id);
            if(dlc >= 2){
                uint16_t v = (uint16_t)buf[0] | ((uint16_t)buf[1] << 8);
                uart_puts(" VAL=");
                uart_putu_dec(v);

                /* Update based on which sensor */
                uint8_t need_update = 0;
                uint32_t now = millis();
                if(id == 0x123) {
                    if(v != last_val1) {
                        last_val1 = v;
                        val1 = v;
                        need_update = 1;
                    }
                    last_time1 = now;
                } else if(id == 0x124) {
                    if(v != last_val2) {
                        last_val2 = v;
                        val2 = v;
                        need_update = 1;
                    }
                    last_time2 = now;
                } else if(id == 0x125) {
                    if(v != last_val3) {
                        last_val3 = v;
                        val3 = v;
                        need_update = 1;
                    }
                    last_time3 = now;
                }

                /* Refresh display if any sensor value changed */
                if(need_update) {
                    tft_update_values(0x123, val1, 0x124, val2, 0x125, val3);
                }

                /* Always forward full frame over UART to ESP32 */
                uart_send_frame(id, dlc, buf);
            }
            uart_puts("\r\n");
        }
        
        /* Check status every 500ms */
        uint32_t now = millis();
        if(now - last_status_check > 500) {
            last_status_check = now;
            uint8_t new_s1 = (now - last_time1 < ECU_TIMEOUT_MS) ? 1 : 0;
            uint8_t new_s2 = (now - last_time2 < ECU_TIMEOUT_MS) ? 1 : 0;
            uint8_t new_s3 = (now - last_time3 < ECU_TIMEOUT_MS) ? 1 : 0;
            if(new_s1 != status1 || new_s2 != status2 || new_s3 != status3) {
                status1 = new_s1;
                status2 = new_s2;
                status3 = new_s3;
                tft_update_status(status1, status2, status3);
            }
        }
        
        /* Minimal delay for faster polling */
        for(volatile uint32_t i = 0; i < 500; i++);
    }
}
