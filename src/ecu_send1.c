/*
 * ECU Sensor Node - Potentiometer Sender 1
 * Role: ECU Sensor Nodes (from system block diagram)
 * 
 * Reads analog potentiometer on ADC, sends CAN frame (ID: 0x123) to Gateway (MCU)
 * over CAN bus at 125 kbps
 */

#include "stm32f1xx.h"

/* ==== Select MCP2515 crystal frequency (set to 8 or 16) ==== */
#ifndef MCP_XTAL_MHZ
#define MCP_XTAL_MHZ 8  /* 8MHz crystal */
#endif

/* ==== UART2 (PA2 TX) ==== */
static void uart_putc(char c){ while (!(USART2->SR & USART_SR_TXE)); USART2->DR = c; }
static void uart_puts(const char *s){ while (*s) uart_putc(*s++); }
static void uart_putu(uint8_t v){ if (v >= 10) uart_putc('0' + v / 10); uart_putc('0' + v % 10); }
static void uart_putu_dec(uint16_t v){ if(!v){ uart_putc('0'); return; } char b[5]; uint8_t i=0; while(v){ b[i++]=(char)('0'+(v%10)); v/=10; } while(i){ uart_putc(b[--i]); } }

static void uart2_init(void)
{
    RCC->APB2ENR |= RCC_APB2ENR_IOPAEN | RCC_APB2ENR_AFIOEN;
    RCC->APB1ENR |= RCC_APB1ENR_USART2EN;

    GPIOA->CRL &= ~(GPIO_CRL_MODE2 | GPIO_CRL_CNF2);
    GPIOA->CRL |= GPIO_CRL_MODE2_1 | GPIO_CRL_CNF2_1;   /* PA2 AF push-pull */

    USART2->BRR = 8000000 / 9600;
    USART2->CR1 |= USART_CR1_TE | USART_CR1_UE;
}

/* ==== SPI1 for MCP2515 ==== */
#define MCP_CS_PORT GPIOA
#define MCP_CS_PIN  4

static void cs_low(void){ MCP_CS_PORT->BRR = (1U << MCP_CS_PIN); }
static void cs_high(void){ MCP_CS_PORT->BSRR = (1U << MCP_CS_PIN); }

static void spi1_init(void)
{
    RCC->APB2ENR |= RCC_APB2ENR_IOPAEN | RCC_APB2ENR_SPI1EN;

    /* PA5 SCK, PA6 MISO, PA7 MOSI */
    GPIOA->CRL &= ~(GPIO_CRL_MODE5 | GPIO_CRL_CNF5 | GPIO_CRL_MODE6 | GPIO_CRL_CNF6 | GPIO_CRL_MODE7 | GPIO_CRL_CNF7 | GPIO_CRL_MODE4 | GPIO_CRL_CNF4);
    GPIOA->CRL |= (GPIO_CRL_MODE5_1 | GPIO_CRL_CNF5_1) |  /* SCK AF PP */
                  (GPIO_CRL_CNF6_0) |                    /* MISO input floating */
                  (GPIO_CRL_MODE7_1 | GPIO_CRL_CNF7_1) |  /* MOSI AF PP */
                  (GPIO_CRL_MODE4_1);                     /* CS output */

    /* fPCLK2/8 (~1MHz @ 8MHz), CPOL=0, CPHA=0, 8-bit, software NSS */
    SPI1->CR1 = SPI_CR1_MSTR | SPI_CR1_BR_1 | SPI_CR1_SSM | SPI_CR1_SSI;
    SPI1->CR1 |= SPI_CR1_SPE;

    cs_high();
}

static void uart_putx(uint8_t v)
{
    if((v >> 4) < 10) uart_putc('0' + (v >> 4));
    else uart_putc('A' - 10 + (v >> 4));
    if((v & 0x0F) < 10) uart_putc('0' + (v & 0x0F));
    else uart_putc('A' - 10 + (v & 0x0F));
}

static uint8_t spi1_txrx(uint8_t v)
{
    while (!(SPI1->SR & SPI_SR_TXE));
    SPI1->DR = v;
    while (!(SPI1->SR & SPI_SR_RXNE));
    return (uint8_t)SPI1->DR;
}

/* ==== MCP2515 primitives ==== */
#define MCP_CMD_RESET        0xC0
#define MCP_CMD_READ         0x03
#define MCP_CMD_WRITE        0x02
#define MCP_CMD_BITMOD       0x05
#define MCP_CMD_RTS_TXB0     0x81
#define MCP_REG_CANCTRL      0x0F
#define MCP_REG_CANSTAT      0x0E
#define MCP_REG_TXB0CTRL     0x30

#define MCP_MODE_CONFIG      0x80
#define MCP_MODE_NORMAL      0x00

static void mcp_reset(void)
{
    cs_low();
    spi1_txrx(MCP_CMD_RESET);
    cs_high();
    for (volatile uint32_t i = 0; i < 10000; i++); /* small settle delay */
}

static void mcp_write(uint8_t addr, uint8_t data)
{
    cs_low();
    spi1_txrx(MCP_CMD_WRITE);
    spi1_txrx(addr);
    spi1_txrx(data);
    cs_high();
}

static uint8_t mcp_read(uint8_t addr)
{
    uint8_t v;
    cs_low();
    spi1_txrx(MCP_CMD_READ);
    spi1_txrx(addr);
    v = spi1_txrx(0xFF);
    cs_high();
    return v;
}

static void mcp_bitmod(uint8_t addr, uint8_t mask, uint8_t data)
{
    cs_low();
    spi1_txrx(MCP_CMD_BITMOD);
    spi1_txrx(addr);
    spi1_txrx(mask);
    spi1_txrx(data);
    cs_high();
}

static void mcp_set_mode(uint8_t mode)
{
    uint8_t target_stat = (mode & 0xE0);
    mcp_bitmod(MCP_REG_CANCTRL, 0xE0, mode);
    for(volatile uint32_t i=0;i<100000;i++);  /* longer wait */
    
    uint32_t retry = 0;
    while (((mcp_read(MCP_REG_CANSTAT) & 0xE0) != target_stat) && (retry++ < 100))
    {
        for(volatile uint32_t i=0;i<1000;i++);
    }
    if(retry >= 100) uart_puts("[WARN] mcp_set_mode timeout\r\n");
}

static void mcp_config_500k(void)
{
    if (MCP_XTAL_MHZ == 16)
    {
        /* 500 kbps @ 16MHz: CNF1=0x00, CNF2=0xD1, CNF3=0x01 */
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
}

static void mcp_load_tx_std(uint16_t id, const uint8_t *data, uint8_t len)
{
    uint8_t sidh = (uint8_t)(id >> 3);
    uint8_t sidl = (uint8_t)((id & 0x07) << 5);
    
    uart_puts("[TX-LOAD-ID] ID=0x");
    uart_putx((uint8_t)(id >> 8));
    uart_putx((uint8_t)id);
    uart_puts(" SIDH=0x");
    uart_putx(sidh);
    uart_puts(" SIDL=0x");
    uart_putx(sidl);
    uart_puts("\r\n");

    cs_low();
    spi1_txrx(MCP_CMD_WRITE);
    spi1_txrx(0x31); /* TXB0SIDH */
    spi1_txrx(sidh);
    spi1_txrx(sidl);
    spi1_txrx(0x00); /* EID8 */
    spi1_txrx(0x00); /* EID0 */
    spi1_txrx(len & 0x0F);

    for (uint8_t i = 0; i < len; i++) spi1_txrx(data[i]);
    cs_high();
    
    /* Read back entire TXB0 buffer to verify */
    uint8_t sidh_read = mcp_read(0x31);
    uint8_t sidl_read = mcp_read(0x32);
    uint8_t eid8_read = mcp_read(0x33);
    uint8_t eid0_read = mcp_read(0x34);
    uint8_t dlc_read = mcp_read(0x35);
    uint8_t d0_read = mcp_read(0x36);
    uint8_t d1_read = mcp_read(0x37);
    
    uart_puts("[TX-VERIFY] SIDH=0x");
    uart_putx(sidh_read);
    uart_puts(" SIDL=0x");
    uart_putx(sidl_read);
    uart_puts(" EID8=0x");
    uart_putx(eid8_read);
    uart_puts(" EID0=0x");
    uart_putx(eid0_read);
    uart_puts(" DLC=0x");
    uart_putx(dlc_read);
    uart_puts(" D0=0x");
    uart_putx(d0_read);
    uart_puts(" D1=0x");
    uart_putx(d1_read);
    uart_puts("\r\n");
}

static void mcp_send_std(uint16_t id, const uint8_t *data, uint8_t len)
{
    uart_puts("[SEND-START] Loading frame ID=0x");
    uart_putx((uint8_t)(id >> 8));
    uart_putx((uint8_t)id);
    uart_puts(" LEN=");
    uart_putu(len);
    uart_puts("\r\n");
    
    mcp_load_tx_std(id, data, len);
    
    uint8_t txctrl_before = mcp_read(0x30);
    uint8_t eflg_before = mcp_read(0x2D);
    uint8_t intf_before = mcp_read(0x2C);
    uint8_t tec = mcp_read(0x1C);  /* TEC - Transmit Error Counter */
    uint8_t rec = mcp_read(0x1D);  /* REC - Receive Error Counter */
    
    uart_puts("[SEND-LOAD] TXB0CTRL=0x");
    uart_putx(txctrl_before);
    uart_puts(" EFLG=0x");
    uart_putx(eflg_before);
    uart_puts(" INTF=0x");
    uart_putx(intf_before);
    uart_puts(" TEC=");
    uart_putu(tec);
    uart_puts(" REC=");
    uart_putu(rec);
    uart_puts("\r\n");
    
    /* Request TX */
    cs_low();
    spi1_txrx(MCP_CMD_RTS_TXB0);
    cs_high();
    
    uart_puts("[SEND-REQUEST] Waiting for TX...\r\n");
    
    /* Wait for TX to complete and check if successful */
    uint32_t timeout = 0;
    uint8_t txctrl;
    do {
        for(volatile uint32_t i=0;i<5000;i++);
        txctrl = mcp_read(0x30);  /* TXB0CTRL */
        timeout++;
        
        if(timeout % 10 == 0)
        {
            uart_puts("[SEND-WAIT] timeout=");
            uart_putu_dec(timeout);
            uart_puts(" TXCTRL=0x");
            uart_putx(txctrl);
            uart_puts("\r\n");
        }
    } while((txctrl & 0x08) && (timeout < 200));  /* Wait for TXRQ to clear */
    
    uint8_t eflg = mcp_read(0x2D);  /* EFLG */
    uint8_t intf = mcp_read(0x2C);  /* CANINTF */
    uint8_t new_tec = mcp_read(0x1C);
    uint8_t new_rec = mcp_read(0x1D);
    
    uart_puts("[SEND-RESULT] timeout=");
    uart_putu_dec(timeout);
    uart_puts(" TXCTRL=0x");
    uart_putx(txctrl);
    uart_puts(" EFLG=0x");
    uart_putx(eflg);
    uart_puts(" INTF=0x");
    uart_putx(intf);
    uart_puts(" TEC=");
    uart_putu(new_tec);
    uart_puts(" REC=");
    uart_putu(new_rec);
    
    /* Check if frame actually sent on bus */
    uint8_t tx_success = 0;
    if(txctrl & 0x08)  /* TXRQ still set = timeout */
    {
        uart_puts(" [FAIL-TIMEOUT]");
    }
    else if(txctrl & 0x40)  /* ABTF = aborted */
    {
        uart_puts(" [FAIL-ABORT]");
    }
    else if((txctrl & 0x10) || (intf & 0x04))  /* TXERR or TX0IF */
    {
        if(intf & 0x04) {
            uart_puts(" [SUCCESS-TX0IF] Frame sent to bus!");
            tx_success = 1;
        } else {
            uart_puts(" [FAIL-TXERR]");
        }
    }
    else if(new_tec == 0 && !(txctrl & 0x08))  /* TEC=0 and TXRQ clear */
    {
        uart_puts(" [SUCCESS-ACK] Frame acknowledged!");
        tx_success = 1;
    }
    else
    {
        uart_puts(" [UNKNOWN]");
    }
    
    if(!tx_success && new_tec > 0) {
        uart_puts(" [WARNING] TEC>0, no ACK from bus!");
    }
    
    uart_puts("\r\n");
}

/* ==== Delay ==== */
static void delay(volatile uint32_t t){ while (t--); }

/* ==== ADC1 PA0 ==== */
static void adc1_init(void)
{
    RCC->APB2ENR |= RCC_APB2ENR_IOPAEN | RCC_APB2ENR_ADC1EN;
    GPIOA->CRL &= ~(GPIO_CRL_MODE0 | GPIO_CRL_CNF0); /* PA0 analog */

    RCC->CFGR &= ~RCC_CFGR_ADCPRE; /* PCLK2/2 */

    ADC1->CR2 |= ADC_CR2_ADON;
    for(volatile uint32_t i=0;i<1000;i++);
    ADC1->CR2 |= ADC_CR2_RSTCAL; while(ADC1->CR2 & ADC_CR2_RSTCAL);
    ADC1->CR2 |= ADC_CR2_CAL;    while(ADC1->CR2 & ADC_CR2_CAL);

    ADC1->SMPR2 |= (ADC_SMPR2_SMP0_1 | ADC_SMPR2_SMP0_0); /* sample time ~55.5 cycles */
}

static uint16_t adc1_read_pa0(void)
{
    ADC1->SQR3 = 0; /* channel 0 */
    ADC1->CR2 |= ADC_CR2_ADON; /* start */
    while(!(ADC1->SR & ADC_SR_EOC));
    return (uint16_t)(ADC1->DR & 0x0FFF);
}

/* ==== MAIN ==== */
int main(void)
{
    uint8_t temp = 32, humi = 65; /* fake DHT11 values */
    uint8_t frame[2];

    uart2_init();
    
    /* Wait 3 seconds for user to open serial monitor */
    uart_puts("\r\n\r\n=== SENDER WAITING 3 SEC ===\r\n");
    for(volatile uint32_t i=0;i<5000000;i++);
    uart_puts("=== SENDER STARTING NOW ===\r\n\r\n");
    
    spi1_init();
    adc1_init();

    mcp_reset();
    for(volatile uint32_t i=0;i<100000;i++);
    
    /* Test loopback mode to verify chip works */
    uart_puts("[TEST] Entering loopback mode...\r\n");
    mcp_set_mode(MCP_MODE_CONFIG);
    mcp_config_500k();  /* Set bitrate first */
    mcp_write(0x2D, 0x00);  /* Clear EFLG */
    
    /* Enter loopback mode */
    mcp_write(MCP_REG_CANCTRL, 0x40);  /* Loopback mode (bit 6-5 = 01) */
    for(volatile uint32_t i=0;i<100000;i++);
    
    uint8_t stat = mcp_read(MCP_REG_CANSTAT);
    uart_puts("[TEST] After loopback set: STAT=0x");
    uart_putx(stat);
    uart_puts("\r\n");
    
    /* Try sending a test frame in loopback */
    uint8_t test_data[2] = {0xAA, 0x55};
    mcp_load_tx_std(0x111, test_data, 2);
    
    /* Trigger TX */
    cs_low();
    spi1_txrx(MCP_CMD_RTS_TXB0);
    cs_high();
    
    /* Wait for TX complete */
    for(volatile uint32_t i=0;i<50000;i++);
    
    uint8_t txctrl_loop = mcp_read(0x30);
    uint8_t intf_loop = mcp_read(0x2C);
    uart_puts("[TEST] Loopback TX: TXCTRL=0x");
    uart_putx(txctrl_loop);
    uart_puts(" INTF=0x");
    uart_putx(intf_loop);
    if(intf_loop & 0x01) uart_puts(" RX0IF=1 (frame received!)");
    uart_puts("\r\n");
    
    /* Switch to Normal mode for bus communication */
    uart_puts("\r\n[MODE] Switching to NORMAL mode for bus communication\r\n");
    mcp_set_mode(MCP_MODE_CONFIG);
    mcp_write(0x2D, 0x00);  /* Clear EFLG */
    mcp_write(0x2C, 0x00);  /* Clear CANINTF */
    
    mcp_set_mode(MCP_MODE_NORMAL);
    uint8_t stat_normal = mcp_read(MCP_REG_CANSTAT);
    uart_puts("[MODE] After NORMAL set: STAT=0x");
    uart_putx(stat_normal);
    uart_puts("\r\n");
    
    uart_puts("MCP2515 TX READY (NORMAL MODE - Bus Communication)\r\n");

    while (1)
    {
        /* Clear error flags every cycle */
        mcp_write(0x2D, 0x00);  /* EFLG = 0 */
        mcp_write(0x2C, 0x00);  /* CANINTF = 0 (clear all flags) */

        uint16_t adc = adc1_read_pa0();
        frame[0] = (uint8_t)(adc & 0xFF);
        frame[1] = (uint8_t)(adc >> 8);

        /* Diagnostic every 10 cycles */
        static uint32_t cnt = 0;
        if(cnt++ % 10 == 0)
        {
            uint8_t stat = mcp_read(MCP_REG_CANSTAT);
            uint8_t eflg = mcp_read(0x2D);  /* EFLG */
            uart_puts("[TX-DIAG] STAT=0x");
            uart_putx(stat);
            uart_puts(" EFLG=0x");
            uart_putx(eflg);
            if(eflg & 0x80) uart_puts(" RxOvr");
            if(eflg & 0x40) uart_puts(" RxWarn");
            if(eflg & 0x20) uart_puts(" TxWarn");
            if(eflg & 0x10) uart_puts(" EWARN");
            if(eflg & 0x08) uart_puts(" BUSSOFF");
            if(eflg & 0x04) uart_puts(" PASSIVE");
            if(eflg & 0x02) uart_puts(" BitErr");
            uart_puts("\r\n");
        }

        mcp_send_std(0x123, frame, 2);

        uart_puts("[POT] raw=");
        uart_putu_dec(adc);
        uart_puts(" pct=");
        uart_putu_dec((uint16_t)((adc * 100U) / 4095U));
        uart_puts("\r\n");

        delay(800000);
    }
}
