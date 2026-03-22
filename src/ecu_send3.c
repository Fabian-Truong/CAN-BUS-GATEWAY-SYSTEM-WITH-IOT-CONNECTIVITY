/*
 * ECU Sensor Node - DHT11 Temperature Sender 3
 * Role: ECU Sensor Nodes (from system block diagram)
 * 
 * Reads DHT11 temperature/humidity sensor, sends CAN frame (ID: 0x125) to Gateway (MCU)
 * over CAN bus at 125 kbps
 */

#include "stm32f1xx.h"

/* DHT11 Sender on CAN ID 0x125 - Based on working sender1/2 code */

#ifndef MCP_XTAL_MHZ
#define MCP_XTAL_MHZ 8
#endif

/* ==== UART2 ==== */
static void uart_putc(char c){ while (!(USART2->SR & USART_SR_TXE)); USART2->DR = c; }
static void uart_puts(const char *s){ while (*s) uart_putc(*s++); }
static void uart_putu(uint8_t v){ if (v >= 10) uart_putc('0' + v / 10); uart_putc('0' + v % 10); }
static void uart_putu_dec(uint16_t v){ if(!v){ uart_putc('0'); return; } char b[5]; uint8_t i=0; while(v){ b[i++]=(char)('0'+(v%10)); v/=10; } while(i){ uart_putc(b[--i]); } }

static void uart_putx(uint8_t v)
{
    char h = (v >> 4), l = (v & 0x0F);
    uart_putc(h < 10 ? '0' + h : 'A' - 10 + h);
    uart_putc(l < 10 ? '0' + l : 'A' - 10 + l);
}

static void uart2_init(void)
{
    RCC->APB2ENR |= RCC_APB2ENR_IOPAEN | RCC_APB2ENR_AFIOEN;
    RCC->APB1ENR |= RCC_APB1ENR_USART2EN;
    GPIOA->CRL &= ~(GPIO_CRL_MODE2 | GPIO_CRL_CNF2);
    GPIOA->CRL |= GPIO_CRL_MODE2_1 | GPIO_CRL_CNF2_1;
    USART2->BRR = 8000000 / 9600;
    USART2->CR1 |= USART_CR1_TE | USART_CR1_UE;
}

/* ==== DHT11 on PA0 ==== */
#define DHT_PORT GPIOA
#define DHT_PIN  0

static void delay_cycles(volatile uint32_t n){ while(n--); }

static void dht_pin_out_low(void)
{
    GPIOA->CRL &= ~(GPIO_CRL_MODE0 | GPIO_CRL_CNF0);
    GPIOA->CRL |= GPIO_CRL_MODE0_1;
    DHT_PORT->BRR = (1 << DHT_PIN);
}

static void dht_pin_in(void)
{
    GPIOA->CRL &= ~(GPIO_CRL_MODE0 | GPIO_CRL_CNF0);
    GPIOA->CRL |= GPIO_CRL_CNF0_0;
}

static uint8_t dht_pin_read(void)
{
    return (DHT_PORT->IDR & (1 << DHT_PIN)) ? 1 : 0;
}

static void delay_us(uint16_t us){ delay_cycles(us * 2); }
static void delay_ms(uint16_t ms){ while(ms--) delay_us(1000); }

static uint8_t dht11_read(uint8_t *temp, uint8_t *temp_dec, uint8_t *humi)
{
    uint8_t data[5] = {0};
    
    /* Start signal: low >18ms */
    dht_pin_out_low();
    delay_ms(20);
    DHT_PORT->BSRR = (1 << DHT_PIN);
    delay_us(20);
    dht_pin_in();
    delay_us(20);
    
    /* Check response */
    if(dht_pin_read()) return 0;
    
    /* Wait for DHT to pull HIGH */
    uint16_t timeout = 500;
    while(!dht_pin_read() && timeout--);
    if(!timeout) return 0;
    
    /* Wait for DHT to pull LOW (start data) */
    timeout = 500;
    while(dht_pin_read() && timeout--);
    if(!timeout) return 0;
    
    /* Read 40 bits */
    for(uint8_t i = 0; i < 40; i++)
    {
        /* Wait for bit start (LOW->HIGH) */
        timeout = 500;
        while(!dht_pin_read() && timeout--);
        if(!timeout) return 0;
        
        /* Sample at 35us: LOW=0, HIGH=1 */
        delay_us(35);
        if(dht_pin_read())
            data[i/8] |= (1 << (7 - (i%8)));
        
        /* Wait for bit end */
        timeout = 500;
        while(dht_pin_read() && timeout--);
    }
    
    /* Checksum */
    uint8_t sum = data[0] + data[1] + data[2] + data[3];
    if(sum != data[4]) return 0;
    
    *temp = data[2];
    *temp_dec = data[3];  /* Decimal part (0.1°C) */
    *humi = data[0];
    return 1;
}

/* ==== SPI1 for MCP2515 ==== */
#define MCP_CS_PORT GPIOA
#define MCP_CS_PIN  4

static void cs_low(void){ MCP_CS_PORT->BRR = (1U << MCP_CS_PIN); }
static void cs_high(void){ MCP_CS_PORT->BSRR = (1U << MCP_CS_PIN); }

static void spi1_init(void)
{
    RCC->APB2ENR |= RCC_APB2ENR_IOPAEN | RCC_APB2ENR_SPI1EN;
    GPIOA->CRL &= ~(GPIO_CRL_MODE5 | GPIO_CRL_CNF5 | GPIO_CRL_MODE6 | GPIO_CRL_CNF6 | GPIO_CRL_MODE7 | GPIO_CRL_CNF7 | GPIO_CRL_MODE4 | GPIO_CRL_CNF4);
    GPIOA->CRL |= (GPIO_CRL_MODE5_1 | GPIO_CRL_CNF5_1) | (GPIO_CRL_CNF6_0) | (GPIO_CRL_MODE7_1 | GPIO_CRL_CNF7_1) | (GPIO_CRL_MODE4_1);
    SPI1->CR1 = SPI_CR1_MSTR | SPI_CR1_BR_1 | SPI_CR1_SSM | SPI_CR1_SSI;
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

/* ==== MCP2515 ==== */
#define MCP_CMD_RESET    0xC0
#define MCP_CMD_READ     0x03
#define MCP_CMD_WRITE    0x02
#define MCP_CMD_BITMOD   0x05
#define MCP_CMD_RTS_TXB0 0x81
#define MCP_REG_CANCTRL  0x0F
#define MCP_REG_CANSTAT  0x0E
#define MCP_MODE_CONFIG  0x80
#define MCP_MODE_NORMAL  0x00

static void mcp_reset(void)
{
    cs_low(); spi1_txrx(MCP_CMD_RESET); cs_high();
    delay_cycles(10000);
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
    cs_low();
    spi1_txrx(MCP_CMD_READ);
    spi1_txrx(addr);
    uint8_t v = spi1_txrx(0xFF);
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
    uint8_t target = (mode & 0xE0);
    mcp_bitmod(MCP_REG_CANCTRL, 0xE0, mode);
    delay_cycles(100000);
    uint32_t retry = 0;
    while(((mcp_read(MCP_REG_CANSTAT) & 0xE0) != target) && (retry++ < 100))
        delay_cycles(1000);
}

static void mcp_config_125k(void)
{
    mcp_write(0x2A, 0x01);  /* CNF3 */
    mcp_write(0x29, 0xB8);  /* CNF2 */
    mcp_write(0x28, 0x05);  /* CNF1 */
}

static void mcp_load_tx_std(uint16_t id, const uint8_t *data, uint8_t len)
{
    uint8_t sidh = (uint8_t)(id >> 3);
    uint8_t sidl = (uint8_t)((id & 0x07) << 5);
    
    cs_low();
    spi1_txrx(MCP_CMD_WRITE);
    spi1_txrx(0x31);  /* TXB0SIDH */
    spi1_txrx(sidh);
    spi1_txrx(sidl);
    spi1_txrx(0x00);
    spi1_txrx(0x00);
    spi1_txrx(len & 0x0F);
    for(uint8_t i = 0; i < len; i++) spi1_txrx(data[i]);
    cs_high();
}

static void mcp_send_std(uint16_t id, const uint8_t *data, uint8_t len)
{
    mcp_load_tx_std(id, data, len);
    
    cs_low();
    spi1_txrx(MCP_CMD_RTS_TXB0);
    cs_high();
    
    delay_ms(50);  /* Wait longer */
    
    uint8_t intf = mcp_read(0x2C);
    uint8_t txctrl = mcp_read(0x30);
    
    /* Only print on error */
    if(txctrl & 0x10) {
        uart_puts("[TXERR] Abort\r\n");
        mcp_bitmod(0x30, 0x08, 0x00);
        delay_ms(10);
    }
}

static void delay(uint32_t n){ delay_cycles(n); }

/* ==== MAIN ==== */
int main(void)
{
    uint8_t frame[2];
    uint8_t temp, temp_dec, humi;

    uart2_init();
    uart_puts("\r\n\r\n=== DHT11 SENDER (ID 0x125) ===\r\n");
    uart_puts("Waiting 2s for DHT11 to stabilize...\r\n");
    delay_ms(2000);
    
    spi1_init();
    dht_pin_in();

    uart_puts("[MCP] Init...\r\n");
    mcp_reset();
    delay_ms(50);
    
    mcp_set_mode(MCP_MODE_CONFIG);
    uart_puts("[MCP] CANSTAT=0x");
    uart_putx(mcp_read(MCP_REG_CANSTAT));
    uart_puts("\r\n");
    
    mcp_config_125k();
    mcp_write(0x2D, 0x00);
    mcp_write(0x2C, 0x00);
    
    mcp_set_mode(MCP_MODE_NORMAL);
    uart_puts("[MCP] NORMAL mode ready\r\n\r\n");

    while (1)
    {
        /* Clear all flags before each transmission */
        mcp_bitmod(0x2D, 0xFF, 0x00);  /* Clear all error flags */
        mcp_write(0x2C, 0x00);         /* Clear all interrupt flags */
        delay_ms(5);

        if(dht11_read(&temp, &temp_dec, &humi))
        {
            uart_puts("[DHT11] Temp=");
            uart_putu(temp);
            uart_putc('.');
            uart_putu(temp_dec);
            uart_puts("C Humi=");
            uart_putu(humi);
            uart_puts("%\r\n");
            
            /* Combine integer and decimal: value = temp*10 + temp_dec */
            uint16_t temp_val = (uint16_t)temp * 10 + temp_dec;
            frame[0] = (uint8_t)(temp_val & 0xFF);
            frame[1] = (uint8_t)(temp_val >> 8);
            
            mcp_send_std(0x125, frame, 2);
        }
        else
        {
            uart_puts("[DHT11] Read FAILED\r\n");
        }

        uart_puts("\r\n");
        delay_ms(1000);  /* 1Hz update rate (DHT11 max) */
    }
}
