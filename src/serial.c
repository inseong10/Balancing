#include "stm32f103xb.h"
#include "serial.h"
#include <stdint.h>

void Serial_USART3_Init(void){
    /*
        Partial remap
        PC10 : USART3_TX
        PC11 : USART3_RX
    */

    RCC->APB2ENR |= RCC_APB2ENR_AFIOEN | RCC_APB2ENR_IOPCEN;
    RCC->APB1ENR |= RCC_APB1ENR_USART3EN;

    AFIO->MAPR &= ~(0x3UL << 4);
    AFIO->MAPR |=  (0x1UL << 4);

    /* PC10 = USART3_TX : AF Push-Pull 50MHz */
    GPIOC->CRH &= ~(0xFUL << 8);
    GPIOC->CRH |=  (0xBUL << 8);

    /* PC11 = USART3_RX : Input floating */
    GPIOC->CRH &= ~(0xFUL << 12);
    GPIOC->CRH |=  (0x4UL << 12);

    /* 36MHz / 9600 baud */
    USART3->BRR = (234 << 4) | 6;

    USART3->CR1 = USART_CR1_UE | USART_CR1_TE | USART_CR1_RE;
}

void Serial_USART2_Init(void)
{
    RCC->APB2ENR |= RCC_APB2ENR_IOPAEN;
    RCC->APB1ENR |= RCC_APB1ENR_USART2EN;

    /* PA2 = USART2_TX : AF PP 50MHz */
    GPIOA->CRL &= ~(0xFUL << 8);
    GPIOA->CRL |=  (0xBUL << 8);

    /* PA3 = USART2_RX : Input floating */
    GPIOA->CRL &= ~(0xFUL << 12);
    GPIOA->CRL |=  (0x4UL << 12);

    /* APB1 = 36MHz, 115200 baud -> BRR = 0x0138 */
    USART2->BRR = 0x0138;

    USART2->CR1 = USART_CR1_TE | USART_CR1_RE;
    USART2->CR1 |= USART_CR1_UE;
}

#if defined(BALANCE_PERIODIC)
#define USART2_IRQ 38U
#define TX_BUFFER_SIZE 512U
#define TX_BUFFER_MASK (TX_BUFFER_SIZE - 1U)
#define NVIC_ISER ((volatile uint32_t *)0xE000E100UL)
#define NVIC_IPR ((volatile uint8_t *)0xE000E400UL)

static volatile uint8_t tx_buffer[TX_BUFFER_SIZE];
static volatile uint16_t tx_head, tx_tail;
static uint32_t tx_dropped;
static int tx_async;

void Serial_AsyncStart(void)
{
    NVIC_IPR[USART2_IRQ] = 0x80U;
    NVIC_ISER[USART2_IRQ / 32U] = 1UL << (USART2_IRQ % 32U);
    tx_async = 1;
}

void USART2_IRQHandler(void)
{
    if (!(USART2->SR & USART_SR_TXE))
        return;
    const uint16_t tail = tx_tail;
    if (tail == tx_head) {
        USART2->CR1 &= ~USART_CR1_TXEIE;
        return;
    }
    USART2->DR = tx_buffer[tail];
    tx_tail = (tail + 1U) & TX_BUFFER_MASK;
}

void Serial_AsyncDrain(void)
{
    while (tx_head != tx_tail || !(USART2->SR & USART_SR_TC)) { }
    USART2->CR1 &= ~USART_CR1_TXEIE;
    tx_async = 0;
}

uint32_t Serial_AsyncDropped(void)
{
    return tx_dropped;
}
#endif

void Serial_WriteChar(char c)
{
#if defined(BALANCE_PERIODIC)
    if (tx_async) {
        const uint16_t head = tx_head;
        const uint16_t next = (head + 1U) & TX_BUFFER_MASK;
        if (next == tx_tail) {
            ++tx_dropped;
            return;
        }
        tx_buffer[head] = (uint8_t)c;
        tx_head = next;
        USART2->CR1 |= USART_CR1_TXEIE;
        return;
    }
#endif
    while (!(USART2->SR & USART_SR_TXE));
    USART2->DR = (uint8_t)c;
}

void Serial_WriteString(const char *s)
{
    while (*s) {
        Serial_WriteChar(*s++);
    }
}

void Serial_WriteInt(int32_t value)
{
    char buf[16];
    int i = 0;
    int j;
    int32_t temp = value;

    if (temp == 0) {
        Serial_WriteChar('0');
        return;
    }

    if (temp < 0) {
        Serial_WriteChar('-');
        temp = -temp;
    }

    while (temp > 0) {
        buf[i++] = (char)('0' + (temp % 10));
        temp /= 10;
    }

    for (j = i - 1; j >= 0; j--) {
        Serial_WriteChar(buf[j]);
    }
}

void Serial_WriteFloat2(float value)
{
    int32_t scaled;
    int32_t int_part;
    int32_t frac_part;

    if (value < 0.0f) {
        Serial_WriteChar('-');
        value = -value;
    }

    scaled = (int32_t)(value * 100.0f + 0.5f);
    int_part = scaled / 100;
    frac_part = scaled % 100;

    Serial_WriteInt(int_part);
    Serial_WriteChar('.');
    Serial_WriteChar((char)('0' + (frac_part / 10)));
    Serial_WriteChar((char)('0' + (frac_part % 10)));
}

void Read_CMD(void){
    if (USART3->SR & USART_SR_RXNE) {
        char cmd = (char)USART3->DR;


        Serial_WriteString("CMD : ");
        Serial_WriteChar(cmd);
        Serial_WriteString("\r\n");
    }
}