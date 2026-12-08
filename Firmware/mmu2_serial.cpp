#include "mmu2_serial.h"
#ifdef __AVR__
#include "uart2.h"
#else
// STM32 port: the MMU is connected to USART2 on the "TFT" header of the SKR Mini E3 V3,
// to USART1 on the Raspberry Pi header of the Cheetah V3
#include <Arduino.h>
#include "Configuration_var.h"
#include "pins.h"
#if defined(MMU_SERIAL_USART1_DMA) && !defined(EMULATION)
// FYSETC Cheetah V3: USART1 (PA9 TX, PA10 RX) driven directly, both directions by DMA.
// DMA2 stream 2 copies every received byte into a ring buffer, so no byte is lost when the
// interrupts are held off for a moment (TMC driver UART, flash EEPROM, stepper interrupt).
// With the interrupt driven HardwareSerial, MMU replies lost bytes now and then: the reply
// was incomplete, the printer timed out and restarted the link (S0..S3 in the log).
#include <string.h>
namespace {
constexpr uint16_t RX_SIZE = 128;
volatile uint8_t rxBuf[RX_SIZE];
uint16_t rxTail;
uint8_t txBuf[32];

void dma_stream_off(DMA_Stream_TypeDef *s) {
    s->CR &= ~DMA_SxCR_EN;
    while (s->CR & DMA_SxCR_EN) {}
}

struct {
    void begin(uint32_t baud) {
        RCC->AHB1ENR |= RCC_AHB1ENR_GPIOAEN | RCC_AHB1ENR_DMA2EN;
        RCC->APB2ENR |= RCC_APB2ENR_USART1EN;
        (void)RCC->APB2ENR;
        NVIC_DisableIRQ(USART1_IRQn);
        USART1->CR1 = 0;
        // PA9 TX, PA10 RX (pull-up): alternate function 7
        GPIOA->AFR[1] = (GPIOA->AFR[1] & ~((0xFUL << 4) | (0xFUL << 8))) | (7UL << 4) | (7UL << 8);
        GPIOA->PUPDR = (GPIOA->PUPDR & ~((3UL << 18) | (3UL << 20))) | (1UL << 20);
        GPIOA->OSPEEDR |= 2UL << 18;
        GPIOA->MODER = (GPIOA->MODER & ~((3UL << 18) | (3UL << 20))) | (2UL << 18) | (2UL << 20);
        USART1->BRR = (HAL_RCC_GetPCLK2Freq() + baud / 2) / baud;
        USART1->CR2 = 0;
        USART1->CR3 = USART_CR3_DMAR | USART_CR3_DMAT;
        // RX: DMA2 stream 2, channel 4 (USART1_RX), circular
        dma_stream_off(DMA2_Stream2);
        DMA2->LIFCR = DMA_LIFCR_CTCIF2 | DMA_LIFCR_CHTIF2 | DMA_LIFCR_CTEIF2 | DMA_LIFCR_CDMEIF2 | DMA_LIFCR_CFEIF2;
        DMA2_Stream2->PAR = (uint32_t)(uintptr_t)&USART1->DR;
        DMA2_Stream2->M0AR = (uint32_t)(uintptr_t)rxBuf;
        DMA2_Stream2->NDTR = RX_SIZE;
        DMA2_Stream2->FCR = 0;
        DMA2_Stream2->CR = (4UL << DMA_SxCR_CHSEL_Pos) | DMA_SxCR_PL_1 | DMA_SxCR_MINC | DMA_SxCR_CIRC;
        DMA2_Stream2->CR |= DMA_SxCR_EN;
        rxTail = 0;
        // TX: DMA2 stream 7, channel 4 (USART1_TX), started by write()
        dma_stream_off(DMA2_Stream7);
        DMA2_Stream7->PAR = (uint32_t)(uintptr_t)&USART1->DR;
        DMA2_Stream7->FCR = 0;
        USART1->CR1 = USART_CR1_UE | USART_CR1_TE | USART_CR1_RE;
    }
    int read() {
        uint16_t ndtr = DMA2_Stream2->NDTR; // counts down, reloads at RX_SIZE
        if (ndtr == 0 || ndtr > RX_SIZE) ndtr = RX_SIZE;
        const uint16_t head = RX_SIZE - ndtr;
        if (rxTail == head) return -1;
        const uint8_t c = rxBuf[rxTail];
        rxTail = (rxTail + 1) % RX_SIZE;
        return c;
    }
    size_t write(const uint8_t *buffer, size_t size) {
        const size_t total = size;
        while (size) {
            const uint32_t t0 = millis();
            while ((DMA2_Stream7->CR & DMA_SxCR_EN) && millis() - t0 < 10) {} // previous message
            dma_stream_off(DMA2_Stream7);
            const size_t n = size > sizeof(txBuf) ? sizeof(txBuf) : size;
            memcpy(txBuf, buffer, n);
            __DSB();
            DMA2->HIFCR = DMA_HIFCR_CTCIF7 | DMA_HIFCR_CHTIF7 | DMA_HIFCR_CTEIF7 | DMA_HIFCR_CDMEIF7 | DMA_HIFCR_CFEIF7;
            DMA2_Stream7->M0AR = (uint32_t)(uintptr_t)txBuf;
            DMA2_Stream7->NDTR = n;
            DMA2_Stream7->CR = (4UL << DMA_SxCR_CHSEL_Pos) | DMA_SxCR_PL_1 | DMA_SxCR_MINC | DMA_SxCR_DIR_0;
            DMA2_Stream7->CR |= DMA_SxCR_EN;
            buffer += n;
            size -= n;
        }
        return total;
    }
} uart2;
} // namespace
#elif defined(MMU_SERIAL_RX_PIN)
static HardwareSerial uart2(MMU_SERIAL_RX_PIN, MMU_SERIAL_TX_PIN);
#else
// no MMU port on this build (the pins have another use): the MMU never answers
static struct {
    void begin(uint32_t) {}
    int read() { return -1; }
    size_t write(const uint8_t *, size_t n) { return n; }
} uart2;
#endif
#endif

namespace MMU2 {

void MMU2Serial::begin(uint32_t baud){
#ifdef __AVR__
    uart2_init(baud); // @@TODO we may skip the baud rate setting in case of 8bit FW ... could save some bytes...
#else
    uart2.begin(baud);
#endif
}

void MMU2Serial::close() {
    // @@TODO - probably turn off the UART
}

int MMU2Serial::read() {
#ifdef __AVR__
    return fgetc(uart2io);
#else
    return uart2.read();
#endif
}

void MMU2Serial::flush() {
    // @@TODO - clear the output buffer
}

void MMU2Serial::write(const uint8_t *buffer, size_t size) {
#ifdef __AVR__
    while(size--){
        fputc(*buffer, uart2io);
        ++buffer;
    }
#else
    uart2.write(buffer, size);
#endif
}

MMU2Serial mmu2Serial;

} // namespace MMU2
