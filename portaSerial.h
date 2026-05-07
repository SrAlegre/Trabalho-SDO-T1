#pragma once

#include <cstdint>
#include <cstring>
#include "driver/gpio.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"

// Tamanho do buffer circular de recepção
#define SERIAL_RX_BUFFER_SIZE 64

// Compensacao da latencia do esp_timer (em microsegundos).
// O esp_timer tem overhead de ~20-40 us no ESP-IDF 5.x.
// Se os bits estao sendo lidos adiantados (recebido = enviado << 1),
// AUMENTE este valor. Se estiverem atrasados, DIMINUA.
// Valores tipicos: 20 a 50 us.
#define RX_TIMER_OFFSET_US 30

class portaSerial
{
public:
    portaSerial(int tx_pin, int rx_pin, uint32_t baud_rate);
    ~portaSerial();

    // Envia um único byte
    void envia(char c);

    // Envia uma string (null-terminated)
    void envia(const char *str);

    // Bloqueia até que um byte seja recebido
    char le();

    // Retorna true se há bytes disponíveis no buffer (não bloqueante)
    bool disponivel();

private:
    // Pinos
    gpio_num_t _tx_pin;
    gpio_num_t _rx_pin;

    // Temporização
    uint32_t _baud_rate;
    uint64_t _bit_period_us;
    uint64_t _rx_start_time_us;

    // ── TX ──────────────────────────────────────────────────────────────
    esp_timer_handle_t _tx_timer;
    uint8_t _tx_byte;  // byte sendo transmitido (acesso só pelo timer, sem lock)
    int _tx_bit_index; // idem

    // Mutex: garante que apenas uma task envia por vez (envia() é reentrante)
    SemaphoreHandle_t _tx_mutex;

    // Semáforo binário: task bloqueia aqui até o timer sinalizar fim do frame
    SemaphoreHandle_t _tx_done_sem;

    static void IRAM_ATTR tx_timer_cb(void *arg);
    void tx_send_byte(uint8_t byte);

    // ── RX ──────────────────────────────────────────────────────────────
    esp_timer_handle_t _rx_timer;
    uint8_t _rx_byte; // byte em construção (acesso só pelo timer/ISR)
    int _rx_bit_index;

    // Buffer circular — head escrito pela ISR/timer; tail lido/escrito pela task
    uint8_t _rx_buf[SERIAL_RX_BUFFER_SIZE];
    volatile int _rx_head; // escrito em contexto de interrupção
    volatile int _rx_tail; // lido/escrito pela task

    // Mutex: protege leitura do tail (le() / disponivel()) contra reentrada entre tasks
    SemaphoreHandle_t _rx_mutex;

    // Semáforo de contagem: cada Give = 1 byte disponível no buffer
    SemaphoreHandle_t _rx_data_sem;

    static void IRAM_ATTR rx_timer_cb(void *arg);
    static void IRAM_ATTR rx_isr(void *arg);

    // Chamada apenas de contexto de interrupção (usa variante FromISR)
    void rx_buf_push(uint8_t byte);
    // Chamada de contexto de task (protegida por _rx_mutex externamente)
    bool rx_buf_pop(uint8_t &byte);
};
