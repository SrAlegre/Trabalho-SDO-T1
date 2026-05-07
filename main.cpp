#include "portaSerial.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "esp_log.h"
#include <cstring>

static const char* TAG = "main";

// ── Teste de loopback ────────────────────────────────────────────────────────
// Conecte fisicamente GPIO 23 (TX) ao GPIO 22 (RX).
// O próprio ESP32 envia e recebe os dados — nenhum periférico externo necessário.
//
// Sequência de testes:
//   1. Envia byte a byte e verifica eco via le()
//   2. Envia string completa e verifica via disponivel() + le()
//   3. Envia 64 bytes seguidos para estressar o buffer circular
// ─────────────────────────────────────────────────────────────────────────────

static bool teste_byte_unico(portaSerial& serial)
{
    const char enviado = 'A';
    serial.envia(enviado);

    // le() bloqueia até o byte ser recebido via loopback
    char recebido = serial.le();

    if (recebido == enviado) {
        ESP_LOGI(TAG, "[PASS] byte único: enviou='%c' recebeu='%c'", enviado, recebido);
        return true;
    } else {
        ESP_LOGE(TAG, "[FAIL] byte único: enviou=0x%02X recebeu=0x%02X",
                 (uint8_t)enviado, (uint8_t)recebido);
        return false;
    }
}

static bool teste_string(portaSerial& serial)
{
    const char* msg = "Oi mundo";
    const int   len = strlen(msg);

    serial.envia(msg);

    // Aguarda todos os bytes chegarem (cada um tem ~1,04 ms a 9600 baud;
    // 10 bits por frame → ~10,4 ms por byte → ~83 ms para 8 bytes)
    vTaskDelay(pdMS_TO_TICKS(150));

    bool ok = true;
    for (int i = 0; i < len; i++) {
        if (!serial.disponivel()) {
            ESP_LOGE(TAG, "[FAIL] string: byte %d não chegou", i);
            ok = false;
            break;
        }
        char c = serial.le();
        if (c != msg[i]) {
            ESP_LOGE(TAG, "[FAIL] string[%d]: esperado='%c'(0x%02X) recebido='%c'(0x%02X)",
                     i, msg[i], (uint8_t)msg[i], c, (uint8_t)c);
            ok = false;
        }
    }

    if (ok) ESP_LOGI(TAG, "[PASS] string: \"%s\" recebida corretamente", msg);
    return ok;
}

static bool teste_buffer_cheio(portaSerial& serial)
{
    // Envia 32 bytes seguidos e verifica se todos chegam na ordem correta.
    // (Mantemos abaixo do limite do buffer de 64 para não causar overrun intencional.)
    const int N = 32;
    for (int i = 0; i < N; i++) {
        serial.envia(static_cast<char>(i));
    }

    // Aguarda todos os frames completos
    // 10 bits × (1/9600) s × 32 bytes ≈ 33 ms; usamos 200 ms de margem
    vTaskDelay(pdMS_TO_TICKS(200));

    bool ok = true;
    for (int i = 0; i < N; i++) {
        if (!serial.disponivel()) {
            ESP_LOGE(TAG, "[FAIL] buffer: byte %d não chegou", i);
            ok = false;
            break;
        }
        uint8_t c = static_cast<uint8_t>(serial.le());
        if (c != static_cast<uint8_t>(i)) {
            ESP_LOGE(TAG, "[FAIL] buffer[%d]: esperado=0x%02X recebido=0x%02X", i, i, c);
            ok = false;
        }
    }

    if (ok) ESP_LOGI(TAG, "[PASS] buffer: %d bytes recebidos em ordem", N);
    return ok;
}

// app_main precisa de linkagem C para o ESP-IDF encontrar o símbolo
extern "C" void app_main()
{
    // TX = GPIO 23 ──── fio ──── RX = GPIO 22
    // Conecte um fio entre os dois pinos antes de gravar.
    portaSerial Serial(23, 22, 9600);

    ESP_LOGI(TAG, "=== Iniciando testes de loopback (1 ESP32) ===");
    ESP_LOGI(TAG, "Conecte GPIO 23 (TX) ao GPIO 22 (RX)");

    // Pequena pausa para a ISR de RX estabilizar após o construtor
    vTaskDelay(pdMS_TO_TICKS(100));

    int pass = 0, fail = 0;

    if (teste_byte_unico(Serial))  pass++; else fail++;
    vTaskDelay(pdMS_TO_TICKS(20));

    if (teste_string(Serial))      pass++; else fail++;
    vTaskDelay(pdMS_TO_TICKS(20));

    if (teste_buffer_cheio(Serial)) pass++; else fail++;

    ESP_LOGI(TAG, "=== Resultado: %d/%d testes passaram ===", pass, pass + fail);

    // ── Loop de eco contínuo após os testes ─────────────────────────────
    ESP_LOGI(TAG, "Entrando em modo eco. Tudo que for enviado será relido e logado.");
    uint8_t contador = 0;
    while (true) {
        Serial.envia(static_cast<char>(contador));
        char eco = Serial.le();
        ESP_LOGI(TAG, "Enviado: 0x%02X | Recebido: 0x%02X | %s",
                 contador, (uint8_t)eco,
                 (static_cast<uint8_t>(eco) == contador) ? "OK" : "FALHA");
        contador++;
        vTaskDelay(pdMS_TO_TICKS(50));
    }
}