#include "portaSerial.h"
#include "esp_log.h"

static const char *TAG = "portaSerial";

// ============================================================
//  Construtor / Destrutor
// ============================================================

portaSerial::portaSerial(int tx_pin, int rx_pin, uint32_t baud_rate)
    : _tx_pin(static_cast<gpio_num_t>(tx_pin)),
      _rx_pin(static_cast<gpio_num_t>(rx_pin)),
      _baud_rate(baud_rate),
      _bit_period_us(1'000'000ULL / baud_rate),
      _tx_timer(nullptr),
      _tx_byte(0),
      _tx_bit_index(0),
      _rx_timer(nullptr),
      _rx_byte(0),
      _rx_bit_index(0),
      _rx_head(0),
      _rx_tail(0)
{
    _tx_mutex = xSemaphoreCreateMutex();
    _tx_done_sem = xSemaphoreCreateBinary();
    _rx_mutex = xSemaphoreCreateMutex();
    _rx_data_sem = xSemaphoreCreateCounting(SERIAL_RX_BUFFER_SIZE, 0);

    gpio_config_t tx_cfg = {
        .pin_bit_mask = (1ULL << _tx_pin),
        .mode = GPIO_MODE_OUTPUT,
        .pull_up_en = GPIO_PULLUP_DISABLE,
        .pull_down_en = GPIO_PULLDOWN_DISABLE,
        .intr_type = GPIO_INTR_DISABLE,
    };
    gpio_config(&tx_cfg);
    gpio_set_level(_tx_pin, 1);

    gpio_config_t rx_cfg = {
        .pin_bit_mask = (1ULL << _rx_pin),
        .mode = GPIO_MODE_INPUT,
        .pull_up_en = GPIO_PULLUP_ENABLE,
        .pull_down_en = GPIO_PULLDOWN_DISABLE,
        .intr_type = GPIO_INTR_NEGEDGE,
    };
    gpio_config(&rx_cfg);

    esp_timer_create_args_t tx_args = {
        .callback = tx_timer_cb,
        .arg = this,
        .dispatch_method = ESP_TIMER_TASK,
        .name = "uart_tx",
    };
    esp_timer_create(&tx_args, &_tx_timer);

    esp_timer_create_args_t rx_args = {
        .callback = rx_timer_cb,
        .arg = this,
        .dispatch_method = ESP_TIMER_TASK,
        .name = "uart_rx",
    };
    esp_timer_create(&rx_args, &_rx_timer);

    gpio_install_isr_service(0);
    gpio_isr_handler_add(_rx_pin, rx_isr, this);

    ESP_LOGI(TAG, "portaSerial: TX=%d RX=%d baud=%lu period=%llu µs",
             tx_pin, rx_pin, baud_rate, _bit_period_us);
}

portaSerial::~portaSerial()
{
    gpio_isr_handler_remove(_rx_pin);
    esp_timer_stop(_tx_timer);
    esp_timer_stop(_rx_timer);
    esp_timer_delete(_tx_timer);
    esp_timer_delete(_rx_timer);
    vSemaphoreDelete(_tx_mutex);
    vSemaphoreDelete(_tx_done_sem);
    vSemaphoreDelete(_rx_mutex);
    vSemaphoreDelete(_rx_data_sem);
}

void portaSerial::envia(char c)
{
    tx_send_byte(static_cast<uint8_t>(c));
}

void portaSerial::envia(const char *str)
{
    while (*str)
    {
        tx_send_byte(static_cast<uint8_t>(*str++));
    }
}

char portaSerial::le()
{
    xSemaphoreTake(_rx_data_sem, portMAX_DELAY);
    xSemaphoreTake(_rx_mutex, portMAX_DELAY);
    uint8_t byte = 0;
    rx_buf_pop(byte);
    xSemaphoreGive(_rx_mutex);
    return static_cast<char>(byte);
}

bool portaSerial::disponivel()
{
    return uxSemaphoreGetCount(_rx_data_sem) > 0;
}

void portaSerial::tx_send_byte(uint8_t byte)
{
    xSemaphoreTake(_tx_mutex, portMAX_DELAY);
    _tx_byte = byte;
    _tx_bit_index = 1;
    gpio_set_level(_tx_pin, 0);
    esp_timer_start_periodic(_tx_timer, _bit_period_us);
    xSemaphoreTake(_tx_done_sem, portMAX_DELAY);
    xSemaphoreGive(_tx_mutex);
}

void IRAM_ATTR portaSerial::tx_timer_cb(void *arg)
{
    portaSerial *self = static_cast<portaSerial *>(arg);
    int idx = self->_tx_bit_index;

    if (idx <= 8)
    {
        int bit = (self->_tx_byte >> (idx - 1)) & 0x01;
        gpio_set_level(self->_tx_pin, bit);
        self->_tx_bit_index++;
    }
    else
    {
        gpio_set_level(self->_tx_pin, 1);
        esp_timer_stop(self->_tx_timer);
        xSemaphoreGive(self->_tx_done_sem);
    }
}

void IRAM_ATTR portaSerial::rx_isr(void *arg)
{
    portaSerial *self = static_cast<portaSerial *>(arg);
    gpio_intr_disable(self->_rx_pin);

    self->_rx_byte = 0;
    self->_rx_bit_index = 0;

    // Salva o instante da borda de descida do start bit.
    // Usaremos timestamps absolutos para agendar cada amostra,
    // evitando acumulo de erro entre disparos consecutivos.
    self->_rx_start_time_us = esp_timer_get_time();

    // Alvo da primeira amostra: meio do bit D0.
    // O start bit dura bit_period (104 us). O meio de D0 esta em
    // 1.5 * bit_period = 156 us apos a borda.
    // O esp_timer tem latencia de ~20-40 us, entao agendamos com
    // antecedencia: 156 - 30 = 126 us.
    // RX_TIMER_OFFSET_US compensa essa latencia. Ajuste se necessario.
    uint64_t target = self->_rx_start_time_us
                      + (self->_bit_period_us * 3 / 2)
                      - RX_TIMER_OFFSET_US;
    int64_t delay = (int64_t)target - (int64_t)esp_timer_get_time();
    if (delay < 10) delay = 10;
    esp_timer_start_once(self->_rx_timer, (uint64_t)delay);
}

void IRAM_ATTR portaSerial::rx_timer_cb(void *arg)
{
    portaSerial *self = static_cast<portaSerial *>(arg);
    int idx = self->_rx_bit_index;

    if (idx < 8)
    {
        // Amostra o bit no instante atual (meio do intervalo)
        int bit = gpio_get_level(self->_rx_pin);
        self->_rx_byte |= (static_cast<uint8_t>(bit) << idx);
        self->_rx_bit_index++;

        // Proximo alvo: amostra (idx+1) esta em 1.5 + (idx+1) periodos
        // desde o start, menos a latencia do timer.
        uint64_t target = self->_rx_start_time_us
                          + (uint64_t)((1.5 + (idx + 1)) * self->_bit_period_us)
                          - RX_TIMER_OFFSET_US;
        int64_t delay = (int64_t)target - (int64_t)esp_timer_get_time();
        if (delay < 10) delay = 10;
        esp_timer_start_once(self->_rx_timer, (uint64_t)delay);
    }
    else
    {
        // Todos os 8 bits coletados — salva no buffer e reabilita ISR
        self->rx_buf_push(self->_rx_byte);
        gpio_intr_enable(self->_rx_pin);
    }
}

void portaSerial::rx_buf_push(uint8_t byte)
{
    int next = (_rx_head + 1) % SERIAL_RX_BUFFER_SIZE;
    if (next != _rx_tail) {
        _rx_buf[_rx_head] = byte;
        _rx_head = next;
        xSemaphoreGive(_rx_data_sem);   // Give normal (não FromISR)
    }
    // Caso o buffer esteja cheio, descarta o byte (overrun silencioso)
}

bool portaSerial::rx_buf_pop(uint8_t &byte)
{
    if (_rx_head == _rx_tail)
        return false;
    byte = _rx_buf[_rx_tail];
    _rx_tail = (_rx_tail + 1) % SERIAL_RX_BUFFER_SIZE;
    return true;
}
