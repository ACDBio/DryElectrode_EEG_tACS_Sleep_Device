#include <SPI.h>
#include <math.h>
#include "ml_model.h" 
// #include <WiFi.h> // УДАЛЕНО по вашему требованию

// ДОБАВЛЕНО: Подключения для синтеза речи SAM
#include <ESP8266SAM_ES.h> // ДОБАВЛЕНО:
#include <AudioOutput.h>   // ДОБАВЛЕНО:
#include "reciter_en.h"    // ДОБАВЛЕНО:
#include <esp_timer.h>
// =========================================================================
//            BLE-UART МОСТ (Nordic UART Service) — ДОБАВЛЕННЫЙ БЛОК
// -------------------------------------------------------------------------
//  Как это работает:
//   * Класс BleSerial ведёт себя как Serial (printf/println/available/read).
//   * Строка "#define Serial SerialBLE" в конце блока перенаправляет ВЕСЬ
//     существующий код прошивки в BLE — сам код НЕ ИЗМЕНЁН.
//   * Всё, что прошивка печатает, дублируется и в USB Serial (для отладки).
//   * Команды принимаются и из BLE, и из USB Serial одновременно.
//   * UUID сервиса — стандартный Nordic UART Service (NUS), совпадает с
//     теми, что прошиты в Flutter-приложении.
//  Единственное изменение в остальном коде: удалён btStop() в setup().
// =========================================================================
#include <BLEDevice.h>
#include <BLEServer.h>
#include <BLEUtils.h>
#include <BLE2902.h>



#define BLE_DEVICE_NAME "ESP32S3-STIM"
//INFERENCE PARAMS
// Выбор модели: 0 = Decision Tree, 1 = Random Forest
#define USE_MODEL           1


int INFER_INTERVAL_MS  = 1000;      // Интервал инференса (мс)
int CLASS1_HOLD_MS    =  3000;    // Удержание класса 1 (мс) = n секунд
int COOLDOWN_MS = 60000;
String STIM_CMD = "mode_3__p1f50a500w0__p2f20a1000w0__aud1_beatloud40_samloud30_samvoice1_ff432.5fs44_txtПривет__led1pwm100f20__time60";
bool predstim = true;

// Кольцевой буфер ADC
float adc_buffer[WINDOW_SIZE];
int buf_head = 0;
bool buf_ready = false;
bool topred = true;
// Входной массив для модели (линеаризованный из кольцевого)
float model_input[WINDOW_SIZE];
// Тайминги
unsigned long last_sample_time = 0;
unsigned long last_infer_time = 0;
// --- Простой таймер ---
unsigned long class1_first_seen = 0;
bool class1_timing = false;
bool timer_triggered = false;

// Статистика
unsigned long total_inferences = 0;
unsigned long total_class1 = 0;
unsigned long inference_time_sum = 0;
bool action_active = false;






static const char *NUS_SERVICE_UUID = "6e400001-b5a3-f393-e0a9-e50e24dcca9e";
static const char *NUS_RX_UUID      = "6e400002-b5a3-f393-e0a9-e50e24dcca9e"; // телефон -> ESP32 (Write)
static const char *NUS_TX_UUID      = "6e400003-b5a3-f393-e0a9-e50e24dcca9e"; // ESP32 -> телефон (Notify)

class BleSerial : public Stream {
public:
    // ---------------- ИНИЦИАЛИЗАЦИЯ ----------------
    // void begin(unsigned long baud) {
    //     ::Serial.begin(baud); // USB-порт оставляем — удобно для отладки кабелем
    //     if (_bleStarted) return;
        void begin(unsigned long baud) {
            ::Serial.begin(baud); // USB-порт оставляем — удобно для отладки кабелем
    #if ARDUINO_USB_CDC_ON_BOOT
            // КРИТИЧНО: без подключённого ПК USB CDC блокирует каждый write()
            // до 100 мс (буфер полон, читать некому). Это рвало тайминг loop():
            // dt для фазы синуса прыгал в 30-100 раз -> "ёлка" вместо синусоиды.
            // 0 = не ждать вообще: буфер полон -> байты в USB просто отбрасываются.
            ::Serial.setTxTimeoutMs(0);
    #endif
            if (_bleStarted) return;


        _bleStarted = true;

        BLEDevice::init(BLE_DEVICE_NAME);
        BLEDevice::setMTU(247); // приложение запрашивает MTU 247
        BLEDevice::setPower(ESP_PWR_LVL_N12); // минимально возможная мощность

        
        _server = BLEDevice::createServer();
        _server->setCallbacks(new SrvCB(this));

        BLEService *svc = _server->createService(NUS_SERVICE_UUID);

        _txChar = svc->createCharacteristic(
            NUS_TX_UUID, BLECharacteristic::PROPERTY_NOTIFY);
        _txChar->addDescriptor(new BLE2902());

        BLECharacteristic *rxChar = svc->createCharacteristic(
            NUS_RX_UUID,
            BLECharacteristic::PROPERTY_WRITE |
            BLECharacteristic::PROPERTY_WRITE_NR);
        rxChar->setCallbacks(new RxCB(this));

        svc->start();

        BLEAdvertising *adv = BLEDevice::getAdvertising();
        adv->addServiceUUID(NUS_SERVICE_UUID);
        adv->setScanResponse(true);
        BLEDevice::startAdvertising();

        // Фоновая задача FreeRTOS: сливает TX-буфер в BLE-notify.
        // Благодаря ей loop() НИКОГДА не блокируется отправкой BLE.
        xTaskCreatePinnedToCore(txTaskThunk, "bleTx", 4096, this, 1, nullptr, 0);
    }

    // ---------------- Stream / Print API (как у Serial) ----------------
    int available() override {
        return _rxCount() + ::Serial.available();
    }

    int read() override {
        int b = _rxPop();
        if (b >= 0) return b;
        return ::Serial.read();
    }

    int peek() override {
        portENTER_CRITICAL(&_mux);
        int b = (_rxHead == _rxTail) ? -1 : _rxBuf[_rxTail];
        portEXIT_CRITICAL(&_mux);
        if (b >= 0) return b;
        return ::Serial.peek();
    }

    void flush() override { ::Serial.flush(); }

    size_t write(uint8_t b) override { return write(&b, 1); }

    size_t write(const uint8_t *data, size_t len) override {
        ::Serial.write(data, len); // дубль в USB для отладки

        if (!_connected) { _lineLen = 0; return len; } // телефона нет — не копим

        // ПОСТРОЧНАЯ АТОМАРНОСТЬ: printf/println могут писать одну строку
        // несколькими вызовами write (println пишет текст и "\r\n" отдельно!).
        // Поэтому копим байты в построчный буфер и кладём в TX-кольцо ТОЛЬКО
        // ЗАКОНЧЕННЫЕ строки (до '\n' включительно) — целиком или никак.
        // Если радио не успевает — теряется ЦЕЛАЯ строка, и приложение
        // никогда не получит рваный кусок телеметрии.
        for (size_t i = 0; i < len; i++) {
            uint8_t b = data[i];
            if (_lineLen < BLE_LINE_MAX) _lineBuf[_lineLen++] = b;
            if (b == '\n') {
                _lineBuf[_lineLen - 1] = '\n'; // гарантируем терминатор
                _enqueueLine(_lineBuf, _lineLen);
                _lineLen = 0;
            }
        }
        return len;
    }

private:
    // Размеры буферов — СТЕПЕНИ ДВОЙКИ (для быстрой маски вместо %).
    static const size_t TX_SIZE = 8192;
    static const size_t RX_SIZE = 512;
    static const size_t BLE_LINE_MAX = 512; // макс. длина одной строки

    uint8_t _txBuf[TX_SIZE];
    volatile size_t _txHead = 0, _txTail = 0;

    uint8_t _lineBuf[BLE_LINE_MAX]; // построчный накопитель для атомарной укладки
    size_t _lineLen = 0;

    // Кладёт законченную строку в TX-кольцо целиком (или отбрасывает целиком).
    void _enqueueLine(const uint8_t *d, size_t n) {
        portENTER_CRITICAL(&_mux);
        size_t used = (_txHead - _txTail) & (TX_SIZE - 1);
        size_t freeSpace = TX_SIZE - 1 - used;
        if (freeSpace >= n) {
            for (size_t i = 0; i < n; i++) {
                _txBuf[_txHead] = d[i];
                _txHead = (_txHead + 1) & (TX_SIZE - 1);
            }
        }
        portEXIT_CRITICAL(&_mux);
    }

    uint8_t _rxBuf[RX_SIZE];
    volatile size_t _rxHead = 0, _rxTail = 0;

    portMUX_TYPE _mux = portMUX_INITIALIZER_UNLOCKED;
    volatile bool _connected = false;
    bool _bleStarted = false;

    BLEServer *_server = nullptr;
    BLECharacteristic *_txChar = nullptr;

    // ---------------- RX-кольцо ----------------
    void _rxPush(uint8_t b) {
        portENTER_CRITICAL(&_mux);
        size_t next = (_rxHead + 1) & (RX_SIZE - 1);
        if (next != _rxTail) { // если переполнено — байт теряем
            _rxBuf[_rxHead] = b;
            _rxHead = next;
        }
        portEXIT_CRITICAL(&_mux);
    }

    int _rxPop() {
        portENTER_CRITICAL(&_mux);
        int b = -1;
        if (_rxHead != _rxTail) {
            b = _rxBuf[_rxTail];
            _rxTail = (_rxTail + 1) & (RX_SIZE - 1);
        }
        portEXIT_CRITICAL(&_mux);
        return b;
    }

    size_t _rxCount() {
        portENTER_CRITICAL(&_mux);
        size_t n = (_rxHead - _rxTail) & (RX_SIZE - 1);
        portEXIT_CRITICAL(&_mux);
        return n;
    }

    // ---------------- Колбэки BLE ----------------
    class SrvCB : public BLEServerCallbacks {
    public:
        SrvCB(BleSerial *p) : _p(p) {}
        void onConnect(BLEServer *s) override { _p->_connected = true; }
        void onDisconnect(BLEServer *s) override {
            _p->_connected = false;
            // Чистим TX — после переподключения не шлём устаревшие данные.
            portENTER_CRITICAL(&_p->_mux);
            _p->_txHead = _p->_txTail = 0;
            portEXIT_CRITICAL(&_p->_mux);
            s->startAdvertising(); // снова видимы: приложение переподключится само
        }
    private:
        BleSerial *_p;
    };

    class RxCB : public BLECharacteristicCallbacks {
    public:
        RxCB(BleSerial *p) : _p(p) {}
        void onWrite(BLECharacteristic *c) override {
            // getValue() возвращает std::string (core 2.x) или String (core 3.x)
            // — auto работает с обоими вариантами.
            auto v = c->getValue();
            for (size_t i = 0; i < v.length(); i++) {
                _p->_rxPush((uint8_t)v[i]);
            }
        }
    private:
        BleSerial *_p;
    };

    // ---------------- Задача отправки ----------------
    static void txTaskThunk(void *arg) { ((BleSerial *)arg)->txTask(); }

    void txTask() {
        uint8_t chunk[180]; // < MTU(247)-3, безопасный размер notify
        for (;;) {
            if (_connected && _txChar != nullptr) {
                size_t n = 0;
                portENTER_CRITICAL(&_mux);
                while (n < sizeof(chunk) && _txTail != _txHead) {
                    chunk[n++] = _txBuf[_txTail];
                    _txTail = (_txTail + 1) & (TX_SIZE - 1);
                }
                portEXIT_CRITICAL(&_mux);

                if (n > 0) {
                    _txChar->setValue(chunk, n);
                    _txChar->notify();
                    vTaskDelay(pdMS_TO_TICKS(5)); // пауза, чтобы не душить BLE-стек
                    continue; // сразу проверяем, не накопилось ли ещё
                }
            }
            vTaskDelay(pdMS_TO_TICKS(10));
        }
    }
};

BleSerial SerialBLE;

// Весь дальнейший код прошивки автоматически работает через BLE:
#define Serial SerialBLE
// =========================================================================
//                    КОНЕЦ ДОБАВЛЕННОГО БЛОКА BLE
// =========================================================================

// ===== Пины =====
#define PIN_CS 9
#define PIN_START 14
#define MOSI_PIN 11
#define SCK_PIN 13
#define PIN_DRDY 10
#define MISO_PIN 12
#define PIN_RESET 8

// --- INA / DRV: КАНАЛ 1 ---
#define CH1_PIN_DRV_IN1 16      // IN1
#define CH1_PIN_DRV_IN2 17      // IN2
#define CH1_PIN_ISENSE  4       // Выход INA с шунта

// --- INA / DRV: КАНАЛ 2 ---
#define CH2_PIN_DRV_IN1 15      // IN1
#define CH2_PIN_DRV_IN2 21      // IN2
#define CH2_PIN_ISENSE  5       // Выход INA с шунта

#define PWM_FREQ 20000
#define PWM_RES 8

struct LedParams {
  int freq = -1; // -1: constant, >0: pulse freq (Hz)
  int pwm = 0;   // 0-255
  unsigned long durationSec = 0; // можно оставить, если потом понадобится
};

const int ledPin = 15;
const int ledPwmChannel = 0;
const int pwmFreq = 1000;
const int pwmResolution = 8;

LedParams g_ledParams;
bool g_ledActive = false;

//RELAY
const uint8_t relayPins[4] = {6, 1, 7, 2}; 
const uint8_t RELAY_ON  = HIGH;
const uint8_t RELAY_OFF = LOW;
const unsigned long SWITCH_DELAY_MS = 100;
struct SwitchingMode {
    char command;            
    bool relayState[4];      
    uint8_t outputForInput[4]; 
    const char* description; 
};

const SwitchingMode modes[] = {
    { '0', {false, false, false, false}, {3, 4, 1, 2}, "Все реле выключены" },
    { '1', {true, false, true, false},   {1, 4, 3, 2}, "Переключена пара входов 1 и 3" },
    { '2', {false, true, false, true},   {3, 2, 1, 4}, "Переключена пара входов 2 и 4" },
    { '3', {true, true, true, true},     {1, 2, 3, 4}, "Все входы подключены к одноименным выходам" }
};
const uint8_t MODE_COUNT = sizeof(modes) / sizeof(modes[0]);
int8_t currentModeIndex = -1;

// ---------------------------------------------------------------
//AUDIO
#define KCX_RX 42  // ESP RX <- KCX TX
#define KCX_TX 40  // ESP TX -> KCX RX

#define PIN_L 41   // Левый канал
#define PIN_R 39   // Правый канал

// Убираем const, чтобы можно было менять на лету
float freqL = 432.0; 
float freqR = 440.0; 
volatile bool g_sam_is_speaking = false; 
// Флаг работы генератора звука (по умолчанию выключен)
bool audioEnabled = false; 
HardwareSerial KcxSerial(2); // Создаем безопасный порт UART2 для аудио


// ДОБАВЛЕНО: Глобальные переменные для SAM и бинауральных ритмов
int g_sam_loud = 30; // ДОБАВЛЕНО: 
int g_beat_loud = 0; // ДОБАВЛЕНО: 
ESP8266SAM_ES::SAMVoice gVoice = ESP8266SAM_ES::VOICE_SAM; // ДОБАВЛЕНО: 
String g_pending_sam_text = ""; // ДОБАВЛЕНО: 
uint32_t g_global_stop_time_ms = 0; // ДОБАВЛЕНО: Таймер отключения
float volumeFactor = 0.5; // Оставлено из оригинального кода (хоть и замещено)

// ===== Команды =====
#define CMD_RESET 0x06
#define CMD_START1 0x08
#define CMD_STOP1 0x0A
#define CMD_RDATA1 0x12
#define CMD_RREG 0x20
#define CMD_WREG 0x40
// ===== Регистры =====
#define REG_ID 0x00
#define REG_POWER 0x01
#define REG_INTERFACE 0x02
#define REG_MODE0 0x03
#define REG_MODE1 0x04
#define REG_MODE2 0x05
#define REG_INPMUX 0x06
#define REG_REFMUX 0x0F
// // ===== PGA =====
// #define PGA_1 (0 << 4)
// #define PGA_2 (1 << 4)
// #define PGA_4 (2 << 4)
// #define PGA_8 (3 << 4)
// #define PGA_16 (4 << 4)
// #define PGA_32 (5 << 4)
// #define PGA_BYPASS 0x80
// #define PGA_CUR (3 << 4)
// // ===== Data rate =====
// #define DR_2_5 0x00
// #define DR_5 0x01
// #define DR_10 0x02
// #define DR_16_6 0x03
// #define DR_20 0x04
// #define DR_50 0x05
// #define DR_60 0x06
// #define DR_100 0x07
// #define DR_400 0x08
// #define DR_1200 0x09
// #define DR_2400 0x0A
// #define DR_4800 0x0B
// #define DR_7200 0x0C
// #define DR_14400 0x0D
// #define DR_19200 0x0E
// #define DR_38400 0x0F
// // ===== Filters =====
// #define FILTER_SINC1 (0 << 5)
// #define FILTER_FIR (4 << 5)
// #define FILTER_SINC2 (1 << 5)
// #define FILTER_SINC3 (2 << 5)
// #define FILTER_SINC4 (3 << 5)
// // ===== INPMUX =====
// #define MUX(p,n) (((p) << 4) | (n))
// #define INPMUX_AIN2_AIN3 MUX(0x2, 0x3)
// #define INPMUX_AIN0_AIN3 MUX(0x0, 0x3)
// #define INPMUX_AIN2_AIN4 MUX(0x2, 0x4)
// #define INPMUX_AIN0_AIN2 MUX(0x0, 0x2)
// #define INPMUX_CUR MUX(0x4, 0x6)


// ===== PGA =====
#define PGA_1        (0 << 4)
#define PGA_2        (1 << 4)
#define PGA_4        (2 << 4)
#define PGA_8        (3 << 4)
#define PGA_16       (4 << 4)
#define PGA_32       (5 << 4)
#define PGA_BYPASS   0x80
#define PGA_CUR      (3 << 4)

// ===== Data rate =====
#define DR_2_5     0x00
#define DR_5       0x01
#define DR_10      0x02
#define DR_16_6    0x03
#define DR_20      0x04
#define DR_50      0x05
#define DR_60      0x06
#define DR_100     0x07
#define DR_400     0x08
#define DR_1200    0x09
#define DR_2400    0x0A
#define DR_4800    0x0B
#define DR_7200    0x0C
#define DR_14400   0x0D
#define DR_19200   0x0E
#define DR_38400   0x0F

// ===== Filters =====
#define FILTER_SINC1  (0 << 5)
#define FILTER_FIR    (4 << 5)
#define FILTER_SINC2  (1 << 5)
#define FILTER_SINC3  (2 << 5)
#define FILTER_SINC4  (3 << 5)

// ===== INPMUX =====
#define MUX(p, n)           (((p) << 4) | (n))
#define INPMUX_AIN0_AIN2    MUX(0x0, 0x2)
#define INPMUX_AIN0_AIN4    MUX(0x0, 0x4)
#define INPMUX_AIN0_AIN6    MUX(0x0, 0x6)
#define INPMUX_AIN2_AIN4    MUX(0x2, 0x4)
#define INPMUX_AIN2_AIN6    MUX(0x2, 0x6)
#define INPMUX_AIN4_AIN6    MUX(0x4, 0x6)


// ===== текущие настройки ADC =====
static uint8_t adc_pga    = PGA_16;
static uint8_t adc_dr     = DR_100;
static uint8_t adc_filter = FILTER_SINC1;
static uint8_t adc_mux    = INPMUX_AIN4_AIN6;


















//4-6 SINC1 DR 20 OK EOG
// ===== Тест / Стимуляция =====
#define TEST_ENABLED 1
static bool g_log_enabled = true;
static bool g_adc_ok = false;
// ===== ЗАЩИТЫ =====
#define HARD_CURRENT_LIMIT_MA       5.0f
#define NO_CURRENT_THRESHOLD_MA     0.05f
#define NO_CURRENT_TIMEOUT_MS       50
#define MAX_DUTY_WHEN_NO_CURRENT    100
#define FAULT_COOLDOWN_MS           500

enum StimWaveForm { WAVE_SINE, WAVE_SQUARE, WAVE_TRIANGLE };

// --- ПАРАМЕТРЫ СТИМУЛЯЦИИ: КАНАЛ 1 ---
static float        g_ch1_freq_hz      = 5.0f;   // Частота, Гц
static float        g_ch1_amplitude_ua = 1000.0f;  // Амплитуда, мкА
static StimWaveForm g_ch1_form         = WAVE_SINE;

// --- ПАРАМЕТРЫ СТИМУЛЯЦИИ: КАНАЛ 2 (могут отличаться!) ---
static float        g_ch2_freq_hz      = 20.0f;   // Частота, Гц
static float        g_ch2_amplitude_ua = 1000.0f;  // Амплитуда, мкА
static StimWaveForm g_ch2_form         = WAVE_SINE;
float raw = 0;
// --- НАСТРОЙКИ ТОКА (общие для обоих каналов) ---
#define ISENSE_SHUNT_OHMS   10.0f
#define ISENSE_INA_GAIN     20.0f
#define INA_REF_MV          1650.0f

#define V_BAT               4.8f
#define V_OUT               30.0f
#define DCDC_EFFICIENCY     0.85f

#define STIM_MAX_DUTY       245
#define ISENSE_CAL_SAMPLES  64

#define DEADZONE_MA 0.02f

float g_pga_gain = 32.0f;
SPIClass spi(HSPI);
uint32_t g_test_start_ms = 0;
uint8_t g_test_mode = 255;

// ===== Состояния калибровки =====
enum CalState {
    CAL_IDLE,
    CAL_BASELINE,
    CAL_WAIT_RES,
    CAL_KNOWN_RES,
    CAL_DONE
};

// ---------- параметры калибровки/проверки ----------
#define CAL_CURRENT_UA        500.0f
#define CHECK_TOLERANCE_PCT   10.0f
#define CHECK_DURATION_MS     2000

#define CURRENT_CALIBRATION 1.0f

// ===== Параметры feedforward / PI =====
#define LOAD_R_OHMS_NOMINAL 100000.0f
#define STIM_KP 8.0f
#define STIM_KI 0.5f
#define STIM_INTEGRAL_MAX 245.0f
#define STIM_INTEGRAL_MIN -245.0f

#define ISENSE_OVERSAMPLE 16

// =========================================================================
//                СТРУКТУРА КАНАЛА СТИМУЛЯЦИИ
// =========================================================================
struct StimChannel {
    // --- пины ---
    uint8_t pin_in1;
    uint8_t pin_in2;
    uint8_t pin_isense;
    const char *name;

    // --- параметры волны (свои у каждого канала) ---
    float freq_hz;
    float target_amplitude_ua;
    StimWaveForm form;

    // --- состояние петли ---
    float stim_phase;
    float integral;
    uint32_t low_current_count;
    uint32_t fault_until_ms;
    bool open_load_suspected;
    float prev_target_mA;

    // --- калибровка нуля INA ---
    float isense_zero_mv;

    // --- бэйзлайн ---
    float baseline_currents[5];
    int   last_duty;
    float baseline_current_mA;
    bool  baseline_ready;

    // --- состояние калибровки ---
    CalState cal_state;
    float cal_known_R;
    bool  check_active;
    float check_R;

    double   cal_current_sum;
    double   cal_duty_sum;
    uint32_t cal_count;

    bool  cal_valid;
    float saved_amplitude_ua;

    // --- проверка ---
    uint32_t check_t0;
    double   check_current_sum;
    double   check_duty_sum;
    uint32_t check_count;

    // --- логи ---
    volatile float log_target_mA;
    volatile float log_measured_mA;
    volatile float log_shunt_mv;
    volatile int   log_duty;
    volatile float measured_current_mA;
};

int g_baseline_duties[5] = {0, 60, 120, 180, 240};  // общая сетка ШИМ

static StimChannel g_ch[2];
static StimChannel *g_active_cal_ch = &g_ch[0];  // канал, выбранный для калибровки (s1/s2)

// =========================================================================
// ДОБАВЛЕНО: ФУНКЦИИ И КЛАССЫ АУДИО (РАСПОЛОЖЕНЫ ЗДЕСЬ ВО ИЗБЕЖАНИЕ ОШИБОК IDE)
// =========================================================================
#define AUD_PWM_HZ   25000 
#define AUD_PWM_BITS 10    
#define AUD_PWM_MAX  ((1 << AUD_PWM_BITS) - 1) 
static const float PI2 = 6.28318530718f; 

void ledcOut(int l, int r) {
  if (l < 0) l = 0; if (l > AUD_PWM_MAX) l = AUD_PWM_MAX;
  if (r < 0) r = 0; if (r > AUD_PWM_MAX) r = AUD_PWM_MAX;
#if ESP_ARDUINO_VERSION_MAJOR >= 3
  ledcWrite(PIN_L, (uint32_t)l);
  ledcWrite(PIN_R, (uint32_t)r);
#else
  ledcWrite(1, (uint32_t)l); 
  ledcWrite(2, (uint32_t)r);
#endif
}

void mixWrite(int speech10) {
  if (!audioEnabled) { ledcOut(0, 0); return; }
  int mid = AUD_PWM_MAX / 2;
  int sp = ((speech10 - mid) * g_sam_loud) / 100;
  int bL = 0, bR = 0;
  if (g_beat_loud > 0) {
    float t = micros() / 1000000.0f;
    float a = (mid * g_beat_loud) / 100.0f;
    bL = (int)(sinf(PI2 * freqL * t) * a);
    bR = (int)(sinf(PI2 * freqR * t) * a);
  }
  ledcOut(mid + sp + bL, mid + sp + bR);
}

class AudioOutputLEDC : public AudioOutput {
public:
  bool begin() override {
    hertz = 22050; channels = 1; SetGain(1.0f);
#if ESP_ARDUINO_VERSION_MAJOR >= 3
    ledcAttach(PIN_L, AUD_PWM_HZ, AUD_PWM_BITS); ledcAttach(PIN_R, AUD_PWM_HZ, AUD_PWM_BITS);
#else
    ledcSetup(1, AUD_PWM_HZ, AUD_PWM_BITS); ledcSetup(2, AUD_PWM_HZ, AUD_PWM_BITS);
    ledcAttachPin(PIN_L, 1); ledcAttachPin(PIN_R, 2);
#endif
    mixWrite(AUD_PWM_MAX / 2); nextUs = micros(); return true;
  }
  bool ConsumeSample(int16_t sample[2]) override {
    int speech = ((int)sample[0] + 32768) >> (16 - AUD_PWM_BITS);
    mixWrite(speech); nextUs += 45; int32_t d;
    while ((d = (int32_t)(nextUs - micros())) > 0) { if (d > 200) delayMicroseconds(d - 50); }
    if ((int32_t)(micros() - nextUs) > 2000) nextUs = micros();
    return true;
  }
  bool stop() override { mixWrite(AUD_PWM_MAX / 2); return true; }
private:
  uint32_t nextUs = 0;
};
AudioOutputLEDC *audioOut; 

void addPh(String &ph, const char *p) { if (ph.length()) ph += ' '; ph += p; }
bool isRuVowel(uint16_t u) {
  switch (u) {
    case 0x410: case 0x430: case 0x415: case 0x435: case 0x401: case 0x451: case 0x418: case 0x438:
    case 0x41E: case 0x43E: case 0x423: case 0x443: case 0x42B: case 0x44B: case 0x42D: case 0x44D:
    case 0x42E: case 0x44E: case 0x42F: case 0x44F: return true;
  } return false;
}
void ruLetter(String &ph, uint16_t u, uint16_t prev) {
  bool start = (prev == 0 || prev == ' ' || isRuVowel(prev) || prev == 0x42C || prev == 0x44C || prev == 0x42A || prev == 0x44A);
  switch (u) {
    case 0x410: case 0x430: addPh(ph, "AA4"); break; case 0x411: case 0x431: addPh(ph, "B"); break;
    case 0x412: case 0x432: addPh(ph, "V"); break; case 0x413: case 0x433: addPh(ph, "G"); break;
    case 0x414: case 0x434: addPh(ph, "D"); break; case 0x415: case 0x435: addPh(ph, start ? "Y EH4" : "EH4"); break;
    case 0x401: case 0x451: addPh(ph, "Y OW4"); break; case 0x416: case 0x436: addPh(ph, "ZH"); break;
    case 0x417: case 0x437: addPh(ph, "Z"); break; case 0x418: case 0x438: addPh(ph, "IY4"); break;
    case 0x419: case 0x439: addPh(ph, "Y"); break; case 0x41A: case 0x43A: addPh(ph, "K"); break;
    case 0x41B: case 0x43B: addPh(ph, "L"); break; case 0x41C: case 0x43C: addPh(ph, "M"); break;
    case 0x41D: case 0x43D: addPh(ph, "N"); break; case 0x41E: case 0x43E: addPh(ph, "AO4"); break;
    case 0x41F: case 0x43F: addPh(ph, "P"); break; case 0x420: case 0x440: addPh(ph, "R"); break;
    case 0x421: case 0x441: addPh(ph, "S"); break; case 0x422: case 0x442: addPh(ph, "T"); break;
    case 0x423: case 0x443: addPh(ph, "UW4"); break; case 0x424: case 0x444: addPh(ph, "F"); break;
    case 0x425: case 0x445: addPh(ph, "HH"); break; case 0x426: case 0x446: addPh(ph, "T S"); break;
    case 0x427: case 0x447: addPh(ph, "CH"); break; case 0x428: case 0x448: addPh(ph, "SH"); break;
    case 0x429: case 0x449: addPh(ph, "SH CH"); break; case 0x42A: case 0x44A: break;
    case 0x42B: case 0x44B: addPh(ph, "IH4"); break; case 0x42C: case 0x44C: break;
    case 0x42D: case 0x44D: addPh(ph, "EH4"); break; case 0x42E: case 0x44E: addPh(ph, "Y UW4"); break;
    case 0x42F: case 0x44F: addPh(ph, "Y AA4"); break;
  }
}
bool englishWordToPh(const String &word, String &ph) {
  char buf[256]; memset(buf, 0, sizeof(buf)); size_t j = 0;
  for (size_t i = 0; i < word.length() && j + 2 < sizeof(buf); i++) { buf[j++] = (char)toupper((int)word[i]); }
  buf[j++] = '['; buf[j] = 0;
  if (!EnglishToPhonemes(buf)) return false;
  for (int i = 0; buf[i]; i++) { if ((uint8_t)buf[i] == 155 || buf[i] == '[') { buf[i] = 0; break; } }
  if (ph.length()) ph += ' '; ph += buf; return true;
}
bool textToPhonemes(const String &in, String &ph) {
  ph = ""; String latinWord; uint16_t prev = ' ';
  auto flushLatin = [&]() -> bool {
    if (!latinWord.length()) return true; bool ok = englishWordToPh(latinWord, ph); latinWord = ""; return ok;
  };
  for (int i = 0; i < (int)in.length();) {
    uint8_t c = (uint8_t)in[i];
    if (c < 0x80) {
      if (isAlpha(c)) { latinWord += (char)c; prev = c; i++; continue; }
      if (!flushLatin()) return false;
      if (c == ' ' || c == '\t') addPh(ph, " "); else if (c == '.' || c == ',' || c == '!' || c == '?') addPh(ph, ".");
      prev = (c == ' ') ? ' ' : c; i++; continue;
    }
    if ((c & 0xE0) == 0xC0 && i + 1 < (int)in.length()) {
      if (!flushLatin()) return false;
      uint16_t u = ((c & 0x1F) << 6) | ((uint8_t)in[i + 1] & 0x3F);
      ruLetter(ph, u, prev); prev = u; i += 2; continue;
    } i++;
  } return flushLatin();
}
// void samSpeakTask(void *pvParameters) {
//   String ph;
//   if (textToPhonemes(g_pending_sam_text, ph)) {
//       char buf[512]; ph.toCharArray(buf, sizeof(buf));
//       ESP8266SAM_ES *sam = new ESP8266SAM_ES();
//       sam->SetVoice(gVoice); sam->SetPhonetic(true); sam->Say(audioOut, buf); delete sam;
//   }
//   audioOut->stop(); g_pending_sam_text = ""; vTaskDelete(NULL); 
// }

void samSpeakTask(void *pvParameters) {
  g_sam_is_speaking = true; // Отключаем фоновый бинаурал, пока говорит SAM

  String ph;
  if (textToPhonemes(g_pending_sam_text, ph)) {
      char buf[512]; ph.toCharArray(buf, sizeof(buf));
      ESP8266SAM_ES *sam = new ESP8266SAM_ES();
      sam->SetVoice(gVoice); sam->SetPhonetic(true); sam->Say(audioOut, buf); delete sam;
  }
  audioOut->stop(); 
  g_pending_sam_text = ""; 
  
  g_sam_is_speaking = false; // Речь закончена, возвращаем бинаурал
  vTaskDelete(NULL); 
}
// ДОБАВЛЕНО: Обработчик аппаратного таймера
void audio_timer_callback(void* arg) {
    // Генерируем бинаурал строго по таймеру, только если аудио включено и SAM молчит
    if (audioEnabled && !g_sam_is_speaking) {
        mixWrite(AUD_PWM_MAX / 2);
    }
}




bool applyMode(uint8_t modeIndex); // ДОБАВЛЕНО: Объявление для парсера

void processUnifiedBlock(String b) {
    if (b.startsWith("mode_")) { int m = b.substring(5).toInt(); applyMode(m); } 
    else if (b.startsWith("p1") || b.startsWith("p2")) {
        int chIdx = (b.charAt(1) == '1') ? 0 : 1;
        int idxF = b.indexOf('f'); int idxA = b.indexOf('a'); int idxW = b.indexOf('w');
        if (idxF != -1) { int endF = (idxA != -1) ? idxA : (idxW != -1 ? idxW : b.length()); g_ch[chIdx].freq_hz = b.substring(idxF+1, endF).toFloat(); }
        if (idxA != -1) { int endA = (idxW != -1) ? idxW : b.length(); g_ch[chIdx].target_amplitude_ua = b.substring(idxA+1, endA).toFloat(); }
        if (idxW != -1) {
            int w = b.substring(idxW+1).toInt();
            if (w == 0) g_ch[chIdx].form = WAVE_SINE; else if (w == 1) g_ch[chIdx].form = WAVE_SQUARE; else if (w == 2) g_ch[chIdx].form = WAVE_TRIANGLE;
        }
    } 
    else if (b.startsWith("aud1")) {
        audioEnabled = true;
        int idxBeat = b.indexOf("beatloud"); int idxSam = b.indexOf("samloud"); int idxVoice = b.indexOf("samvoice");
        int idxFf = b.indexOf("ff"); int idxFs = b.indexOf("fs"); int idxTxt = b.indexOf("txt");
        if (idxBeat != -1) g_beat_loud = b.substring(idxBeat+8).toInt(); 
        if (idxSam != -1) g_sam_loud = b.substring(idxSam+7).toInt();
        if (idxVoice != -1) {
            int v = b.substring(idxVoice+8).toInt();
            if(v==0) gVoice = ESP8266SAM_ES::VOICE_SAM; else if(v==1) gVoice = ESP8266SAM_ES::VOICE_ELF;
            else if(v==2) gVoice = ESP8266SAM_ES::VOICE_ROBOT; else if(v==3) gVoice = ESP8266SAM_ES::VOICE_STUFFY;
            else if(v==4) gVoice = ESP8266SAM_ES::VOICE_OLDLADY; else if(v==5) gVoice = ESP8266SAM_ES::VOICE_ET;
        }
        if (idxFf != -1) freqL = b.substring(idxFf+2).toFloat();
        if (idxFs != -1) freqR = b.substring(idxFs+2).toFloat();
        if (idxTxt != -1) {
            g_pending_sam_text = b.substring(idxTxt+3);
           // xTaskCreatePinnedToCore(samSpeakTask, "samSpeak", 8192, NULL, 1, NULL, 0);
           xTaskCreatePinnedToCore(samSpeakTask, "samSpeak", 8192, NULL, 1, NULL, 1); // Core 1
        }
    } 
    else if (b.startsWith("aud0")) { audioEnabled = false; }
    else if (b.startsWith("led1")) {
        g_ledActive = true; int idxPwm = b.indexOf("pwm"); int idxF = b.indexOf('f', idxPwm > -1 ? idxPwm+3 : 4);
        if (idxPwm != -1) { int endPwm = (idxF != -1) ? idxF : b.length(); g_ledParams.pwm = b.substring(idxPwm+3, endPwm).toInt(); }
        if (idxF != -1) g_ledParams.freq = b.substring(idxF+1).toInt();
    }
    else if (b.startsWith("led0")) { g_ledActive = false; g_ledParams.pwm = 0; }
    else if (b.startsWith("time")) {
        int t = b.substring(4).toInt();
        if (t > 0) g_global_stop_time_ms = millis() + (t * 1000); else g_global_stop_time_ms = 0;
    }
}
void parseUnifiedCommand(String cmd) {
    int startIdx = 0;
    while(startIdx < cmd.length()) {
        int endIdx = cmd.indexOf("__", startIdx);
        if (endIdx == -1) endIdx = cmd.length();
        String block = cmd.substring(startIdx, endIdx);
        processUnifiedBlock(block);
        startIdx = endIdx + 2;
    }
    Serial.println(">>> Unified command applied!");
}
// =========================================================================

void initChannelStruct(StimChannel &ch, uint8_t in1, uint8_t in2, uint8_t isense,
                       const char *name, float freq, float amp_ua, StimWaveForm form) {
    ch.pin_in1 = in1;
    ch.pin_in2 = in2;
    ch.pin_isense = isense;
    ch.name = name;
    ch.freq_hz = freq;
    ch.target_amplitude_ua = amp_ua;
    ch.form = form;
    ch.stim_phase = 0.0f;
    ch.integral = 0.0f;
    ch.low_current_count = 0;
    ch.fault_until_ms = 0;
    ch.open_load_suspected = false;
    ch.prev_target_mA = 0.0f;
    ch.isense_zero_mv = 1650.0f;
    for (int i = 0; i < 5; i++) ch.baseline_currents[i] = 0.0f;
    ch.last_duty = 0;
    ch.baseline_current_mA = 0.0f;
    ch.baseline_ready = false;
    ch.cal_state = CAL_IDLE;
    ch.cal_known_R = 0.0f;
    ch.check_active = false;
    ch.check_R = 0.0f;
    ch.cal_current_sum = 0.0;
    ch.cal_duty_sum = 0.0;
    ch.cal_count = 0;
    ch.cal_valid = false;
    ch.saved_amplitude_ua = 0.0f;
    ch.check_t0 = 0;
    ch.check_current_sum = 0.0;
    ch.check_duty_sum = 0.0;
    ch.check_count = 0;
    ch.log_target_mA = 0.0f;
    ch.log_measured_mA = 0.0f;
    ch.log_shunt_mv = 0.0f;
    ch.log_duty = 0;
    ch.measured_current_mA = 0.0f;
}

// ===== Усреднённое чтение ISENSE (антиалиасинг PWM) =====
float readIsenseAvg_mV(StimChannel &ch) {
    uint32_t sum = 0;
    for (int i = 0; i < ISENSE_OVERSAMPLE; i++) {
        sum += analogReadMilliVolts(ch.pin_isense);
    }
    return (float)sum / ISENSE_OVERSAMPLE;
}

float calculateStimCurrent_mA(StimChannel &ch, float ina_mv) {
    float delta_mv = fabsf(ina_mv - ch.isense_zero_mv);
    if (delta_mv < 1.0f) delta_mv = 0.0f;

    float i_bat_mA = delta_mv / (ISENSE_SHUNT_OHMS * ISENSE_INA_GAIN);
    float i_stim_mA = i_bat_mA * (V_BAT / V_OUT) * DCDC_EFFICIENCY * CURRENT_CALIBRATION;

    return i_stim_mA;
}

// ===== Калибровка нуля INA =====
void calibrateIsense(StimChannel &ch) {
    ledcWrite(ch.pin_in1, 0);
    ledcWrite(ch.pin_in2, 0);
    delay(500);  // дать DCDC уйти в холостой ход

    double sum = 0;
    const int N = 512;
    for (int i = 0; i < N; i++) {
        sum += analogReadMilliVolts(ch.pin_isense);
        delay(2);
    }
    ch.isense_zero_mv = (float)(sum / N);
    Serial.printf(">>> [%s] ISENSE zero = %.2f mV\n", ch.name, ch.isense_zero_mv);
}

// =========================================================
void writeReg(uint8_t reg, uint8_t val) {
    spi.beginTransaction(SPISettings(1000000, MSBFIRST, SPI_MODE1));
    digitalWrite(PIN_CS, LOW);
    delayMicroseconds(5);
    spi.transfer(CMD_WREG | reg);
    spi.transfer(0x00);
    spi.transfer(val);
    delayMicroseconds(5);
    digitalWrite(PIN_CS, HIGH);
    spi.endTransaction();
    delay(2);
}
uint8_t readReg(uint8_t reg) {
    spi.beginTransaction(SPISettings(1000000, MSBFIRST, SPI_MODE1));
    digitalWrite(PIN_CS, LOW);
    delayMicroseconds(5);
    spi.transfer(CMD_RREG | reg);
    spi.transfer(0x00);
    uint8_t v = spi.transfer(0x00);
    delayMicroseconds(5);
    digitalWrite(PIN_CS, HIGH);
    spi.endTransaction();
    return v;
}
void sendCmd(uint8_t cmd) {
    spi.beginTransaction(SPISettings(1000000, MSBFIRST, SPI_MODE1));
    digitalWrite(PIN_CS, LOW);
    delayMicroseconds(5);
    spi.transfer(cmd);
    delayMicroseconds(5);
    digitalWrite(PIN_CS, HIGH);
    spi.endTransaction();
}
int32_t readData(uint8_t *statusOut) {
    spi.beginTransaction(SPISettings(1000000, MSBFIRST, SPI_MODE1));
    digitalWrite(PIN_CS, LOW);
    delayMicroseconds(5);
    spi.transfer(CMD_RDATA1);
    uint8_t st = spi.transfer(0x00);
    uint8_t b3 = spi.transfer(0x00);
    uint8_t b2 = spi.transfer(0x00);
    uint8_t b1 = spi.transfer(0x00);
    uint8_t b0 = spi.transfer(0x00);
    digitalWrite(PIN_CS, HIGH);
    spi.endTransaction();
    if (statusOut) *statusOut = st;
    return ((int32_t)b3 << 24) | ((int32_t)b2 << 16) |
           ((int32_t)b1 << 8) | (int32_t)b0;
}

void configADC(uint8_t pga, uint8_t dr, uint8_t filter, uint8_t inpmux) {
    writeReg(REG_POWER, 0x03);
    writeReg(REG_INTERFACE, 0x00);
    writeReg(REG_MODE0, 0x10);
    writeReg(REG_MODE1, filter);
    writeReg(REG_MODE2, pga | dr);
    writeReg(REG_INPMUX, inpmux);
    writeReg(REG_REFMUX, 0x00);
    switch (pga) {
        case PGA_1: g_pga_gain = 1; break;
        case PGA_2: g_pga_gain = 2; break;
        case PGA_4: g_pga_gain = 4; break;
        case PGA_8: g_pga_gain = 8; break;
        case PGA_16: g_pga_gain = 16; break;
        case PGA_32: g_pga_gain = 32; break;
    }
    sendCmd(CMD_START1);
    Serial.println("=== REGISTERS ===");
    Serial.printf("MODE0=0x%02X MODE1=0x%02X MODE2=0x%02X INPMUX=0x%02X REFMUX=0x%02X\n",
        readReg(0x03), readReg(0x04), readReg(0x05), readReg(0x06), readReg(0x0F));
}

// =========================================================================
// ПРЯМОЙ РАСЧЕТ ТОКА: Наблюдаемый ток - Бэйзлайн ток
// =========================================================================

float getAbsoluteCurrent_mA(float raw_mv) {
    float delta_mv = INA_REF_MV - raw_mv;
    if (delta_mv < 0.0f) delta_mv = 0.0f;
    return delta_mv / (ISENSE_SHUNT_OHMS * ISENSE_INA_GAIN);
}

// Динамический бэйзлайн по текущему ШИМу (для конкретного канала)
float getDynamicBaseline_mA(StimChannel &ch, int current_duty) {
    if (!ch.baseline_ready) return 0.0f;

    int abs_duty = abs(current_duty);

    if (abs_duty <= g_baseline_duties[0]) return ch.baseline_currents[0];
    if (abs_duty >= g_baseline_duties[4]) return ch.baseline_currents[4];

    for (int i = 0; i < 4; i++) {
        if (abs_duty >= g_baseline_duties[i] && abs_duty <= g_baseline_duties[i+1]) {
            float t = (float)(abs_duty - g_baseline_duties[i]) / (g_baseline_duties[i+1] - g_baseline_duties[i]);
            return ch.baseline_currents[i] + t * (ch.baseline_currents[i+1] - ch.baseline_currents[i]);
        }
    }
    return ch.baseline_currents[4];
}

float currentFromRaw_mA(StimChannel &ch, float active_mv) {
    float total_bat_mA = getAbsoluteCurrent_mA(active_mv);

    float dynamic_baseline_mA = ch.baseline_ready ? getDynamicBaseline_mA(ch, ch.last_duty) : 0.0f;

    float active_bat_mA = total_bat_mA - dynamic_baseline_mA;
    if (active_bat_mA < 0.0f) active_bat_mA = 0.0f;

    float load_current_mA = active_bat_mA * (V_BAT / V_OUT) * DCDC_EFFICIENCY * CURRENT_CALIBRATION;
    return load_current_mA;
}

// =========================================================================
//              ОСНОВНАЯ ПЕТЛЯ СТИМУЛЯЦИИ (ПО КАНАЛУ)
// =========================================================================
void updateTestSignal(StimChannel &ch, float dt_s) {
#if TEST_ENABLED
    // 1) фаза
    float delta_phase = 2.0f * M_PI * ch.freq_hz * dt_s;
    ch.stim_phase += delta_phase;
    while (ch.stim_phase > (2.0f * M_PI)) ch.stim_phase -= (2.0f * M_PI);

    // 2) форма
    float wave = 0.0f;
    if (ch.cal_state == CAL_KNOWN_RES || ch.check_active) {
        // При калибровке/проверке — чистый DC
        // При калибровке/проверке — чистый DC
        wave = 1.0f;
    } else {
        if (ch.form == WAVE_SINE) {
            wave = sinf(ch.stim_phase);
        } else if (ch.form == WAVE_SQUARE) {
            wave = (ch.stim_phase < M_PI) ? 1.0f : -1.0f;
        } else if (ch.form == WAVE_TRIANGLE) {
            wave = (ch.stim_phase < M_PI)
                   ? (2.0f * ch.stim_phase / M_PI - 1.0f)
                   : (3.0f - 2.0f * ch.stim_phase / M_PI);
        }
    }

    // 3) целевой ток (мА)
    float target_mA = wave * (ch.target_amplitude_ua / 1000.0f);
    ch.prev_target_mA = target_mA;

    // 4) Мёртвая зона
    if (fabsf(target_mA) < DEADZONE_MA) {
        ledcWrite(ch.pin_in1, 0);
        ledcWrite(ch.pin_in2, 0);
        ch.integral = 0.0f; 
        ch.low_current_count = 0;
        ch.log_target_mA = target_mA;
        ch.log_measured_mA = 0.0f;
        ch.log_shunt_mv = readIsenseAvg_mV(ch);
        ch.log_duty = 0;
        return;
    }

    // 5) измерение (напрямую RAW)
    float raw_ina_mv = readIsenseAvg_mV(ch);
    float abs_measured_mA = currentFromRaw_mA(ch, raw_ina_mv);

    // 5.1) HARD CURRENT LIMIT — аварийная отсечка
    if (abs_measured_mA > HARD_CURRENT_LIMIT_MA) {
        ledcWrite(ch.pin_in1, 0);
        ledcWrite(ch.pin_in2, 0);
        ch.integral = 0.0f;
        ch.fault_until_ms = millis() + FAULT_COOLDOWN_MS;
        if (g_log_enabled) Serial.printf("!!! [%s] OVERCURRENT %.2f mA — fault\n", ch.name, abs_measured_mA);
        ch.log_target_mA = target_mA;
        ch.log_measured_mA = abs_measured_mA;
        ch.log_shunt_mv = raw_ina_mv;
        ch.log_duty = 0;
        return;
    }

    // 5.2) Если в аварии — молчим до конца cooldown
    if (millis() < ch.fault_until_ms) {
        ledcWrite(ch.pin_in1, 0);
        ledcWrite(ch.pin_in2, 0);
        ch.integral = 0.0f;
        ch.log_target_mA = target_mA;
        ch.log_measured_mA = abs_measured_mA;
        ch.log_shunt_mv = raw_ina_mv;
        ch.log_duty = 0;
        return;
    }

    // 6) FEEDFORWARD
    float expected_R = LOAD_R_OHMS_NOMINAL;
    if (ch.cal_state == CAL_KNOWN_RES) expected_R = ch.cal_known_R;
    else if (ch.check_active)          expected_R = ch.check_R;

    float abs_target_mA = fabsf(target_mA);
    float u_load_v = (abs_target_mA / 1000.0f) * expected_R;
    float duty_ff = (u_load_v / V_OUT) * 255.0f;

    // 7) PI как коррекция
    float error = abs_target_mA - abs_measured_mA;
    ch.integral += error * STIM_KI;
    if (ch.integral > STIM_INTEGRAL_MAX) ch.integral = STIM_INTEGRAL_MAX;
    if (ch.integral < STIM_INTEGRAL_MIN) ch.integral = STIM_INTEGRAL_MIN;

    float duty_correction = error * STIM_KP + ch.integral;

    // 8) итоговый duty
    int duty = (int)(duty_ff + duty_correction);
    if (duty < 0) duty = 0;
    if (duty > STIM_MAX_DUTY) duty = STIM_MAX_DUTY;

    // ЗАПОМИНАЕМ ШИМ ДЛЯ ДИНАМИЧЕСКОГО БЭЙЗЛАЙНА
    ch.last_duty = duty;

    // 8.1) ЗАЩИТА ОТ ОБРЫВА НАГРУЗКИ
    if (abs_measured_mA < NO_CURRENT_THRESHOLD_MA && abs_target_mA > 0.1f) {
        ch.low_current_count++;
        if (ch.low_current_count > NO_CURRENT_TIMEOUT_MS) {
            ch.open_load_suspected = true;
            ch.integral = 0.0f; 
        }
    } else {
        if (ch.open_load_suspected && abs_measured_mA > NO_CURRENT_THRESHOLD_MA) {
            Serial.printf("# [%s] Load reconnected\n", ch.name);
        }
        ch.low_current_count = 0;
        ch.open_load_suspected = false;
    }

    // 9) направление
    if (target_mA >= 0.0f) {
        ledcWrite(ch.pin_in2, 0);
        ledcWrite(ch.pin_in1, duty);
    } else {
        ledcWrite(ch.pin_in1, 0);
        ledcWrite(ch.pin_in2, duty);
    }

    float signed_measured_mA = (target_mA >= 0.0f) ? abs_measured_mA : -abs_measured_mA;
    ch.measured_current_mA = signed_measured_mA;

    ch.log_target_mA = target_mA;
    ch.log_measured_mA = signed_measured_mA;
    ch.log_shunt_mv = raw_ina_mv;
    ch.log_duty = duty;
#endif
}

// =========================================================================
//                  КАЛИБРОВКА / ПРОВЕРКА / ХАРДКОД
// =========================================================================

// ---------- ЗАХАРДКОЖЕННАЯ КАЛИБРОВКА ----------
#define HARDCODE_CAL                  0
#define HARDCODE_BASELINE_CURRENT_MA  0.25f

static float g_hc_baselines_ch1[5] = { 0.00f, 0.50f, 1.20f, 2.50f, 3.20f };
static float g_hc_baselines_ch2[5] = { 0.00f, 0.50f, 1.20f, 2.50f, 3.20f };

void resetCalAccum(StimChannel &ch) {
    ch.cal_current_sum = 0.0;
    ch.cal_duty_sum    = 0.0;
    ch.cal_count       = 0;
}

// загрузка захардкоженной калибровки — вызвать в конце setup()
void loadHardcodeCal() {
#if HARDCODE_CAL
    for (int i = 0; i < 5; i++) {
        g_ch[0].baseline_currents[i] = g_hc_baselines_ch1[i];
        g_ch[1].baseline_currents[i] = g_hc_baselines_ch2[i];
    }
    g_ch[0].baseline_current_mA = g_hc_baselines_ch1[0];
    g_ch[1].baseline_current_mA = g_hc_baselines_ch2[0];
    g_ch[0].baseline_ready = true;
    g_ch[1].baseline_ready = true;
    g_ch[0].cal_valid = true;
    g_ch[1].cal_valid = true;
    Serial.println(">>> HARDCODE CAL loaded: Таблицы токов холостого хода применены (оба канала).");
#endif
}

// ============================ КАЛИБРОВКА: STEP ============================
void calibrationStep(StimChannel &ch) {
    switch (ch.cal_state) {
        case CAL_BASELINE:
            ch.cal_current_sum += getAbsoluteCurrent_mA(ch.log_shunt_mv);
            ch.cal_duty_sum    += ch.log_duty;
            ch.cal_count++;
            break;
        case CAL_KNOWN_RES:
            ch.cal_current_sum += currentFromRaw_mA(ch, ch.log_shunt_mv);
            ch.cal_duty_sum    += ch.log_duty;
            ch.cal_count++;
            break;
        default: break;
    }
}

// ============================ ПРОВЕРКА: START ============================
void startCheck(StimChannel &ch, float R) {
    if (!ch.cal_valid && !ch.baseline_ready) {
        Serial.printf("!!! [%s] CHECK: нет калибровки. Сначала откалибруй (c b r f) или захардкодь.\n", ch.name);
        return;
    }
    if (R <= 0.0f) { Serial.println("!!! пример: k1000"); return; }

    ch.check_R           = R;
    ch.check_current_sum = 0.0;
    ch.check_duty_sum    = 0.0;
    ch.check_count       = 0;
    ch.check_t0          = millis();
    ch.check_active      = true;

    ch.saved_amplitude_ua  = ch.target_amplitude_ua;
    ch.target_amplitude_ua = CAL_CURRENT_UA;

    Serial.printf(">>> [%s] CHECK: R=%.1f Ом, ток=%.2f мА, сбор %d мс...\n",
                  ch.name, ch.check_R, CAL_CURRENT_UA / 1000.0f, CHECK_DURATION_MS);
}

// ============================ ПРОВЕРКА: STEP ============================
void checkStep(StimChannel &ch) {
    if (!ch.check_active) return;

    ch.check_current_sum += currentFromRaw_mA(ch, ch.log_shunt_mv);
    ch.check_duty_sum    += ch.log_duty;
    ch.check_count++;

    if (millis() - ch.check_t0 < CHECK_DURATION_MS) return;

    ch.check_active = false;
    ch.target_amplitude_ua = ch.saved_amplitude_ua;

    if (ch.check_count == 0) { Serial.printf("!!! [%s] CHECK: нет данных\n", ch.name); return; }

    float i_meas_mA = (float)(ch.check_current_sum / ch.check_count);
    float duty_avg  = (float)(ch.check_duty_sum    / ch.check_count);

    float i_target_mA = CAL_CURRENT_UA / 1000.0f;
    float err_I = (i_target_mA > 0.0001f) ? (i_meas_mA - i_target_mA) / i_target_mA * 100.0f : 0.0f;

    Serial.printf(">>> [%s] CHECK RESULT:\n", ch.name);
    Serial.printf("    duty       = %.1f / %d", duty_avg, STIM_MAX_DUTY);
    if (duty_avg >= (STIM_MAX_DUTY - 2)) Serial.print("  (!) НАСЫЩЕНИЕ");
    Serial.println();

    Serial.printf("    Target I   = %.3f мА\n", i_target_mA);
    Serial.printf("    Meas I     = %.3f мА | err = %+.1f%%\n", i_meas_mA, err_I);

    bool ok = (fabsf(err_I) <= CHECK_TOLERANCE_PCT) && (duty_avg < (STIM_MAX_DUTY - 2));
    if (ok)
        Serial.printf(">>> [%s] CHECK: OK (в пределах %.0f%%). Можно начинать сеанс.\n", ch.name, CHECK_TOLERANCE_PCT);
    else
        Serial.printf(">>> [%s] CHECK: FAIL (откл. > %.0f%%).\n", ch.name, CHECK_TOLERANCE_PCT);
}

// --- ВСТАВИТЬ ВЫРЕЗАННЫЙ БЛОК СЮДА ---
// HardwareSerial OpenLog(1);
// const int OPENLOG_TX = 47;
// const int OPENLOG_RX = 19;
// const long OPENLOG_BAUD = 115200;
// bool g_openlog_isLogging = false;
// // Новая переменная для отсчета времени (мс) с начала записи
HardwareSerial OpenLog(1);            // ТЕПЕРЬ это линк к логгеру C3 (не к OpenLog!)
const int OPENLOG_TX = 47;            // -> C3 RX (GPIO20)
const int OPENLOG_RX = 19;            // <- C3 TX
const long OPENLOG_BAUD = 115200;
bool g_openlog_isLogging = false;

// --- ДОБАВЛЕНО для нового логгера ---
uint32_t g_log_start_ms = 0;          // millis() в момент старта лога (точка отсчёта T=)
String   g_log_filename = "";         // имя текущего файла (узнаём от C3)
int      g_task_manual = -1;          // -1 = авто (predicted/predstim), >=0 = ручной ID задачи

String   g_log_base = "";   



// Время с начала логирования в мс — пишем в каждую строку
static uint32_t logElapsedMs() {
    return g_openlog_isLogging ? (uint32_t)(millis() - g_log_start_ms) : 0;
}

// Читаем одну строку от C3 (до '\n') с таймаутом. "" при таймауте.
String loggerReadLine(unsigned long timeoutMs) {
    String s = "";
    unsigned long t0 = millis();
    while (millis() - t0 < timeoutMs) {
        while (OpenLog.available()) {
            char c = OpenLog.read();
            if (c == '\n') return s;
            if (c != '\r') s += c;
            t0 = millis();            // сброс таймаута на каждый принятый байт
        }
    }
    return s;
}

void loggerSendLine(const char* line) {
    while (OpenLog.available()) OpenLog.read();   // слить мусор, присланный ранее
    OpenLog.print(line);
    OpenLog.print('\n');
    OpenLog.flush();
}

bool loggerPing() {
    loggerSendLine("#PING");
    String r = loggerReadLine(1000);
    return r.indexOf("#PONG") >= 0;
}










// ============================ ОБРАБОТКА КОМАНД ============================
void handleSerialCommand(char c, String arg) {
    StimChannel &ch = *g_active_cal_ch;  // все c/b/r/f/k работают с выбранным каналом

    // ДОБАВЛЕНО: Парсинг унифицированной команды
    // if (arg.indexOf("__") != -1 || (String(c) + arg).indexOf("__") != -1) {
    //     parseUnifiedCommand(String(c) + " " + arg);
    //     return;
    // }
    // if (arg.indexOf("__") != -1 || (String(c) + arg).indexOf("__") != -1) {
    //     String fullCmd = String(c) + " " + arg;
    //     if (g_openlog_isLogging && OpenLog.availableForWrite() >= fullCmd.length() + 10) {
    //         OpenLog.println("CMD: " + fullCmd); // Пишем команду в лог
    //     }
    //     parseUnifiedCommand(fullCmd);
    //     return;
    // }
    if (arg.indexOf("__") != -1 || (String(c) + arg).indexOf("__") != -1) {
        String fullCmd = String(c) + arg; // ПРОБЕЛ УБРАН! Иначе mode_3 бьется на "m ode_3"
        // if (g_openlog_isLogging && OpenLog.availableForWrite() >= fullCmd.length() + 10) {
        //     OpenLog.println("CMD: " + fullCmd); // Пишем команду в лог
        // }
        if (g_openlog_isLogging && OpenLog.availableForWrite() >= (int)(fullCmd.length() + 32)) {
            OpenLog.printf("T=%lu CMD: %s\n", (unsigned long)logElapsedMs(), fullCmd.c_str());
        }
        parseUnifiedCommand(fullCmd);
        return;
    }
    switch (c) {

        // ---------- ADC: PGA, n0..n7 ----------
        case 'n': { // n <0-7> : PGA
            arg.trim();
            bool ok = false;
            if      (arg == "0") { adc_pga = PGA_1;      ok = true; }
            else if (arg == "1") { adc_pga = PGA_2;      ok = true; }
            else if (arg == "2") { adc_pga = PGA_4;      ok = true; }
            else if (arg == "3") { adc_pga = PGA_8;      ok = true; }
            else if (arg == "4") { adc_pga = PGA_16;     ok = true; }
            else if (arg == "5") { adc_pga = PGA_32;     ok = true; }
            else if (arg == "6") { adc_pga = PGA_BYPASS; ok = true; }
            else if (arg == "7") { adc_pga = PGA_CUR;    ok = true; }
            if (ok) {
                configADC(adc_pga, adc_dr, adc_filter, adc_mux);
                Serial.println("OK");
            } else {
                Serial.println("ERR");
            }
            break;
        }

        case 'y': { // y <0-F> : скорость
            arg.trim();
            bool ok = false;
            if      (arg == "0") { adc_dr = DR_2_5;     ok = true; }
            else if (arg == "1") { adc_dr = DR_5;       ok = true; }
            else if (arg == "2") { adc_dr = DR_10;      ok = true; }
            else if (arg == "3") { adc_dr = DR_16_6;    ok = true; }
            else if (arg == "4") { adc_dr = DR_20;      ok = true; }
            else if (arg == "5") { adc_dr = DR_50;      ok = true; }
            else if (arg == "6") { adc_dr = DR_60;      ok = true; }
            else if (arg == "7") { adc_dr = DR_100;     ok = true; }
            else if (arg == "8") { adc_dr = DR_400;     ok = true; }
            else if (arg == "9") { adc_dr = DR_1200;    ok = true; }
            else if (arg.equalsIgnoreCase("a")) { adc_dr = DR_2400;  ok = true; }
            else if (arg.equalsIgnoreCase("b")) { adc_dr = DR_4800;  ok = true; }
            else if (arg.equalsIgnoreCase("c")) { adc_dr = DR_7200;  ok = true; }
            else if (arg.equalsIgnoreCase("d")) { adc_dr = DR_14400; ok = true; }
            else if (arg.equalsIgnoreCase("e")) { adc_dr = DR_19200; ok = true; }
            else if (arg.equalsIgnoreCase("f")) { adc_dr = DR_38400; ok = true; }
            if (ok) {
                configADC(adc_pga, adc_dr, adc_filter, adc_mux);
                Serial.println("OK");
            } else {
                Serial.println("ERR");
            }
            break;
        }

        case 'z': { // z <0-4> фильтр / z <5-A> пара каналов
            arg.trim();
            bool ok = false;
            if      (arg == "0") { adc_filter = FILTER_SINC1; ok = true; }
            else if (arg == "1") { adc_filter = FILTER_SINC2; ok = true; }
            else if (arg == "2") { adc_filter = FILTER_SINC3; ok = true; }
            else if (arg == "3") { adc_filter = FILTER_SINC4; ok = true; }
            else if (arg == "4") { adc_filter = FILTER_FIR;   ok = true; }
            else if (arg == "5") { adc_mux = INPMUX_AIN0_AIN2; ok = true; }
            else if (arg == "6") { adc_mux = INPMUX_AIN0_AIN4; ok = true; }
            else if (arg == "7") { adc_mux = INPMUX_AIN0_AIN6; ok = true; }
            else if (arg == "8") { adc_mux = INPMUX_AIN2_AIN4; ok = true; }
            else if (arg == "9") { adc_mux = INPMUX_AIN2_AIN6; ok = true; }
            else if (arg.equalsIgnoreCase("a")) { adc_mux = INPMUX_AIN4_AIN6; ok = true; }
            if (ok) {
                configADC(adc_pga, adc_dr, adc_filter, adc_mux);
                Serial.println("OK");
            } else {
                Serial.println("ERR");
            }
            break;
        }


















        case 'v': {
            Serial.printf("STOPPING BLUETOOTH");
            BLEDevice::stopAdvertising();
            esp_bt_controller_disable();
            esp_bt_controller_deinit();
        }

        case 'i': { // Установка интервала инференса. Пример: i 150
            arg.trim();
            if (arg.length() > 0) {
                INFER_INTERVAL_MS = arg.toInt();
                Serial.printf("INFER_INTERVAL_MS set to: %d ms\n", INFER_INTERVAL_MS);
            }
            break;
        }

        case 'h': { // Удержание класса 1. Пример: h 3000
            arg.trim();
            if (arg.length() > 0) {
                CLASS1_HOLD_MS = arg.toInt();
                Serial.printf("CLASS1_HOLD_MS set to: %d ms\n", CLASS1_HOLD_MS);
            }
            break;
        }

        case 'o': { // Время кулдауна. Пример: o 60000
            arg.trim();
            if (arg.length() > 0) {
                COOLDOWN_MS = arg.toInt();
                Serial.printf("COOLDOWN_MS set to: %d ms\n", COOLDOWN_MS);
            }
            break;
        }

        case 'g': { // Запись новой строки STIM_CMD. Пример: s mode_3_new
            arg.trim();
            if (arg.length() > 0) {
                STIM_CMD = arg;
                Serial.print("STIM_CMD updated to: ");
                Serial.println(STIM_CMD);
            }
            break;
        }

        case 'j': { // Запись новой строки STIM_CMD. Пример: s mode_3_new
            arg.trim();
            if (arg.length() > 0) {
                int kval = arg.toInt();
                if (kval>0)  {
                    predstim = true;
                    topred = true;
                } else { predstim = false; };
                Serial.print("PREDSTIM updated to: ");
                Serial.println(predstim);
            }
            break;
        }


        case 'e': { // Запись новой строки STIM_CMD. Пример: s mode_3_new
            arg.trim();
            if (arg.length() > 0) {
                int kval = arg.toInt();
                if (kval>0)  {
                    topred = true;
                } else { topred = false; };
                Serial.print("TOPRED updated to: ");
                Serial.println(topred);
            }
            break;
        }







        case 'd': { // d on / d off / d <pwm> <freq>
            arg.trim();

            if (arg.equalsIgnoreCase("on") || arg == "1") {
                g_ledActive = true;
                Serial.printf("LED ON: pwm=%d freq=%d\n", g_ledParams.pwm, g_ledParams.freq);
                break;
            }

            if (arg.equalsIgnoreCase("off") || arg == "0") {
                g_ledActive = false;
                ledcWriteChannel(ledPwmChannel, 0);
                Serial.println("LED OFF");
                break;
            }

            int spaceIndex = arg.indexOf(' ');
            if (spaceIndex < 0) {
                Serial.println("!!! ОШИБКА: формат команды d");
                Serial.println("Использование:");
                Serial.println("  d on");
                Serial.println("  d off");
                Serial.println("  d <pwm 0..255> <freq>");
                Serial.println("Где freq = -1 для постоянного света");
                Serial.println("Примеры:");
                Serial.println("  d 255 -1");
                Serial.println("  d 128 5");
                break;
            }

            int pwm = arg.substring(0, spaceIndex).toInt();
            int freq = arg.substring(spaceIndex + 1).toInt();

            pwm = constrain(pwm, 0, 255);

            if (freq == 0) {
                Serial.println("!!! ОШИБКА: freq=0 нельзя. Используй -1 для постоянного света или >0 для мигания.");
                break;
            }

            g_ledParams.pwm = pwm;
            g_ledParams.freq = freq;
            g_ledActive = (pwm > 0);

            Serial.printf("LED SET: pwm=%d freq=%d active=%d\n",
                        g_ledParams.pwm,
                        g_ledParams.freq,
                        g_ledActive);
            break;
        }



        case 'm': { // Управление реле: m <режим 0,1,2,3>
            char modeCmd = ' ';
            if (arg.length() > 0) {
                modeCmd = arg.charAt(0);
            }
            int8_t modeIdx = findModeByCommand(modeCmd);
            
            if (modeIdx >= 0) {
                applyMode(modeIdx);
            } else {
                Serial.println("!!! ОШИБКА: Доступные режимы реле: m 0, m 1, m 2, m 3");
            }
            break;
        }

        case 'l': {
            if (arg == "start") {
                openLogStart(); // ВОССТАНОВЛЕНО
            } else if (arg == "stop") {
                openLogStop(); // ВОССТАНОВЛЕНО
            } else if (arg == "clear") {
                openLogClear(); // ВОССТАНОВЛЕНО
            } else {
                Serial.println("!!! log args: start / stop / clear");
            }
            break;
        }
        case 'p': { // Установка параметров: p <channel> <param> <value>
            // Формат: p 1 f 50 (канал 1, частота 50)
            // p 2 a 500 (канал 2, амплитуда 500)
            // p 1 w 1 (канал 1, форма 1=SQUARE)
            int space1 = arg.indexOf(' ');
            if (space1 == -1) { Serial.println("!!! format: p <1|2> <f|a|w> <value>"); break; }
            int chNum = arg.substring(0, space1).toInt();
            String rest = arg.substring(space1 + 1);
            rest.trim();

            int space2 = rest.indexOf(' ');
            if (space2 == -1) { Serial.println("!!! format: p <1|2> <f|a|w> <value>"); break; }
            char paramType = rest.charAt(0);
            float val = rest.substring(space2 + 1).toFloat();

            StimChannel *targetCh = nullptr;
            if (chNum == 1) targetCh = &g_ch[0];
            else if (chNum == 2) targetCh = &g_ch[1];
            else { Serial.println("!!! wrong channel (1 or 2)"); break; }

            if (paramType == 'f') {
                targetCh->freq_hz = val;
                Serial.printf(">>> CH%d Frequency = %.1f Hz\n", chNum, val);
            } else if (paramType == 'a') {
                targetCh->target_amplitude_ua = val;
                Serial.printf(">>> CH%d Amplitude = %.1f uA\n", chNum, val);
            } else if (paramType == 'w') {
                int w = (int)val;
                if (w == 0) { targetCh->form = WAVE_SINE; Serial.printf(">>> CH%d Wave = SINE\n", chNum); }
                else if (w == 1) { targetCh->form = WAVE_SQUARE; Serial.printf(">>> CH%d Wave = SQUARE\n", chNum); }
                else if (w == 2) { targetCh->form = WAVE_TRIANGLE; Serial.printf(">>> CH%d Wave = TRIANGLE\n", chNum); }
                else { Serial.println("!!! Wave: 0=SINE, 1=SQUARE, 2=TRIANGLE"); }
            } else {
                Serial.println("!!! Param: f(freq), a(amp), w(wave)");
            }
            break;
        }
        case 's': { // выбор канала для калибровки: s1 или s2
                    int n = arg.toInt();
                    if (n == 1) {
                        g_active_cal_ch = &g_ch[0];
                        Serial.println(">>> Выбран канал 1 (CH1) для калибровки/проверки");
                    } else if (n == 2) {
                        g_active_cal_ch = &g_ch[1];
                        Serial.println(">>> Выбран канал 2 (CH2) для калибровки/проверки");
                    } else {
                        Serial.println("!!! пример: s1 или s2");
                    }
                    break;
                }

        case 'q': { // Экстренная остановка всего
            g_global_stop_time_ms = 0; turnAllRelaysOff(); g_ledActive = false; audioEnabled = false;
            g_ch[0].target_amplitude_ua = 0.0f; g_ch[1].target_amplitude_ua = 0.0f;
            ledcWrite(g_ch[0].pin_in1, 0); ledcWrite(g_ch[0].pin_in2, 0);
            ledcWrite(g_ch[1].pin_in1, 0); ledcWrite(g_ch[1].pin_in2, 0);
            ledcOut(0, 0);
            Serial.println(">>> EMERGENCY STOP. All outputs hardware disabled.");
            break;
        }

        case 't': { // Произнести отдельную фразу
            if (arg.length() > 0) {
                audioEnabled = true;
                g_pending_sam_text = arg;
                xTaskCreatePinnedToCore(samSpeakTask, "samSpeak", 8192, NULL, 1, NULL, 0);
                Serial.println(">>> Speaking: " + arg);
            }
            break;
        }
        // ===== НОВОЕ: ручная задача (не трогает существующие команды) =====
        // case 'u': {                                   // приложение/консоль шлёт "T <id>"
        //     g_task_manual = arg.toInt();              // "T -1" -> обратно в авто-режим
        //     Serial.printf(">>> Task manual: %d (%s)\n", g_task_manual,
        //                 g_task_manual >= 0 ? "manual override" : "auto");
        //     break;
        // }
        case 'u': {                                   // "u <база>" или "u" (сброс в авто)v
            g_log_base = arg;
            g_log_base.trim();
            g_log_base.toUpperCase();
            if (g_log_base == "" || g_log_base == "AUTO" || g_log_base == "LOG") {
                g_log_base = "";                      // пусто = авто (база LOG, +1 к последнему)
                Serial.println(">>> Log base: AUTO (LOG_NNNN.TXT)");
            } else {
                String clean = "";
                for (char c : g_log_base) {
                    if (isalnum((unsigned char)c) || c == '_' || c == '-') clean += c;
                }
                g_log_base = clean;
                Serial.printf(">>> Log base set: %s_NNNN.TXT\n", g_log_base.c_str());
            }
            break;
        }

        case 'c': { // старт baseline — прогон по массиву ШИМ без нагрузки
            g_log_enabled = false;
            Serial.printf(">>> [%s] CAL: Ищем бэйзлайн ТОК. Нагрузку СНЯТЬ. Идет сбор 5 точек...\n", ch.name);
            ch.saved_amplitude_ua = ch.target_amplitude_ua;

            // Глушим ОБА канала, чтобы не мешали друг другу при измерении
            ledcWrite(g_ch[0].pin_in1, 0); ledcWrite(g_ch[0].pin_in2, 0);
            ledcWrite(g_ch[1].pin_in1, 0); ledcWrite(g_ch[1].pin_in2, 0);

            for (int i = 0; i < 5; i++) {
                int d = g_baseline_duties[i];
                ledcWrite(ch.pin_in1, d);
                ledcWrite(ch.pin_in2, 0);

                delay(1000);

                double sum_mA = 0;
                int count = 0;

                for (int j = 0; j < 200; j++) {
                    float raw_mv = readIsenseAvg_mV(ch);
                    sum_mA += getAbsoluteCurrent_mA(raw_mv);
                    count++;
                    delay(5);
                }
                ch.baseline_currents[i] = (float)(sum_mA / count);
                Serial.printf("    ШИМ = %3d -> Ток покоя = %.3f мА\n", d, ch.baseline_currents[i]);
            }

            ledcWrite(ch.pin_in1, 0);
            ch.baseline_ready = true;
            ch.baseline_current_mA = ch.baseline_currents[0];

            resetCalAccum(ch);
            ch.cal_state = CAL_WAIT_RES;
            Serial.printf(">>> [%s] CAL: Сбор завершен. (Команда 'b' нажата автоматически)\n", ch.name);
            Serial.println(">>> Вставь известный R: r<Ом>, напр. r1000");
            break;
        }

        case 'b': // стоп baseline (оставлено для совместимости)
            if (ch.baseline_ready) {
                Serial.printf(">>> [%s] CAL: baseline уже собран. Переходи к вводу R (например, r1000)\n", ch.name);
                ch.cal_state = CAL_WAIT_RES;
            } else {
                Serial.println("!!! baseline не набран (сначала c)");
            }
            break;

        case 'r': // известный резистор + сбор
            g_log_enabled = false;
            if (ch.cal_state == CAL_WAIT_RES || ch.cal_state == CAL_DONE) {
                ch.cal_known_R = arg.toFloat();
                if (ch.cal_known_R <= 0) { Serial.println("!!! пример: r1000"); break; }
                ch.target_amplitude_ua = CAL_CURRENT_UA;
                Serial.printf(">>> [%s] CAL: R=%.1f Ом, ток=%.2f мА. Сбор...\n",
                              ch.name, ch.cal_known_R, CAL_CURRENT_UA / 1000.0f);
                resetCalAccum(ch);
                ch.cal_state = CAL_KNOWN_RES;
            } else {
                Serial.println("!!! сначала baseline (c)");
            }
            break;

        case 'f': {
            if (ch.cal_state == CAL_DONE) {
                Serial.printf(">>> [%s] CAL уже завершена. Для новой калибровки: c → r<Ом> → f\n", ch.name);
                break;
            }
            if (ch.cal_state != CAL_KNOWN_RES || ch.cal_count == 0) {
                Serial.println("!!! нет данных по известному R (сначала: c, потом r<Ом>)");
                break;
            }
            float i_load_mA = (float)(ch.cal_current_sum / ch.cal_count);
            float duty_avg  = (float)(ch.cal_duty_sum / ch.cal_count);

            if (duty_avg >= (STIM_MAX_DUTY - 2)) {
                Serial.printf("!!! [%s] DUTY В НАСЫЩЕНИИ (%.1f >= %d). Петля не держит ток.\n",
                              ch.name, duty_avg, STIM_MAX_DUTY);
                Serial.println("!!! Уменьши R или ток.");
                ch.cal_state = CAL_DONE;
                ch.target_amplitude_ua = ch.saved_amplitude_ua;
                break;
            }

            float i_target_mA = CAL_CURRENT_UA / 1000.0f;

            if (i_load_mA > 0.001f) {
                ch.cal_valid = true;
                Serial.printf(">>> [%s] CAL DONE (ВЕРИФИКАЦИЯ):\n", ch.name);
                Serial.printf("    Захардкодь массив g_hc_baselines_%s = { %.3ff, %.3ff, %.3ff, %.3ff, %.3ff };\n",
                  (&ch == &g_ch[0]) ? "ch1" : "ch2",
                  ch.baseline_currents[0], ch.baseline_currents[1],
                  ch.baseline_currents[2], ch.baseline_currents[3],
                  ch.baseline_currents[4]);
                Serial.printf("    duty(avg)   = %.1f / %d  (запас есть)\n", duty_avg, STIM_MAX_DUTY);
                Serial.printf("    Target I    = %.3f мА\n", i_target_mA);
                Serial.printf("    Meas I      = %.3f мА (наблюдаемый по физике)\n", i_load_mA);
            } else {
                Serial.println("!!! ток слишком мал, проверь подключение");
            }
            ch.cal_state = CAL_DONE;
            ch.target_amplitude_ua = ch.saved_amplitude_ua;
            break;
        }

        case 'a': { // ОТМЕНА калибровки/проверки на выбранном канале
            bool was_busy = (ch.cal_state != CAL_IDLE) || ch.check_active;
            if (!was_busy) {
                Serial.printf(">>> [%s] нечего отменять\n", ch.name);
                break;
            }
            // амплитуда подменялась только на этапах r (KNOWN_RES) и k (check)
            if (ch.check_active || ch.cal_state == CAL_KNOWN_RES) {
                ch.target_amplitude_ua = ch.saved_amplitude_ua;
            }
            ch.check_active = false;
            ch.cal_state    = CAL_IDLE;
            resetCalAccum(ch);

            // заглушить выход и сбросить ПИ, чтобы не дёрнуло при возврате в норму
            ledcWrite(ch.pin_in1, 0);
            ledcWrite(ch.pin_in2, 0);
            ch.integral = 0.0f;

            Serial.printf(">>> [%s] CAL/CHECK ОТМЕНЕНА. Нажми 'x' чтобы вернуть поток.\n", ch.name);
            break;
        }

        case 'x':
            g_log_enabled = true;
            break;

        case 'k':
            g_log_enabled = false;
            startCheck(ch, arg.toFloat());
            break;

        case '?':
            // ДОБАВЛЕНО: Справка по новому синтаксису
            if (arg == "a") {
                // + строки существующего help
                Serial.println(F("ADC:"));
                Serial.println(F(" n: PGA   n0=x1 n1=x2 n2=x4 n3=x8 n4=x16 n5=x32 n6=bypass n7=current"));
                Serial.println(F(" y: SPS   y0=2.5 y1=5 y2=10 y3=16.6 y4=20 y5=50 y6=60 y7=100"));
                Serial.println(F("         y8=400 y9=1200 ya=2400 yb=4800 yc=7200 yd=14400 ye=19200 yf=38400"));
                Serial.println(F(" z: filter z0=SINC1 z1=SINC2 z2=SINC3 z3=SINC4 z4=FIR"));
                Serial.println(F(" z: pair   z5=0-2 z6=0-4 z7=0-6 z8=2-4 z9=2-6 za=4-6"));

            }


            if(arg == "?") {
                Serial.println("--- УНИФИЦИРОВАННЫЙ СИНТАКСИС ---");
                Serial.println("Пример: mode_3__p1f50a500w1__p2f20a1000w1__aud1_beatloud40_samloud30_samvoice1_ff432.5fs44_txtПривет__led1pwm100f20__time60");
                Serial.println("Разделитель блоков: __");
                Serial.println("Блоки: mode_<X>, p1f<X>a<X>w<X>, aud1_beatloud<X>_samloud<X>_samvoice<0-5>_ff<X>fs<X>_txt<TEXT>, led1pwm<X>f<X>, time<MS>");
            }
            else if (arg="l") {
                Serial.println("\n===== СПРАВКА ПО КОМАНДАМ =====");
                Serial.println("d [on/1/off/0]     - Включить/выключить LED");
                Serial.println("i [число]          - Установить интервал инференса (мс)");
                Serial.println("h [число]          - Установить удержание класса 1 (мс)");
                Serial.println("o [число]          - Установить время кулдауна (мс)");
                Serial.println("g [строка]         - Записать новую команду STIM_CMD");
                Serial.println("j [1/0]            - Включить/выключить режим PREDSTIM");
                Serial.println("e [1/0]            - Включить/выключить режим TOPRED");
                Serial.println("?                  - Показать эту справку и текущие значения");
                Serial.println("===============================");
                Serial.printf("ТЕКУЩИЕ НАСТРОЙКИ:\n");
                Serial.printf("  INFER_INTERVAL_MS = %d\n", INFER_INTERVAL_MS);
                Serial.printf("  CLASS1_HOLD_MS    = %d\n", CLASS1_HOLD_MS);
                Serial.printf("  COOLDOWN_MS       = %d\n", COOLDOWN_MS);
                Serial.print("  PREDSTIM          = "); Serial.println(predstim ? "true" : "false");
                Serial.print("  STIM_CMD          = "); Serial.println(STIM_CMD);
                Serial.println("===============================");
            }
            else {
                Serial.println("--- ВЫБОР КАНАЛА ---");
                Serial.println("s1 / s2 = выбрать канал для калибровки/проверки");
                Serial.printf("(сейчас выбран: %s)\n", g_active_cal_ch->name);
                Serial.println("--- КАЛИБРОВКА (редко) ---");
                Serial.println("c=baseline start, b=baseline stop, r<Ом>=known R, f=finish");
                Serial.println("--- ПРОВЕРКА (перед сеансом) ---");
                Serial.println("k<Ом>=check with known R");
                Serial.println("a=ОТМЕНА калибровки/проверки, x=вернуть поток");
                Serial.println("?? = справка по единому синтаксису");
            }
            break;



        // case 'w': { // ДОБАВЛЕНО/ИЗМЕНЕНО: Обработка команд аудио по старой схеме (совместимость)
        //     if (arg == "on") {
        //         audioEnabled = true;
        //         Serial.println("=> Audio Generator: ON");
        //     } 
        //     else if (arg == "off") {
        //         audioEnabled = false;
        //         Serial.println("=> Audio Generator: OFF");
        //     } 
        //     else if (arg.startsWith("vol ")) {
        //         String volVal = arg.substring(4); 
        //         volVal.trim(); 
        //         int volNum = volVal.toInt();
        //         volNum = constrain(volNum, 0, 100);
        //         g_sam_loud = volNum;
        //         g_beat_loud = volNum; // По старому синтаксису меняем оба сразу
        //         Serial.println("=> Volume updated");
        //     }
        //     else if (arg.startsWith("freq ")) {
        //         int spaceIndex = arg.indexOf(' ', 5); 
        //         if (spaceIndex > 0) {
        //             freqL = arg.substring(5, spaceIndex).toFloat();
        //             freqR = arg.substring(spaceIndex + 1).toFloat();
        //             Serial.print("=> Frequencies updated: L=");
        //             Serial.print(freqL);
        //             Serial.print(" Hz, R=");
        //             Serial.print(freqR);
        //             Serial.println(" Hz");
        //         } 
        //     } 
        //     break; 
        // }
        // case 'w': { 
        //     if (arg == "on") { 
        //         audioEnabled = true; 
        //         Serial.println("=> Audio Generator: ON");
        //     } 
        //     else if (arg == "off") { 
        //         audioEnabled = false; 
        //         ledcOut(0, 0); // Жестко прижимаем пины к земле, чтобы не было шума
        //         Serial.println("=> Audio Generator: OFF");
        //     } 
        //     else if (arg.startsWith("vol ")) { String volVal = arg.substring(4); volVal.trim(); g_sam_loud = volVal.toInt(); g_beat_loud = g_sam_loud; Serial.println("=> Volume updated");} 
        //     else if (arg.startsWith("sam ")) { String volVal = arg.substring(4); volVal.trim(); g_sam_loud = constrain(volVal.toInt(), 0, 100); Serial.println("=> SAM volume updated");} 
        //     else if (arg.startsWith("beat ")) { String volVal = arg.substring(5); volVal.trim(); g_beat_loud = constrain(volVal.toInt(), 0, 100); Serial.println("=> Beat volume updated");} 
        //     else if (arg.startsWith("freq ")) { int spaceIndex = arg.indexOf(' ', 5); if (spaceIndex > 0) { freqL = arg.substring(5, spaceIndex).toFloat(); freqR = arg.substring(spaceIndex + 1).toFloat(); Serial.println("=> Frequencies updated");} } 
        //     break; 
        // }

        case 'w': { 
            if (arg == "on") { 
                audioEnabled = true; 
                Serial.println("=> Audio Generator: ON");
            } 
            else if (arg == "off") { 
                audioEnabled = false; 
                ledcOut(0, 0); // Жесткий ноль, чтобы убрать шипение
                Serial.println("=> Audio Generator: OFF");
            } 
            else if (arg.startsWith("sam ")) { 
                g_sam_loud = constrain(arg.substring(4).toInt(), 0, 100); 
            } 
            else if (arg.startsWith("beat ")) { 
                g_beat_loud = constrain(arg.substring(5).toInt(), 0, 100); 
            } 
            // ВОССТАНОВЛЕНО: Отправка громкости в сам чип KCX
            else if (arg.startsWith("vol ")) { 
                String volVal = arg.substring(4); 
                volVal.trim(); 
                int v = volVal.toInt(); // от 0 до 31 (для KCX)
                g_sam_loud = constrain(v * 3, 0, 100); // Синхронизируем внутреннюю громкость
                g_beat_loud = g_sam_loud;
            //  Serial1.print("VOL=" + volVal + "\r\n"); // Разблокируем усилитель!
                KcxSerial.print("VOL=" + volVal + "\r\n"); // <--- ЗАМЕНИТЬ Serial1 на KcxSerial
                delay(50);
                Serial.println("=> KCX Volume updated: " + volVal);
            } 
            else if (arg.startsWith("freq ")) { 
                int spaceIndex = arg.indexOf(' ', 5); 
                if (spaceIndex > 0) { 
                    freqL = arg.substring(5, spaceIndex).toFloat(); 
                    freqR = arg.substring(spaceIndex + 1).toFloat(); 
                } 
            } 
            break; 
        }






        default:
            Serial.println("!!! неизвестная команда, '?' для справки");
            break;
    }
}
// Serial calibration - end
// ==================================================================


// --- OpenLog ---
// ПОЛНОСТЬЮ ВОССТАНОВЛЕНО ИЗ ИСХОДНОГО КОДА
// HardwareSerial OpenLog(1);
// const int OPENLOG_TX = 47;
// const int OPENLOG_RX = 19;
// const long OPENLOG_BAUD = 9600;
// bool g_openlog_isLogging = false;

// bool openLogEnterCommandMode() {
//     while (OpenLog.available()) OpenLog.read();










// bool openLogEnterCommandMode() {
//     OpenLog.flush(); // дождаться отправки буферизованного хвоста данных,
//                      // чтобы Ctrl+Z ушли сразу и таймаут 2с не съедался дренажем
//     while (OpenLog.available()) OpenLog.read();


//     OpenLog.write(26); OpenLog.write(26); OpenLog.write(26);
//     unsigned long t = millis();
//     while (millis() - t < 2000) {
//         if (OpenLog.available() && OpenLog.read() == '>') return true;
//     }
//     return false;
// }

// void openLogSendCommand(const char* cmd) {
//     OpenLog.print(cmd);
//     OpenLog.write(13);
//     unsigned long t = millis();
//     while (millis() - t < 1000) {
//         while (OpenLog.available()) {
//             OpenLog.read();
//             t = millis();
//         }
//     }
// }

// void openLogStart() {
//     if (g_openlog_isLogging) return;
//     if (!openLogEnterCommandMode()) {
//         Serial.println("!!! Нет ответа от OpenLog.");
//         return;
//     }
//     char filename[32];
//     snprintf(filename, sizeof(filename), "LOG_%04d.TXT", (int)(millis() % 10000));

//     String cmdNew = String("new ") + filename;
//     openLogSendCommand(cmdNew.c_str());

//     String cmdApp = String("append ") + filename;
//     openLogSendCommand(cmdApp.c_str());

//     g_openlog_isLogging = true;
//     Serial.printf(">>> OpenLog: Начат лог в файл %s\n", filename);
// }

// void openLogStop() {
//     g_openlog_isLogging = false;
//     OpenLog.flush(); // хвост данных должен уйти ДО Ctrl+Z
//     OpenLog.write(26); OpenLog.write(26); OpenLog.write(26);
//     delay(500);
//     while (OpenLog.available()) OpenLog.read();
//     Serial.println(">>> OpenLog: Логирование остановлено.");
// }

// void openLogClear() {
//     bool wasLogging = g_openlog_isLogging;
//     g_openlog_isLogging = false;
//     if (!openLogEnterCommandMode()) {
//         Serial.println("!!! Нет ответа от OpenLog.");
//         return;
//     }
//     openLogSendCommand("rm *.*");
//     openLogSendCommand("rm *");
//     Serial.println(">>> OpenLog: SD карта очищена.");
// }


void openLogStart() {
    if (g_openlog_isLogging) return;
    if (!loggerPing()) {
        Serial.println("!!! Нет ответа от логгера C3.");
        return;
    }
   // loggerSendLine("#NEW");                  // C3 сам сканирует SD и открывает LOG_(N+1).TXT
    loggerSendLine(g_log_base.length() ? ("#NEW " + g_log_base).c_str() : "#NEW");
    String r = loggerReadLine(2000);
    int sp = r.indexOf("#OK");
    if (sp < 0) {
        Serial.println("!!! Логгер C3 не создал файл (ответ: " + r + ")");
        return;
    }
    int sp2 = r.indexOf(' ', sp);
    g_log_filename = (sp2 >= 0) ? r.substring(sp2 + 1) : "";
    g_log_filename.trim();
    if (g_log_filename.length() == 0) {
        Serial.println("!!! Логгер C3 вернул пустое имя файла.");
        return;
    }
    g_log_start_ms    = millis();            // <-- точка отсчёта времени лога
    g_openlog_isLogging = true;
    Serial.printf(">>> Logger C3: Начат лог в файл %s\n", g_log_filename.c_str());
}

void openLogStop() {
    if (!g_openlog_isLogging) return;
    g_openlog_isLogging = false;             // сначала останавливаем поток данных
    OpenLog.flush();
    loggerSendLine("#STOP");                 // C3 закрывает файл
    loggerReadLine(1000);
    Serial.println(">>> Logger C3: Логирование остановлено (" + g_log_filename + ").");
}

void openLogClear() {
    g_openlog_isLogging = false;
    if (!loggerPing()) {
        Serial.println("!!! Нет ответа от логгера C3.");
        return;
    }
    loggerSendLine("#CLEAR");                // C3 стирает LOG_*.TXT
    loggerReadLine(2000);
    Serial.println(">>> Logger C3: SD очищена.");
}



//RELAY
void turnAllRelaysOff() {
    for (uint8_t relay = 0; relay < 4; relay++) {
        digitalWrite(relayPins[relay], RELAY_OFF);
    }
}

void setRelay(uint8_t relayNumber, bool enabled) {
    if (relayNumber >= 4) return;
    digitalWrite(relayPins[relayNumber], enabled ? RELAY_ON : RELAY_OFF);
}

bool isModeSafe(const SwitchingMode& mode) {
    for (uint8_t firstInput = 0; firstInput < 4; firstInput++) {
        uint8_t output = mode.outputForInput[firstInput];
        if (output < 1 || output > 4) return false;
        for (uint8_t secondInput = firstInput + 1; secondInput < 4; secondInput++) {
            if (mode.outputForInput[firstInput] == mode.outputForInput[secondInput]) return false;
        }
    }
    if (mode.relayState[0] != mode.relayState[2]) return false;
    if (mode.relayState[1] != mode.relayState[3]) return false;
    return true;
}

bool applyMode(uint8_t modeIndex) {
    if (modeIndex >= MODE_COUNT) return false;
    const SwitchingMode& mode = modes[modeIndex];
    if (!isModeSafe(mode)) {
        Serial.println("!!! ОШИБКА: в таблице обнаружен опасный режим! Переключение отменено.");
        return false;
    }
    
    turnAllRelaysOff();
    delay(SWITCH_DELAY_MS); // Ждем физического переключения контактов
    
    for (uint8_t relay = 0; relay < 4; relay++) {
        setRelay(relay, mode.relayState[relay]);
    }
    currentModeIndex = modeIndex;
    Serial.printf(">>> РЕЛЕ: Установлен режим %c (%s)\n", mode.command, mode.description);
    return true;
}

int8_t findModeByCommand(char command) {
    for (uint8_t i = 0; i < MODE_COUNT; i++) {
        if (modes[i].command == command) return i;
    }
    return -1;
}

void controlLed(int channel, LedParams params, bool isActive) {
  if (!isActive || params.pwm == 0) {
    ledcWriteChannel(channel, 0);
    return;
  }

  if (params.freq == -1) {
    ledcWriteChannel(channel, params.pwm);
  } else {
    unsigned long periodMs = 1000UL / max(1, params.freq);
    if ((millis() % periodMs) < (periodMs / 2)) {
      ledcWriteChannel(channel, params.pwm);
    } else {
      ledcWriteChannel(channel, 0);
    }
  }
}


//PREDICTIONS


void buffer_add(float value) {
    adc_buffer[buf_head] = value;
    buf_head = (buf_head + 1) % WINDOW_SIZE;
    if (buf_head == 0) buf_ready = true;
}

void buffer_linearize() {
    // Копируем кольцевой буфер в линейный массив
    // от самого старого к самому новому
    for (int i = 0; i < WINDOW_SIZE; i++) {
        model_input[i] = adc_buffer[(buf_head + i) % WINDOW_SIZE];
    }
}

int run_inference() {
    buffer_linearize();
    
    unsigned long t_start = micros();
    
    int predicted;
    #if USE_MODEL == 0
        predicted = predict_dt(model_input);
    #else
        predicted = predict_forest(model_input);
    #endif
    
    unsigned long t_elapsed = micros() - t_start;
    
    // Статистика
    total_inferences++;
    inference_time_sum += t_elapsed;
    if (predicted == 1) total_class1++;
    
    // Лог каждые 50 предсказаний
    if (total_inferences % 50 == 0) {
        float avg_time = (float)inference_time_sum / total_inferences;
        float class1_pct = 100.0f * total_class1 / total_inferences;
        Serial.printf("[STAT] inferences=%lu, avg_time=%.1f us, "
                      "class1=%.1f%%\n",
                      total_inferences, avg_time, class1_pct);
    }
    
    return predicted;
}

void activate_action() {
    if (action_active) return;  // уже активно
    action_active = true;
    
    // digitalWrite(BUZZER_PIN, HIGH);
    parseUnifiedCommand(STIM_CMD);
    Serial.println(">>> ACTION ACTIVATED <<<");
    
    // Можно отправить по WiFi/BLE
    // Можно записать в EEPROM/SPIFFS
    // Можно запустить мотор/сервопривод и т.д.
}

void deactivate_action() {
    if (!action_active) return;  // уже неактивно
    action_active = false;
    Serial.println(">>> ACTION DEACTIVATED <<<");
}

void handle_simple_timer(int predicted) {
    if (predicted == 1) {
        if (!class1_timing) {
            class1_timing = true;
            class1_first_seen = millis();
            Serial.println("[TIMER] Class 1 detected, starting timer...");
        }
        
        if (class1_timing && !timer_triggered) {
            if (millis() > g_global_stop_time_ms+COOLDOWN_MS){
                if (millis() - class1_first_seen >= CLASS1_HOLD_MS) {
                    timer_triggered = true;
                    activate_action();
                    Serial.printf("[TIMER] Class 1 held for %d ms -> ACTION!\n",
                                CLASS1_HOLD_MS);
                }
            }
        }
    } else {
        if (class1_timing) {
            Serial.println("[TIMER] Class 1 interrupted, reset.");
        }
        class1_timing = false;
        timer_triggered = false;
        deactivate_action();
    }

}

//predictions-end






void disableChopOnly() {
  // 1. Читаем текущее состояние регистра MODE0 (адрес 0x02)
  // Используем правильное имя функции из вашей библиотеки: readReg
  uint8_t current_mode0 = readReg(0x02); 

  // 2. Сбрасываем в 0 только старший 7-й бит (CHOP), 
  // сохраняя все остальные биты (0x7F = 0b01111111)
  uint8_t new_mode0 = current_mode0 & 0x7F; 

  // 3. Записываем обновленное значение обратно в АЦП
  // Используем правильное имя функции из вашей библиотеки: writeReg
  writeReg(0x02, new_mode0); 
}




void setup() {

    // Инфо
    #if USE_MODEL == 0
        Serial.println("Model: Decision Tree");
    #else
        Serial.println("Model: Random Forest");
    #endif

    Serial.printf("Window: %d samples\n", WINDOW_SIZE);
    Serial.printf("Inference interval: %d ms\n", INFER_INTERVAL_MS);
    Serial.printf("Hold time: %d ms\n", CLASS1_HOLD_MS);





    if (!ledcAttachChannel(ledPin, pwmFreq, pwmResolution, ledPwmChannel)) {
    Serial.println("ERROR: ledcAttachChannel failed");
    }
    ledcWriteChannel(ledPwmChannel, 0);

    for (uint8_t relay = 0; relay < 4; relay++) {
        pinMode(relayPins[relay], OUTPUT);
    }
    turnAllRelaysOff();
    currentModeIndex = 0; // По умолчанию режим '0' (все выключены)


    analogReadResolution(12);

    // WiFi.mode(WIFI_OFF); // УДАЛЕНО: по вашему требованию
    // btStop();  // <-- УДАЛЕНО: Bluetooth теперь НУЖЕН — связь идёт по BLE!
    Serial.begin(921600); // это SerialBLE.begin(): стартует USB Serial + BLE-сервер
    delay(200);
    Serial.println("\n=== SYSTEM ===");

    // Инициализация OpenLog
    OpenLog.setTxBufferSize(512);
    OpenLog.begin(OPENLOG_BAUD, SERIAL_8N1, OPENLOG_RX, OPENLOG_TX);
    KcxSerial.begin(9600, SERIAL_8N1, KCX_RX, KCX_TX);

    analogReadResolution(12);

    // Инициализация структур каналов
    initChannelStruct(g_ch[0], CH1_PIN_DRV_IN1, CH1_PIN_DRV_IN2, CH1_PIN_ISENSE,
                      "CH1", g_ch1_freq_hz, g_ch1_amplitude_ua, g_ch1_form);
    initChannelStruct(g_ch[1], CH2_PIN_DRV_IN1, CH2_PIN_DRV_IN2, CH2_PIN_ISENSE,
                      "CH2", g_ch2_freq_hz, g_ch2_amplitude_ua, g_ch2_form);
    g_active_cal_ch = &g_ch[0];

    pinMode(PIN_CS, OUTPUT); digitalWrite(PIN_CS, HIGH);
    pinMode(PIN_START, OUTPUT); digitalWrite(PIN_START, LOW);
    pinMode(PIN_RESET, OUTPUT);
    digitalWrite(PIN_RESET, HIGH);
    pinMode(PIN_DRDY, INPUT);

    spi.begin(SCK_PIN, MISO_PIN, MOSI_PIN, PIN_CS);

    digitalWrite(PIN_RESET, LOW);
    delay(10);
    digitalWrite(PIN_RESET, HIGH);
    delay(100);
    sendCmd(CMD_RESET);
    delay(50);

    uint8_t id = readReg(REG_ID);
    Serial.printf("ID = 0x%02X\n", id);
    if (id == 0x00 || id == 0xFF) {
        Serial.println("!!! SPI ADC не подключен или не отвечает. Продолжаем без ADC.");
        g_adc_ok = false;
    } else {
        g_adc_ok = true;
        disableChopOnly();

        configADC(adc_pga, adc_dr, adc_filter, adc_mux);
        //configADC(PGA_16, DR_100, FILTER_SINC1, INPMUX_CUR); //HERE CH TO CUR WAS AIN0_AIN3  FILTER_FIR
        delay(20);
        Serial.printf("MODE1=0x%02X MODE2=0x%02X INPMUX=0x%02X\n",
                      readReg(REG_MODE1), readReg(REG_MODE2), readReg(REG_INPMUX));
        delay(100);
        digitalWrite(PIN_START, HIGH);
        delay(50);
    }

#if TEST_ENABLED
    // --- Настройка пинов обоих каналов ---
    for (int i = 0; i < 2; i++) {
        pinMode(g_ch[i].pin_in1, OUTPUT);
        pinMode(g_ch[i].pin_in2, OUTPUT);
        pinMode(g_ch[i].pin_isense, INPUT);
        analogSetPinAttenuation(g_ch[i].pin_isense, ADC_11db);

        ledcAttach(g_ch[i].pin_in1, PWM_FREQ, PWM_RES);
        ledcAttach(g_ch[i].pin_in2, PWM_FREQ, PWM_RES);
        ledcWrite(g_ch[i].pin_in1, 0);
        ledcWrite(g_ch[i].pin_in2, 0);
    }

    // Калибровка нуля INA для обоих каналов (при выключенных выходах)
    calibrateIsense(g_ch[0]);
    calibrateIsense(g_ch[1]);

    g_test_start_ms = millis();
    Serial.println(">>> DRV8871 CLOSED-LOOP ready (2 channels)");
#endif
    loadHardcodeCal();

    // ДОБАВЛЕНО: Инициализация аудио LEDC для SAM и бинауральных ритмов
    // audioOut = new AudioOutputLEDC();
    // audioOut->begin();

    // Serial.println("=== Стрим ===");
    // ДОБАВЛЕНО: Инициализация аудио LEDC для SAM и бинауральных ритмов
    //KcxSerial.begin(9600, SERIAL_8N1, KCX_RX, KCX_TX);
    audioOut = new AudioOutputLEDC();
    audioOut->begin();

    // ====== ДОБАВЛЕННЫЙ БЛОК ТАЙМЕРА ======
    esp_timer_create_args_t audio_timer_args = {};
    audio_timer_args.callback = &audio_timer_callback;
    audio_timer_args.name = "audio_binaural";
    audio_timer_args.skip_unhandled_events = true; 

    esp_timer_handle_t audio_timer;
    esp_timer_create(&audio_timer_args, &audio_timer);
    
    // Запускаем таймер с периодом 100 мкс (10 000 Гц). 
    // Это даст идеально чистый синус без загрузки основного ядра!
    esp_timer_start_periodic(audio_timer, 500);
    // =======================================

    Serial.println("=== Стрим ===");

    //MODEL 
    // Заполняем буфер начальными значениями
    Serial.println("Filling buffer...");

    if (g_adc_ok) {
        int i = 0;
        while (i < WINDOW_SIZE) {
            if (digitalRead(PIN_DRDY) == LOW) {
                uint8_t st;
                raw = readData(&st);
                Serial.println(raw); // ВОССТАНОВЛЕН
                buffer_add(raw);
                i++; // Увеличиваем ТОЛЬКО если успешно прочитали значение
            }
            // Здесь можно добавить yield() или задержку, если используется ESP8266/ESP32, чтобы не сработал Watchdog
        }
    }

    buf_ready = true;
    
    Serial.printf("Free heap after init: %d bytes\n", ESP.getFreeHeap());
    Serial.println("System ready!\n");
}

// ===== Оценка шума =====
// ПОЛНОСТЬЮ ВОССТАНОВЛЕНО ИЗ ИСХОДНОГО КОДА
#define NOISE_WINDOW_MS 2000
#define NOISE_BUF_SIZE 4096
static int32_t noise_buf[NOISE_BUF_SIZE];
static uint16_t noise_idx = 0;
static uint32_t noise_t_start = 0;

void compute_and_print_noise() {
    if (noise_idx < 16) {
        noise_idx = 0;
        noise_t_start = millis();
        return;
    }
    double sum = 0;
    int32_t mn = INT32_MAX, mx = INT32_MIN;
    for (uint16_t i = 0; i < noise_idx; i++) {
        sum += noise_buf[i];
        if (noise_buf[i] < mn) mn = noise_buf[i];
        if (noise_buf[i] > mx) mx = noise_buf[i];
    }
    double mean = sum / noise_idx;
    double sq = 0;
    for (uint16_t i = 0; i < noise_idx; i++) {
        double d = noise_buf[i] - mean;
        sq += d * d;
    }
    double rms = sqrt(sq / noise_idx);
    double pp = (double)(mx - mn);
    uint16_t q = noise_idx / 4;
    double m1 = 0, m2 = 0;
    for (uint16_t i = 0; i < q; i++) m1 += noise_buf[i];
    for (uint16_t i = noise_idx - q; i < noise_idx; i++) m2 += noise_buf[i];
    m1 /= q; m2 /= q;
    double drift = m2 - m1;
    uint32_t dt_ms = millis() - noise_t_start;
    float fs = (dt_ms > 0) ? (1000.0f * noise_idx / dt_ms) : 0.0f;
    Serial.printf("# NOISE N=%u fs=%.1f mean=%.1f RMS=%.2f PP=%.0f drift=%.1f\n", noise_idx, fs, mean, rms, pp, drift);
    noise_idx = 0;
    noise_t_start = millis();
}
static uint32_t lastOpenLogTelemetryMs = 0;
void loop() {
    // ДОБАВЛЕНО: Таймер глобального отключения (команда timeXX)
    // if (g_global_stop_time_ms > 0 && millis() > g_global_stop_time_ms) {
    //     g_global_stop_time_ms = 0;
    //     turnAllRelaysOff();
    //     g_ledActive = false;
    //     audioEnabled = false;
    //     g_ch[0].target_amplitude_ua = 0.0f;
    //     g_ch[1].target_amplitude_ua = 0.0f;
    //     Serial.println(">>> Global Timer Elapsed. All off.");
    // }
    if (g_global_stop_time_ms > 0 && millis() > g_global_stop_time_ms) {
        g_global_stop_time_ms = 0; turnAllRelaysOff(); g_ledActive = false; audioEnabled = false;
        g_ch[0].target_amplitude_ua = 0.0f; g_ch[1].target_amplitude_ua = 0.0f;
        ledcWrite(g_ch[0].pin_in1, 0); ledcWrite(g_ch[0].pin_in2, 0); // Аппаратный ноль
        ledcWrite(g_ch[1].pin_in1, 0); ledcWrite(g_ch[1].pin_in2, 0); // Аппаратный ноль
        ledcOut(0, 0); // Обнуляем звук
        Serial.println(">>> Global Timer Elapsed. ALL OFF.");
    }



    controlLed(ledPwmChannel, g_ledParams, g_ledActive);
    // ===== ЭХО-ТЕСТ: печатаем каждый принятый байт =====
    static char    cmdBuf[512]; // Увеличено для длинных команд
    static uint16_t cmdLen = 0; // Заменено на uint16_t
    
    // ДОБАВЛЕНО/ИЗМЕНЕНО: Генерация звука (смешивание)
    // if (audioEnabled && g_pending_sam_text.length() == 0) {
    //     mixWrite(AUD_PWM_MAX / 2);
    // }

    while (Serial.available()) {
        char ch = (char)Serial.read();

        // Байтовое эхо ОТКЛЮЧЕНО: оно засоряло канал и консоль приложения
        // (на каждый принятый символ уходила целая строка ответа).
        // Для отладки по кабелю можно раскомментировать:
        // Serial.printf("[RX byte=%d '%c']\n", (int)ch, (ch >= 32 ? ch : '?'));

        if (ch == '\n' || ch == '\r') {
            if (cmdLen > 0) {
                cmdBuf[cmdLen] = '\0';
                char cmd = cmdBuf[0];
                String arg = (cmdLen > 1) ? String(&cmdBuf[1]) : String("");
                arg.trim();
                handleSerialCommand(cmd, arg);
                cmdLen = 0;
            }
        } else {
            if (cmdLen < sizeof(cmdBuf) - 1) {
                cmdBuf[cmdLen++] = ch;
            }
        }
    }

// #if TEST_ENABLED
//     static uint32_t lastStimMicros = 0;
//     uint32_t now = micros();
//     uint32_t dt_us = now - lastStimMicros;
//     if (dt_us >= 1000) {
//         lastStimMicros = now;
//         float dt_s = (float)dt_us * 1e-6f;   // реальный шаг в секундах

//         // --- КАНАЛ 1 ---
//         updateTestSignal(g_ch[0], dt_s);
//         calibrationStep(g_ch[0]);
//         checkStep(g_ch[0]);

//         // --- КАНАЛ 2 ---
//         updateTestSignal(g_ch[1], dt_s);
//         calibrationStep(g_ch[1]);
//         checkStep(g_ch[1]);
//     }
// #endif
// #if TEST_ENABLED
//     static uint32_t lastStimMicros = 0;
//     uint32_t now = micros();
//     uint32_t dt_us = now - lastStimMicros;
//     if (dt_us >= 1000) {
//         lastStimMicros = now;
#if TEST_ENABLED
    static uint32_t lastStimMicros = 0;
    uint32_t nowUs = micros();
    uint32_t dt_us = nowUs - lastStimMicros;
    if (dt_us >= 1000) {
        lastStimMicros = nowUs;


        float dt_s = (float)dt_us * 1e-6f;

        // Идет ли калибровка/проверка хоть на одном канале?
        // CAL_DONE = калибровка завершена, канал НЕ занят
        bool cal_busy = (g_ch[0].cal_state != CAL_IDLE && g_ch[0].cal_state != CAL_DONE) || g_ch[0].check_active ||
                        (g_ch[1].cal_state != CAL_IDLE && g_ch[1].cal_state != CAL_DONE) || g_ch[1].check_active;

        if (cal_busy) {
            // КАК В ОРИГИНАЛЕ: работает ТОЛЬКО калибруемый канал,
            // второй полностью заглушен
            StimChannel &act = *g_active_cal_ch;
            StimChannel &oth = (g_active_cal_ch == &g_ch[0]) ? g_ch[1] : g_ch[0];

            ledcWrite(oth.pin_in1, 0);
            ledcWrite(oth.pin_in2, 0);
            oth.integral = 0.0f;   // чтобы ПИ второго канала не накопил ошибку за время простоя

            updateTestSignal(act, dt_s);
            calibrationStep(act);
            checkStep(act);
        } else {
            // Обычный режим — оба канала
            updateTestSignal(g_ch[0], dt_s);
            calibrationStep(g_ch[0]);
            checkStep(g_ch[0]);

            updateTestSignal(g_ch[1], dt_s);
            calibrationStep(g_ch[1]);
            checkStep(g_ch[1]);
        }
    }
#endif
    if ((g_log_enabled && g_adc_ok) && (digitalRead(PIN_DRDY) == LOW)) {
        // if (digitalRead(PIN_DRDY) == LOW) {
            uint8_t st;
            raw = readData(&st);
            Serial.println(raw); // ВОССТАНОВЛЕНО
            buffer_add(raw);
        // }
            // --- ДОБАВЛЕНО: Максимально быстрая запись raw в OpenLog ---
            // Пишем короткую строку, чтобы экономить пропускную способность UART
            // if (g_openlog_isLogging && OpenLog.availableForWrite() >= 16) {
            //     OpenLog.printf("R=%.0f\n", raw); 
            // }
        if (g_openlog_isLogging && OpenLog.availableForWrite() >= 32) {
            OpenLog.printf("T=%lu R=%.0f\n", (unsigned long)logElapsedMs(), raw);
        }

    } 

//predictions
    int predicted = -1;
    // ---- Инференс ----
    // if (buf_ready && (now - last_infer_time >= INFER_INTERVAL_MS)) {
    //     last_infer_time = now;
    uint32_t nowMsInfer = millis();
    if (buf_ready && (nowMsInfer - last_infer_time >= (uint32_t)INFER_INTERVAL_MS)) {
        last_infer_time = nowMsInfer;        
        predicted = run_inference();
        handle_simple_timer(predicted);
    }  else {predicted = -1;}





    static uint32_t lastPrintMs = 0;
    uint32_t nowMs = millis();

    // if (g_log_enabled && nowMs - lastPrintMs >= 20) {
    //     // БЫЛО 5 мс (200 строк/с ≈ 30 КБ/с) — это выше пропускной способности
    //     // BLE-notify, буфер переполнялся, строки терялись, связь рвалась.
    //     // 20 мс = 50 строк/с — надёжно для BLE и более чем достаточно для глаз.
    //     lastPrintMs = nowMs;
    // if (g_log_enabled && nowMs - lastPrintMs >= 20) {
    //     lastPrintMs = nowMs; //HERE - UNCOMMENT
    //     Serial.printf("Predicted:%.1f,Action:%.1f,Shunt1_mV:%.1f,Meas1_mA:%.3f,Exp1_mA:%.3f,Duty1:%d,Base1_mA:%.3f,CAL1:%d,Shunt2_mV:%.1f,Meas2_mA:%.3f,Exp2_mA:%.3f,Duty2:%d,Base2_mA:%.3f,CAL2:%d\n",
    //                   predicted, action_active, g_ch[0].log_shunt_mv, g_ch[0].log_measured_mA, g_ch[0].log_target_mA,
    //                   g_ch[0].log_duty, g_ch[0].baseline_current_mA, (int)g_ch[0].cal_valid,
    //                   g_ch[1].log_shunt_mv, g_ch[1].log_measured_mA, g_ch[1].log_target_mA,
    //                   g_ch[1].log_duty, g_ch[1].baseline_current_mA, (int)g_ch[1].cal_valid);
    // }
    if (g_log_enabled && nowMs - lastPrintMs >= 5) {
        lastPrintMs = nowMs; //HERE - UNCOMMENT
        // Serial.printf("Predicted:%.1f,Action:%d,Shunt1_mV:%.1f,Meas1_mA:%.3f,Exp1_mA:%.3f,Duty1:%d,Base1_mA:%.3f,CAL1:%d,Shunt2_mV:%.1f,Meas2_mA:%.3f,Exp2_mA:%.3f,Duty2:%d,Base2_mA:%.3f,CAL2:%d\n",
        //                 predicted, 
        //                 (int)action_active, // <-- ИСПРАВЛЕНО (%d и (int))
            Serial.printf("Predicted:%d,Action:%d,Shunt1_mV:%.1f,Meas1_mA:%.3f,Exp1_mA:%.3f,Duty1:%d,Base1_mA:%.3f,CAL1:%d,Shunt2_mV:%.1f,Meas2_mA:%.3f,Exp2_mA:%.3f,Duty2:%d,Base2_mA:%.3f,CAL2:%d\n",
                    predicted, // <-- Теперь %d правильно прочитает int
                    (int)action_active, 
                        g_ch[0].log_shunt_mv, g_ch[0].log_measured_mA, g_ch[0].log_target_mA,
                        g_ch[0].log_duty, g_ch[0].baseline_current_mA, (int)g_ch[0].cal_valid,
                        g_ch[1].log_shunt_mv, g_ch[1].log_measured_mA, g_ch[1].log_target_mA,
                        g_ch[1].log_duty, g_ch[1].baseline_current_mA, (int)g_ch[1].cal_valid);
    }
    // Пишем в лог без блокировки (если есть место в буфере TX).
    // Буфер 128 байт, поэтому проверяем availableForWrite().
    // Если g_openlog_isLogging включен, данные будут сливаться как только UART освобождается.
    // if (g_openlog_isLogging && OpenLog.availableForWrite() >= 200) {
    //     OpenLog.printf("R=%.1f|", raw);
    //     OpenLog.printf("CH1:F=%.1f,A=%.1f,Fm=%d,T=%.3f,M=%.3f,S=%.1f,D=%d,B=%.3f,C=%d|",
    //         g_ch[0].freq_hz, g_ch[0].target_amplitude_ua, g_ch[0].form,
    //         g_ch[0].log_target_mA, g_ch[0].log_measured_mA, g_ch[0].log_shunt_mv, g_ch[0].log_duty, g_ch[0].baseline_current_mA, (int)g_ch[0].cal_valid);
    //     OpenLog.printf("CH2:F=%.1f,A=%.1f,Fm=%d,T=%.3f,M=%.3f,S=%.1f,D=%d,B=%.3f,C=%d\n",
    //         g_ch[1].freq_hz, g_ch[1].target_amplitude_ua, g_ch[1].form,
    //         g_ch[1].log_target_mA, g_ch[1].log_measured_mA, g_ch[1].log_shunt_mv, g_ch[1].log_duty, g_ch[1].baseline_current_mA, (int)g_ch[1].cal_valid);
    // }

    
    
    // Записываем остальную телеметрию каждые 500 мс (2 раза в секунду)
    if (g_openlog_isLogging && (nowMs - lastOpenLogTelemetryMs >= 1000)) {
        if (OpenLog.availableForWrite() >= 250) { 
            lastOpenLogTelemetryMs = nowMs; // Сбрасываем таймер только если успешно записали
            
            // Добавляем маркер TEL|, чтобы отличать эту строку от R=...
            // OpenLog.printf("TEL|");
            // OpenLog.printf("Predstim: %d|", predstim);
            // OpenLog.printf("STIM_CMD:"); // Убрал c_str() баг, который мог крашить
            // OpenLog.print(STIM_CMD);
    
            // OpenLog.printf("|INFER_INTERVAL_MS:%d,CLASS1_HOLD_MS:%d, COOLDOWN_MS:%d|", INFER_INTERVAL_MS, CLASS1_HOLD_MS, COOLDOWN_MS);
            OpenLog.printf("T=%lu TEL|", (unsigned long)logElapsedMs());
            OpenLog.printf("Predstim: %d|", predstim);
            OpenLog.printf("STIM_CMD:");
            OpenLog.print(STIM_CMD);
            OpenLog.printf("|INFER_INTERVAL_MS:%d,CLASS1_HOLD_MS:%d, COOLDOWN_MS:%d|",
                        INFER_INTERVAL_MS, CLASS1_HOLD_MS, COOLDOWN_MS);    


            OpenLog.printf("Predicted:%d,Action:%d|", predicted, (int)action_active);

            int taskNow = (g_task_manual >= 0) ? g_task_manual : predicted;
            OpenLog.printf("TASK:%d%s|", taskNow, (g_task_manual >= 0 ? "M" : "A"));

            OpenLog.printf("CH1:F=%.1f,A=%.1f,Fm=%d,T=%.3f,M=%.3f,S=%.1f,D=%d,B=%.3f,C=%d|",
                g_ch[0].freq_hz, g_ch[0].target_amplitude_ua, g_ch[0].form,
                g_ch[0].log_target_mA, g_ch[0].log_measured_mA, g_ch[0].log_shunt_mv, g_ch[0].log_duty, g_ch[0].baseline_current_mA, (int)g_ch[0].cal_valid);
            OpenLog.printf("CH2:F=%.1f,A=%.1f,Fm=%d,T=%.3f,M=%.3f,S=%.1f,D=%d,B=%.3f,C=%d|",
                g_ch[1].freq_hz, g_ch[1].target_amplitude_ua, g_ch[1].form,
                g_ch[1].log_target_mA, g_ch[1].log_measured_mA, g_ch[1].log_shunt_mv, g_ch[1].log_duty, g_ch[1].baseline_current_mA, (int)g_ch[1].cal_valid);
            
            OpenLog.printf("LED:A=%d,P=%d,F=%d|REL:%d|AUD:A=%d,S=%d,B=%d,FL=%.1f,FR=%.1f\n",
                g_ledActive, g_ledParams.pwm, g_ledParams.freq, currentModeIndex,
                audioEnabled, g_sam_loud, g_beat_loud, freqL, freqR);
        }
    }


}