#include <Arduino.h>
#include "ml_model.h"   // Сгенерированный файл с моделями

// ================================================================
// КОНФИГУРАЦИЯ — подстрой под свой проект
// ================================================================
#define ADC_PIN             34       // GPIO для ADC
#define SAMPLE_INTERVAL_MS  10       // Интервал сэмплирования (мс)
#define INFER_INTERVAL_MS   100      // Интервал инференса (мс)
#define CLASS1_HOLD_MS      3000     // Удержание класса 1 (мс) = n секунд

// Пины действий
#define RELAY_PIN           25
#define LED_PIN             2
#define BUZZER_PIN          26

// Выбор модели: 0 = Decision Tree, 1 = Random Forest
#define USE_MODEL           1

// Логика удержания: 0=простой таймер, 1=голосование, 2=EMA, 3=FSM
#define HOLD_LOGIC          1

// Для логики голосования
#define VOTE_WINDOW         30
#define VOTE_THRESHOLD      0.8f
#define VOTE_DEACTIVATE     0.3f

// Для EMA
#define EMA_ALPHA           0.15f
#define EMA_ACTIVATE        0.7f
#define EMA_DEACTIVATE      0.3f

// ================================================================
// ГЛОБАЛЬНЫЕ ПЕРЕМЕННЫЕ
// ================================================================

// Кольцевой буфер ADC
float adc_buffer[WINDOW_SIZE];
int buf_head = 0;
bool buf_ready = false;

// Входной массив для модели (линеаризованный из кольцевого)
float model_input[WINDOW_SIZE];

// Тайминги
unsigned long last_sample_time = 0;
unsigned long last_infer_time = 0;

// Состояние действий
bool action_active = false;

// --- Простой таймер ---
unsigned long class1_first_seen = 0;
bool class1_timing = false;
bool timer_triggered = false;

// --- Голосование ---
int vote_history[VOTE_WINDOW];
int vote_idx = 0;
bool vote_filled = false;

// --- EMA ---
float ema_value = 0.0f;
bool ema_triggered = false;

// --- FSM ---
enum FSMState { 
    S_IDLE, 
    S_DETECTING, 
    S_ACTIVE, 
    S_COOLDOWN 
};
FSMState fsm_state = S_IDLE;
unsigned long fsm_entry_time = 0;
int fsm_consecutive = 0;
#define FSM_CONFIRM_COUNT   10
#define FSM_COOLDOWN_MS     5000

// Статистика
unsigned long total_inferences = 0;
unsigned long total_class1 = 0;
unsigned long inference_time_sum = 0;

// ================================================================
// ФУНКЦИИ: Буфер
// ================================================================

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

// ================================================================
// ФУНКЦИИ: Инференс
// ================================================================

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

// ================================================================
// ФУНКЦИИ: Логика удержания
// ================================================================

// --- Вариант 0: Простой таймер ---
void handle_simple_timer(int predicted) {
    if (predicted == 1) {
        if (!class1_timing) {
            class1_timing = true;
            class1_first_seen = millis();
            Serial.println("[TIMER] Class 1 detected, starting timer...");
        }
        
        if (class1_timing && !timer_triggered) {
            if (millis() - class1_first_seen >= CLASS1_HOLD_MS) {
                timer_triggered = true;
                activate_action();
                Serial.printf("[TIMER] Class 1 held for %d ms -> ACTION!\n",
                              CLASS1_HOLD_MS);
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

// --- Вариант 1: Скользящее голосование ---
void handle_voting(int predicted) {
    // Добавляем в историю
    vote_history[vote_idx] = predicted;
    vote_idx = (vote_idx + 1) % VOTE_WINDOW;
    if (vote_idx == 0) vote_filled = true;
    
    if (!vote_filled) return;
    
    // Считаем долю класса 1
    int count1 = 0;
    for (int i = 0; i < VOTE_WINDOW; i++) {
        if (vote_history[i] == 1) count1++;
    }
    float ratio = (float)count1 / VOTE_WINDOW;
    
    if (ratio >= VOTE_THRESHOLD && !action_active) {
        activate_action();
        Serial.printf("[VOTE] Ratio=%.2f >= %.2f -> ACTION!\n", 
                      ratio, VOTE_THRESHOLD);
    } else if (ratio < VOTE_DEACTIVATE && action_active) {
        deactivate_action();
        Serial.printf("[VOTE] Ratio=%.2f < %.2f -> DEACTIVATE\n", 
                      ratio, VOTE_DEACTIVATE);
    }
}

// --- Вариант 2: Экспоненциальное сглаживание ---
void handle_ema(int predicted) {
    float input_val = (predicted == 1) ? 1.0f : 0.0f;
    ema_value = EMA_ALPHA * input_val + (1.0f - EMA_ALPHA) * ema_value;
    
    if (ema_value >= EMA_ACTIVATE && !ema_triggered) {
        ema_triggered = true;
        activate_action();
        Serial.printf("[EMA] value=%.3f >= %.2f -> ACTION!\n", 
                      ema_value, EMA_ACTIVATE);
    } else if (ema_value < EMA_DEACTIVATE && ema_triggered) {
        ema_triggered = false;
        deactivate_action();
        Serial.printf("[EMA] value=%.3f < %.2f -> DEACTIVATE\n", 
                      ema_value, EMA_DEACTIVATE);
    }
}

// --- Вариант 3: Конечный автомат ---
void handle_fsm(int predicted) {
    unsigned long now = millis();
    
    switch (fsm_state) {
        case S_IDLE:
            if (predicted == 1) {
                fsm_state = S_DETECTING;
                fsm_entry_time = now;
                fsm_consecutive = 1;
                Serial.println("[FSM] IDLE -> DETECTING");
            }
            break;
            
        case S_DETECTING:
            if (predicted == 1) {
                fsm_consecutive++;
                bool time_ok = (now - fsm_entry_time) >= CLASS1_HOLD_MS;
                bool count_ok = fsm_consecutive >= FSM_CONFIRM_COUNT;
                
                if (time_ok || count_ok) {
                    fsm_state = S_ACTIVE;
                    fsm_entry_time = now;
                    activate_action();
                    Serial.printf("[FSM] DETECTING -> ACTIVE "
                                  "(count=%d, time=%lu ms)\n",
                                  fsm_consecutive, now - fsm_entry_time);
                }
            } else {
                fsm_state = S_IDLE;
                fsm_consecutive = 0;
                Serial.printf("[FSM] DETECTING -> IDLE "
                              "(interrupted after %d)\n", fsm_consecutive);
            }
            break;
            
        case S_ACTIVE:
            if (predicted != 1) {
                fsm_state = S_COOLDOWN;
                fsm_entry_time = now;
                deactivate_action();
                Serial.println("[FSM] ACTIVE -> COOLDOWN");
            }
            // Пока активно — можно делать периодические действия
            break;
            
        case S_COOLDOWN:
            if (now - fsm_entry_time >= FSM_COOLDOWN_MS) {
                fsm_state = S_IDLE;
                Serial.println("[FSM] COOLDOWN -> IDLE");
            }
            break;
    }
}

// Диспетчер
void handle_prediction(int predicted) {
    #if HOLD_LOGIC == 0
        handle_simple_timer(predicted);
    #elif HOLD_LOGIC == 1
        handle_voting(predicted);
    #elif HOLD_LOGIC == 2
        handle_ema(predicted);
    #elif HOLD_LOGIC == 3
        handle_fsm(predicted);
    #endif
}

// ================================================================
// ФУНКЦИИ: Действия
// ================================================================

void activate_action() {
    if (action_active) return;  // уже активно
    action_active = true;
    
    digitalWrite(RELAY_PIN, HIGH);
    digitalWrite(LED_PIN, HIGH);
    // digitalWrite(BUZZER_PIN, HIGH);
    
    Serial.println(">>> ACTION ACTIVATED <<<");
    
    // Можно отправить по WiFi/BLE
    // Можно записать в EEPROM/SPIFFS
    // Можно запустить мотор/сервопривод и т.д.
}

void deactivate_action() {
    if (!action_active) return;  // уже неактивно
    action_active = false;
    
    digitalWrite(RELAY_PIN, LOW);
    digitalWrite(LED_PIN, LOW);
    // digitalWrite(BUZZER_PIN, LOW);
    
    Serial.println(">>> ACTION DEACTIVATED <<<");
}

// ================================================================
// SETUP & LOOP
// ================================================================
// Добавь в loop() для управления через Serial:

void processSerialCommands() {
    if (Serial.available()) {
        String cmd = Serial.readStringUntil('\n');
        cmd.trim();
        
        if (cmd == "status") {
            Serial.printf("State: %s\n", action_active ? "ACTIVE" : "IDLE");
            Serial.printf("Inferences: %lu\n", total_inferences);
            Serial.printf("Heap: %d\n", ESP.getFreeHeap());
            Serial.printf("EMA: %.3f\n", ema_value);
        }
        else if (cmd == "reset") {
            action_active = false;
            class1_timing = false;
            timer_triggered = false;
            ema_value = 0;
            fsm_state = S_IDLE;
            deactivate_action();
            Serial.println("System reset.");
        }
        else if (cmd == "test") {
            // Один инференс с выводом
            int pred = run_inference();
            Serial.printf("Test prediction: Class %d\n", pred);
        }
        else if (cmd == "buffer") {
            // Вывод текущего буфера
            buffer_linearize();
            for (int i = 0; i < WINDOW_SIZE; i++) {
                Serial.printf("%.0f ", model_input[i]);
            }
            Serial.println();
        }
        else if (cmd.startsWith("model ")) {
            // Переключение модели в рантайме (потребует доп. логики)
            Serial.println("Model switching at runtime not implemented.");
        }
    }
}

void setup() {
    Serial.begin(115200);
    delay(1000);
    
    Serial.println("================================");
    Serial.println("ESP32 ML Inference System");
    Serial.println("================================");
    
    // Пины
    pinMode(ADC_PIN, INPUT);
    pinMode(RELAY_PIN, OUTPUT);
    pinMode(LED_PIN, OUTPUT);
    pinMode(BUZZER_PIN, OUTPUT);
    
    digitalWrite(RELAY_PIN, LOW);
    digitalWrite(LED_PIN, LOW);
    digitalWrite(BUZZER_PIN, LOW);
    
    // ADC
    analogReadResolution(12);
    analogSetAttenuation(ADC_11db);
    
    // Инфо
    #if USE_MODEL == 0
        Serial.println("Model: Decision Tree");
    #else
        Serial.println("Model: Random Forest");
    #endif
    
    #if HOLD_LOGIC == 0
        Serial.println("Logic: Simple Timer");
    #elif HOLD_LOGIC == 1
        Serial.println("Logic: Voting");
    #elif HOLD_LOGIC == 2
        Serial.println("Logic: EMA");
    #elif HOLD_LOGIC == 3
        Serial.println("Logic: FSM");
    #endif
    
    Serial.printf("Window: %d samples\n", WINDOW_SIZE);
    Serial.printf("Sample interval: %d ms\n", SAMPLE_INTERVAL_MS);
    Serial.printf("Inference interval: %d ms\n", INFER_INTERVAL_MS);
    Serial.printf("Hold time: %d ms\n", CLASS1_HOLD_MS);
    Serial.printf("Free heap: %d bytes\n", ESP.getFreeHeap());
    
    // Заполняем буфер начальными значениями
    Serial.println("Filling buffer...");
    for (int i = 0; i < WINDOW_SIZE; i++) {
        buffer_add((float)analogRead(ADC_PIN));
        delay(SAMPLE_INTERVAL_MS);
    }
    buf_ready = true;
    
    Serial.printf("Free heap after init: %d bytes\n", ESP.getFreeHeap());
    Serial.println("System ready!\n");
}

void loop() {
    unsigned long now = millis();
    
    // ---- Сэмплирование ADC ----
    if (now - last_sample_time >= SAMPLE_INTERVAL_MS) {
        last_sample_time = now;
        
        // Можно усреднить несколько чтений для стабильности
        int raw = 0;
        const int N_READS = 4;
        for (int i = 0; i < N_READS; i++) {
            raw += analogRead(ADC_PIN);
        }
        float value = (float)raw / N_READS;
        
        buffer_add(value);
    }
    
    // ---- Инференс ----
    if (buf_ready && (now - last_infer_time >= INFER_INTERVAL_MS)) {
        last_infer_time = now;
        
        int predicted = run_inference();
        handle_prediction(predicted);
    }
}