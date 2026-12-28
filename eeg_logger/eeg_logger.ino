// ============================================================================
//  logger_c3.ino  —  логгер на ESP32-C3 (приём UART -> запись на SD)
//
//  Принимает данные от основного ESP32 по UART и пишет их в файлы на SD.
//  Сам сканирует SD и выдаёт следующее имя <BASE>_(N+1).TXT по запросу.
//  База по умолчанию "LOG"; основной ESP32 может задать свою через "#NEW <BASE>".
//
//  ПРОТОКОЛ (строки, завершаются '\n'):
//    Main -> C3:
//      #PING           C3 отвечает "#PONG" (handshake)
//      #NEW [BASE]     C3 сканирует SD по базе (по умолчанию LOG), открывает
//                      <BASE>_(N+1).TXT (append) и отвечает "#OK <BASE>_NNNN.TXT"
//      #STOP           C3 закрывает открытый файл, отвечает "#OK"
//      #CLEAR          C3 удаляет все LOG_*.TXT (и всё остальное по маске), отвечает "#OK"
//      #LS             C3 шлёт "#FILE <name>" для каждого файла, затем "#END"
//      <любая строка без '#' в начале> -> дописывается в открытый файл
//    C3 -> Main:
//      #OK [name] | #PONG | #FILE <name> | #END | #ERR <msg>
//
//  ВАЖНО ПО ПИНАМ (см. настройки ниже):
//    TTL-UART TX в состоянии покоя ДОЛЖЕН быть HIGH (метка/Idle = 1).
//    Вы замерили на C3 GPIO21 = LOW -> скорее всего это НЕ UART-TX.
//    Проверьте, какой пин C3 реально подключён к RX(19) основного ESP32,
//    и укажите его в C3_TX.
// ============================================================================

#include <Arduino.h>
#include <SPI.h>
#include <HardwareSerial.h>
#include <SD.h>
#include <FS.h>

// ---- ПИНЫ UART (ПРОВЕРЬТЕ!) ------------------------------------------------
// RX принимает от main TX(47). Подтверждено: main TX -> GPIO20.
#define C3_RX       20
// TX обратно в main RX(19). TTL-UART TX в idle = HIGH.
// Если указанный пин в покое = LOW -> это не TX, выберите правильный пин!
#define C3_TX       21      // <-- ПРОВЕРЬТЕ; если idle=LOW, замените на реальный TX-пин
#define UART_BAUD   115200

// ---- ПИНЫ SD (SPI, точно как в твоём тесте SD-карты) ----------------------
#define SD_SCK      4
#define SD_MISO     5
#define SD_MOSI     6
#define SD_CS       7
#define SD_FREQ     20000000   // 20 МГц (проверено в тесте; при сбоях записи снизить до 10000000)

// Периодический flush (безопасность при сбое питания). 0 = только на #STOP.
#define FLUSH_MS    2000

HardwareSerial Uart(1);
File   g_logFile;
String g_curName = "";
String g_line    = "";

// ----------------------------------------------------------------------------
//  Настройка SD (SPI, пины как в твоём тесте: SCK=4 MISO=5 MOSI=6 CS=7 @20МГц)
// ----------------------------------------------------------------------------
void initSD() {
    SPI.begin(SD_SCK, SD_MISO, SD_MOSI, SD_CS);   // явная инициализация SPI (как в тесте)
    bool ok = SD.begin(SD_CS, SPI, SD_FREQ);       // SPI-SD
    if (!ok) {
        Serial.println("SD init FAILED");
    } else {
        Serial.println("SD init OK");
        uint8_t cardType = SD.cardType();
        Serial.printf("Card type: %d (1=SD1,2=SD2,3=SDHC/SDXC,4=unknown)\n", cardType);
    }
}

// ----------------------------------------------------------------------------
//  Следующее имя файла: сканируем <base>_*.TXT, берём max(N),
//  возвращаем <base>_(N+1).TXT. База по умолчанию "LOG".
// ----------------------------------------------------------------------------
String nextLogName(const String& base) {
    int maxN = 0;
    String pat = base + "_";
    File root = SD.open("/");
    if (root && root.isDirectory()) {
        File f = root.openNextFile();
        while (f) {
            String nm = String(f.name());
            if (nm.startsWith("/")) nm = nm.substring(1);   // убираем ведущий '/'
            nm.toUpperCase();
            if (nm.startsWith(pat) && nm.endsWith(".TXT")) {
                int n = nm.substring(pat.length(), pat.length() + 4).toInt();
                if (n > maxN) maxN = n;
            }
            f = root.openNextFile();
        }
    }
    char buf[64];
    snprintf(buf, sizeof(buf), "%s_%04d.TXT", base.c_str(), maxN + 1);
    return String(buf);
}

void sendLine(const String& s) {
    Uart.print(s);
    Uart.print('\n');
}

// ----------------------------------------------------------------------------
//  Обработка одной принятой строки
// ----------------------------------------------------------------------------
void processLine(const String& line) {
    if (line.startsWith("#NEW")) {
        if (g_logFile) g_logFile.close();
        // опциональная база: "#NEW" -> "LOG", "#NEW MYBASE" -> "MYBASE"
        String base = "LOG";
        int sp = line.indexOf(' ');
        if (sp >= 0) {
            base = line.substring(sp + 1);
            base.trim();
            base.toUpperCase();
        }
        String name = nextLogName(base);
        g_logFile = SD.open("/" + name, FILE_APPEND);
        if (g_logFile) {
            g_curName = name;
            sendLine("#OK " + name);
            Serial.println("OPENED " + name);
        } else {
            sendLine("#ERR open_failed");
            Serial.println("OPEN FAILED " + name);
        }
    }
    else if (line.startsWith("#STOP")) {
        if (g_logFile) { g_logFile.flush(); g_logFile.close(); }
        sendLine("#OK");
        Serial.println("STOPPED " + g_curName);
        g_curName = "";
    }
    else if (line.startsWith("#CLEAR")) {
        File root = SD.open("/");
        if (root && root.isDirectory()) {
            File f = root.openNextFile();
            while (f) {
                String nm = String(f.name());
                String up = nm; up.toUpperCase();
                if (up.startsWith("LOG_") && up.endsWith(".TXT")) {
                    SD.remove(nm);
                }
                f = root.openNextFile();
            }
        }
        if (g_logFile) { g_logFile.close(); g_curName = ""; }
        sendLine("#OK");
        Serial.println("CLEARED");
    }
    else if (line.startsWith("#PING")) {
        sendLine("#PONG");
    }
    else if (line.startsWith("#LS")) {
        File root = SD.open("/");
        if (root && root.isDirectory()) {
            File f = root.openNextFile();
            while (f) {
                if (!f.isDirectory()) sendLine("#FILE " + String(f.name()));
                f = root.openNextFile();
            }
        }
        sendLine("#END");
    }
    else {
        // Обычная строка данных -> дописываем в открытый файл
        if (g_logFile) {
            g_logFile.println(line);
        }
    }
}

void setup() {
    Serial.begin(115200);
    Uart.begin(UART_BAUD, SERIAL_8N1, C3_RX, C3_TX);
    initSD();
    Serial.printf("Logger C3 ready. RX=%d TX=%d baud=%d\n", C3_RX, C3_TX, UART_BAUD);
}

void loop() {
    // Сбор строки из UART
    while (Uart.available()) {
        int c = Uart.read();
        if (c < 0) break;
        char ch = (char)c;
        if (ch == '\n') {
            processLine(g_line);
            g_line = "";
        } else if (ch != '\r') {
            g_line += ch;
        }
    }

    // Периодический flush открытого файла (безопасность при сбое питания)
    static uint32_t lastFlush = 0;
    if (FLUSH_MS > 0 && g_logFile && (millis() - lastFlush >= (uint32_t)FLUSH_MS)) {
        g_logFile.flush();
        lastFlush = millis();
    }
}
