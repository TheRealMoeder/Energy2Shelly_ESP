#pragma once
#include "config/Configuration.h"

extern AsyncWebSocket wsConsole;
extern volatile bool enableConsoleOutputSerial;
extern volatile bool enableConsoleOutputWeb;

class WebDebugLogger : public Print {
private:
    #ifdef ESP32
        static const size_t QUEUE_SIZE = 4096;
        portMUX_TYPE mux = portMUX_INITIALIZER_UNLOCKED;
        #define LOGGER_LOCK()       portENTER_CRITICAL(&mux)
        #define LOGGER_UNLOCK()     portEXIT_CRITICAL(&mux)
        #define LOGGER_LOCK_ISR()   portENTER_CRITICAL_ISR(&mux)
        #define LOGGER_UNLOCK_ISR() portEXIT_CRITICAL_ISR(&mux)
    #elif defined(ESP8266)
        static const size_t QUEUE_SIZE = 1024;
        #define LOGGER_LOCK()       noInterrupts()
        #define LOGGER_UNLOCK()     interrupts()
        #define LOGGER_LOCK_ISR()   noInterrupts()
        #define LOGGER_UNLOCK_ISR() interrupts()
    #else
        static const size_t QUEUE_SIZE = 512;
        #define LOGGER_LOCK()
        #define LOGGER_UNLOCK()
        #define LOGGER_LOCK_ISR()
        #define LOGGER_UNLOCK_ISR()
    #endif

    // NOTE: Do NOT mark queue volatile so memcpy() works cleanly;
    // head, tail, and droppedBytes are protected by portMUX spinlock.
    char queue[QUEUE_SIZE];
    size_t head = 0;
    size_t tail = 0;
    size_t droppedBytes = 0;

    // Cache WebSocket client presence safely from loop() (Core 1)
    volatile bool hasWebClients = false;

    inline size_t getFreeSpaceUnsafe() const {
        if (head >= tail) {
            return QUEUE_SIZE - (head - tail) - 1;
        }
        return tail - head - 1;
    }

    inline void clearQueueUnsafe() {
        tail = head;
        droppedBytes = 0;
    }

    // Fast, flash-free overflow notice safe for Core 0, Core 1, and ISRs
    void IRAM_ATTR writeOverflowNoticeUnsafe() {
        static const char prefix[] = "\n[Logger Overflow: ";
        static const char suffix[] = "B dropped]\n";

        char numBuf[12];
        size_t val = droppedBytes;
        int numLen = 0;
        do {
            numBuf[numLen++] = '0' + (val % 10);
            val /= 10;
        } while (val > 0 && numLen < (int)sizeof(numBuf));

        size_t totalNotice = (sizeof(prefix) - 1) + numLen + (sizeof(suffix) - 1);
        if (getFreeSpaceUnsafe() <= totalNotice) return;

        for (size_t i = 0; i < sizeof(prefix) - 1; i++) {
            queue[head] = prefix[i];
            head = (head + 1) % QUEUE_SIZE;
        }
        for (int i = numLen - 1; i >= 0; i--) {
            queue[head] = numBuf[i];
            head = (head + 1) % QUEUE_SIZE;
        }
        for (size_t i = 0; i < sizeof(suffix) - 1; i++) {
            queue[head] = suffix[i];
            head = (head + 1) % QUEUE_SIZE;
        }
        droppedBytes = 0;
    }

    inline void IRAM_ATTR writeCharUnsafe(uint8_t character) {
        if (droppedBytes > 0) {
            writeOverflowNoticeUnsafe();
        }
        if (getFreeSpaceUnsafe() > 0) {
            queue[head] = (char)character;
            head = (head + 1) % QUEUE_SIZE;
        } else {
            droppedBytes++;
        }
    }

public:
    void begin(unsigned long baud) {
        Serial.begin(baud);
    }

    void clearQueue() {
        LOGGER_LOCK();
        clearQueueUnsafe();
        LOGGER_UNLOCK();
    }

    // Core 0 & Core 1 safe: ONLY enqueues to RAM under spinlock (never touches Serial or wsConsole)
    virtual size_t write(uint8_t character) override {
        if (!enableConsoleOutputSerial && !(enableConsoleOutputWeb && hasWebClients)) {
            return 1;
        }

        LOGGER_LOCK();
        writeCharUnsafe(character);
        LOGGER_UNLOCK();
        return 1;
    }

    // Core 0 & Core 1 safe block write
    virtual size_t write(const uint8_t *buffer, size_t size) override {
        if (size == 0 || !buffer) return 0;
        if (!enableConsoleOutputSerial && !(enableConsoleOutputWeb && hasWebClients)) {
            return size;
        }

        LOGGER_LOCK();
        for (size_t i = 0; i < size; i++) {
            writeCharUnsafe(buffer[i]);
        }
        LOGGER_UNLOCK();
        return size;
    }

    // ISR safe (IRAM only, no snprintf/flash access)
    void IRAM_ATTR writeFromISR(const char* msg) {
        if (!msg) return;
        if (!enableConsoleOutputSerial && !(enableConsoleOutputWeb && hasWebClients)) {
            return;
        }

        LOGGER_LOCK_ISR();
        while (*msg) {
            writeCharUnsafe((uint8_t)*msg++);
        }
        LOGGER_UNLOCK_ISR();
    }

    // MUST be called regularly in loop() on Core 1: drains ring buffer to Serial & WebSocket
    void handleQueue() {
        bool webActive = enableConsoleOutputWeb && (wsConsole.count() > 0);
        hasWebClients = webActive;

        bool serialActive = enableConsoleOutputSerial;

        if (!serialActive && !webActive) {
            clearQueue();
            return;
        }

        // Snapshot head & tail under lock, then copy a linear chunk out to a local stack buffer
        // so Serial.write() and wsConsole.textAll() never hold the spinlock or race with producers.
        char txBuf[256];
        size_t chunkLen = 0;

        LOGGER_LOCK();
        if (head == tail) {
            LOGGER_UNLOCK();
            return;
        }

        size_t avail = (head >= tail) ? (head - tail) : (QUEUE_SIZE - tail + head);
        if (avail > sizeof(txBuf)) avail = sizeof(txBuf);

        // Prefer stopping right after a newline so WebSocket frames stay line-aligned
        size_t newlinePos = 0;
        for (size_t i = 0; i < avail; i++) {
            char c = queue[(tail + i) % QUEUE_SIZE];
            txBuf[i] = c;
            if (c == '\n') {
                newlinePos = i + 1;
            }
        }

        // If WebSocket is active and can't accept writes yet, wait unless Serial needs to drain a full buffer
        if (webActive && !wsConsole.availableForWriteAll()) {
            if (!serialActive && avail < sizeof(txBuf)) {
                LOGGER_UNLOCK();
                return;
            }
            webActive = false; // Still flush to Serial if enabled, or drop WebSocket if buffer is full
        }

        chunkLen = (newlinePos > 0) ? newlinePos : avail;
        tail = (tail + chunkLen) % QUEUE_SIZE;
        LOGGER_UNLOCK();

        // Safe single-core (Core 1) I/O outside the spinlock
        if (serialActive && chunkLen > 0) {
            Serial.write((const uint8_t*)txBuf, chunkLen);
        }
        if (webActive && chunkLen > 0) {
            wsConsole.textAll(txBuf, chunkLen);
        }
    }
};
