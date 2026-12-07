#pragma once
#include "config/Configuration.h"

extern AsyncWebSocket wsConsole;
extern bool enableConsoleOutputSerial;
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
        #define LOGGER_LOCK_ISR()   
        #define LOGGER_UNLOCK_ISR()
    #else
        static const size_t QUEUE_SIZE = 512;
        #define LOGGER_LOCK()
        #define LOGGER_UNLOCK()
        #define LOGGER_LOCK_ISR()
        #define LOGGER_UNLOCK_ISR()
    #endif

    volatile char queue[QUEUE_SIZE];
    volatile size_t head = 0;
    volatile size_t tail = 0;
    volatile size_t droppedBytes = 0;

    // safeguard: returns the number of free bytes in the queue (not including the byte needed to distinguish full/empty)
    size_t getFreeSpaceUnsafe() const {
        if (head >= tail) {
            return QUEUE_SIZE - (head - tail) - 1;
        }
        return tail - head - 1;
    }

    //safeguard: returns the number of bytes currently in the queue
    void clearQueueUnsafe() {
        tail = head;
        droppedBytes = 0;
    }

    // within lock, central byte write
    void writeCharUnsafe(uint8_t character) {
        if (getFreeSpaceUnsafe() > 0) {
            if (droppedBytes > 0 && getFreeSpaceUnsafe() > 45) {
                char overflowMsg[45];
                int len = snprintf(overflowMsg, sizeof(overflowMsg), "\n[Logger Overflow: %zu bytes dropped]\n", droppedBytes);
                
                for (int i = 0; i < len; i++) {
                    queue[head] = overflowMsg[i];
                    head = (head + 1) % QUEUE_SIZE;
                }
                droppedBytes = 0; 
            }

            queue[head] = (char)character;
            head = (head + 1) % QUEUE_SIZE;
        } else {
            droppedBytes = droppedBytes + 1;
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

    // write single char, core0 and core1 safe, but NOT for ISR
    virtual size_t write(uint8_t character) override {
        if (enableConsoleOutputSerial) Serial.write(character);
        if (!enableConsoleOutputWeb) return 1;

        LOGGER_LOCK();
        if (wsConsole.count() == 0) {
            if (head != tail) clearQueueUnsafe();
        } else {
            writeCharUnsafe(character);
        }
        LOGGER_UNLOCK();

        return 1;
    }

    // write longer block, not safe in ISR
    virtual size_t write(const uint8_t *buffer, size_t size) override {
        if (enableConsoleOutputSerial) Serial.write(buffer, size);
        if (!enableConsoleOutputWeb || size == 0) return size;

        LOGGER_LOCK();
        if (wsConsole.count() == 0) {
            if (head != tail) clearQueueUnsafe();
        } else {
            for (size_t i = 0; i < size; i++) {
                writeCharUnsafe(buffer[i]);
            }
        }
        LOGGER_UNLOCK();

        return size;
    }

    // special handling for ISR debug write, NO FLASH! accessed allowed
    void IRAM_ATTR writeFromISR(const char* msg) {
        if (!enableConsoleOutputWeb || !msg) return;

        LOGGER_LOCK_ISR();
        while (*msg) {
            size_t nextHead = (head + 1) % QUEUE_SIZE;
            if (nextHead != tail) {
                queue[head] = *msg;
                head = nextHead;
            } else {
                droppedBytes = droppedBytes + 1;
            }
            msg++;
        }
        LOGGER_UNLOCK_ISR();
    }

    // needs to be called in loop() to send data over WebSocket, core0 and core1 safe
    void handleQueue() {
        if (wsConsole.count() == 0) {
            clearQueue();
            return;
        }

        if (!wsConsole.availableForWriteAll()) return; 

        size_t currentTail = 0;
        size_t sendLength = 0;

        LOGGER_LOCK();

        if (head == tail) {
            LOGGER_UNLOCK();
            return;
        }

        currentTail = tail;
        size_t currentHead = head;
        size_t maxLinearBytes = (currentHead >= currentTail) ? (currentHead - currentTail) : (QUEUE_SIZE - currentTail);
        bool foundNewline = false;

        for (size_t i = 0; i < maxLinearBytes; i++) {
            sendLength++;
            if (queue[currentTail + i] == '\n') { 
                foundNewline = true;
                break; 
            }
        }

        if (!foundNewline) {
            size_t totalBytes = (currentHead >= currentTail) ? (currentHead - currentTail) : (QUEUE_SIZE - currentTail + currentHead);
            bool newlineExistsAhead = false;
            
            for (size_t i = 0; i < totalBytes; i++) {
                if (queue[(currentTail + i) % QUEUE_SIZE] == '\n') {
                    newlineExistsAhead = true;
                    break;
                }
            }

            if (newlineExistsAhead) {
                sendLength = maxLinearBytes;
            } else {
                sendLength = 0; 
            }
        }

        LOGGER_UNLOCK();

        if (sendLength > 0) {
            const char* chunkPtr = const_cast<const char*>(&queue[currentTail]);
            wsConsole.textAll(chunkPtr, sendLength);

            LOGGER_LOCK();
            if (tail == currentTail) {
                tail = (currentTail + sendLength) % QUEUE_SIZE;
            }
            LOGGER_UNLOCK();
        }
    }
};
