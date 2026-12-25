#ifndef UTILS_H
#define UTILS_H

#include <Arduino.h>

enum class Energy2Shelly_ResetReason
{
  POWER_ON = 0,
  LOW_MEMORY = 1,
  MANUAL_RESET = 2,
  WIFI_DISCONNECT = 3,
  OTA_UPDATE = 4,
  RECONFIGURE = 5,
  OTHER = 6,
  AP_TIMEOUT = 7,
  REBOOT_REQUEST = 8,
  WIFI_RECONFIG = 9,
  FACTORY_RESET = 10
};

 #define RTC_RESET_COUNTER_THRESHOLD 5
 #define RTC_RESET_COUNTER_CLEAR_INTERVAL_MS 60000ull // 1 minute

void all_esp_reset(Energy2Shelly_ResetReason reason);
void update_reset_reason(Energy2Shelly_ResetReason reason);
void stackWD(void);
uint64_t extendedMillis();
void status_print(void);
void wifi_reset();
void checkreset_counter();
Energy2Shelly_ResetReason clear_rtc_power_on(void);

String getISO8601Time();
void getISO8601Time(char *buf, size_t size_buffer);
void printPacket(const uint8_t* packet, size_t length);

// to be tuned for ESP32 and ESP8266
#if defined(ESP32)
#ifdef ONA_ACTIVE
#define MIN_HEAP_SIZE 40000
#else
#define MIN_HEAP_SIZE 12000
#endif
#elif defined(ESP8266)
#ifdef ONA_ACTIVE
#define MIN_HEAP_SIZE 2000
#else
#define MIN_HEAP_SIZE 5000
#endif
#endif


#endif // UTILS_H