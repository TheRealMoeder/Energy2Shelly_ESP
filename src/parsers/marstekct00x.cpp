#include "../config/Configuration.h"
#include "../data/DataProcessing.h"
#include "Parsers.h"
#include "../utils/utils.h"

const uint16_t CT_PORT    = 12345;

// Protokoll-Konstanten
const uint8_t SOH = 0x01;
const uint8_t STX = 0x02;
const uint8_t ETX = 0x03;

static bool ctRequestPending = false;
static unsigned long ctQuerySentTime = 0;
#define CT_TIMEOUT_MS  5000
static unsigned long timeoutCounter = 0;
static unsigned long requestCounter = 0;


char* ctQueryPacket = nullptr;
size_t ctQueryPacketLen = 0;

void initMarstekCT00XQueryPacket() {
  String shellyMac = config_doc["shelly"]["shelly_mac"] | "";
  shellyMac.toLowerCase();  

  char body[96];
  int bodyLen = snprintf(body, sizeof(body), "|%s|%s|%s|%s|0|0",
                         "HMG-50",
                         shellyMac.c_str(),
                         config_doc["marstek"]["CT_type"].as<const char*>(),
                         marstek_server_mac);

  
  size_t baseSize = 1 + 1 + bodyLen + 1 + 2;
  size_t totalLength = 0;
  for (int digits = 1; digits <= 4; digits++) {
    totalLength = baseSize + digits;
    size_t temp = totalLength, actualDigits = 0;
    do { actualDigits++; temp /= 10; } while (temp > 0);
    if (actualDigits == (size_t)digits) break;
  }

  if (ctQueryPacket != nullptr) {
    delete[] ctQueryPacket; 
  }
  ctQueryPacket = new char[totalLength + 1];
  ctQueryPacketLen = totalLength;

  int pos = snprintf(ctQueryPacket, totalLength + 1, "\x01\x02%u%s\x03",
                     (unsigned int)totalLength,
                     body);

  uint8_t xorVal = 0;
  for (int i = 0; i < pos; i++) {
    xorVal ^= (uint8_t)ctQueryPacket[i];
  }
  snprintf(ctQueryPacket + pos, 3, "%02x", xorVal);

}


uint8_t calculateChecksum(const uint8_t* data, size_t len) {
  uint8_t xorVal = 0;
  for (size_t i = 0; i < len; i++) {
    xorVal ^= data[i];
  }
  return xorVal;
}

void sendCtQuery() {
  if (ctQueryPacket == nullptr || ctQueryPacketLen == 0) {
    return;
  }

  Udp->beginPacket(marstek_server, CT_PORT);
  Udp->write((const uint8_t*)ctQueryPacket, ctQueryPacketLen);
  Udp->endPacket();
  yield();
  printPacket((const uint8_t*)ctQueryPacket, ctQueryPacketLen);
  requestCounter++;
}

void parseCtResponse(uint8_t* buffer, int len) { 
  if (len < 10 || buffer[0] != 0x01 || buffer[1] != 0x02 || buffer[len - 3] != 0x03) {
    DEBUG_SERIAL.println(F("Error: Invalid packet structure."));
    return;
  }

  
  uint8_t expectedCs = 0;
  for (int i = 0; i < len - 2; i++) {
    expectedCs ^= buffer[i];
  }
  char expectedHex[3];
  snprintf(expectedHex, sizeof(expectedHex), "%02x", expectedCs);

  if (tolower(buffer[len - 2]) != expectedHex[0] || tolower(buffer[len - 1]) != expectedHex[1]) {
    DEBUG_SERIAL.println(F("ERROR: Checksum does not match!"));
    return;
  }

  
  buffer[len - 3] = '\0';

  
  char* ptr = strchr((char*)(buffer + 2), '|');
  if (ptr == nullptr) return;
  ptr++; 

  
  int power1 = 0;
  int power2 = 0;
  int power3 = 0;
  int totalPower = 0;
  int fieldIdx = 0;

  while (ptr != nullptr && fieldIdx <= 7) {
    char* nextPipe = strchr(ptr, '|');
    if (nextPipe != nullptr) {
      *nextPipe = '\0'; 
    }

    switch (fieldIdx) {
      case 4: power1     = atoi(ptr); break; // Phase A
      case 5: power2     = atoi(ptr); break; // Phase B
      case 6: power3     = atoi(ptr); break; // Phase C
      case 7: totalPower = atoi(ptr); break; // Sum
    }

    if (nextPipe == nullptr) break;
    ptr = nextPipe + 1;
    fieldIdx++;
  }

  if (fieldIdx >= 7) {
    setPowerData(power1, power2, power3);
  } else {
    DEBUG_SERIAL.println(F("Error: Too few data fields in packet."));
  }
}

void marstekprintstatus(){
    DEBUG_SERIAL.print(F("Timeout counter: "));
    DEBUG_SERIAL.print(timeoutCounter);
    DEBUG_SERIAL.print(F(", Timeout average: "));
    if (requestCounter > 0) {
        DEBUG_SERIAL.print((float)timeoutCounter / (float)requestCounter * 1000.0);
        DEBUG_SERIAL.println(F("/1000"));
    } else {
        DEBUG_SERIAL.println(F("N/A"));
    }
}

void parseMarstekCT00X() {
  if (ctRequestPending) {   
    DEBUG_SERIAL.println(F("Marstek CT Timeout - new request will be sent"));
    timeoutCounter++;
  }

  WiFi.setSleep(false);
  delay(10);
  sendCtQuery();
  ctQuerySentTime = millis();
  ctRequestPending = true;
}

void pollMarstek() {
  if (!ctRequestPending) {
    return;
  }

  int packetSize = Udp->parsePacket();
  while (packetSize > 0) {
    uint8_t incomingPacket[512];
    int len = Udp->read(incomingPacket, sizeof(incomingPacket) - 1);
    if (len > 0) {
      incomingPacket[len] = '\0';
      printPacket((const uint8_t*)incomingPacket, len);
      parseCtResponse(incomingPacket, len);
      ctRequestPending = false;
      marstekprintstatus();
      WiFi.setSleep(Wifi_sleepMode);

    }
    packetSize = Udp->parsePacket();
    
  }
}