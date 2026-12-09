#include "../config/Configuration.h"
#include "SmlCommon.h"
#include <base64.h>

#define TIBBER_STREAM_STALL_TIMEOUT_MS 10000 // Reconnect if no valid frame for 10s
#define ONTIBBER_BUFFER_SIZE           32

static volatile bool tibber_ever_parsed_ok = false;

static volatile unsigned long last_valid_frame_ms = 0;
static volatile bool tibber_stream_running = false;


static uint8_t guess = 0;
static uint8_t success_counter = 0;
static unsigned int tibber_byte_counter = 0;

const char* tibber_rpc[] = {"/data.json?node_id=", "/node_data.json?node_id="};

void TibberPulse_URL_guesser(void) {
  if (success_counter > 0) {
    success_counter--;
  } else {
    guess = (guess + 1) % 2;
  }
}

// 1. Continuously parses incoming SML frames on Core 0 without closing the stream
void onTibberData(void* optParm, asyncHTTPrequest* req, size_t available) {
    if (req->responseHTTPcode() != 200) return;

    uint8_t buf[ONTIBBER_BUFFER_SIZE];
    char hexBuf[ONTIBBER_BUFFER_SIZE * 3 + 1]; 
    static const char hexChars[] PROGMEM = "0123456789abcdef";

    while (true) {
        size_t len = req->responseRead(buf, sizeof(buf));
        if (len == 0) break;

        size_t hexIdx = 0;
        bool logHex = (success_counter < 10);

        for (size_t i = 0; i < len; i++) {
            uint8_t val = buf[i];
            tibber_byte_counter++;

            sml_states_t s = smlParseByte(val);

            if ((logHex || (s == SML_UNEXPECTED)) && (hexIdx + 3 < sizeof(hexBuf))) {
                hexBuf[hexIdx++] = (s == SML_UNEXPECTED) ? '%' : ' ';
                hexBuf[hexIdx++] = pgm_read_byte(&hexChars[(val >> 4) & 0x0F]);
                hexBuf[hexIdx++] = pgm_read_byte(&hexChars[val & 0x0F]);
            }

            if (s == SML_FINAL) {
                success_counter = 10;
                tibber_ever_parsed_ok = true;
                last_valid_frame_ms = millis();
                logHex = false;

                // Reset counter per frame so it doesn't overflow over days of streaming
                tibber_byte_counter = 0; 
            }
        }

        if (hexIdx > 0) {
            hexBuf[hexIdx] = '\0';
            if (hexIdx>=sizeof(hexBuf)-1) {DEBUG_SERIAL.println(hexBuf);} else {DEBUG_SERIAL.print(hexBuf);}
        }
    }
}

// Call once in setup()
void TibberPulseSetup() {
  request->setDebug(false);
  // Set timeout to 10s (resets every time a TCP packet arrives from the Pulse)
  request->setTimeout(10); 
  request->onData(onTibberData);
}

void resetTibberRequest() {
  if (request != nullptr) {
    request->onData(nullptr);
    request->abort();
    delete request;
    request = nullptr;
  }
  request = new asyncHTTPrequest();
  TibberPulseSetup();
}



// Call periodically in loop() (Core 1)
bool parseTibberPulse() {
  // 1. Stream was started: monitor via watchdog only
  if (tibber_stream_running) {
    if (millis() - last_valid_frame_ms > TIBBER_STREAM_STALL_TIMEOUT_MS) {
      DEBUG_SERIAL.printf_P(PSTR("Tibber stream stalled/failed (HTTP %d), resetting stream...\n"), request->responseHTTPcode());
      tibber_stream_running = false;
      resetTibberRequest();
      return false;
    }
    return true; // Stream healthy
  }


  // 3. Open new persistent stream
  TibberPulse_URL_guesser();

  char url[128];
  snprintf_P(url, sizeof(url), PSTR("http://%s%s%u"), tibber_host, tibber_rpc[guess], tibber_nodeid);
  DEBUG_SERIAL.printf_P(PSTR("Opening persistent TibberPulse stream: %s\r\n"), url);

  if (request->open("GET", url)) {
    String auth = String(tibber_user) + ":" + String(tibber_password);
    String encoded = base64::encode(auth);
    encoded.replace("\n", "");
    encoded.replace("\r", "");
    String authHeader = "Basic " + encoded;

    request->setReqHeader(F("Authorization"), authHeader.c_str());
    last_valid_frame_ms = millis(); // Start 10s grace period for initial connect + first frame
    tibber_stream_running = true;
    request->send();
    return true;
  }

  return false;
}