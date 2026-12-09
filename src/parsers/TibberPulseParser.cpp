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

bool parseTibberPulse() {
  int state = request->readyState();

  // 1. If stream was marked running, check our 12s SML frame watchdog
  if (tibber_stream_running) {
    if (millis() - last_valid_frame_ms <= TIBBER_STREAM_STALL_TIMEOUT_MS) {
      return true;
    }

    DEBUG_SERIAL.printf_P(PSTR("Tibber stream stalled (state %d, HTTP %d), resetting...\n"), state, request->responseHTTPcode());
    tibber_stream_running = false;

    // Only call abort() if the request is actually still active (states 1..3)
    if (state != 0 && state != 4) {
      request->abort();
      return false; // Let AsyncTCP finish closing before calling open() next time
    }
  }

  // 2. Do not call open() while a previous socket is still closing
  if (state != 0 && state != 4) {
    return false;
  }

  // 3. Open persistent stream on the single static request instance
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
    last_valid_frame_ms = millis();
    tibber_stream_running = true;
    request->send();
    return true;
  }

  return false;
}
