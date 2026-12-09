#include "../config/Configuration.h"
#include "SmlCommon.h"
#include <base64.h> // Built into both ESP8266 and ESP32 Arduino cores

#define HTTP_TIMEOUT_SEC 5
#define TIBBER_PULSE_RETRY_INTERVAL 2000 // milliseconds
#define ONTIBBER_BUFFER_SIZE 32

static unsigned long last_failed_tibber_ms = 0;
static unsigned long request_started_ms = 0;

static uint8_t guess = 0;
static uint8_t success_counter = 0;

// State tracking across async callbacks (Core 0 -> Core 1)
static volatile bool tibber_busy = false;
static volatile bool tibber_parsed_ok = false;
static volatile bool tibber_req_finished = false;
static volatile int tibber_last_http_code = 0;
static volatile unsigned int tibber_byte_counter = 0;
static unsigned int tibber_last_bytes = 0;

const char* tibber_rpc[] = {"/data.json?node_id=", "/node_data.json?node_id="};

void TibberPulse_URL_guesser(void) {
  if (success_counter > 0) {
    success_counter--;
  } else {
    guess = (guess + 1) % 2;
  }
}

// Shared helper to drain and parse incoming SML bytes (Safe with lock-free WebDebugLogger)
static void processTibberStream(asyncHTTPrequest* req) {
  uint8_t buf[ONTIBBER_BUFFER_SIZE];
  // buffer hex output for logging: 3 chars per byte (delimiter + 2 hex) + null terminator
  char hexBuf[ONTIBBER_BUFFER_SIZE * 3 + 1];
  // lookup table for fast hex conversion
  static const char hexChars[] PROGMEM = "0123456789abcdef";

  while (true) {
    size_t len = req->responseRead(buf, sizeof(buf));
    if (len == 0) break;

    size_t hexIdx = 0;
    bool logHex = (success_counter < 10);

    for (size_t i = 0; i < len; i++) {
      uint8_t val = buf[i];
      tibber_byte_counter=tibber_byte_counter+1;

      sml_states_t s = smlParseByte(val);

      // byte to hex output for logging, if enabled
      if ( ( logHex || SML_UNEXPECTED==s) && (hexIdx + 3 < sizeof(hexBuf))) {
        hexBuf[hexIdx++] = (s == SML_UNEXPECTED) ? '%' : ' ';
        hexBuf[hexIdx++] = pgm_read_byte(&hexChars[(val >> 4) & 0x0F]);
        hexBuf[hexIdx++] = pgm_read_byte(&hexChars[val & 0x0F]);
      }

      if (s == SML_FINAL) {
        success_counter = 10;
        tibber_parsed_ok = true;
        logHex = false;
      }
    }

    if (hexIdx > 0) {
      hexBuf[hexIdx] = '\0';
      DEBUG_SERIAL.println(hexBuf);
    }
  }
}

// 1. Streams incoming binary SML bytes as TCP packets arrive (Core 0)
void onTibberData(void* optParm, asyncHTTPrequest* req, size_t available) {
  if (req->responseHTTPcode() != 200) return;
  processTibberStream(req);
}

// 2. Handles request completion, HTTP errors, and URL fallback guessing (Core 0)
void onTibberReadyState(void* optParm, asyncHTTPrequest* req, int readyState) {
  if (readyState == 4) { // 4 = readyStateDone
    int code = req->responseHTTPcode();

    // Drain any trailing bytes still sitting in xbuf when Connection: close arrives
    if (code == 200 && req->available() > 0) {
      processTibberStream(req);
    }

    tibber_last_http_code = code;
    tibber_last_bytes = tibber_byte_counter;
    tibber_byte_counter = 0; // Reset byte counter for next request

    if (code != 200) {
      last_failed_tibber_ms = millis();
    }

    tibber_req_finished = true;
    tibber_busy = false; // Release lock so loopTask (Core 1) can start the next request
  }
}

// Call once in setup()
void TibberPulseSetup() {
  request->setDebug(false);
  request->setTimeout(HTTP_TIMEOUT_SEC);
  request->onData(onTibberData);
  request->onReadyStateChange(onTibberReadyState);
}

// Call periodically in loop() (non-blocking, Core 1)
bool parseTibberPulse() {
  // Print completion status on Core 1 in exact chronological order
  if (tibber_req_finished) {
    tibber_req_finished = false;
    if (tibber_last_http_code == 200) {
      DEBUG_SERIAL.print(F("\nSML, Number of bytes parsed: "));
      DEBUG_SERIAL.println(tibber_last_bytes);
    } else {
      DEBUG_SERIAL.printf_P(PSTR("HTTP request failed, error code: %d\n"), tibber_last_http_code);
    }
  }

  // Never touch `request` while Core 0 is still draining data or closing the socket
  if (tibber_busy) {
    // Safety net ONLY if AsyncTCP stalls mid-flight and never fires readyState == 4
    if (millis() - request_started_ms > (HTTP_TIMEOUT_SEC + 3) * 1000UL) {
      DEBUG_SERIAL.println(F("TibberPulse request stalled, forcing abort..."));
      request->abort();
      tibber_byte_counter = 0;
      last_failed_tibber_ms = millis();
      tibber_busy = false;
    }
    return false;
  }

  if (request->readyState() == 0 || request->readyState() == 4) {
    if (!tibber_parsed_ok) {
      TibberPulse_URL_guesser();
    }
    tibber_parsed_ok = false;

    if (millis() - last_failed_tibber_ms < TIBBER_PULSE_RETRY_INTERVAL) {
      DEBUG_SERIAL.println(F("Waiting before retrying TibberPulse request..."));
      return false; // Avoid hammering the server after a recent failure
    }

    char url[128];
    snprintf_P(url, sizeof(url), PSTR("http://%s%s%u"), tibber_host, tibber_rpc[guess], tibber_nodeid);
    DEBUG_SERIAL.printf_P(PSTR("Querying TibberPulse raw SML URL:%s, user:%s\r\n"), url, tibber_user);

    tibber_busy = true;
    request_started_ms = millis();

    if (request->open("GET", url)) {
      // Build Basic Auth header: "Basic " + base64("user:password")
      String auth = String(tibber_user) + ":" + String(tibber_password);
      String encoded = base64::encode(auth);
      encoded.replace("\n", ""); // Prevent line-wrap breaks in HTTP headers
      encoded.replace("\r", "");
      String authHeader = "Basic " + encoded;

      request->setReqHeader(F("Authorization"), authHeader.c_str());
      request->setReqHeader(F("Connection"), F("close"));
      request->send();
      return true; // Request successfully started
    } else {
      tibber_busy = false;
    }
  }
  return false; // Busy or failed to open
}
