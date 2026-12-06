#include "../config/Configuration.h"
#include "SmlCommon.h"
#include <base64.h> // Built into both ESP8266 and ESP32 Arduino cores

#define HTTP_TIMEOUT_SEC 5

static uint8_t guess = 0;
static uint8_t success_counter = 0;

// State tracking across async callbacks
static volatile bool tibber_parsed_ok = false;
static unsigned int tibber_byte_counter = 0;

const char* tibber_rpc[] = {"/data.json?node_id=", "/node_data.json?node_id="};

void TibberPulse_URL_guesser(void) {
  if (success_counter > 0) {
    success_counter--;
  } else {
    guess = (guess + 1) % 2;
  }
}

// 1. Streams incoming binary SML bytes as TCP packets arrive
void onTibberData(void* optParm, asyncHTTPrequest* req, size_t available) {
  if (req->responseHTTPcode() != 200) return;

  uint8_t buf[64];
  while (req->available() > 0) {
    size_t len = req->responseRead(buf, sizeof(buf));
    for (size_t i = 0; i < len; i++) {
      uint8_t val = buf[i];
      tibber_byte_counter++;

      if (success_counter < 10) {        
        DEBUG_SERIAL.printf_P(PSTR("%02x "), val);
      }

      sml_states_t s = smlParseByte(val);
      if (s == SML_UNEXPECTED) {
        DEBUG_SERIAL.printf_P(PSTR(">>> Unexpected byte >%02X<! <<<\n"), val);
      } else if (s == SML_FINAL) {
        success_counter = 10;
        tibber_parsed_ok = true;
      }
    }
  }
}

// 2. Handles request completion, HTTP errors, and URL fallback guessing
void onTibberReadyState(void* optParm, asyncHTTPrequest* req, int readyState) {
  if (readyState == 4) { // 4 = readyStateDone
    int code = req->responseHTTPcode();
    if (code == 200) {
      DEBUG_SERIAL.print(F("\nSML, Number of bytes parsed: "));
      DEBUG_SERIAL.println(tibber_byte_counter);
    } else {
      DEBUG_SERIAL.printf_P(PSTR("HTTP request failed, error code: %d\n"), code);
    }

    if (!tibber_parsed_ok) {
      TibberPulse_URL_guesser();
    }
  }
}

// Call once in setup()
void TibberPulseSetup() {
  request->setDebug(false);
  request->setTimeout(HTTP_TIMEOUT_SEC);
  request->onData(onTibberData);
  request->onReadyStateChange(onTibberReadyState);
}

// Call periodically in loop() (non-blocking)
bool parseTibberPulse() {
  if (request->readyState() == 0 || request->readyState() == 4) {
    tibber_parsed_ok = false;
    tibber_byte_counter = 0;

    char url[128];
    snprintf_P(url, sizeof(url), PSTR("http://%s%s%u"), tibber_host, tibber_rpc[guess], tibber_nodeid);
    DEBUG_SERIAL.printf_P(PSTR("Querying TibberPulse raw SML URL:%s, user:%s\r\n"), url, tibber_user);

    if (request->open("GET", url)) {
      // Build Basic Auth header: "Basic " + base64("user:password")
      String auth = String(tibber_user) + ":" + String(tibber_password);
      String encoded = base64::encode(auth);
      encoded.replace("\n", ""); // Prevent line-wrap breaks in HTTP headers
      encoded.replace("\r", "");
      String authHeader = F("Basic ") + encoded;

      request->setReqHeader(F("Authorization"), authHeader.c_str());
      request->setReqHeader(F("Connection"), F("close")); // needed? or let the server decide? TibberPulse is HTTP/1.1
      request->send();
      return true; // Request successfully started
    }
  }
  return false; // Busy or failed to open
}
