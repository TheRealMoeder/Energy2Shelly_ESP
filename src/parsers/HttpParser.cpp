#include "../config/Configuration.h"
#include "../data/DataProcessing.h"

// Lightweight adapter so ArduinoJson can read directly from asyncHTTPrequest's xbuf
struct AsyncReqReader {
  asyncHTTPrequest* req;
  int read() {
    uint8_t c;
    return (req->responseRead(&c, 1) == 1) ? c : -1;
  }
  size_t readBytes(char* buffer, size_t length) {
    return req->responseRead((uint8_t*)buffer, length);
  }
};

void onHttpResponse(void* optParm, asyncHTTPrequest* req, int readyState) {
  if (readyState == 4) { // 4 = readyStateDone
    if (req->responseHTTPcode() == 200) {
      JsonDocument json;
      AsyncReqReader reader{req}; // Reads 64-byte chunks directly—no responseText() String!

      DeserializationError error = deserializeJson(json, reader);
      if (!error) {
        if (strcmp(power_path, "") == 0) {
          DEBUG_SERIAL.println(F("HTTP query: no JSONPath for power data provided"));
        } else {
          setJsonPathPower(json);
        }
      } else {
        DEBUG_SERIAL.printf_P(PSTR("JSON Deserialization Error: %s\n"), error.c_str());
      }
    } else {
      DEBUG_SERIAL.printf_P(PSTR("HTTP Error: %d\n"), req->responseHTTPcode());
    }
  }
}

void HTTPsetup() {
  request->setDebug(false);
  request->onReadyStateChange(onHttpResponse);
}

void queryHTTP() {
  // 0 = readyStateUnsent, 4 = readyStateDone
  if (request->readyState() == 0 || request->readyState() == 4) {
    DEBUG_SERIAL.println(F("Querying HTTP source (Async)"));
    if (request->open("GET", http_server)) {
      request->setReqHeader("Connection", "close");
      request->send();
    }
  }
}
