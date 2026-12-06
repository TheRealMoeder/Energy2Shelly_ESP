#include "../config/Configuration.h"
#include "../data/DataProcessing.h"
#include <asyncHTTPrequest.h>

asyncHTTPrequest request;

// Callback function (acts as your checker when data is ready)
void onHttpResponse(void* optParm, asyncHTTPrequest* req, int readyState) {
  if (readyState == 4) { // 4 = readyStateDone
    if (req->responseHTTPcode() == 200) {
      JsonDocument json;
      DeserializationError error = deserializeJson(json, req->responseText());

      if (!error) {
        if (strcmp(power_path, "") == 0) {
          DEBUG_SERIAL.println(F("HTTP query: no JSONPath for power data provided"));
        } else {
          setJsonPathPower(json);
        }
      } else {
        DEBUG_SERIAL.printf(F("JSON Deserialization Error: "));
        DEBUG_SERIAL.println(error.c_str());
      }
    } else {
      DEBUG_SERIAL.printf(F("HTTP Error:"));
      DEBUG_SERIAL.println(req->responseHTTPcode());
    }
  }
}

void HTTPsetup() {
  request.setDebug(false);
  request.onReadyStateChange(onHttpResponse);
}

void queryHTTP() {
  // 0 = readyStateUnsent, 4 = readyStateDone
  if (request.readyState() == 0 || request.readyState() == 4) {
    DEBUG_SERIAL.println(F("Querying HTTP source (Async)"));
    if (request.open("GET", http_server)) {
      request.send();
    }
  }
}
