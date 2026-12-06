#include "../config/Configuration.h"
#include "../data/DataProcessing.h"
#include <AsyncHTTPRequest_Generic.h>

AsyncHTTPRequest request;


void queryHTTP() {
  if (request.readyState() == readyStateUnsent || request.readyState() == readyStateDone) {
    DEBUG_SERIAL.println(F("Querying HTTP source (Async)"));
    if (request.open("GET", http_server)) {
      request.send();
    }
  }
}

// Callback function (acts as your checker when data is ready)
void onHttpResponse(void* optParm, AsyncHTTPRequest* req, int readyState) {
  if (readyState == readyStateDone) {
    if (req->responseHTTPcode() == 200) {
      JsonDocument json;
      DeserializationError error = deserializeJson(json, req->responseText());
      
      if (!error) {
        if (strcmp(power_path, "") == 0) {
          DEBUG_SERIAL.println(F("HTTP query: no JSONPath for power data provided"));
        } else {
          setJsonPathPower(json);
        }
      }
    } else {
      DEBUG_SERIAL.printf("HTTP Error: %d\n", req->responseHTTPcode());
    }
  }
}


void HTTPsetup() {
  request.onReadyStateChange(onHttpResponse);
}
