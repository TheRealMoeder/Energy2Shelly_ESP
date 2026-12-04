#include "../config/Configuration.h"
#include "../data/DataProcessing.h"

static const uint32_t HTTP_STALE_TIMEOUT_MS = 5UL * 60UL * 1000UL; // 5 minutes
static uint32_t lastValidHttpDataMillis = 0;
static bool hasValidHttpData = false;
static bool fallbackPowerApplied = false;

/** If HTTP data is unavailable or stale, apply fallback power after HTTP_STALE_TIMEOUT_MS */
static void handleHttpFailure()
{
  if ((!hasValidHttpData ||
       static_cast<uint32_t>(millis() - lastValidHttpDataMillis) >= HTTP_STALE_TIMEOUT_MS) &&
      !fallbackPowerApplied)
  {
    DEBUG_SERIAL.println(F("HTTP data unavailable; applying fallback power"));
    setPowerData(http_fallback_power);
    fallbackPowerApplied = true;
  }
}

void checkHTTPTimeout()
{
  handleHttpFailure();
}

static bool hasNumericValue(JsonDocument &json, const char *path)
{
  return resolveJsonPath(json.as<JsonVariant>(), path).is<double>();
}

static bool hasPowerData(JsonDocument &json)
{
  if (json["a_current"].is<JsonVariant>() || json["a_act_power"].is<JsonVariant>())
  {
    return json["a_act_power"].is<double>() &&
           json["b_act_power"].is<double>() &&
           json["c_act_power"].is<double>();
  }
  if (strcmp(power_path, "TRIPHASE") == 0)
  {
    return hasNumericValue(json, power_l1_path) &&
           hasNumericValue(json, power_l2_path) &&
           hasNumericValue(json, power_l3_path);
  }
  if (strcmp(power_path, "") == 0)
  {
    return false;
  }
  if (strcmp(pwr_export_path, "") != 0)
  {
    return hasNumericValue(json, power_path) &&
           hasNumericValue(json, pwr_export_path);
  }
  return hasNumericValue(json, power_path);
}

// Query a generic HTTP endpoint and parse JSON response
void queryHTTP()
{
  JsonDocument json;
  DEBUG_SERIAL.println(F("Querying HTTP source"));
  http->begin(wifi_client, http_server);
  const int status = http->GET();
  if (status < 200 || status >= 300)
  {
    DEBUG_SERIAL.printf("HTTP GET failed: %d\n", status);
    http->end();
    handleHttpFailure();
    return;
  }
  DeserializationError error = deserializeJson(json, http->getStream());
  if (error)
  {
    DEBUG_SERIAL.print(F("HTTP JSON parse failed: "));
    DEBUG_SERIAL.println(error.f_str());
    http->end();
    handleHttpFailure();
    return;
  }
  if (strcmp(power_path, "") == 0)
  {
    DEBUG_SERIAL.println(F("HTTP query: no JSONPath for power data provided"));
    http->end();
    handleHttpFailure();
    return;
  }
  if (!hasPowerData(json))
  {
    DEBUG_SERIAL.println(F("HTTP JSON missing valid power data"));
    http->end();
    handleHttpFailure();
    return;
  }
  setJsonPathPower(json);
  lastValidHttpDataMillis = millis();
  hasValidHttpData = true;
  fallbackPowerApplied = false;
  http->end();
}
