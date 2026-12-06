#include "../config/Configuration.h"
#include "../data/DataProcessing.h"

static const uint32_t HTTP_STALE_TIMEOUT_MS = 5UL * 60UL * 1000UL; // 5 minutes
static const uint32_t HTTP_REQUEST_TIMEOUT_MS = 10UL * 1000UL;
static uint32_t lastValidHttpDataMillis = 0;
static bool hasValidHttpData = false;
static bool fallbackPowerApplied = false;
static AsyncClient httpClient;
static bool httpClientInitialized = false;
static bool httpRequestInProgress = false;
static uint32_t httpRequestStartedAt = 0;
static String httpServerHost;
static String httpServerPath;
static String httpResponseBuffer;
static String httpRequestBuffer;
static uint16_t httpServerPort = 80;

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

static bool decodeChunkedBody(const String &encoded, String &decoded)
{
  size_t offset = 0;
  while (offset < encoded.length())
  {
    const int lineEnd = encoded.indexOf("\r\n", static_cast<int>(offset));
    if (lineEnd < 0)
      return false;

    String sizeLine = encoded.substring(static_cast<int>(offset), lineEnd);
    const int extensionStart = sizeLine.indexOf(';');
    if (extensionStart >= 0)
      sizeLine.remove(extensionStart);
    sizeLine.trim();

    char *end = nullptr;
    const unsigned long chunkLength = strtoul(sizeLine.c_str(), &end, 16);
    if (end == sizeLine.c_str() || *end != '\0')
      return false;

    offset = static_cast<size_t>(lineEnd) + 2;
    if (chunkLength == 0)
      return true;
    if (chunkLength > encoded.length() - offset ||
        encoded.length() - offset - chunkLength < 2)
      return false;

    decoded.concat(encoded.c_str() + offset, chunkLength);
    offset += chunkLength;
    if (encoded[offset] != '\r' || encoded[offset + 1] != '\n')
      return false;
    offset += 2;
  }
  return false;
}

static void failHttpRequest(const char *reason)
{
  if (!httpRequestInProgress)
    return;

  httpRequestInProgress = false;
  httpResponseBuffer = "";
  DEBUG_SERIAL.printf("HTTP request failed: %s\n", reason);
  handleHttpFailure();
  httpClient.close();
}

static void processHttpResponse()
{
  const int headerEnd = httpResponseBuffer.indexOf("\r\n\r\n");
  if (headerEnd < 0)
  {
    failHttpRequest("incomplete response headers");
    return;
  }

  const String headers = httpResponseBuffer.substring(0, headerEnd);
  const int statusLineEnd = headers.indexOf("\r\n");
  const String statusLine = statusLineEnd < 0 ? headers : headers.substring(0, statusLineEnd);
  const int statusStart = statusLine.indexOf(' ') + 1;
  const int statusEnd = statusLine.indexOf(' ', statusStart);
  const int status = statusLine.substring(statusStart, statusEnd < 0 ? statusLine.length() : statusEnd).toInt();
  if (status < 200 || status >= 300)
  {
    DEBUG_SERIAL.printf("HTTP GET failed: %d\n", status);
    httpRequestInProgress = false;
    httpResponseBuffer = "";
    handleHttpFailure();
    return;
  }

  String responseBody = httpResponseBuffer.substring(headerEnd + 4);
  String lowerHeaders = headers;
  lowerHeaders.toLowerCase();
  const int contentLengthHeader = lowerHeaders.indexOf("content-length:");
  if (contentLengthHeader >= 0)
  {
    const int valueStart = contentLengthHeader + strlen("content-length:");
    const int valueEnd = lowerHeaders.indexOf("\r\n", valueStart);
    const int contentLength = lowerHeaders.substring(valueStart, valueEnd < 0 ? lowerHeaders.length() : valueEnd).toInt();
    if (contentLength < 0 || responseBody.length() < static_cast<size_t>(contentLength))
    {
      failHttpRequest("incomplete response body");
      return;
    }
    responseBody.remove(contentLength);
  }
  else if (lowerHeaders.indexOf("chunked") >= 0)
  {
    String decodedBody;
    if (!decodeChunkedBody(responseBody, decodedBody))
    {
      failHttpRequest("incomplete chunked response body");
      return;
    }
    responseBody = decodedBody;
  }

  JsonDocument json;
  DeserializationError error = deserializeJson(json, responseBody);
  if (error)
  {
    DEBUG_SERIAL.print(F("HTTP JSON parse failed: "));
    DEBUG_SERIAL.println(error.f_str());
    failHttpRequest("invalid JSON response");
    return;
  }
  if (strcmp(power_path, "") == 0)
  {
    DEBUG_SERIAL.println(F("HTTP query: no JSONPath for power data provided"));
    failHttpRequest("no JSONPath configured");
    return;
  }
  if (!hasPowerData(json))
  {
    DEBUG_SERIAL.println(F("HTTP JSON missing valid power data"));
    failHttpRequest("missing valid power data");
    return;
  }
  setJsonPathPower(json);
  lastValidHttpDataMillis = millis();
  hasValidHttpData = true;
  fallbackPowerApplied = false;
  httpRequestInProgress = false;
  httpResponseBuffer = "";
}

static bool hasCompleteContentLengthResponse()
{
  const int headerEnd = httpResponseBuffer.indexOf("\r\n\r\n");
  if (headerEnd < 0)
    return false;

  String lowerHeaders = httpResponseBuffer.substring(0, headerEnd);
  lowerHeaders.toLowerCase();
  const int contentLengthHeader = lowerHeaders.indexOf("content-length:");
  if (contentLengthHeader < 0)
    return false;

  const int valueStart = contentLengthHeader + strlen("content-length:");
  const int valueEnd = lowerHeaders.indexOf("\r\n", valueStart);
  const long contentLength = lowerHeaders.substring(valueStart, valueEnd < 0 ? lowerHeaders.length() : valueEnd).toInt();
  const size_t bodyLength = httpResponseBuffer.length() - static_cast<size_t>(headerEnd + 4);
  return contentLength >= 0 && bodyLength >= static_cast<size_t>(contentLength);
}

static void onHttpClientConnect(void *optParm, AsyncClient *client)
{
  (void)optParm;
  if (!httpRequestInProgress)
    return;

  httpRequestBuffer = "GET ";
  httpRequestBuffer += httpServerPath;
  httpRequestBuffer += " HTTP/1.0\r\nHost: ";
  httpRequestBuffer += httpServerHost;
  if (httpServerPort != 80)
  {
    httpRequestBuffer += ":";
    httpRequestBuffer += httpServerPort;
  }
  httpRequestBuffer += "\r\nAccept: application/json\r\nConnection: close\r\n\r\n";

  if (client->add(httpRequestBuffer.c_str(), httpRequestBuffer.length()) != httpRequestBuffer.length() ||
      !client->send())
  {
    failHttpRequest("could not send request");
  }
}

static void onHttpClientData(void *optParm, AsyncClient *client, void *data, size_t length)
{
  (void)optParm;
  if (httpRequestInProgress)
  {
    httpResponseBuffer.concat(static_cast<const char *>(data), length);
    if (hasCompleteContentLengthResponse())
    {
      processHttpResponse();
      client->close();
    }
  }
}

static void onHttpClientDisconnect(void *optParm, AsyncClient *client)
{
  (void)optParm;
  (void)client;
  if (httpRequestInProgress)
    processHttpResponse();
}

static void onHttpClientError(void *optParm, AsyncClient *client, int8_t error)
{
  (void)optParm;
  (void)client;
  char reason[40];
  snprintf(reason, sizeof(reason), "connection error %d", error);
  failHttpRequest(reason);
}

static bool parseHttpUrl(const String &url)
{
  if (!url.substring(0, 7).equalsIgnoreCase("http://"))
    return false;

  const int authorityStart = 7;
  int authorityEnd = url.indexOf('/', authorityStart);
  const int queryStart = url.indexOf('?', authorityStart);
  if (authorityEnd < 0 || (queryStart >= 0 && queryStart < authorityEnd))
    authorityEnd = queryStart;
  if (authorityEnd < 0)
    authorityEnd = url.length();

  String authority = url.substring(authorityStart, authorityEnd);
  const int portSeparator = authority.lastIndexOf(':');
  httpServerPort = 80;
  if (portSeparator >= 0)
  {
    const long port = authority.substring(portSeparator + 1).toInt();
    if (port <= 0 || port > 65535)
      return false;
    httpServerPort = static_cast<uint16_t>(port);
    authority.remove(portSeparator);
  }
  if (authority.length() == 0)
    return false;

  httpServerHost = authority;
  httpServerPath = authorityEnd == static_cast<int>(url.length()) ? "/" : url.substring(authorityEnd);
  if (httpServerPath.startsWith("?"))
    httpServerPath = "/" + httpServerPath;
  return true;
}

// Start an asynchronous request; the response is consumed by the AsyncClient callbacks.
void queryHTTP()
{
  if (httpRequestInProgress)
  {
    DEBUG_SERIAL.println(F("HTTP request still in progress; skipping query"));
    return;
  }

  if (!parseHttpUrl(String(http_server)))
  {
    DEBUG_SERIAL.println(F("HTTP URL is invalid; expected http://host[:port]/path"));
    handleHttpFailure();
    return;
  }

  if (!httpClientInitialized)
  {
    httpClient.onConnect(onHttpClientConnect);
    httpClient.onData(onHttpClientData);
    httpClient.onDisconnect(onHttpClientDisconnect);
    httpClient.onError(onHttpClientError);
    httpClientInitialized = true;
  }

  DEBUG_SERIAL.println(F("Querying HTTP source (async)"));
  httpResponseBuffer = "";
  httpRequestStartedAt = millis();
  httpRequestInProgress = true;
  if (!httpClient.connect(httpServerHost.c_str(), httpServerPort))
  {
    failHttpRequest("connection could not be started");
  }
}

void checkHTTPTimeout()
{
  if (httpRequestInProgress &&
      static_cast<uint32_t>(millis() - httpRequestStartedAt) >= HTTP_REQUEST_TIMEOUT_MS)
  {
    failHttpRequest("request timed out");
  }
  else
  {
    handleHttpFailure();
  }
}
