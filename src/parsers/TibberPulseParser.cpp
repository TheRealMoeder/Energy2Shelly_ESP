#include "../config/Configuration.h"
#include "SmlCommon.h"

#define HTTP_TIMEOUT 5000
#define INACTIVITY_READ_TIMEOUT 3000

static uint8_t guess = 0;
static uint8_t success_counter = 0;

const char* tibber_rpc[] = {"/data.json?node_id=", "/node_data.json?node_id="}; // fixed rpc path

void TibberPulse_URL_guesser(void)
{
  if (success_counter > 0)
  { // keep old URL fetch some time
    success_counter--;
  }
  else
  { // try another one
    guess++;
    guess %= 2;
  }
}

// State variables to maintain the persistent stream across polling loops
static bool stream_active = false;
static unsigned long last_byte_time = 0;

void parseTibberPulse()
{
  // Check if the active stream has stalled/timed out
  if (stream_active && (millis() - last_byte_time > INACTIVITY_READ_TIMEOUT))
  {
    DEBUG_SERIAL.println(F("Error: Stream inactivity timeout. Resetting connection."));
    http->end();
    stream_active = false;
    TibberPulse_URL_guesser();
  }

  // If already connected and healthy, do nothing
  if (stream_active && http->connected())
  {
    return ;
  }

  // Clean up any stale state before reconnecting
  http->end();
  stream_active = false;

  DEBUG_SERIAL.print(F("Connecting to TibberPulse raw SML stream: "));
  char url[128];
  snprintf_P(url, sizeof(url), PSTR("http://%s%s%u"), tibber_host, tibber_rpc[guess], tibber_nodeid);
  DEBUG_SERIAL.printf("URL:%s, user:%s\r\n", url, tibber_user);

  http->useHTTP10(false); // HTTP/1.1 for persistent streaming
  http->setReuse(true);   // Keep TCP connection open
  http->begin(wifi_client, url);

 // Use Bearer token if tibber_user is empty or "token", otherwise fall back to Basic Auth
  if (strlen(tibber_user) == 0 || strcasecmp(tibber_user, "token") == 0)
  {
    char authHeader[160];
    snprintf_P(authHeader, sizeof(authHeader), PSTR("Bearer %s"), tibber_password);
    http->addHeader("Authorization", authHeader);
  }
  else
  {
   http->setAuthorization(tibber_user, tibber_password);
  }
  http->setTimeout(HTTP_TIMEOUT);

  int httpResponseCode = http->GET();
  if (httpResponseCode == HTTP_CODE_OK) // 200
  {
    stream_active = true;
    last_byte_time = millis();
    DEBUG_SERIAL.println(F("Stream connected."));
    return ;
  }
  else
  {
    DEBUG_SERIAL.printf("HTTP request failed, error code: %d\r\n", httpResponseCode);
    http->end();
    TibberPulse_URL_guesser();
    return ;
  }
}

bool pollTibberPulse()
{
  // Bail out immediately if the stream isn't open
  if (!stream_active || !http->connected())
  {
    stream_active = false;
    return false;
  }

  WiFiClient *w = http->getStreamPtr();
  if (!w || !w->available())
  {
    return false;
  }

  bool ret = false;
  unsigned int counter = 0;
  static unsigned int last_success_counter = 0;

  while (w->available())
  {
    counter++;
    last_success_counter++;
    unsigned char val = w->read();
    last_byte_time = millis(); // Keep alive timestamp updated

    if (success_counter < 10)
    {
      DEBUG_SERIAL.printf("%02x ", val);
    }

    sml_states_t s = smlParseByte(val);
    if (s == SML_UNEXPECTED)
    {
      DEBUG_SERIAL.printf("%%%02X,", val);
    }
    else if (s == SML_FINAL)
    {
      success_counter = 10;
      ret = true;
      DEBUG_SERIAL.printf("\nSML, Bytes parsed: %u\n", last_success_counter);
      last_success_counter = 0;
    }
  }

  return ret;
}
