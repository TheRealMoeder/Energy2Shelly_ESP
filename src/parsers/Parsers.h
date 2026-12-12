#ifndef PARSERS_H
#define PARSERS_H

#include <Arduino.h>
#include "HttpParser.h"
#include "TibberPulseParser.h"

void queryHTTP();
void mqtt_callback(char *topic, byte *payload, unsigned int length);
void mqtt_reconnect();
void parseSHRDZM();
void parseSMA();
void parseSUNSPEC();
void parseTibberPulse();
void parseRCT();
void setupSMLSerial();
void parseSMLSerial();

#endif // PARSERS_H